#include "audio_capture.hpp"

#include <audioclient.h>
#include <audioclientactivationparams.h>
#include <mmdeviceapi.h>
#include <ks.h>
#include <ksmedia.h>
#include <wrl.h>
#include <wrl/wrappers/corewrappers.h>

#include <algorithm>
#include <cstdio>
#include <system_error>

#include "plugin/log.hpp"
#include "route/audio_wave.hpp"

namespace satnav {
namespace {

using Microsoft::WRL::ComPtr;
using Microsoft::WRL::Make;
using Microsoft::WRL::Wrappers::Event;

class ActivationHandler final : public Microsoft::WRL::RuntimeClass<
    Microsoft::WRL::RuntimeClassFlags<Microsoft::WRL::ClassicCom>,
    IActivateAudioInterfaceCompletionHandler, Microsoft::WRL::FtmBase> {
public:
    Event completed{CreateEventW(nullptr, FALSE, FALSE, nullptr)};
    HRESULT result = E_FAIL;
    ComPtr<IAudioClient> client;

    HRESULT STDMETHODCALLTYPE ActivateCompleted(IActivateAudioInterfaceAsyncOperation* operation) override {
        HRESULT activation_result = E_FAIL;
        ComPtr<IUnknown> audio;
        result = operation->GetActivateResult(&activation_result, audio.GetAddressOf());
        if (SUCCEEDED(result)) result = activation_result;
        if (SUCCEEDED(result)) result = audio.As(&client);
        SetEvent(completed.Get());
        return S_OK;
    }
};

HRESULT activate_excluding_game(ComPtr<IAudioClient>& client) {
    auto handler = Make<ActivationHandler>();
    if (!handler) return E_OUTOFMEMORY;
    if (!handler->completed.IsValid()) return HRESULT_FROM_WIN32(GetLastError());

    AUDIOCLIENT_ACTIVATION_PARAMS params{};
    params.ActivationType = AUDIOCLIENT_ACTIVATION_TYPE_PROCESS_LOOPBACK;
    params.ProcessLoopbackParams.TargetProcessId = GetCurrentProcessId();
    params.ProcessLoopbackParams.ProcessLoopbackMode = PROCESS_LOOPBACK_MODE_EXCLUDE_TARGET_PROCESS_TREE;
    PROPVARIANT variant{};
    variant.vt = VT_BLOB;
    variant.blob.cbSize = sizeof(params);
    variant.blob.pBlobData = reinterpret_cast<BYTE*>(&params);

    ComPtr<IActivateAudioInterfaceAsyncOperation> operation;
    HRESULT hr = ActivateAudioInterfaceAsync(VIRTUAL_AUDIO_DEVICE_PROCESS_LOOPBACK, __uuidof(IAudioClient),
                                              &variant, handler.Get(), operation.GetAddressOf());
    if (FAILED(hr)) return hr;
    // The activation is asynchronous and has no cancellation API. Keep its
    // parameters and handler alive until it completes, including on shutdown.
    if (WaitForSingleObject(handler->completed.Get(), INFINITE) != WAIT_OBJECT_0)
        return HRESULT_FROM_WIN32(GetLastError());
    client = handler->client;
    return handler->result;
}

} // namespace

AudioCapture::~AudioCapture() { stop(); }

void AudioCapture::start() {
    if (worker_.joinable()) return;
    stop_event_ = CreateEventW(nullptr, TRUE, FALSE, nullptr);
    if (!stop_event_) {
        rto::log::warn("Could not create audio capture stop event");
        return;
    }
    try {
        worker_ = std::thread(&AudioCapture::run, this);
    } catch (const std::system_error& error) {
        CloseHandle(stop_event_);
        stop_event_ = nullptr;
        rto::log::warn(std::string("Could not start audio capture: ") + error.what());
    }
}

void AudioCapture::stop() {
    if (worker_.joinable()) {
        SetEvent(stop_event_);
        worker_.join();
        CloseHandle(stop_event_);
        stop_event_ = nullptr;
    }
    peak_.store(0.0f, std::memory_order_relaxed);
    for (std::size_t i = 0; i < kMaxSpectrumBands; ++i) {
        spectrum_bands_[i].store(0.0f, std::memory_order_relaxed);
        spectrum_peaks_[i].store(0.0f, std::memory_order_relaxed);
    }
}

float AudioCapture::consume_peak() {
    return peak_.exchange(0.0f, std::memory_order_relaxed);
}

void AudioCapture::configure(float cutoff_hz, float sensitivity, float cooldown_s) {
    cutoff_hz_.store(cutoff_hz, std::memory_order_relaxed);
    sensitivity_.store(sensitivity, std::memory_order_relaxed);
    cooldown_s_.store(cooldown_s, std::memory_order_relaxed);
}

void AudioCapture::configure_spectrum(bool enabled, int band_count, float sensitivity, float decay) {
    spectrum_bars_.store(band_count, std::memory_order_relaxed);
    spectrum_sensitivity_.store(sensitivity, std::memory_order_relaxed);
    spectrum_decay_.store(decay, std::memory_order_relaxed);
    spectrum_enabled_.store(enabled, std::memory_order_relaxed);
}

int AudioCapture::read_spectrum(std::array<float, kMaxSpectrumBands>& out_bands,
                                std::array<float, kMaxSpectrumBands>& out_peaks) const {
    if (!spectrum_enabled_.load(std::memory_order_relaxed)) {
        out_bands.fill(0.0f);
        out_peaks.fill(0.0f);
        return 0;
    }
    const int count = std::clamp(spectrum_bars_.load(std::memory_order_relaxed),
                                 8, static_cast<int>(kMaxSpectrumBands));
    for (int i = 0; i < count; ++i) {
        out_bands[static_cast<std::size_t>(i)] = spectrum_bands_[static_cast<std::size_t>(i)].load(std::memory_order_relaxed);
        out_peaks[static_cast<std::size_t>(i)] = spectrum_peaks_[static_cast<std::size_t>(i)].load(std::memory_order_relaxed);
    }
    for (std::size_t i = static_cast<std::size_t>(count); i < kMaxSpectrumBands; ++i) {
        out_bands[i] = 0.0f;
        out_peaks[i] = 0.0f;
    }
    return count;
}

void AudioCapture::run() {
    HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    if (SUCCEEDED(hr)) {
        hr = capture_loop();
        CoUninitialize();
    }
    if (FAILED(hr)) {
        char message[128];
        std::snprintf(message, sizeof(message), "Audio-reactive trace capture failed (HRESULT 0x%08lX)",
                      static_cast<unsigned long>(hr));
        rto::log::warn(message);
    }
}

HRESULT AudioCapture::capture_loop() {
    ComPtr<IAudioClient> client;
    HRESULT hr = activate_excluding_game(client);
    if (FAILED(hr)) return hr;
    if (WaitForSingleObject(stop_event_, 0) == WAIT_OBJECT_0) return S_OK;

    constexpr int sample_rate = 48000;
    WAVEFORMATEXTENSIBLE format{};
    format.Format.wFormatTag = WAVE_FORMAT_EXTENSIBLE;
    format.Format.nChannels = 2;
    format.Format.nSamplesPerSec = sample_rate;
    format.Format.wBitsPerSample = 32;
    format.Format.nBlockAlign = 2 * sizeof(float);
    format.Format.nAvgBytesPerSec = sample_rate * format.Format.nBlockAlign;
    format.Format.cbSize = sizeof(WAVEFORMATEXTENSIBLE) - sizeof(WAVEFORMATEX);
    format.Samples.wValidBitsPerSample = 32;
    format.dwChannelMask = SPEAKER_FRONT_LEFT | SPEAKER_FRONT_RIGHT;
    format.SubFormat = KSDATAFORMAT_SUBTYPE_IEEE_FLOAT;

    hr = client->Initialize(AUDCLNT_SHAREMODE_SHARED,
                            AUDCLNT_STREAMFLAGS_LOOPBACK | AUDCLNT_STREAMFLAGS_EVENTCALLBACK |
                            AUDCLNT_STREAMFLAGS_AUTOCONVERTPCM,
                            0, 0, &format.Format, nullptr);
    if (FAILED(hr)) return hr;
    Event samples_ready{CreateEventW(nullptr, FALSE, FALSE, nullptr)};
    if (!samples_ready.IsValid()) return HRESULT_FROM_WIN32(GetLastError());
    hr = client->SetEventHandle(samples_ready.Get());
    if (FAILED(hr)) return hr;
    ComPtr<IAudioCaptureClient> capture;
    hr = client->GetService(IID_PPV_ARGS(capture.GetAddressOf()));
    if (FAILED(hr)) return hr;
    hr = client->Start();
    if (FAILED(hr)) return hr;

    rto::log::info("Audio-reactive trace capture started (external audio, 48 kHz stereo)");
    BassDetector detector(sample_rate);
    SpectrumAnalyzer spectrum(sample_rate);
    std::array<float, SpectrumAnalyzer::kMaxBands> spec_bands{};
    std::array<float, SpectrumAnalyzer::kMaxBands> spec_peaks{};
    bool was_spec_enabled = false;
    const HANDLE events[] = {stop_event_, samples_ready.Get()};
    while (true) {
        const DWORD signaled = WaitForMultipleObjects(2, events, FALSE, INFINITE);
        if (signaled == WAIT_OBJECT_0) break;
        if (signaled != WAIT_OBJECT_0 + 1) {
            hr = HRESULT_FROM_WIN32(GetLastError());
            break;
        }
        UINT32 frames = 0;
        while (SUCCEEDED(hr = capture->GetNextPacketSize(&frames)) && frames) {
            BYTE* data = nullptr;
            DWORD flags = 0;
            hr = capture->GetBuffer(&data, &frames, &flags, nullptr, nullptr);
            if (FAILED(hr)) break;
            const float* stereo = (flags & AUDCLNT_BUFFERFLAGS_SILENT) ? nullptr : reinterpret_cast<const float*>(data);
            detector.configure(cutoff_hz_.load(std::memory_order_relaxed),
                               sensitivity_.load(std::memory_order_relaxed),
                               cooldown_s_.load(std::memory_order_relaxed));
            const float impulse = detector.process(stereo, frames);

            const bool spec_on = spectrum_enabled_.load(std::memory_order_relaxed);
            bool spec_updated = false;
            if (spec_on) {
                spectrum.configure(spectrum_bars_.load(std::memory_order_relaxed),
                                   spectrum_sensitivity_.load(std::memory_order_relaxed),
                                   spectrum_decay_.load(std::memory_order_relaxed));
                spec_updated = spectrum.process(stereo, frames, spec_bands, spec_peaks);
                was_spec_enabled = true;
            } else if (was_spec_enabled) {
                spectrum.reset();
                for (std::size_t i = 0; i < kMaxSpectrumBands; ++i) {
                    spectrum_bands_[i].store(0.0f, std::memory_order_relaxed);
                    spectrum_peaks_[i].store(0.0f, std::memory_order_relaxed);
                }
                was_spec_enabled = false;
            }

            hr = capture->ReleaseBuffer(frames);
            if (FAILED(hr)) break;
            float previous = peak_.load(std::memory_order_relaxed);
            while (impulse > previous && !peak_.compare_exchange_weak(previous, impulse, std::memory_order_relaxed)) {}
            if (spec_updated) {
                const int n = spectrum.band_count();
                for (int i = 0; i < n; ++i) {
                    spectrum_bands_[static_cast<std::size_t>(i)].store(spec_bands[static_cast<std::size_t>(i)], std::memory_order_relaxed);
                    spectrum_peaks_[static_cast<std::size_t>(i)].store(spec_peaks[static_cast<std::size_t>(i)], std::memory_order_relaxed);
                }
            }
        }
        if (FAILED(hr)) break;
    }
    client->Stop();
    return hr;
}

} // namespace satnav
