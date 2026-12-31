#include "hud/media_session.hpp"

#include <windows.h>
#include <unknwn.h>
#include <wincodec.h>
#include <wrl/client.h>

#include <winrt/Windows.Foundation.h>
#include <winrt/Windows.Media.Control.h>
#include <winrt/Windows.Storage.Streams.h>
#include <winrt/base.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <string>
#include <vector>

namespace hud {

namespace {

using winrt::Windows::Media::Control::GlobalSystemMediaTransportControlsSession;
using winrt::Windows::Media::Control::GlobalSystemMediaTransportControlsSessionManager;
using winrt::Windows::Media::Control::GlobalSystemMediaTransportControlsSessionPlaybackStatus;
using winrt::Windows::Storage::Streams::DataReader;
using winrt::Windows::Storage::Streams::IRandomAccessStreamReference;

constexpr std::uint32_t kMaxCoverArtDim = 160;
constexpr std::uint64_t kMaxThumbnailBytes = 4u * 1024u * 1024u;

const auto kSteadyOrigin = std::chrono::steady_clock::now();

MediaPlaybackStatus map_playback_status(GlobalSystemMediaTransportControlsSessionPlaybackStatus s) {
    switch (s) {
    case GlobalSystemMediaTransportControlsSessionPlaybackStatus::Closed:   return MediaPlaybackStatus::closed;
    case GlobalSystemMediaTransportControlsSessionPlaybackStatus::Opened:   return MediaPlaybackStatus::opened;
    case GlobalSystemMediaTransportControlsSessionPlaybackStatus::Changing: return MediaPlaybackStatus::changing;
    case GlobalSystemMediaTransportControlsSessionPlaybackStatus::Stopped:  return MediaPlaybackStatus::stopped;
    case GlobalSystemMediaTransportControlsSessionPlaybackStatus::Playing:  return MediaPlaybackStatus::playing;
    case GlobalSystemMediaTransportControlsSessionPlaybackStatus::Paused:   return MediaPlaybackStatus::paused;
    default: return MediaPlaybackStatus::closed;
    }
}

std::string clean_source_app_id(const std::string& raw) {
    if (raw.empty()) return {};
    // Trim path/package suffixes like "Spotify.exe" or "App!AppId"
    std::string s = raw;
    if (const std::size_t bang = s.find('!'); bang != std::string::npos) {
        s = s.substr(0, bang);
    }
    if (const std::size_t slash = s.find_last_of("\\/"); slash != std::string::npos) {
        s = s.substr(slash + 1);
    }
    if (s.size() > 4) {
        const std::string tail = s.substr(s.size() - 4);
        if (tail == ".exe" || tail == ".EXE") {
            s.resize(s.size() - 4);
        }
    }
    // Trim UWP package publisher hash suffix (e.g. "SpotifyAB.SpotifyMusic_zpdnekdrzrea0")
    if (const std::size_t under = s.find('_'); under != std::string::npos && under > 0) {
        s.resize(under);
    }
    if (const std::size_t dot = s.find_last_of('.'); dot != std::string::npos && dot + 1 < s.size()) {
        s = s.substr(dot + 1);
    }
    if (s.size() > 20) s.resize(20);
    return s;
}

std::uint64_t fnv1a_64(const std::uint8_t* data, std::size_t len) {
    std::uint64_t h = 14695981039346656037ull;
    for (std::size_t i = 0; i < len; ++i) {
        h ^= static_cast<std::uint64_t>(data[i]);
        h *= 1099511628211ull;
    }
    return h;
}

std::shared_ptr<const MediaArtwork> decode_thumbnail_rgba(IWICImagingFactory* wic,
                                                          const std::vector<std::uint8_t>& bytes) {
    if (!wic || bytes.empty()) return nullptr;

    Microsoft::WRL::ComPtr<IWICStream> stream;
    if (FAILED(wic->CreateStream(&stream))) return nullptr;
    if (FAILED(stream->InitializeFromMemory(const_cast<BYTE*>(bytes.data()),
                                            static_cast<DWORD>(bytes.size())))) {
        return nullptr;
    }

    Microsoft::WRL::ComPtr<IWICBitmapDecoder> decoder;
    if (FAILED(wic->CreateDecoderFromStream(stream.Get(), nullptr,
                                            WICDecodeMetadataCacheOnDemand, &decoder))) {
        return nullptr;
    }

    Microsoft::WRL::ComPtr<IWICBitmapFrameDecode> frame;
    if (FAILED(decoder->GetFrame(0, &frame))) return nullptr;

    UINT src_w = 0, src_h = 0;
    if (FAILED(frame->GetSize(&src_w, &src_h)) || src_w == 0 || src_h == 0) return nullptr;

    Microsoft::WRL::ComPtr<IWICBitmapSource> source = frame;

    // Center-crop non-square thumbnails (e.g. 16:9 YouTube frames) to 1:1 square.
    if (src_w != src_h) {
        const UINT side = std::min(src_w, src_h);
        WICRect crop{};
        crop.X = static_cast<INT>((src_w - side) / 2);
        crop.Y = static_cast<INT>((src_h - side) / 2);
        crop.Width = static_cast<INT>(side);
        crop.Height = static_cast<INT>(side);

        Microsoft::WRL::ComPtr<IWICBitmapClipper> clipper;
        if (SUCCEEDED(wic->CreateBitmapClipper(&clipper)) &&
            SUCCEEDED(clipper->Initialize(source.Get(), &crop))) {
            source = clipper;
            src_w = side;
            src_h = side;
        }
    }

    UINT dst_w = src_w;
    UINT dst_h = src_h;
    if (src_w > kMaxCoverArtDim || src_h > kMaxCoverArtDim) {
        dst_w = kMaxCoverArtDim;
        dst_h = kMaxCoverArtDim;
        Microsoft::WRL::ComPtr<IWICBitmapScaler> scaler;
        if (SUCCEEDED(wic->CreateBitmapScaler(&scaler)) &&
            SUCCEEDED(scaler->Initialize(source.Get(), dst_w, dst_h, WICBitmapInterpolationModeFant))) {
            source = scaler;
        } else {
            dst_w = src_w;
            dst_h = src_h;
        }
    }

    Microsoft::WRL::ComPtr<IWICFormatConverter> converter;
    if (FAILED(wic->CreateFormatConverter(&converter))) return nullptr;
    if (FAILED(converter->Initialize(source.Get(), GUID_WICPixelFormat32bppRGBA,
                                     WICBitmapDitherTypeNone, nullptr, 0.0,
                                     WICBitmapPaletteTypeCustom))) {
        return nullptr;
    }

    auto art = std::make_shared<MediaArtwork>();
    art->width = dst_w;
    art->height = dst_h;
    const UINT stride = dst_w * 4u;
    art->rgba.resize(static_cast<std::size_t>(stride) * dst_h);
    if (FAILED(converter->CopyPixels(nullptr, stride, static_cast<UINT>(art->rgba.size()), art->rgba.data()))) {
        return nullptr;
    }
    return art;
}

bool read_thumbnail_bytes(const IRandomAccessStreamReference& ref, std::vector<std::uint8_t>& out) {
    out.clear();
    if (!ref) return false;
    try {
        auto stream = ref.OpenReadAsync().get();
        if (!stream) return false;
        const std::uint64_t size = stream.Size();
        if (size == 0 || size > kMaxThumbnailBytes) return false;

        DataReader reader(stream.GetInputStreamAt(0));
        const std::uint32_t loaded = reader.LoadAsync(static_cast<std::uint32_t>(size)).get();
        if (loaded == 0) return false;
        out.resize(loaded);
        reader.ReadBytes(winrt::array_view<std::uint8_t>(out.data(), out.data() + loaded));
        reader.Close();
        return true;
    } catch (...) {
        out.clear();
        return false;
    }
}

double timespan_to_seconds(winrt::Windows::Foundation::TimeSpan ts) {
    return std::chrono::duration<double>(ts).count();
}

} // namespace

MediaSessionMonitor::~MediaSessionMonitor() {
    stop();
}

double MediaSessionMonitor::steady_now_s() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - kSteadyOrigin).count();
}

void MediaSessionMonitor::start() {
    if (running_.exchange(true, std::memory_order_acq_rel)) return;
    stop_requested_.store(false, std::memory_order_release);
    worker_ = std::thread([this]() { worker_main(); });
}

void MediaSessionMonitor::stop() {
    if (!running_.exchange(false, std::memory_order_acq_rel)) return;
    stop_requested_.store(true, std::memory_order_release);
    wake_cv_.notify_all();
    if (worker_.joinable()) {
        worker_.join();
    }
}

MediaSnapshot MediaSessionMonitor::snapshot() const {
    std::lock_guard lock(snapshot_mutex_);
    return snapshot_;
}

void MediaSessionMonitor::worker_main() {
    bool apartment_initialized = false;
    try {
        winrt::init_apartment(winrt::apartment_type::multi_threaded);
        apartment_initialized = true;
    } catch (...) {
        // Thread already initialized in compatible apartment or WinRT unavailable.
    }

    Microsoft::WRL::ComPtr<IWICImagingFactory> wic;
    CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER,
                     __uuidof(IWICImagingFactory), reinterpret_cast<void**>(wic.GetAddressOf()));

    GlobalSystemMediaTransportControlsSessionManager manager{nullptr};
    try {
        manager = GlobalSystemMediaTransportControlsSessionManager::RequestAsync().get();
    } catch (...) {
        if (apartment_initialized) winrt::uninit_apartment();
        return;
    }
    if (!manager) {
        if (apartment_initialized) winrt::uninit_apartment();
        return;
    }

    std::atomic<bool> dirty_session{true};
    std::atomic<bool> dirty_props{false};
    std::atomic<bool> dirty_playback{false};
    std::atomic<bool> dirty_timeline{false};

    auto wake = [&]() { wake_cv_.notify_one(); };

    winrt::event_token manager_token{};
    try {
        manager_token = manager.CurrentSessionChanged([&](auto const&, auto const&) {
            dirty_session.store(true, std::memory_order_release);
            wake();
        });
    } catch (...) {
    }

    GlobalSystemMediaTransportControlsSession session{nullptr};
    winrt::event_token props_token{};
    winrt::event_token playback_token{};
    winrt::event_token timeline_token{};

    auto detach_session = [&]() {
        if (!session) return;
        try { if (props_token) session.MediaPropertiesChanged(props_token); } catch (...) {}
        try { if (playback_token) session.PlaybackInfoChanged(playback_token); } catch (...) {}
        try { if (timeline_token) session.TimelinePropertiesChanged(timeline_token); } catch (...) {}
        props_token = {};
        playback_token = {};
        timeline_token = {};
        session = nullptr;
    };

    MediaSnapshot local{};
    std::uint64_t last_thumb_hash = 0;
    std::vector<std::uint8_t> thumb_bytes;

    auto publish = [&]() {
        std::lock_guard lock(snapshot_mutex_);
        snapshot_ = local;
    };

    auto refresh_playback = [&]() {
        if (!session) return;
        try {
            auto info = session.GetPlaybackInfo();
            if (!info) return;
            const MediaPlaybackStatus next_status = map_playback_status(info.PlaybackStatus());
            if (next_status != local.status) {
                local.status = next_status;
                local.status_changed_steady_s = steady_now_s();
            }
            if (auto rate = info.PlaybackRate()) {
                local.playback_rate = rate.Value();
            } else {
                local.playback_rate = 1.0;
            }
        } catch (...) {
        }
    };

    auto refresh_timeline = [&]() {
        if (!session) return;
        try {
            auto tl = session.GetTimelineProperties();
            if (!tl) return;
            const double start_s = timespan_to_seconds(tl.StartTime());
            const double end_s = timespan_to_seconds(tl.EndTime());
            const double pos_s = timespan_to_seconds(tl.Position());
            local.duration_s = std::max(0.0, end_s - start_s);
            local.position_s = std::max(0.0, pos_s - start_s);
            local.timeline_updated_steady_s = steady_now_s();
        } catch (...) {
        }
    };

    auto refresh_props = [&]() {
        if (!session) return;
        try {
            auto props = session.TryGetMediaPropertiesAsync().get();
            if (!props) return;
            local.title = winrt::to_string(props.Title());
            local.artist = winrt::to_string(props.Artist());
            local.album = winrt::to_string(props.AlbumTitle());

            auto thumb_ref = props.Thumbnail();
            if (read_thumbnail_bytes(thumb_ref, thumb_bytes)) {
                const std::uint64_t hash = fnv1a_64(thumb_bytes.data(), thumb_bytes.size());
                if (hash != last_thumb_hash || !local.artwork) {
                    auto decoded = decode_thumbnail_rgba(wic.Get(), thumb_bytes);
                    if (decoded) {
                        local.artwork = std::move(decoded);
                        ++local.art_generation;
                        last_thumb_hash = hash;
                    }
                }
            } else if (local.artwork) {
                local.artwork.reset();
                ++local.art_generation;
                last_thumb_hash = 0;
            }
        } catch (...) {
        }
    };

    auto rebind_session = [&]() {
        detach_session();
        try {
            session = manager.GetCurrentSession();
        } catch (...) {
            session = nullptr;
        }
        if (!session) {
            local.has_session = false;
            local.status = MediaPlaybackStatus::closed;
            local.title.clear();
            local.artist.clear();
            local.album.clear();
            local.source_app.clear();
            local.duration_s = 0.0;
            local.position_s = 0.0;
            if (local.artwork) {
                local.artwork.reset();
                ++local.art_generation;
                last_thumb_hash = 0;
            }
            publish();
            return;
        }

        local.has_session = true;
        try {
            local.source_app = clean_source_app_id(winrt::to_string(session.SourceAppUserModelId()));
        } catch (...) {
            local.source_app.clear();
        }

        try {
            props_token = session.MediaPropertiesChanged([&](auto const&, auto const&) {
                dirty_props.store(true, std::memory_order_release);
                wake();
            });
            playback_token = session.PlaybackInfoChanged([&](auto const&, auto const&) {
                dirty_playback.store(true, std::memory_order_release);
                wake();
            });
            timeline_token = session.TimelinePropertiesChanged([&](auto const&, auto const&) {
                dirty_timeline.store(true, std::memory_order_release);
                wake();
            });
        } catch (...) {
        }

        refresh_playback();
        refresh_timeline();
        refresh_props();
        publish();
    };

    while (!stop_requested_.load(std::memory_order_acquire)) {
        if (dirty_session.exchange(false, std::memory_order_acq_rel)) {
            dirty_props.store(false, std::memory_order_relaxed);
            dirty_playback.store(false, std::memory_order_relaxed);
            dirty_timeline.store(false, std::memory_order_relaxed);
            rebind_session();
        } else {
            bool updated = false;
            if (dirty_playback.exchange(false, std::memory_order_acq_rel)) {
                refresh_playback();
                updated = true;
            }
            if (dirty_timeline.exchange(false, std::memory_order_acq_rel)) {
                refresh_timeline();
                updated = true;
            }
            if (dirty_props.exchange(false, std::memory_order_acq_rel)) {
                refresh_props();
                updated = true;
            }
            if (updated) publish();
        }

        std::unique_lock lock(wake_mutex_);
        wake_cv_.wait(lock, [&]() {
            return stop_requested_.load(std::memory_order_acquire) ||
                   dirty_session.load(std::memory_order_acquire) ||
                   dirty_props.load(std::memory_order_acquire) ||
                   dirty_playback.load(std::memory_order_acquire) ||
                   dirty_timeline.load(std::memory_order_acquire);
        });
    }

    detach_session();
    try {
        if (manager_token) manager.CurrentSessionChanged(manager_token);
    } catch (...) {
    }
    manager = nullptr;
    wic.Reset();
    if (apartment_initialized) {
        winrt::uninit_apartment();
    }
}

} // namespace hud
