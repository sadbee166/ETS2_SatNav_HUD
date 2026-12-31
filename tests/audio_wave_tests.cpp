#include "route/audio_wave.hpp"
#include "route/route.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <numbers>
#include <vector>

using namespace satnav;

static void require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(1);
    }
}

static float feed_tone(BassDetector& detector, int sample_rate, float hz, float amplitude,
                       float duration_s = 0.08f, float phase_offset = 0.0f) {
    const std::size_t frames = static_cast<std::size_t>(sample_rate * duration_s);
    std::vector<float> stereo(frames * 2);
    for (std::size_t i = 0; i < frames; ++i) {
        const float s = amplitude * std::sin(2.0f * std::numbers::pi_v<float> * hz * i / sample_rate + phase_offset);
        stereo[i * 2] = stereo[i * 2 + 1] = s;
    }
    return detector.process(stereo.data(), frames);
}

int main() {
    for (const int sample_rate : {44100, 48000}) {
        BassDetector detector(sample_rate);
        require(detector.process(nullptr, sample_rate) == 0.0f, "silence must stay at zero");
        require(feed_tone(detector, sample_rate, 60.0f, 0.4f) > 0.7f, "60 Hz kick must trigger strongly");
        detector.process(nullptr, sample_rate * 4);
        require(feed_tone(detector, sample_rate, 60.0f, 0.035f) > 0.7f, "quiet kicks must also trigger");
        detector.process(nullptr, sample_rate * 4);
        require(detector.process(nullptr, sample_rate) == 0.0f, "settled silence must stay at zero");

        // Sustained steady bass drone must trigger only once on its attack, not smear.
        BassDetector drone(sample_rate);
        const float initial_attack = feed_tone(drone, sample_rate, 60.0f, 0.25f, 0.05f);
        require(initial_attack > 0.7f, "drone attack must trigger once");
        // Continue phase-continuous 60 Hz for 0.6 s in 50 ms blocks (exact 3 cycles each).
        float steady_peak = 0.0f;
        for (int b = 0; b < 12; ++b) {
            steady_peak = std::max(steady_peak, feed_tone(drone, sample_rate, 60.0f, 0.25f, 0.05f));
        }
        require(steady_peak == 0.0f, "sustained constant bass must not keep re-triggering");

        // Periodic kicks sitting over a continuous bassline must trigger each beat cleanly.
        BassDetector music(sample_rate);
        feed_tone(music, sample_rate, 60.0f, 0.12f, 1.5f); // settle baseline onto bassline
        const float beat_over_bass = feed_tone(music, sample_rate, 60.0f, 0.24f, 0.05f);
        require(beat_over_bass > 0.55f, "kick above continuous bassline must still trigger strongly");

        // Cooldown must prevent a second trigger immediately after a beat.
        BassDetector cooled(sample_rate);
        cooled.configure(120.0f, 1.0f, 0.30f);
        require(feed_tone(cooled, sample_rate, 60.0f, 0.35f, 0.04f) > 0.7f, "first beat triggers");
        cooled.process(nullptr, sample_rate / 20); // 50 ms gap (still inside 300 ms cooldown)
        require(feed_tone(cooled, sample_rate, 60.0f, 0.35f, 0.04f) == 0.0f,
                "beat inside cooldown must be suppressed");
        cooled.process(nullptr, sample_rate / 2); // 500 ms gap (past cooldown)
        require(feed_tone(cooled, sample_rate, 60.0f, 0.35f, 0.04f) > 0.7f,
                "beat after cooldown must trigger again");

        BassDetector treble(sample_rate);
        require(feed_tone(treble, sample_rate, 4000.0f, 0.8f) < 0.1f, "4 kHz tone must not trigger bass glow");

        BassDetector deep_bass(sample_rate);
        deep_bass.configure(50.0f, 1.0f);
        BassDetector wide_bass(sample_rate);
        wide_bass.configure(250.0f, 1.0f);
        require(feed_tone(deep_bass, sample_rate, 300.0f, 0.02f) < 0.1f,
                "a lower cutoff must reject higher bass frequencies");
        require(feed_tone(wide_bass, sample_rate, 300.0f, 0.02f) > 0.25f,
                "a higher cutoff must respond to higher bass frequencies");

        BassDetector low_sensitivity(sample_rate), high_sensitivity(sample_rate);
        low_sensitivity.configure(120.0f, 0.25f);
        high_sensitivity.configure(120.0f, 2.0f);
        require(feed_tone(low_sensitivity, sample_rate, 60.0f, 0.012f) < 0.4f,
                "lower sensitivity must attenuate soft kicks");
        require(feed_tone(high_sensitivity, sample_rate, 60.0f, 0.012f) > 0.7f,
                "higher sensitivity must amplify soft kicks before clamping");
    }

    TraceWave wave;
    require(wave.sample(TraceWave::emitter_distance_m).intensity == 0.0f, "initial wave must be silent");

    // Launching a beat creates a compact spot centered at emitter_distance_m.
    wave.advance(0.016f, 1.0f, 45.0f);
    const auto launch = wave.sample(TraceWave::emitter_distance_m, 6.0f, 250.0f, 1.0f);
    require(launch.glow_tier == 2 && launch.intensity > 0.99f, "a full kick must launch a peak spot at the emitter");
    require(wave.sample(TraceWave::emitter_distance_m + 12.0f, 6.0f, 250.0f, 1.0f).intensity == 0.0f,
            "spot must remain spatially compact, not smear far ahead");
    require(wave.sample(TraceWave::emitter_distance_m, 6.0f, 250.0f, 0.0f).glow_tier == 0,
            "zero visual intensity must disable bloom");
    require(wave.sample(TraceWave::emitter_distance_m, 6.0f, 250.0f, 0.4f).glow_tier == 1,
            "visual intensity must control glow tier independently");
    const auto no_glow = wave.sample(TraceWave::emitter_distance_m, 6.0f, 250.0f, 1.0f, 0.0f);
    require(no_glow.glow_tier == 0 && no_glow.intensity > 0.99f,
            "zero glow multiplier must disable glow while retaining the wave intensity");
    const auto stronger_glow = wave.sample(TraceWave::emitter_distance_m, 6.0f, 250.0f, 0.4f, 2.0f);
    require(stronger_glow.glow_tier == 2 && std::abs(stronger_glow.intensity - 0.4f) < 0.001f,
            "glow multiplier must amplify glow independently of wave intensity");

    // Advance 0.5 s at 45 m/s relative to the truck -> spot moves +22.5 m ahead of emitter.
    for (int i = 0; i < 50; ++i) wave.advance(0.01f, 0.0f, 45.0f);
    const float expected_pos = TraceWave::emitter_distance_m + 22.5f;
    const auto moved = wave.sample(expected_pos, 6.0f, 250.0f, 1.0f);
    require(moved.glow_tier == 2 && moved.intensity > 0.85f,
            "spot must travel forward at wave_speed_mps relative to truck");
    require(wave.sample(TraceWave::emitter_distance_m, 6.0f, 250.0f, 1.0f).intensity == 0.0f,
            "emitter must return dark after spot moves forward");

    // A truck at 25 m/s advances 12.5 m in 0.5 s; spot is at world z = 12.5 + 32.5 = 45 m
    // (world speed = truck_speed + base_offset = 70 m/s).
    const Point moving_path[] = {{0, 0, 12.5f}, {0, 0, 120.0f}};
    const auto moving_segments = ribbon_segments(moving_path);
    const auto brightest = std::max_element(moving_segments.begin(), moving_segments.end(), [&](const auto& a, const auto& b) {
        return wave.sample(a.center_distance_m).intensity < wave.sample(b.center_distance_m).intensity;
    });
    const float world_z = (brightest->start.z + brightest->end.z) * 0.5f;
    require(brightest != moving_segments.end() && world_z > 44.0f && world_z < 46.0f,
            "moving truck spot must advance at truck_speed + base_offset in world space");

    // Distance falloff control: short falloff dims fast, zero disables falloff.
    const auto short_falloff = wave.sample(expected_pos, 6.0f, 30.0f, 1.0f);
    const auto no_falloff = wave.sample(expected_pos, 6.0f, 0.0f, 1.0f);
    require(short_falloff.intensity < moved.intensity && no_falloff.intensity > moved.intensity,
            "falloff_distance_m must control distance attenuation and 0 must disable it");

    // Pulse length control: wider pulse illuminates farther from spot center.
    const auto tight_edge = wave.sample(expected_pos + 5.0f, 3.0f, 250.0f, 1.0f);
    const auto wide_edge = wave.sample(expected_pos + 5.0f, 12.0f, 250.0f, 1.0f);
    require(wide_edge.intensity > tight_edge.intensity + 0.3f,
            "pulse_length_m must control the spatial width of each spot");

    // Multiple discrete spots can travel simultaneously with dark space between them.
    wave.advance(0.01f, 0.9f, 45.0f);
    require(wave.sample(TraceWave::emitter_distance_m, 6.0f, 250.0f, 1.0f).glow_tier == 2 &&
            wave.sample(expected_pos + 0.45f, 6.0f, 250.0f, 1.0f).glow_tier == 2 &&
            wave.sample((TraceWave::emitter_distance_m + expected_pos) * 0.5f, 6.0f, 250.0f, 1.0f).intensity < 0.05f,
            "two beats must form two distinct spots separated by dark arrows");

    // Spots expire cleanly past max_distance_m.
    for (int i = 0; i < 200; ++i) wave.advance(0.1f, 0.0f, 45.0f, 450.0f);
    require(wave.sample(400.0f).intensity == 0.0f, "spots past max distance must expire");

    wave.reset();
    wave.advance(0.016f, 1.0f, 45.0f);
    wave.reset();
    require(wave.sample(TraceWave::emitter_distance_m).glow_tier == 0, "reset must clear all spots");

    // SpectrumAnalyzer tests
    {
        constexpr int sr = 48000;
        SpectrumAnalyzer spec(sr);
        spec.configure(16, 1.0f, 0.85f);
        std::array<float, SpectrumAnalyzer::kMaxBands> bands{};
        std::array<float, SpectrumAnalyzer::kMaxBands> peaks{};

        // Silence stays zero.
        require(spec.process(nullptr, 2048, bands, peaks), "2048 silent frames must complete FFT hops");
        for (int b = 0; b < 16; ++b) {
            require(bands[b] == 0.0f && peaks[b] == 0.0f, "silence must keep spectrum bands and peaks at zero");
        }

        auto feed_spec_tone = [&](SpectrumAnalyzer& s, float hz, float amp, std::size_t frames) {
            std::vector<float> buf(frames * 2);
            for (std::size_t i = 0; i < frames; ++i) {
                const float v = amp * std::sin(2.0f * std::numbers::pi_v<float> * hz * i / sr);
                buf[i * 2] = buf[i * 2 + 1] = v;
            }
            s.process(buf.data(), frames, bands, peaks);
        };

        auto peak_band = [&]() {
            return static_cast<int>(std::distance(bands.begin(), std::max_element(bands.begin(), bands.begin() + 16)));
        };

        // Low, mid, and high pure tones peak in monotonically increasing bands.
        spec.reset();
        feed_spec_tone(spec, 90.0f, 0.5f, 4096);
        const int low_idx = peak_band();
        require(bands[low_idx] > 0.7f, "90 Hz tone must produce strong bass band");

        spec.reset();
        feed_spec_tone(spec, 1000.0f, 0.5f, 4096);
        const int mid_idx = peak_band();
        require(bands[mid_idx] > 0.7f && mid_idx > low_idx, "1 kHz tone must peak above 90 Hz band");

        spec.reset();
        feed_spec_tone(spec, 8000.0f, 0.5f, 4096);
        const int high_idx = peak_band();
        require(bands[high_idx] > 0.7f && high_idx > mid_idx, "8 kHz tone must peak above 1 kHz band");

        // Peak-hold lingers above the decaying bar during silence, then drops cleanly to zero.
        const float active_val = bands[high_idx];
        spec.process(nullptr, 2048, bands, peaks); // 4 hops (~42 ms)
        require(bands[high_idx] < active_val, "bar must decay during silence");
        require(peaks[high_idx] > bands[high_idx] + 0.1f, "peak-hold cap must linger above decaying bar");
        spec.process(nullptr, 48000, bands, peaks); // 1 second of silence
        require(bands[high_idx] == 0.0f && peaks[high_idx] == 0.0f, "extended silence must decay bars and peaks to zero");

        // Sensitivity scales quiet signals cleanly.
        SpectrumAnalyzer low_s(sr), high_s(sr);
        low_s.configure(16, 0.5f, 0.85f);
        high_s.configure(16, 2.0f, 0.85f);
        std::array<float, SpectrumAnalyzer::kMaxBands> b_lo{}, p_lo{}, b_hi{}, p_hi{};
        std::vector<float> quiet(4096 * 2);
        for (std::size_t i = 0; i < 4096; ++i) {
            const float v = 0.02f * std::sin(2.0f * std::numbers::pi_v<float> * 1000.0f * i / sr);
            quiet[i * 2] = quiet[i * 2 + 1] = v;
        }
        low_s.process(quiet.data(), 4096, b_lo, p_lo);
        high_s.process(quiet.data(), 4096, b_hi, p_hi);
        require(b_hi[mid_idx] > b_lo[mid_idx] + 0.25f, "higher sensitivity must boost quiet spectrum bars");
    }
}
