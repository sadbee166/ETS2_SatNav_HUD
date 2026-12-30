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

static float feed_tone(BassDetector& detector, int sample_rate, float hz, float amplitude) {
    std::vector<float> stereo(sample_rate / 10 * 2);
    for (std::size_t i = 0; i < stereo.size() / 2; ++i) {
        const float s = amplitude * std::sin(2.0f * std::numbers::pi_v<float> * hz * i / sample_rate);
        stereo[i * 2] = stereo[i * 2 + 1] = s;
    }
    return detector.process(stereo.data(), stereo.size() / 2);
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
    require(wave.sample(0).intensity == 0.0f, "initial wave must be silent");
    wave.advance(0.01f, 1.0f);
    const auto launch = wave.sample(6.0f);
    require(launch.glow_tier == 2, "a full kick must launch a peak glow");
    require(wave.sample(5.9f).intensity == 0.0f, "the wave must launch ahead of the cab");
    require(wave.sample(6.0f, 32.0f, 0.0f).glow_tier == 0, "zero visual intensity must disable bloom");
    require(wave.sample(6.0f, 32.0f, 0.5f).glow_tier == 1, "visual intensity must control the glow tier independently");
    require(wave.sample(28.0f).intensity == 0.0f, "wave must not appear ahead of its front");

    for (int i = 0; i < 20; ++i) wave.advance(0.01f, 0.0f);
    const auto near = wave.sample(12.4f);
    require(near.intensity > wave.sample(6.0f).intensity && near.intensity < launch.intensity,
            "the pulse must travel 6.4 m ahead of the cab in 0.2 s and decay");
    require(wave.sample(56.0f).intensity == 0.0f, "the pulse must not jump ahead");

    for (int i = 0; i < 20; ++i) wave.advance(0.01f, 0.0f);
    require(wave.sample(18.8f).intensity < near.intensity && wave.sample(18.8f).intensity > 0.0f,
            "the same pulse must lose intensity as it travels farther");
    require(wave.sample(18.8f).intensity > wave.sample(18.0f).intensity,
            "sampling between history entries must interpolate the pulse");

    // A truck at 25 m/s advances 10 m in 0.4 s. The same pulse is 18.8 m
    // ahead of the truck, at about world z=29 m instead of world z=19 m.
    const Point moving_path[] = {{0, 0, 10}, {0, 0, 100}};
    const auto moving_segments = ribbon_segments(moving_path);
    const auto brightest = std::max_element(moving_segments.begin(), moving_segments.end(), [&](const auto& a, const auto& b) {
        return wave.sample(a.center_distance_m).intensity < wave.sample(b.center_distance_m).intensity;
    });
    require(brightest != moving_segments.end() && (brightest->start.z + brightest->end.z) * 0.5f > 28.0f &&
            (brightest->start.z + brightest->end.z) * 0.5f < 30.0f,
            "a pulse must continue forward from the current moving truck position");
    for (int i = 0; i < 400; ++i) wave.advance(0.01f, 0.0f);
    require(wave.sample(56.0f).glow_tier == 0, "old pulses must expire");

    wave.reset();
    wave.advance(0.01f, 1.0f);
    wave.advance(0.1f, 0.0f);
    require(wave.sample(13.0f, 70.0f).intensity > 0.9f, "configured wave speed must control propagation");
    wave.reset();
    require(wave.sample(6.0f).glow_tier == 0, "reset must clear the wave");

    TraceWave short_pulse, long_pulse;
    short_pulse.advance(0.01f, 1.0f, 0.1f);
    long_pulse.advance(0.01f, 1.0f, 0.5f);
    short_pulse.advance(0.2f, 0.0f, 0.1f);
    long_pulse.advance(0.2f, 0.0f, 0.5f);
    require(short_pulse.sample(6.0f).glow_tier == 0 && long_pulse.sample(6.0f).glow_tier == 2,
            "pulse duration must control the glow remaining near the truck");
}
