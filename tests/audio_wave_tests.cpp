#include "route/audio_wave.hpp"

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
    }

    TraceWave wave;
    require(wave.sample(0).intensity == 0.0f, "initial wave must be silent");
    wave.advance(0.01f, 1.0f);
    const auto launch = wave.sample(0.0f);
    require(launch.glow_tier == 2, "a full kick must launch a peak glow");
    require(wave.sample(28.0f).intensity == 0.0f, "wave must not appear ahead of its front");

    for (int i = 0; i < 20; ++i) wave.advance(0.01f, 0.0f);
    const auto near = wave.sample(28.0f);
    require(near.intensity > wave.sample(0).intensity && near.intensity < launch.intensity,
            "the pulse must travel 28 m in 0.2 s and decay");
    require(wave.sample(56.0f).intensity == 0.0f, "the pulse must not jump ahead");

    for (int i = 0; i < 20; ++i) wave.advance(0.01f, 0.0f);
    require(wave.sample(56.0f).intensity < near.intensity && wave.sample(56.0f).intensity > 0.0f,
            "the same pulse must lose intensity as it travels farther");
    require(wave.sample(56.0f).intensity > wave.sample(55.0f).intensity,
            "sampling between history entries must interpolate the pulse");
    for (int i = 0; i < 400; ++i) wave.advance(0.01f, 0.0f);
    require(wave.sample(56.0f).glow_tier == 0, "old pulses must expire");

    wave.reset();
    wave.advance(0.01f, 1.0f);
    wave.advance(0.1f, 0.0f);
    require(wave.sample(7.0f, 70.0f).intensity > 0.9f, "configured wave speed must control propagation");
    wave.reset();
    require(wave.sample(0.0f).glow_tier == 0, "reset must clear the wave");
}
