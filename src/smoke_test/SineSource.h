#ifndef OPEN_EARABLE_SINE_SOURCE_H
#define OPEN_EARABLE_SINE_SOURCE_H

#include <Arduino.h>
#include "audio_play/AudioSource.h"
#include "audio_play/ToneGenerator.h"

/*
 * Test tone for the smoke test (included by TaskManager.cpp only).
 *
 * ToneGenerator is not used here because it is only ever created at 43478 Hz, which cannot run
 * together with a 100 kHz recording, and because it calls sinf() for every sample, which is
 * too slow at 100 kHz while recording. This source runs at any playback rate and needs a few
 * multiplications per sample.
 */
class SineSource final : public AudioSource {
public:
    SineSource(uint32_t frequency, float amplitude, uint32_t sample_rate)
        : _frequency(frequency), _amplitude(amplitude), _rate(sample_rate),
          _phase_inc((uint32_t)(((uint64_t)frequency << 32) / sample_rate)) {}

    bool begin() override {
        if (!stream || !(*stream)) return false;
        (*stream)->buffer.clear();
        (*stream)->open();
        _phase = 0;
        _available = true;
        provide(PRELOAD_BLOCKS);
        return true;
    }

    void end() override {
        _available = false;
        if (stream && *stream) (*stream)->close();
    }

    bool available() override { return _available; }

    void setStream(BufferedStream ** s) override {
        if (_available) end();
        stream = s;
    }

    int provide(int n) override {
        if (!_available) return 0;
        const int samples = (*stream)->buffer.getBlockSize() / sizeof(int16_t);
        const float to_rad = 2.0f * (float)PI / 4294967296.0f;
        const float dc = cosf((float)_phase_inc * to_rad);
        const float ds = sinf((float)_phase_inc * to_rad);
        const float scale = 32767.0f * _amplitude;
        for (int b = 0; b < n; b++) {
            int16_t * out = (int16_t *)(*stream)->buffer.getWritePointer();
            // the exact phase is restored at the start of every block, so rounding cannot build up
            float s = scale * sinf((float)_phase * to_rad);
            float c = scale * cosf((float)_phase * to_rad);
            for (int i = 0; i < samples; i++) {
                out[i] = (int16_t)s;
                const float next = s * dc + c * ds;
                c = c * dc - s * ds;
                s = next;
            }
            _phase += _phase_inc * (uint32_t)samples;
            (*stream)->provide(1);
        }
        return n;
    }

    float getSampleRate() override { return (float)_rate; }

    WAVConfigurationPacket get_config() override {
        WAVConfigurationPacket p;
        const Tone tone = {(float)_frequency, _amplitude};
        p.mode = 2;
        p.size = 1;   // SINE + 1
        memcpy(p.name, &tone, sizeof(tone));
        return p;
    }

private:
    static const int PRELOAD_BLOCKS = 6;
    const uint32_t _frequency;
    const float _amplitude;
    const uint32_t _rate;
    const uint32_t _phase_inc;
    uint32_t _phase = 0;
    bool _available = false;
};

#endif // OPEN_EARABLE_SINE_SOURCE_H
