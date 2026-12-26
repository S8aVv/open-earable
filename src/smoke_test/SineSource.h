#ifndef OPEN_EARABLE_SINE_SOURCE_H
#define OPEN_EARABLE_SINE_SOURCE_H

#include <Arduino.h>
#include "audio_play/AudioSource.h"
#include "audio_play/ToneGenerator.h"
#include "SmokeTest_Service.h"

/*
 * Test signal for the smoke test (included by TaskManager.cpp only): a sine, or the chirp of
 * smoke_chirp_phase() if the frequency is 0. The chirp is followed by zeros, and one block of zeros
 * comes first: I2S_Player applies the equalizer twice to the first block of a playback (in begin()
 * and in start()), so its level is wrong and the step to the second block would be a loud click.
 *
 * ToneGenerator is not used here because it is only ever created at 43478 Hz, which cannot run
 * together with a 100 kHz recording, and because it calls sinf() for every sample, which is
 * too slow at 100 kHz while recording. This source runs at any playback rate and needs a few
 * multiplications per sample.
 */
class SineSource final : public AudioSource {
public:
    SineSource(uint32_t frequency, float amplitude, uint32_t sample_rate, uint32_t chirp_ms)
        : _frequency(frequency), _amplitude(amplitude), _rate(sample_rate),
          _phase_inc((uint32_t)(((uint64_t)frequency << 32) / sample_rate)),
          _chirp_len((uint32_t)((uint64_t)chirp_ms * sample_rate / 1000)) {}

    bool begin() override {
        if (!stream || !(*stream)) return false;
        (*stream)->buffer.clear();
        (*stream)->open();
        _phase = 0;
        _pos = 0;
        _lead = true;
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
        if (!_frequency) {
            for (int b = 0; b < n; b++) {
                int16_t * out = (int16_t *)(*stream)->buffer.getWritePointer();
                if (_lead) memset(out, 0, samples * sizeof(int16_t));
                else chirp(out, samples);
                _lead = false;
                (*stream)->provide(1);
            }
            return n;
        }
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
        const Tone tone = {_frequency ? (float)_frequency : 33.0f,   // middle of the chirp
                           _amplitude};
        p.mode = 2;
        p.size = 1;   // SINE + 1
        memcpy(p.name, &tone, sizeof(tone));
        return p;
    }

private:
    static const int PRELOAD_BLOCKS = 6;
    static const int CHIRP_STEP = 256;

    // Raised cosine fade-in and fade-out of 20 ms, 0 after the end.
    float envelope(uint32_t pos) const {
        if (pos >= _chirp_len) return 0;
        const uint32_t fade = _rate / 50;
        const uint32_t edge = min(pos, _chirp_len - pos);
        return edge >= fade ? 1.0f : 0.5f - 0.5f * cosf((float)PI * edge / fade);
    }

    // The frequency is constant for CHIRP_STEP samples, chosen so that the phase is exact at both
    // ends: it is continuous and rounding cannot build up. The envelope is interpolated linearly.
    void chirp(int16_t * out, int samples) {
        const float to_rad = 2.0f * (float)PI / 4294967296.0f;
        for (int done = 0; done < samples; done += CHIRP_STEP) {
            const int count = min(samples - done, CHIRP_STEP);
            const uint32_t next_phase = smoke_chirp_phase(_pos + count, _chirp_len, _rate);
            const float step = (float)(next_phase - _phase) / count * to_rad;
            const float dc = cosf(step), ds = sinf(step);
            float s = sinf((float)_phase * to_rad), c = cosf((float)_phase * to_rad);
            float gain = 32767.0f * _amplitude * envelope(_pos);
            const float dgain = (32767.0f * _amplitude * envelope(_pos + count) - gain) / count;
            for (int i = 0; i < count; i++) {
                *out++ = (int16_t)(s * gain);
                gain += dgain;
                const float next = s * dc + c * ds;
                c = c * dc - s * ds;
                s = next;
            }
            _phase = next_phase;
            _pos += count;
        }
    }

    const uint32_t _frequency;
    const float _amplitude;
    const uint32_t _rate;
    const uint32_t _phase_inc;
    const uint32_t _chirp_len;     // samples
    uint32_t _phase = 0;
    uint32_t _pos = 0;             // samples produced, chirp only
    bool _lead = false;            // the block of zeros is next, chirp only
    bool _available = false;
};

#endif // OPEN_EARABLE_SINE_SOURCE_H
