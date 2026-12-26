#include "TaskManager.h"
#include "usb_control/USB_Control.h"
#include "time_sync/TimeSync_Service.h"
#include "audio_pdm/PDM_Mic.h"
#include "audio_pdm/WavRecorder.h"
#include "smoke_test/SmokeTest_Service.h"
#include "smoke_test/SineSource.h"

// ---- actions for the USB serial commands (see usb_control/USB_Control.cpp) ----
bool usb_action_rec(int rate, int gain) {
    SensorConfigurationPacket c;
    c.sensorId = PDM_MIC;
    c.sampleRate = (float)rate;
    c.latency = (uint32_t)gain | 0xFF00UL;   // one microphone, the other one disabled
    Recorder::config_callback(&c);
    return recorder.available();
}

bool usb_action_play(const char * name) {
    const size_t len = strlen(name);
    if (len == 0 || len > MAX_WAV_NAME_LENGTH) return false;
    WAVConfigurationPacket p;
    p.mode = 1;
    p.size = len;
    memcpy(p.name, name, len);
    audio_player.ble_configuration(p);
    return i2s_player.is_running();
}

void usb_action_stop(bool rec, bool play) {
    if (rec) {
        SensorConfigurationPacket c;
        c.sensorId = PDM_MIC;
        c.sampleRate = 0;
        c.latency = 0;
        Recorder::config_callback(&c);
    }
    if (play) audio_player.set_state(STOP);
}

void usb_action_time(uint64_t utc_ms) {
    time_sync_service.setUtcMillis(utc_ms);
}

void usb_action_state(bool & rec, bool & play, int & rate) {
    rec = recorder.available();
    play = i2s_player.is_running();
    rate = pdm_mic.getSampleRate();
}

// ---- actions for the smoke test (see smoke_test/SmokeTest_Service.cpp) ----
// The recorder target and the tone source belong to the smoke test and are deleted after use.
static WavRecorder * smoke_target = NULL;
static SineSource * smoke_tone = NULL;

bool smoke_action_audio_busy() {
    return recorder.available() || i2s_player.is_running();
}

bool smoke_action_rate_valid(int rate) {
    for (int valid : valid_sample_rates) if (valid == rate) return true;
    return false;
}

// 100 kHz recording shares the I2S clock with the playback; at the other rates the microphone has
// its own hardware and the tone runs at 50 kHz, which is inside the range of the amplifier.
uint32_t smoke_action_play_rate(int rec_rate) {
    return rec_rate == 100000 ? 100000 : 50000;
}

void smoke_action_rec_stop() {
    if (!smoke_target) return;
    if (recorder.target == smoke_target) {
        recorder.stop();
        recorder.setTarget(NULL);
    }
    delete smoke_target;   // exact type, so the missing virtual destructor does not matter
    smoke_target = NULL;
}

bool smoke_action_rec_running() {
    return smoke_target && recorder.target == smoke_target && recorder.available();
}

// Same steps as Recorder::config_callback with one microphone, but with a fixed file name.
bool smoke_action_rec_start(const char * path, int rate, int gain) {
    recorder.stop();
    audio_player.end();   // a finished playback still holds the I2S peripheral at its own rate
    smoke_action_rec_stop();
    recorder.setSampleRate(rate);
    recorder.setChannels(1);
    pdm_mic.setGain((int8_t)gain, -1);
    smoke_target = new WavRecorder(path);   // replaces an existing file
    recorder.setTarget(smoke_target);
    recorder.record();
    return smoke_action_rec_running();
}

void smoke_action_play_stop() {
    if (!smoke_tone) return;
    if (audio_player.source == smoke_tone) {
        audio_player.end();
        audio_player.setSource(NULL);
    }
    delete smoke_tone;
    smoke_tone = NULL;
}

bool smoke_action_play_running() {
    return smoke_tone && audio_player.source == smoke_tone && i2s_player.is_running();
}

// frequency 0 = chirp of duration_ms; a tone plays until it is stopped
bool smoke_action_play_start(uint32_t frequency, float amplitude, uint32_t play_rate, uint32_t duration_ms) {
    audio_player.end();
    smoke_action_play_stop();
    smoke_tone = new SineSource(frequency, amplitude, play_rate, duration_ms);
    audio_player.setSource(smoke_tone);
    if (audio_player.begin()) audio_player.play();
    return smoke_action_play_running();
}

void TaskManager::update() {
    update_edge_ml();

    usb_control.update();
    smoke_test_service.update();
    i2s_player.report_underruns();
    i2s_player.report_capture_drops();

    if (_buffer_flag) return;
    _buffer_flag = true;

    const int _min_blocks = 2;
    // 6 instead of 4: at 100 kHz, playing and recording together need about 4.1 blocks per 50 ms cycle.
    const int _max_blocks = 6;
    //const float STD = 0.5;

    /*Serial.print("Play: ");
    Serial.print(audio_player.available() ? (*audio_player.source->stream)->remaining() : -1);
    Serial.print(" PDM: ");
    Serial.println(recorder.available() ? (*recorder.target->stream)->remaining() : -1);*/

    Provider * provider;

    int _blocks_handled = 0;
    
    while (!check_overlap(NULL) && max(recorder.available() ? (*recorder.target->stream)->ready() : 0, audio_player.available() ? (*audio_player.source->stream)->ready() : 0) >= _min_blocks) {
        // check priority
        float diff = (recorder.available() ? (*recorder.target->stream)->remaining() : pdm_b_count) - (audio_player.available() ? (*audio_player.source->stream)->remaining() : audio_b_count);
        //float mean = (pdm_mic_sensor.remaining_blocks() + audio_player.remaining_blocks()) / 2.0;
        int blocks = min(abs(diff) + _min_blocks / 2, _max_blocks - _blocks_handled); //max(mean * STD, min_update / 2); //min_update / 2;
        //int blocks = 1;

        if (audio_player.available() && diff > 0) {
            provider = audio_player.source;
        } else if (recorder.available()) {
            provider = recorder.target;
        } else {
            break; // needed?
        }

        long start = millis();
        //_blocks_handled += update(provider, min(blocks,(*provider->stream)->ready()));
        int cont = update_audio(provider, min(blocks,(*provider->stream)->ready()));
        float _time = millis() - start;
        
        if (cont == 0) {
            // The chosen side had nothing to do (e.g. playback finished while still recording).
            // Serve the other side instead of spinning until the time slot is over.
            Provider * other = NULL;
            if (provider == audio_player.source) {
                if (recorder.available()) other = recorder.target;
            } else if (audio_player.available()) {
                other = audio_player.source;
            }
            if (other) cont = update_audio(other, min(blocks, (*other->stream)->ready()));
            if (cont == 0) break;
        }

        _blocks_handled += cont;

        /*if (cont > 0) {
            if (provider == audio_player.source) {
                _mean_i2s = (1-alpha) * _mean_i2s + alpha * _time / cont;
                _var_i2s = (1-alpha) * _var_i2s + alpha * powf(_time / cont - _mean_i2s, 2);
            } else if (provider == recorder.target){
                _mean_pdm = (1-alpha) * _mean_pdm + alpha * _time / cont;
                _var_pdm = (1-alpha) * _var_pdm + alpha * powf(_time / cont - _mean_pdm , 2);
            }
        }*/

        if (_blocks_handled >= _max_blocks) break;
    }

    /*long now = millis();
    Serial.print(now - (long)_edge_ml_last - (long)_edge_ml_delay);
    Serial.print(", ");
    Serial.println(_blocks_handled);*/

    /*Serial.print("I2S: ");
    Serial.print(_mean_i2s);
    Serial.print(", ");
    Serial.print(sqrt(_var_i2s));

    Serial.print(" PDM: ");
    Serial.print(_mean_pdm);
    Serial.print(", ");
    Serial.println(sqrt(_var_pdm));*/
}

void TaskManager::update_edge_ml() {
    unsigned int now = millis();
    if (now - _edge_ml_last >= _edge_ml_delay) {
        //Serial.print("delay: ");
        //Serial.println(now - _edge_ml_last - _edge_ml_delay);

        //edge_ml_generic.update(true);
        sensorProvider.update_manager();
        if (now - _baro_last >= _baro_delay) {
            sensorProvider.update_sensor(BARO_TEMP, true);
            _baro_last = now;
        }
        if (now - _imu_last >= _imu_delay) {
            sensorProvider.update_sensor(ACC_GYRO_MAG, true);
            _imu_last = now;
        }

        bleHandler_G.update();
        //Serial.print(" edge_ml time: ");
        //Serial.println(millis() - now);

        _edge_ml_last = now;
        _buffer_flag = false;
        //now = millis();
    }

    BLE.poll();
}

int TaskManager::update_audio(Provider * provider, int max_buffers) {
    if (max_buffers <= 0 || (*provider->stream)->ready() == 0) return 0;

    int cont = provider->provide(max_buffers);

    // Make sure that time limit is not reached
    // Compute rest: rest 0 => good; rest == total blocks => bad and return
    if (!cont || max_buffers == cont || check_overlap(provider)) return cont;
    int cont2 = provider->provide(max_buffers - cont);
    return cont + cont2;
}

void TaskManager::begin(float baro_samplerate, float imu_samplerate) {
    if (baro_samplerate >= 0) _baro_delay = (int) baro_samplerate > 0 ? (1000.0/baro_samplerate) : _default_loop_delay;
    if (imu_samplerate >= 0) _imu_delay = (int) imu_samplerate > 0 ? (1000.0/imu_samplerate) : _default_loop_delay;

    _edge_ml_delay = min(_baro_delay, _imu_delay);

    /*float edge_rate = max(baro_samplerate, imu_samplerate);

    if (edge_rate <= 0) {
        edge_rate = _default_loop_rate;
    }

    _edge_ml_delay = (int)(1000.0/edge_rate);*/
    _edge_ml_last = millis();
    _baro_last = _edge_ml_last;
    _imu_last = _edge_ml_last;

    _buffer_interval_time = _edge_ml_delay - _overlap;

    _buffer_flag = false;
}

bool TaskManager::check_overlap(Provider * provider) {
    float est = 0;
    if (provider == audio_player.source) {
        est = _mean_i2s + 2 * _std_i2s;
    } else if (provider == recorder.target) {
        est = _mean_pdm + 2 * _std_pdm;
    }
    return (millis() - _edge_ml_last + est > _buffer_interval_time);
}

TaskManager task_manager;