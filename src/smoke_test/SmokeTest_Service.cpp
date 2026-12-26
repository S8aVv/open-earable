#include "SmokeTest_Service.h"

#include <Arduino.h>
#include <math.h>
#include "ble_config/ble_config_earable.h"
#include "utility/ATT.h"
#include "utility/HCI.h"
#include <cmsis_os2.h>

// Implemented in TaskManager.cpp: the recorder / player headers define constant tables that cost
// about 1.3 KB of RAM for every source file that includes them (see usb_control/USB_Control.cpp).
bool smoke_action_audio_busy();
bool smoke_action_rate_valid(int rate);
bool smoke_action_rec_start(const char * path, int rate, int gain);
bool smoke_action_rec_running();
void smoke_action_rec_stop();
uint32_t smoke_action_play_rate(int rec_rate);
bool smoke_action_play_start(uint32_t frequency, float amplitude, uint32_t play_rate, uint32_t duration_ms);
bool smoke_action_play_running();
void smoke_action_play_stop();

// Link layer of the BLE controller (Cordio, part of the mbed library), see begin().
extern "C" uint8_t LlSetOpFlags(uint32_t flags, bool enable);

namespace {
const char TEST_FILE[] = "/smoke_test.wav";
const uint16_t TEST_FILE_INDEX = 0xFFFF;

enum Opcode : uint8_t { OP_START = 0x01, OP_ABORT = 0x02, OP_OPEN = 0x11, OP_READ = 0x12, OP_CLOSE = 0x13 };
enum Message : uint8_t { MSG_STATE = 0x01, MSG_RESULT = 0x02, MSG_FILE_INFO = 0x11,
                         MSG_READ_DONE = 0x12, MSG_ERROR = 0x7F };
enum State : uint8_t { ST_IDLE, ST_SILENCE, ST_TONE, ST_CHECK, ST_DONE, ST_FAILED };
enum Error : uint8_t { ERR_NONE, ERR_BUSY, ERR_CARD, ERR_NOT_FOUND, ERR_RECORDER, ERR_PLAYER, ERR_PARAM, ERR_NO_FILE, ERR_CHECK };
enum Reason : uint8_t { READ_COMPLETE, READ_ABORTED, READ_FAILED, READ_LOST /* only for the diagnostics */ };

const uint32_t DEFAULT_RATE = 50000;
const uint16_t DEFAULT_SILENCE_MS = 500;
const uint16_t DEFAULT_TONE_MS = 1500;
const uint16_t DEFAULT_CHIRP_MS = 3000;
const uint16_t DEFAULT_CHIRP_SILENCE_MS = 1000;
const uint8_t DEFAULT_GAIN = 40;
// Measured with the speaker next to the microphone, 1 kHz, gain 40: at 50 kHz playback the recording
// clips from about 10 % and reaches half of full scale at 5 %. The 100 kHz path has no equalizer
// and is about 7 times quieter.
const uint8_t DEFAULT_AMPLITUDE = 5;
const uint8_t DEFAULT_AMPLITUDE_100K = 20;
const uint8_t DEFAULT_AMPLITUDE_CHIRP = 50;

const uint32_t SKIP_SILENCE_MS = 150;
const uint32_t SKIP_TONE_MS = 250;
const uint16_t MIN_SILENCE_MS = 300;   // leaves at least 100 ms to measure at every rate
const uint16_t MIN_TONE_MS = 400;
const uint16_t MIN_CHIRP_MS = 1500;
const uint16_t MIN_CHIRP_SILENCE_MS = 500;
const uint32_t SKIP_CHIRP_SILENCE_MS = 250;   // the microphone needs longer to settle at 30 Hz

// Chirp analysis: segments of about SEGMENT_MS, GUARD_MS left out at both ends of every section of
// the sweep (the sound arrives 20 to 35 ms late), and the frequency used in the silent part.
const uint32_t SEGMENT_MS = 200;
const uint32_t GUARD_MS = 50;
const uint32_t SILENT_REF_HZ = 33;
const uint32_t PLAY_BLOCK_SAMPLES = 2048;   // the chirp starts after one block of zeros (SineSource.h)
const uint32_t CHIRP_TAIL_MS = 50;     // playback goes on (with zeros) so that the end is not cut off

// "Detected", tone: at least MIN_AMPLITUDE and MIN_RATIO times the silent part.
const uint16_t MIN_AMPLITUDE = 30;
const uint32_t MIN_RATIO = 10;
// The same for the chirp. Measured in open air at the default amplitude and 50 kHz playback: about 40,
// without a signal 1 to 6.
const uint16_t MIN_CHIRP_AMPLITUDE = 15;
const uint32_t MIN_CHIRP_RATIO = 2;

// One microphone block is 6144 bytes (pdm_b_size). WavRecorder drops the first block, so the file
// begins one block after the recording. The tone is started when the *file* has reached the end of
// the silent part. Up to about five blocks are still in RAM (and lost) when the recorder is
// stopped, so the recording goes on for DRAIN_BLOCKS after the tone.
const uint32_t REC_BLOCK_SAMPLES = 3072;
const uint32_t DRAIN_BLOCKS = 6;

const uint32_t WAV_HEADER = 44;
const uint32_t READ_CHUNK = 512;       // one SD sector, on the stack
const uint32_t SLICE_MS = 10;          // longest time spent on file reading per main loop pass

// ArduinoBLE offers an ATT MTU of 247 at most: 247 - 3 (notification header) - 4 (offset) = 240.
const uint8_t DATA_HEADER = 4;
const uint8_t MAX_PAYLOAD = 240;

// The transfer is meant to be reliable, not fast. A packet with up to 105 bytes of payload fits
// into the 128 byte buffers of the BLE controller. Larger ones share the 8 large buffers with
// reception, and without a free one the controller skips connection events.
// A payload above DEFAULT_PAYLOAD in READ selects the fast mode: no gap, one more packet in flight.
const uint8_t DEFAULT_PAYLOAD = 100;
const uint8_t PACKETS_IN_FLIGHT = 2;
const uint32_t PACKET_GAP_MS = 15;
const uint32_t LATE_MS = 2000;         // no packet completed for this long: see read_step()
const uint32_t PROGRESS_MS = 5000;

const float PHASE_TO_RAD = 2.0f * (float)PI / 4294967296.0f;

void put16(uint8_t * p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
void put32(uint8_t * p, uint32_t v) { put16(p, (uint16_t)v); put16(p + 2, (uint16_t)(v >> 16)); }
uint16_t get16(const uint8_t * p) { return (uint16_t)(p[0] | (p[1] << 8)); }
uint32_t get32(const uint8_t * p) { return get16(p) | ((uint32_t)get16(p + 2) << 16); }

uint16_t saturate16(double v) { return v <= 0 ? 0 : (v >= 65535.0 ? 65535 : (uint16_t)(v + 0.5)); }

// CRC-32 (IEEE 802.3, same as zlib) with a 16 entry table in flash.
uint32_t crc32_update(uint32_t crc, const uint8_t * data, uint32_t len) {
    static const uint32_t TABLE[16] = {
        0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4, 0x4DB26158, 0x5005713C,
        0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C, 0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C
    };
    crc = ~crc;
    while (len--) {
        crc ^= *data++;
        crc = (crc >> 4) ^ TABLE[crc & 0x0F];
        crc = (crc >> 4) ^ TABLE[crc & 0x0F];
    }
    return ~crc;
}

// ---- BLE flow control -------------------------------------------------------------------------
// ArduinoBLE 1.3.6 never drops a notification: HCIClass::sendAclPkt() waits until the controller
// has a free buffer. Two things make its counter of packets in flight necessary here:
//  - the transfer should not wait inside writeValue() but let the main loop continue;
//  - packets that were in flight when the connection was lost are never reported as completed, and
//    the library does not reset the counter, so sendAclPkt() would wait forever.
// The counter is private; explicit template instantiation is the standard C++ way to reach it
// without changing the library.
template <typename Tag, typename Tag::type Member>
struct Expose { friend typename Tag::type expose(Tag) { return Member; } };
struct PendingPkt { typedef uint8_t HCIClass::*type; friend type expose(PendingPkt); };
struct MaxPkt { typedef uint8_t HCIClass::*type; friend type expose(MaxPkt); };
struct RecvBuffer { typedef uint8_t (HCIClass::*type)[3 + 255]; friend type expose(RecvBuffer); };
template struct Expose<PendingPkt, &HCIClass::_pendingPkt>;
template struct Expose<MaxPkt, &HCIClass::_maxPkt>;
template struct Expose<RecvBuffer, &HCIClass::_recvBuffer>;

uint8_t & ble_pending() { return HCI.*expose(PendingPkt()); }
uint8_t ble_max_packets() { return HCI.*expose(MaxPkt()); }

// The HCI event being handled. Only for the connect / disconnect handlers: the library does not
// pass on the connection parameters or the reason of a disconnect.
const uint8_t * hci_event() { return HCI.*expose(RecvBuffer()); }

// ATT MTU of the current connection, 23 if there is none.
uint16_t link_mtu() {
    uint16_t mtu = 23;
    for (uint16_t handle = 0; handle < 8; handle++) mtu = max(mtu, ATT.mtu(handle));   // 23 for unknown handles
    return mtu;
}

int link_rssi() {
    for (uint16_t handle = 0; handle < 8; handle++) if (ATT.connected(handle)) return HCI.readRssi(handle);
    return 127;   // unknown
}

// ---- transfer diagnostics on USB serial, main loop only ---------------------------------------
void print_value(const char * name, int32_t value) {
    Serial.print(' ');
    Serial.print(name);
    Serial.print('=');
    Serial.print(value);
}

const char * reason_text(uint8_t reason) {
    switch (reason) {
        case 0x08: return "connection timeout, radio contact lost";
        case 0x13: return "closed by the computer";
        case 0x16: return "closed by this device";
        case 0x22: return "link layer response timeout";
        case 0x28: return "instant passed";
        case 0x3B: return "unacceptable connection parameters";
        case 0x3D: return "MIC failure";
        case 0x3E: return "connection failed to be established";
        default: return "see Bluetooth HCI error codes";
    }
}
} // namespace

SmokeTest_Service smoke_test_service;

// Piecewise linear frequency: 20 -> 28 Hz in the first sixth, 28 -> 38 Hz in the middle two thirds,
// 38 -> 50 Hz in the last sixth. Only a few calls per audio block, so double is affordable.
uint32_t smoke_chirp_phase(uint32_t sample, uint32_t length, uint32_t rate) {
    const double n = length, x = min(sample, length);
    double p;                          // phase in turns, times the sample rate
    if (x * 6 < n) {
        p = x * (20.0 + 24.0 * x / n);
    } else if (x * 6 < n * 5) {
        const double s = x - n / 6;
        p = 4.0 * n + s * (28.0 + 7.5 * s / n);
    } else {
        const double s = x - n * 5 / 6;
        p = 26.0 * n + s * (38.0 + 36.0 * s / n);
    }
    p /= rate;
    return (uint32_t)((p - (double)(uint32_t)p) * 4294967296.0);
}

void SmokeTest_Service::begin() {
    _service = new BLEService(smokeTestServiceUuid);
    _controlC = new BLECharacteristic(smokeTestControlUuid, BLEWrite, CMD_MAX);
    _statusC = new BLECharacteristic(smokeTestStatusUuid, BLERead | BLENotify, 20);
    _dataC = new BLECharacteristic(smokeTestDataUuid, BLENotify, DATA_HEADER + MAX_PAYLOAD);

    _service->addCharacteristic(*_controlC);
    _service->addCharacteristic(*_statusC);
    _service->addCharacteristic(*_dataC);
    BLE.addService(*_service);

    // Listen to every connection event, also if the computer allows skipping some (slave latency).
    // While events are skipped, every packet makes the controller reschedule the connection
    // directly in our thread, without a lock against its own thread (LctrTxAcl -> SchRemove).
    const uint32_t ENA_SLV_LATENCY = 1UL << 19;   // LL_OP_MODE_FLAG_ENA_SLV_LATENCY
    LlSetOpFlags(ENA_SLV_LATENCY, false);

    send_state(ST_IDLE);
    _controlC->setEventHandler(BLEWritten, on_control);
    BLE.setEventHandler(BLEConnected, on_connect);
    BLE.setEventHandler(BLEDisconnected, on_disconnect);
}

// Called from BLE.poll(): store the command only.
void SmokeTest_Service::on_control(BLEDevice central, BLECharacteristic characteristic) {
    (void)central;
    SmokeTest_Service & self = smoke_test_service;
    uint8_t cmd[CMD_MAX];
    const int len = characteristic.readValue(cmd, sizeof(cmd));
    if (len <= 0) return;
    if ((uint8_t)(self._queue_w - self._queue_r) >= QUEUE) {
        self._rejected_op = cmd[0];
        return;
    }
    const uint8_t slot = self._queue_w % QUEUE;
    memcpy(self._queue[slot], cmd, len);
    self._queue_len[slot] = (uint8_t)len;
    self._queue_w++;
}

// Both handlers are called from BLE.poll(): remember the values, update() prints them.
void SmokeTest_Service::on_connect(BLEDevice central) {
    (void)central;
    SmokeTest_Service & self = smoke_test_service;
    const uint8_t * e = hci_event();      // 04 3E len subevent status handle(2) role type address(6) ...
    self._x.interval = 0;
    if (e[1] == 0x3E && (e[3] == 0x01 || e[3] == 0x0A)) {
        e += e[3] == 0x01 ? 15 : 27;      // the enhanced event has two more addresses
        self._x.interval = get16(e);
        self._x.latency = get16(e + 2);
        self._x.timeout = get16(e + 4);
    }
    self._connected = true;
}

void SmokeTest_Service::on_disconnect(BLEDevice central) {
    (void)central;
    SmokeTest_Service & self = smoke_test_service;
    const uint8_t * e = hci_event();      // 04 05 len status handle(2) reason
    self._x.hci_reason = e[1] == 0x05 ? e[6] : 0;
    self._x.lost_pending = ble_pending();
    self._x.lost_ms = millis();
    ble_pending() = 0;                    // see "BLE flow control" above
    self._queue_r = self._queue_w;        // commands of the lost connection
    self._rejected_op = 0;
    self._disconnected = true;
}

// ---- messages ---------------------------------------------------------------------------------

void SmokeTest_Service::send_status(const uint8_t * msg, uint8_t len) {
    _statusC->writeValue(msg, len);
}

void SmokeTest_Service::send_state(uint8_t state, uint8_t error) {
    const uint8_t msg[3] = {MSG_STATE, state, error};
    send_status(msg, sizeof(msg));
}

void SmokeTest_Service::send_error(uint8_t opcode, uint8_t error) {
    const uint8_t msg[3] = {MSG_ERROR, opcode, error};
    send_status(msg, sizeof(msg));
}

// ---- main loop --------------------------------------------------------------------------------

void SmokeTest_Service::update() {
    if (_disconnected) {
        _disconnected = false;
        record_lost();
        // a running loopback test finishes on its own; its result can be read from Status later
        if (!loopback_active()) {
            _job = JOB_NONE;
            _file.close();
        }
    }
    if (_connected) {
        _connected = false;
        print_link();
    }

    if (_queue_r != _queue_w) {
        uint8_t cmd[CMD_MAX];
        const uint8_t slot = _queue_r % QUEUE;
        const uint8_t len = _queue_len[slot];
        memcpy(cmd, _queue[slot], len);
        _queue_r++;
        handle_command(cmd, len);
    } else if (_rejected_op) {
        const uint8_t op = _rejected_op;
        _rejected_op = 0;
        send_error(op, ERR_BUSY);
    }

    switch (_job) {
        case JOB_NONE: break;
        case JOB_CRC: crc_step(); break;
        case JOB_READ: read_step(); break;
        case JOB_DUMP: dump_step(); break;
        default: update_loopback(); break;
    }
}

void SmokeTest_Service::handle_command(const uint8_t * cmd, uint8_t len) {
    const uint8_t op = cmd[0];
    uint8_t error = ERR_NONE;

    switch (op) {
        case OP_START:
            if (len < 13) { error = ERR_PARAM; break; }
            error = start_loopback(get32(cmd + 1), get16(cmd + 5), get16(cmd + 7), get16(cmd + 9), cmd[11], cmd[12], false);
            break;

        case OP_ABORT:
            if (loopback_active()) stop_loopback(ST_IDLE, ERR_NONE);
            else cancel_transfer();
            break;

        case OP_OPEN:
            if (len < 3) { error = ERR_PARAM; break; }
            if (get16(cmd + 1) != TEST_FILE_INDEX) { error = ERR_NOT_FOUND; break; }
            if (_job != JOB_NONE || smoke_action_audio_busy()) { error = ERR_BUSY; break; }
            error = open_file();
            break;

        case OP_READ: {
            if (len < 10) { error = ERR_PARAM; break; }
            if (_job != JOB_NONE || smoke_action_audio_busy()) { error = ERR_BUSY; break; }
            if (!_file.isOpen()) { error = ERR_NO_FILE; break; }
            const uint32_t size = (uint32_t)_file.fileSize();
            const uint32_t offset = get32(cmd + 1);
            const uint32_t length = get32(cmd + 5);
            if (offset > size) { error = ERR_PARAM; break; }
            _pos = offset;
            _end = (length == 0 || length > size - offset) ? size : offset + length;
            _payload = (uint8_t)min((int)(cmd[9] ? min(cmd[9], MAX_PAYLOAD) : DEFAULT_PAYLOAD), link_mtu() - 3 - DATA_HEADER);
            _job = JOB_READ;
            read_begin();
            if (!_file.seekSet(offset)) read_done(READ_FAILED);
            break;
        }

        case OP_CLOSE:
            cancel_transfer();
            _file.close();
            break;

        default:
            error = ERR_PARAM;
            break;
    }
    if (error) send_error(op, error);
}

// ---- loopback test ----------------------------------------------------------------------------

bool SmokeTest_Service::start_from_usb(uint32_t rate, uint8_t amplitude) {
    return start_loopback(rate, 0, 0, 0, 0, amplitude, true) == ERR_NONE;
}

// Returns an error if the test was refused. Failures after the start are reported as STATE failed.
uint8_t SmokeTest_Service::start_loopback(uint32_t rate, uint32_t tone, uint32_t silence_ms, uint32_t tone_ms, uint8_t gain, uint8_t amplitude, bool usb) {
    if (!rate) rate = DEFAULT_RATE;
    if (!silence_ms) silence_ms = tone ? DEFAULT_SILENCE_MS : DEFAULT_CHIRP_SILENCE_MS;
    if (!tone_ms) tone_ms = tone ? DEFAULT_TONE_MS : DEFAULT_CHIRP_MS;
    if (!gain) gain = DEFAULT_GAIN;
    if (!amplitude) amplitude = !tone ? DEFAULT_AMPLITUDE_CHIRP : rate == 100000 ? DEFAULT_AMPLITUDE_100K : DEFAULT_AMPLITUDE;

    if (rate > 100000 || !smoke_action_rate_valid((int)rate) || gain > 80 || amplitude > 100
        || silence_ms < (tone ? MIN_SILENCE_MS : MIN_CHIRP_SILENCE_MS) || tone_ms < (tone ? MIN_TONE_MS : MIN_CHIRP_MS)) return ERR_PARAM;
    // 0 = chirp. A tone must be below the Nyquist frequency of both the playback and the recording
    if (tone && (tone < 100 || tone > min(rate, smoke_action_play_rate((int)rate)) * 45 / 100)) return ERR_PARAM;

    if (loopback_active() || _job == JOB_DUMP || smoke_action_audio_busy()) return ERR_BUSY;
    cancel_transfer();
    _file.close();

    // Accepted: tell the client before the slow part (card, removing the old file) begins.
    send_state(ST_SILENCE);
    _usb = usb;
    _rate = rate;
    _tone = tone;
    _silence_ms = (uint16_t)silence_ms;
    _tone_ms = (uint16_t)tone_ms;
    _amplitude = amplitude;

    if (!sd_manager.begin()) {
        stop_loopback(ST_FAILED, ERR_CARD);
        return ERR_NONE;
    }
    // Record first, then play: at 100 kHz both share one clock that the recording sets up.
    if (!smoke_action_rec_start(TEST_FILE, (int)rate, gain)) {
        stop_loopback(ST_FAILED, ERR_RECORDER);
        return ERR_NONE;
    }
    _t_rec = millis();
    _job = JOB_SILENCE;
    return ERR_NONE;
}

void SmokeTest_Service::stop_loopback(uint8_t state, uint8_t error) {
    smoke_action_play_stop();
    smoke_action_rec_stop();
    _file.close();
    _job = JOB_NONE;
    send_state(state, error);
    if (_usb && state != ST_DONE) {
        Serial.print("SMOKE stopped, error ");
        Serial.println(error);
    }
}

void SmokeTest_Service::update_loopback() {
    const uint32_t now = millis();
    const uint32_t lead_ms = _tone ? 0 : PLAY_BLOCK_SAMPLES * 1000 / smoke_action_play_rate((int)_rate);

    if (_job != JOB_CHECK && !smoke_action_rec_running()) {   // stopped or replaced from outside
        stop_loopback(ST_FAILED, ERR_RECORDER);
        return;
    }

    switch (_job) {
        case JOB_SILENCE:
            if (now - _t_rec + lead_ms < _silence_ms + (REC_BLOCK_SAMPLES * 1000 + _rate - 1) / _rate) return;
            if (!smoke_action_play_start(_tone, _amplitude / 100.0f, smoke_action_play_rate((int)_rate), _tone_ms)) {
                stop_loopback(ST_FAILED, ERR_PLAYER);
                return;
            }
            _t_tone = millis();
            _job = JOB_TONE;
            send_state(ST_TONE);
            return;

        case JOB_TONE:
            if (!smoke_action_play_running()) {
                stop_loopback(ST_FAILED, ERR_PLAYER);
                return;
            }
            if (now - _t_tone < _tone_ms + (_tone ? 0 : lead_ms + CHIRP_TAIL_MS)) return;
            smoke_action_play_stop();
            _t_drain = millis();
            _job = JOB_DRAIN;
            send_state(ST_CHECK);
            return;

        case JOB_DRAIN: {
            if (now - _t_drain < DRAIN_BLOCKS * REC_BLOCK_SAMPLES * 1000 / _rate) return;
            smoke_action_rec_stop();
            const uint8_t error = check_begin();
            if (error) stop_loopback(ST_FAILED, error);
            else _job = JOB_CHECK;
            return;
        }

        case JOB_CHECK: {
            const uint32_t start = millis();
            do {
                if (!check_step()) {
                    stop_loopback(ST_FAILED, ERR_CHECK);
                    return;
                }
                if (_pos >= _data_end) {
                    check_finish();
                    return;
                }
            } while (millis() - start < SLICE_MS);
            return;
        }

        default:
            return;
    }
}

// Open the recording and check the WAV header.
uint8_t SmokeTest_Service::check_begin() {
    uint8_t h[WAV_HEADER];
    if (!sd_manager.begin()) return ERR_CARD;
    if (!_file.open(sd_manager.sd, TEST_FILE, O_RDONLY)) return ERR_CHECK;
    if (_file.read(h, sizeof(h)) != (int)sizeof(h)) return ERR_CHECK;

    const uint32_t in_file = (uint32_t)_file.fileSize() - WAV_HEADER;
    _data_bytes = get32(h + 40);
    _header_ok = !memcmp(h, "RIFF", 4) && !memcmp(h + 8, "WAVEfmt ", 8) && !memcmp(h + 36, "data", 4)
              && get32(h + 16) == 16 && get16(h + 20) == 1 && get16(h + 22) == 1 && get16(h + 34) == 16
              && get32(h + 24) == _rate && get32(h + 4) == _data_bytes + 36 && _data_bytes <= in_file;
    _nonzero = false;
    // measured parts, counted from the first sample in the file
    const auto sample = [this](uint32_t ms) { return (uint32_t)((uint64_t)ms * _rate / 1000); };
    memset(&_silent, 0, sizeof(_silent));
    memset(&_loud, 0, sizeof(_loud));
    _silent.from = sample(_tone ? SKIP_SILENCE_MS : SKIP_CHIRP_SILENCE_MS);
    _silent.to = sample(_silence_ms);
    _loud.from = sample(_silence_ms + (_tone ? SKIP_TONE_MS : GUARD_MS));
    _loud.to = sample((uint32_t)_silence_ms + _tone_ms);
    if (!_tone) {
        const uint32_t start = _silence_ms, low_end = start + _tone_ms / 6, mid_end = start + _tone_ms * 5UL / 6;
        // not longer than MAX_SEGMENTS: longer segments would measure less noise than the chirp has
        set_section(_sec[SEC_SILENT], max(SKIP_CHIRP_SILENCE_MS + MAX_SEGMENTS * SEGMENT_MS, start) - MAX_SEGMENTS * SEGMENT_MS, start);
        set_section(_sec[SEC_LOW], start + GUARD_MS, low_end - GUARD_MS);
        set_section(_sec[SEC_MID], low_end + GUARD_MS, mid_end - GUARD_MS);
        set_section(_sec[SEC_HIGH], mid_end + GUARD_MS, start + _tone_ms - GUARD_MS);
        memset(&_seg, 0, sizeof(_seg));
    }
    _pos = WAV_HEADER;
    // without a valid header there is nothing to analyse; the result is sent with bit 0 cleared
    _data_end = WAV_HEADER + (_header_ok ? (_data_bytes & ~1UL) : 0);
    return ERR_NONE;
}

bool SmokeTest_Service::check_step() {
    if (_pos >= _data_end) return true;
    int16_t data[READ_CHUNK / 2];
    // the first read is shorter so that the following ones are aligned to the sectors of the card
    const uint32_t size = min(READ_CHUNK - _pos % READ_CHUNK, _data_end - _pos);
    if (_file.read(data, size) != (int)size) return false;

    const uint32_t count = size / 2;
    const uint32_t index = (_pos - WAV_HEADER) / 2;
    for (uint32_t i = 0; i < count && !_nonzero; i++) _nonzero = data[i] != 0;
    accumulate(_silent, data, count, index);
    accumulate(_loud, data, count, index);
    if (!_tone) accumulate_chirp(data, count, index);
    _pos += size;
    return true;
}

// Add the samples that fall into the window. Single frequency DFT (same result as Goertzel): the
// phase is recomputed for every chunk, so rounding does not build up in long recordings.
void SmokeTest_Service::accumulate(Window & w, const int16_t * data, uint32_t count, uint32_t index) {
    const uint32_t from = max(w.from, index);
    const uint32_t to = min(w.to, index + count);
    if (from >= to) return;

    const uint32_t inc = (uint32_t)(((uint64_t)_tone << 32) / _rate);
    const float dc = cosf((float)inc * PHASE_TO_RAD), ds = sinf((float)inc * PHASE_TO_RAD);
    const float phase = (float)(inc * from) * PHASE_TO_RAD;
    float c = cosf(phase), s = sinf(phase);
    float re = 0, im = 0, cs = 0, ss = 0;
    int32_t sum = 0, peak = w.peak;
    int64_t sum_sq = 0;

    for (uint32_t i = from; i < to; i++) {
        const int32_t x = data[i - index];
        sum += x;
        sum_sq += x * x;
        peak = max(peak, abs(x));
        re += (float)x * c;
        im += (float)x * s;
        cs += c;
        ss += s;
        const float next = s * dc + c * ds;
        c = c * dc - s * ds;
        s = next;
    }
    w.n += to - from;
    w.sum += sum;
    w.sum_sq += sum_sq;
    w.peak = (uint16_t)peak;
    w.re += re;
    w.im += im;
    w.cos_sum += cs;
    w.sin_sum += ss;
}

void SmokeTest_Service::set_section(Section & sec, uint32_t from_ms, uint32_t to_ms) {
    const uint32_t ms = to_ms - from_ms;
    memset(&sec, 0, sizeof(sec));
    sec.segments = (uint8_t)constrain((ms + SEGMENT_MS / 2) / SEGMENT_MS, 1UL, (uint32_t)MAX_SEGMENTS);
    sec.from = (uint32_t)((uint64_t)from_ms * _rate / 1000);
    sec.seg_len = (uint32_t)((uint64_t)to_ms * _rate / 1000 - sec.from) / sec.segments;
}

// Correlate every segment with the nominal chirp (silent part: SILENT_REF_HZ). The sound arrives
// with an unknown delay, which turns the phase by a different angle at every frequency, so only the
// amplitudes of the segments are combined. (Within a segment of a tenth of the 28-38 Hz section a
// delay of 35 ms makes a difference of 0.035 turns at every chirp length, which is negligible.)
void SmokeTest_Service::accumulate_chirp(const int16_t * data, uint32_t count, uint32_t index) {
    const uint32_t chirp_from = (uint32_t)((uint64_t)_silence_ms * _rate / 1000);
    const uint32_t chirp_len = (uint32_t)((uint64_t)_tone_ms * _rate / 1000);

    for (uint8_t k = 0; k < SECTIONS; k++) {
        Section & sec = _sec[k];
        while (sec.done < sec.segments) {
            const uint32_t seg_from = sec.from + sec.done * sec.seg_len;
            const uint32_t seg_to = seg_from + sec.seg_len;
            const uint32_t from = max(seg_from, index);
            const uint32_t to = min(seg_to, index + count);
            if (from >= to) break;

            // At most 256 samples: the frequency is constant here, the phase is exact at both ends.
            uint32_t phase, inc;
            if (k == SEC_SILENT) {
                inc = (uint32_t)(((uint64_t)SILENT_REF_HZ << 32) / _rate);
                phase = inc * from;
            } else {
                phase = smoke_chirp_phase(from - chirp_from, chirp_len, _rate);
                inc = (smoke_chirp_phase(to - chirp_from, chirp_len, _rate) - phase) / (to - from);
            }
            const float dc = cosf((float)inc * PHASE_TO_RAD), ds = sinf((float)inc * PHASE_TO_RAD);
            float c = cosf((float)phase * PHASE_TO_RAD), s = sinf((float)phase * PHASE_TO_RAD);
            float re = 0, im = 0, cs = 0, ss = 0;
            for (uint32_t i = from; i < to; i++) {
                const int32_t x = data[i - index];
                _seg.sum += x;
                re += (float)x * c;
                im += (float)x * s;
                cs += c;
                ss += s;
                const float next = s * dc + c * ds;
                c = c * dc - s * ds;
                s = next;
            }
            _seg.re += re;
            _seg.im += im;
            _seg.cos_sum += cs;
            _seg.sin_sum += ss;
            if (to < seg_to) break;

            const float mean = (float)_seg.sum / sec.seg_len;
            re = _seg.re - mean * _seg.cos_sum;
            im = _seg.im - mean * _seg.sin_sum;
            const float amp = 2.0f * sqrtf(re * re + im * im) / sec.seg_len;
            uint8_t at = sec.done++;
            for (; at && sec.amp[at - 1] > amp; at--) sec.amp[at] = sec.amp[at - 1];
            sec.amp[at] = amp;
            memset(&_seg, 0, sizeof(_seg));
        }
    }
}

uint16_t SmokeTest_Service::median(const Section & sec) {
    if (!sec.done) return 0;
    return saturate16((sec.amp[(sec.done - 1) / 2] + sec.amp[sec.done / 2]) / 2);
}

void SmokeTest_Service::check_finish() {
    uint16_t rms[2] = {0, 0}, amp[2] = {0, 0};
    const Window * windows[2] = {&_silent, &_loud};
    for (int i = 0; i < 2; i++) {
        const Window & w = *windows[i];
        if (!w.n) continue;
        const double mean = (double)w.sum / w.n;
        const double re = w.re - mean * w.cos_sum;
        const double im = w.im - mean * w.sin_sum;
        rms[i] = saturate16(sqrt(max(0.0, (double)w.sum_sq / w.n - mean * mean)));
        amp[i] = saturate16(2.0 * sqrt(re * re + im * im) / w.n);
    }

    if (!_tone) {
        amp[0] = median(_sec[SEC_SILENT]);
        amp[1] = median(_sec[SEC_MID]);
        if (_usb) {
            Serial.print("SMOKE chirp amplitude 20-28,28-38,38-50 Hz:");
            for (uint8_t k = SEC_LOW; k <= SEC_HIGH; k++) {
                Serial.print(' ');
                Serial.print(median(_sec[k]));
            }
            Serial.println();
        }
    }

    const uint64_t expected = (uint64_t)_rate * (_silence_ms + _tone_ms) / 1000 * 2;
    uint8_t flags = 0;
    if (_header_ok) flags |= 1;
    if (_header_ok && (uint64_t)_data_bytes * 5 >= expected * 4) flags |= 2;
    if (_nonzero) flags |= 4;
    if (_silent.n && _loud.n && amp[1] >= (_tone ? MIN_AMPLITUDE : MIN_CHIRP_AMPLITUDE)
        && amp[1] >= (_tone ? MIN_RATIO : MIN_CHIRP_RATIO) * amp[0]) flags |= 8;

    uint8_t msg[20];
    msg[0] = MSG_RESULT;
    msg[1] = flags;
    put32(msg + 2, _rate);
    put32(msg + 6, _data_bytes);
    put16(msg + 10, rms[0]);
    put16(msg + 12, rms[1]);
    put16(msg + 14, amp[0]);
    put16(msg + 16, amp[1]);
    put16(msg + 18, _loud.peak);

    stop_loopback(ST_DONE, ERR_NONE);
    send_status(msg, sizeof(msg));

    if (_usb) {
        const uint32_t values[] = {flags, _rate, _data_bytes, rms[0], rms[1], amp[0], amp[1], _loud.peak};
        Serial.print("SMOKE flags,rate,bytes,rms_silent,rms_tone,amp_silent,amp_tone,peak:");
        for (uint32_t v : values) {
            Serial.print(' ');
            Serial.print(v);
        }
        Serial.println(flags == 15 ? " PASS" : " FAIL");
    }
}

// ---- file transfer ----------------------------------------------------------------------------

// Stop a running OPEN or READ.
void SmokeTest_Service::cancel_transfer() {
    if (_job == JOB_READ) {
        read_done(READ_ABORTED);
    } else if (_job == JOB_CRC) {
        _job = JOB_NONE;
        _file.close();
        send_error(OP_OPEN, ERR_NO_FILE);
    }
}

// Open the test recording and start computing its CRC; FILE_INFO is sent when that is finished.
uint8_t SmokeTest_Service::open_file() {
    _file.close();
    if (!sd_manager.begin()) return ERR_CARD;
    if (!_file.open(sd_manager.sd, TEST_FILE, O_RDONLY)) return ERR_NOT_FOUND;
    _crc = 0;
    _job = JOB_CRC;
    return ERR_NONE;
}

void SmokeTest_Service::crc_step() {
    uint8_t error = smoke_action_audio_busy() ? ERR_BUSY : ERR_NONE;
    const uint32_t size = (uint32_t)_file.fileSize();
    const uint32_t start = millis();
    uint8_t buf[READ_CHUNK];

    while (!error && (uint32_t)_file.curPosition() < size) {
        const int n = _file.read(buf, sizeof(buf));
        if (n <= 0) { error = ERR_CARD; break; }
        _crc = crc32_update(_crc, buf, n);
        if (millis() - start >= SLICE_MS) return;
    }

    _job = JOB_NONE;
    if (error) {
        _file.close();
        send_error(OP_OPEN, error);
        return;
    }
    uint8_t msg[11];
    msg[0] = MSG_FILE_INFO;
    put16(msg + 1, TEST_FILE_INDEX);
    put32(msg + 3, size);
    put32(msg + 7, _crc);
    send_status(msg, sizeof(msg));
}

void SmokeTest_Service::read_begin() {
    _x.used = true;
    _x.running = true;
    _x.late = false;
    _x.offset = _pos;
    _x.mtu = link_mtu();
    _x.packets = 0;
    _x.peak = 0;
    _x.max_wait = 0;
    _x.pending = ble_pending();
    _x.rssi = (int8_t)link_rssi();
    _x.start_ms = _x.sent_ms = _x.done_ms = _x.print_ms = millis();
    print_start();
}

// At most one packet per main loop pass, so BLE.poll() runs between any two packets.
void SmokeTest_Service::read_step() {
    if (_disconnected) return;         // handled at the start of update()
    if (smoke_action_audio_busy()) {   // a recording or playback was started: it needs the main loop
        read_done(READ_ABORTED);
        return;
    }
    if (_pos >= _end) {
        read_done(READ_COMPLETE);
        return;
    }

    const bool fast = _payload > DEFAULT_PAYLOAD;
    const uint32_t now = millis();
    uint8_t pending = ble_pending();
    if (pending < _x.pending || !pending) {     // the controller reported completed packets
        if (_x.pending) _x.max_wait = max(_x.max_wait, now - _x.done_ms);
        _x.done_ms = now;
        _x.late = false;
    }
    _x.pending = pending;

    if (now - _x.print_ms >= PROGRESS_MS) {
        _x.print_ms = now;
        Serial.print("XFER progress:");
        print_value("pos", _pos);
        print_value("of", _end);
        print_value("packets", _x.packets);
        print_value("pending", pending);
        print_value("max_wait_ms", _x.max_wait);
        Serial.println();
    }

    // One controller buffer always stays free for write responses and other notifications.
    const uint8_t limit = min(fast ? PACKETS_IN_FLIGHT + 1 : PACKETS_IN_FLIGHT, max(ble_max_packets() - 1, 1));
    if (pending >= limit) {
        if (now - _x.done_ms < LATE_MS || _x.late) return;
        // Either the link is about to be lost or the library missed a completion event. Go on once
        // in case of the latter; the controller has room for the packets.
        _x.late = true;
        Serial.print("XFER late: no packet completed for 2 s,");
        print_value("pos", _pos);
        print_value("pending", pending);
        Serial.println();
        pending = ble_pending() = 0;
    }
    if (!fast && _x.packets && now - _x.sent_ms < PACKET_GAP_MS) return;

    uint8_t packet[DATA_HEADER + MAX_PAYLOAD];
    const uint32_t n = min((uint32_t)_payload, _end - _pos);
    if (_file.read(packet + DATA_HEADER, n) != (int)n) {
        read_done(READ_FAILED);
        return;
    }
    put32(packet, _pos);
    // The packet enters the BLE controller in this thread; the controller's own thread must not
    // interrupt that. There is room (see above), so writeValue() does not wait for anything.
    const int32_t lock = osKernelLock();
    _dataC->writeValue(packet, DATA_HEADER + n);
    osKernelRestoreLock(lock);

    if (!pending) _x.done_ms = now;    // nothing was in flight: start waiting now
    _x.pending = ble_pending();
    _x.peak = max(_x.peak, _x.pending);
    _x.sent_ms = now;
    _x.packets++;
    _pos += n;
}

void SmokeTest_Service::read_done(uint8_t reason) {
    _job = JOB_NONE;
    uint8_t msg[6];
    msg[0] = MSG_READ_DONE;
    put32(msg + 1, _pos);
    msg[5] = reason;
    send_status(msg, sizeof(msg));
    _x.running = false;
    _x.reason = reason;
    _x.end = _pos;
    _x.end_ms = millis();
    print_end();
}

void SmokeTest_Service::print_link() {
    Serial.print("XFER link: connected");
    if (_x.interval) {
        print_value("interval_us", _x.interval * 1250L);
        print_value("latency", _x.latency);
        print_value("timeout_ms", _x.timeout * 10L);
    }
    Serial.println();
}

void SmokeTest_Service::print_start() {
    Serial.print("XFER start:");
    print_value("offset", _x.offset);
    print_value("end", _end);
    print_value("payload", _payload);
    print_value("mtu", _x.mtu);
    print_value("max_packets", ble_max_packets());
    print_value("subscribed", _dataC->subscribed());
    print_value("rssi", _x.rssi);
    Serial.println();
}

void SmokeTest_Service::print_end() {
    Serial.print("XFER end: ");
    Serial.print(_x.reason == READ_COMPLETE ? "complete" : _x.reason == READ_ABORTED ? "aborted" : _x.reason == READ_LOST ? "connection lost" : "SD card read error");
    print_value("next", _x.end);
    print_value("bytes", _x.end - _x.offset);
    print_value("packets", _x.packets);
    print_value("ms", _x.end_ms - _x.start_ms);
    print_value("peak_pending", _x.peak);
    print_value("max_wait_ms", _x.max_wait);
    Serial.println();
}

void SmokeTest_Service::record_lost() {
    Lost lost{};
    lost.reason = _x.hci_reason;
    lost.pending = _x.lost_pending;
    lost.valid = true;
    if (_job == JOB_READ) {
        lost.active = true;
        lost.pos = _pos;
        lost.packets = _x.packets;
        lost.since_start = _x.lost_ms - _x.start_ms;
        lost.since_sent = _x.lost_ms - _x.sent_ms;
        lost.since_done = _x.lost_ms - _x.done_ms;
        _x.end = _pos;
        _x.end_ms = _x.lost_ms;
        _x.reason = READ_LOST;
        _x.running = false;
    }
    print_lost(lost);
    // closing the page later must not replace the record of a transfer that was interrupted
    if (lost.active || !_lost.active) _lost = lost;
}

void SmokeTest_Service::print_lost(const Lost & lost) {
    Serial.print("XFER disconnect: reason=0x");
    Serial.print(lost.reason, HEX);
    Serial.print(" (");
    Serial.print(reason_text(lost.reason));
    Serial.print(')');
    if (lost.active) {
        Serial.print(" during transfer,");
        print_value("pos", lost.pos);
        print_value("packets", lost.packets);
        print_value("pending", lost.pending);
        print_value("ms_since_start", lost.since_start);
        print_value("ms_since_last_packet", lost.since_sent);
        print_value("ms_since_last_completion", lost.since_done);
    } else {
        Serial.print(" no transfer running");
    }
    Serial.println();
}

// USB command "xfer": the lines of the last connection, the last transfer and the last disconnect
// (preferably one during a transfer) again, for when no serial monitor was open.
void SmokeTest_Service::print_transfer() {
    if (_x.interval) print_link();
    if (_x.used) {
        print_start();
        if (_x.running) Serial.println("XFER running");
        else print_end();
    }
    if (_lost.valid) print_lost(_lost);
    if (!_x.used && !_lost.valid) Serial.println("XFER no transfer since the start");
}

// ---- USB serial commands (see usb_control/USB_Control.cpp) ------------------------------------

// Answer: "DUMP <size>" line, the raw bytes of the file, "CRC <crc32 in hex>" line.
bool SmokeTest_Service::dump_to_usb(const char * path) {
    if (_job != JOB_NONE || smoke_action_audio_busy() || !sd_manager.begin()) return false;
    _file.close();
    if (!_file.open(sd_manager.sd, path, O_RDONLY)) return false;
    if (_file.isDir()) {
        _file.close();
        return false;
    }
    _pos = 0;
    _end = (uint32_t)_file.fileSize();
    _crc = 0;
    _job = JOB_DUMP;
    Serial.print("DUMP ");
    Serial.println(_end);
    return true;
}

void SmokeTest_Service::dump_step() {
    uint8_t buf[READ_CHUNK];
    const int n = _pos < _end ? _file.read(buf, sizeof(buf)) : 0;
    if (n > 0) {
        Serial.write(buf, n);
        _crc = crc32_update(_crc, buf, n);
        _pos += n;
        return;
    }
    _job = JOB_NONE;
    _file.close();
    if (_pos < _end) Serial.println("ERR read error");
    Serial.print("CRC ");
    Serial.println(_crc, HEX);
}

bool SmokeTest_Service::list_to_usb(const char * path) {
    if (_job != JOB_NONE || smoke_action_audio_busy() || !sd_manager.begin()) return false;
    ExFatFile dir, file;
    if (!dir.open(sd_manager.sd, path, O_RDONLY)) return false;
    while (file.openNext(&dir, O_RDONLY)) {
        char name[256];
        file.getName(name, sizeof(name));
        Serial.print(file.isDir() ? "D " : "F ");
        Serial.print((uint32_t)file.fileSize());
        Serial.print(' ');
        Serial.println(name);
        file.close();
    }
    dir.close();
    return true;
}

bool usb_action_dump(const char * path) { return smoke_test_service.dump_to_usb(path); }
void usb_action_xfer() { smoke_test_service.print_transfer(); }
bool usb_action_ls(const char * path) { return smoke_test_service.list_to_usb(path); }

bool usb_action_smoke(int rate, int amplitude) {
    return smoke_test_service.start_from_usb((uint32_t)rate, (uint8_t)constrain(amplitude, 0, 100));
}
