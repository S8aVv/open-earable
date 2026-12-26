#ifndef OPEN_EARABLE_SMOKE_TEST_SERVICE_H
#define OPEN_EARABLE_SMOKE_TEST_SERVICE_H

#include "ArduinoBLE.h"
#include "utils/SDManager.h"

#include <stdint.h>

// Phase of the test chirp (20 -> 28 -> 38 -> 50 Hz, see docs/smoke-test-protocol.md) at a sample of a
// chirp of `length` samples, as a fraction of a turn: 2^32 = one turn. Used by the playback and the
// analysis, so both follow the same law.
uint32_t smoke_chirp_phase(uint32_t sample, uint32_t length, uint32_t rate);

/*
 * Pre-exam smoke test over BLE: speaker + microphone loopback, SD card write/read back check,
 * and transfer of the test recording. Protocol: docs/smoke-test-protocol.md
 *
 * The BLE write handler only queues commands. Everything else runs in update(), which must be
 * called from the main loop and never blocks for long (the audio pipeline runs in the same loop).
 */
class SmokeTest_Service {
public:
    void begin();
    void update();

    // Loopback test with the default settings, result printed to Serial (USB command "smoke").
    bool start_from_usb(uint32_t rate, uint8_t amplitude);

    // USB commands "dump" and "ls": send a file as raw bytes, print the content of a directory.
    bool dump_to_usb(const char * path);
    bool list_to_usb(const char * path);

    // USB command "xfer": diagnostics of the last BLE transfer.
    void print_transfer();

private:
    enum Job : uint8_t { JOB_NONE, JOB_SILENCE, JOB_TONE, JOB_DRAIN, JOB_CHECK, JOB_CRC, JOB_READ, JOB_DUMP };

    // Running sums over one part of the recording.
    struct Window {
        uint32_t from, to;      // sample indices in the file, [from, to)
        uint32_t n;
        int64_t sum;
        int64_t sum_sq;
        double re, im;          // correlation with the tone
        double cos_sum, sin_sum; // correlation of a constant, used to remove the DC offset
        uint16_t peak;
    };

    // Chirp mode: a part of the recording, cut into segments of equal length. The result is the
    // median of the segment amplitudes, so a short noise does not count. The sections do not overlap, so one set of running sums is enough.
    enum { SEC_SILENT, SEC_LOW, SEC_MID, SEC_HIGH, SECTIONS };
    static const uint8_t MAX_SEGMENTS = 10;
    struct Section {
        uint32_t from, seg_len;     // samples in the file
        uint8_t segments, done;
        float amp[MAX_SEGMENTS];    // ascending
    };

    // A lost connection, times in ms before it was lost.
    struct Lost {
        uint32_t pos, packets, since_start, since_sent, since_done;
        uint8_t reason, pending;        // HCI reason code, packets in flight
        bool valid, active;             // active: during a transfer
    };

    static const uint8_t CMD_MAX = 13;
    static const uint8_t QUEUE = 4;

    static void on_control(BLEDevice central, BLECharacteristic characteristic);
    static void on_connect(BLEDevice central);
    static void on_disconnect(BLEDevice central);

    void handle_command(const uint8_t * cmd, uint8_t len);
    uint8_t start_loopback(uint32_t rate, uint32_t tone, uint32_t silence_ms, uint32_t tone_ms, uint8_t gain, uint8_t amplitude, bool usb);
    void update_loopback();
    void stop_loopback(uint8_t state, uint8_t error);
    uint8_t check_begin();
    bool check_step();
    void check_finish();
    void accumulate(Window & w, const int16_t * data, uint32_t count, uint32_t index);
    void set_section(Section & sec, uint32_t from_ms, uint32_t to_ms);
    static uint16_t median(const Section & sec);
    void accumulate_chirp(const int16_t * data, uint32_t count, uint32_t index);

    uint8_t open_file();
    void crc_step();
    void read_begin();
    void read_step();
    void dump_step();
    void read_done(uint8_t reason);
    void cancel_transfer();
    void print_link();
    void print_start();
    void print_end();
    void record_lost();
    void print_lost(const Lost & lost);

    bool loopback_active() const { return _job >= JOB_SILENCE && _job <= JOB_CHECK; }

    void send_status(const uint8_t * msg, uint8_t len);
    void send_state(uint8_t state, uint8_t error = 0);
    void send_error(uint8_t opcode, uint8_t error);

    BLEService * _service{};
    BLECharacteristic * _controlC{};
    BLECharacteristic * _statusC{};
    BLECharacteristic * _dataC{};

    // command queue, filled by the BLE write handler
    uint8_t _queue[QUEUE][CMD_MAX];
    uint8_t _queue_len[QUEUE];
    uint8_t _queue_w = 0;
    uint8_t _queue_r = 0;
    uint8_t _rejected_op = 0;       // opcode that did not fit into the queue
    bool _connected = false;        // set by the BLE event handlers, cleared in update()
    bool _disconnected = false;

    Job _job = JOB_NONE;
    bool _usb = false;

    // file being checked or transferred
    ExFatFile _file;

    // loopback test
    uint32_t _rate = 0;
    uint32_t _tone = 0;             // Hz, 0 = chirp
    uint16_t _silence_ms = 0;
    uint16_t _tone_ms = 0;
    uint8_t _amplitude = 0;
    bool _header_ok = false;
    bool _nonzero = false;
    uint32_t _t_rec = 0;            // millis() when the recording / the tone started
    uint32_t _t_tone = 0;
    uint32_t _t_drain = 0;
    uint32_t _data_bytes = 0;       // from the WAV header
    uint32_t _data_end = 0;         // file position where the readable data ends
    Window _silent;
    Window _loud;
    Section _sec[SECTIONS];
    struct { int64_t sum; float re, im, cos_sum, sin_sum; } _seg;   // the segment being read

    // transfer
    uint8_t _payload = 0;
    uint32_t _crc = 0;
    uint32_t _pos = 0;
    uint32_t _end = 0;

    // diagnostics of the last transfer, times in millis()
    struct {
        uint32_t offset, end;           // first and next file position
        uint32_t start_ms, end_ms, sent_ms, done_ms, print_ms, lost_ms;
        uint32_t max_wait;              // longest time without a completed packet
        uint32_t packets;
        uint16_t mtu;
        uint16_t interval, latency, timeout;   // when the connection was made (1.25 ms, events, 10 ms)
        uint8_t pending, peak, reason;
        uint8_t hci_reason, lost_pending;
        int8_t rssi;
        bool used, running, late;
    } _x{};
    Lost _lost{};
};

extern SmokeTest_Service smoke_test_service;

#endif // OPEN_EARABLE_SMOKE_TEST_SERVICE_H
