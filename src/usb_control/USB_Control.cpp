#include "USB_Control.h"

#include <nrf.h>

// The actions are implemented in TaskManager.cpp. This file deliberately does not include the
// recorder / player / BLE headers: they define per-file constant tables that cost about 1.3 KB
// of RAM for every source file that includes them, and this firmware has no RAM to spare.
bool usb_action_rec(int rate, int gain);
bool usb_action_play(const char * name);
void usb_action_stop(bool rec, bool play);
void usb_action_time(uint64_t utc_ms);
void usb_action_state(bool & rec, bool & play, int & rate);
// smoke_test/SmokeTest_Service.cpp
bool usb_action_smoke(int rate, int amplitude);
bool usb_action_dump(const char * path);
bool usb_action_ls(const char * path);
void usb_action_xfer();

namespace {
// Hardware used for synchronisation. TIMER4 and these PPI channels are not used elsewhere
// in this firmware; "status" prints the PPI enable mask so a clash would be visible.
NRF_TIMER_Type * const SYNC_TIMER = NRF_TIMER4;
const uint8_t PPI_CH_SOF = 7;     // USBD SOF            -> TIMER4 capture 0
const uint8_t PPI_CH_BLOCK = 8;   // audio block event   -> TIMER4 capture 1

struct SyncRecord {
    uint32_t block;    // index of the block inside the WAV file
    uint32_t t_block;  // timer tick at which the block started
    uint32_t t_sof;    // timer tick of the latest USB start-of-frame
    uint16_t frame;    // its 11 bit frame number
};

const uint8_t RING = 8;                  // must be a power of two
SyncRecord ring[RING];
volatile uint8_t ring_w = 0;
uint8_t ring_r = 0;
volatile uint32_t committed = 0;         // blocks committed in this recording
volatile uint32_t ring_lost = 0;

// The first block of every recording is discarded by WavRecorder (initial_drop = 1),
// so the block with file index 0 is the second committed one.
const uint32_t FILE_BLOCK_OFFSET = 1;
}

USB_Control usb_control;

void USB_Control::sync_setup() {
    if (_timer_ready) return;
    SYNC_TIMER->TASKS_STOP = 1;
    SYNC_TIMER->MODE = TIMER_MODE_MODE_Timer;
    SYNC_TIMER->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
    SYNC_TIMER->PRESCALER = 0;            // 16 MHz
    SYNC_TIMER->TASKS_CLEAR = 1;
    SYNC_TIMER->TASKS_START = 1;

    NRF_PPI->CH[PPI_CH_SOF].EEP = (uint32_t)&NRF_USBD->EVENTS_SOF;
    NRF_PPI->CH[PPI_CH_SOF].TEP = (uint32_t)&SYNC_TIMER->TASKS_CAPTURE[0];
    NRF_PPI->CHENSET = (1UL << PPI_CH_SOF);
    _timer_ready = true;
}

void USB_Control::recording_started(volatile uint32_t * block_event, int sample_rate, int block_samples) {
    committed = 0;
    ring_r = ring_w;
    ring_lost = 0;
    if (!_sync) return;
    sync_setup();
    NRF_PPI->CHENCLR = (1UL << PPI_CH_BLOCK);
    NRF_PPI->CH[PPI_CH_BLOCK].EEP = (uint32_t)block_event;
    NRF_PPI->CH[PPI_CH_BLOCK].TEP = (uint32_t)&SYNC_TIMER->TASKS_CAPTURE[1];
    NRF_PPI->CHENSET = (1UL << PPI_CH_BLOCK);

    Serial.print("SYNCINFO rate=");
    Serial.print(sample_rate);
    Serial.print(" block_samples=");
    Serial.print(block_samples);
    // 16 MHz timer ticks per sample as a fraction (both clocks come from the same crystal)
    Serial.print(" ticks_per_sample=16000000/");
    Serial.println(sample_rate);
}

uint32_t USB_Control::block_event_ticks() {
    return SYNC_TIMER->CC[1];
}

void USB_Control::block_committed(uint32_t t_start) {
    const uint32_t index = committed++;
    if (!_sync || index < FILE_BLOCK_OFFSET) return;

    // read a consistent (frame number, capture) pair: retry if a SOF arrived in between
    uint32_t f1, f2, t_sof;
    uint8_t tries = 0;
    do {
        f1 = NRF_USBD->FRAMECNTR;
        t_sof = SYNC_TIMER->CC[0];
        f2 = NRF_USBD->FRAMECNTR;
    } while (f1 != f2 && ++tries < 4);

    const uint8_t w = ring_w;
    if ((uint8_t)(w - ring_r) >= RING) { ring_lost++; return; }
    SyncRecord & r = ring[w & (RING - 1)];
    r.block = index - FILE_BLOCK_OFFSET;
    r.t_block = t_start;
    r.t_sof = t_sof;
    r.frame = (uint16_t)(f2 & 0x7FF);
    ring_w = w + 1;
}

void USB_Control::print_status() {
    bool rec, play;
    int rate;
    usb_action_state(rec, play, rate);
    Serial.print("STATUS rec=");
    Serial.print(rec);
    Serial.print(" rate=");
    Serial.print(rate);
    Serial.print(" play=");
    Serial.print(play);
    Serial.print(" sync=");
    Serial.print(_sync);
    Serial.print(" blocks=");
    Serial.print((uint32_t)committed);
    Serial.print(" sync_lost=");
    Serial.print((uint32_t)ring_lost);
    Serial.print(" frame=");
    Serial.print((uint32_t)(NRF_USBD->FRAMECNTR & 0x7FF));
    Serial.print(" t_sof=");
    Serial.print(_timer_ready ? SYNC_TIMER->CC[0] : 0);
    Serial.print(" ppi=0x");
    Serial.println((uint32_t)NRF_PPI->CHEN, HEX);
}

void USB_Control::handle_line(char * line) {
    // split into up to three space separated words (no strtok: it needs static state)
    char * word[3] = {NULL, NULL, NULL};
    uint8_t n = 0;
    for (char * p = line; *p && n < 3; ) {
        while (*p == ' ' || *p == '\t') p++;
        if (!*p) break;
        word[n++] = p;
        while (*p && *p != ' ' && *p != '\t') p++;
        if (*p) *p++ = 0;
    }
    char * cmd = word[0];
    if (!cmd) return;
    char * a1 = word[1];
    char * a2 = word[2];

    if (!strcmp(cmd, "rec")) {
        const long rate = a1 ? atoi(a1) : 0;
        const int gain = a2 ? constrain(atoi(a2), 0, 80) : 40;
        if (rate <= 0) { Serial.println("ERR usage: rec <rate> [gain 0..80]"); return; }
        const bool ok = usb_action_rec((int)rate, gain);
        bool rec, play;
        int actual;
        usb_action_state(rec, play, actual);
        Serial.print(ok ? "OK rec " : "ERR rec failed ");
        Serial.println(actual);
    } else if (!strcmp(cmd, "play")) {
        if (!a1) { Serial.println("ERR usage: play <file.wav>"); return; }
        Serial.println(usb_action_play(a1) ? "OK play" : "ERR play failed");
    } else if (!strcmp(cmd, "stoprec") || !strcmp(cmd, "stopplay") || !strcmp(cmd, "stop")) {
        usb_action_stop(strcmp(cmd, "stopplay") != 0, strcmp(cmd, "stoprec") != 0);
        Serial.println("OK stopped");
    } else if (!strcmp(cmd, "time")) {
        if (!a1) { Serial.println("ERR usage: time <utc_ms>"); return; }
        uint64_t utc = 0;
        for (const char * p = a1; *p >= '0' && *p <= '9'; p++) utc = utc * 10 + (uint64_t)(*p - '0');
        usb_action_time(utc);
        Serial.println("OK time");
    } else if (!strcmp(cmd, "sync")) {
        _sync = a1 && !strcmp(a1, "on");
        if (_sync) sync_setup();
        Serial.println(_sync ? "OK sync on" : "OK sync off");
    } else if (!strcmp(cmd, "smoke")) {
        Serial.println(usb_action_smoke(a1 ? atoi(a1) : 0, a2 ? atoi(a2) : 0) ? "OK smoke test started" : "ERR smoke test refused (busy, no SD card or bad rate)");
    } else if (!strcmp(cmd, "dump")) {
        if (!a1 || !usb_action_dump(a1)) Serial.println("ERR dump: busy or no such file");
    } else if (!strcmp(cmd, "ls")) {
        Serial.println(usb_action_ls(a1 ? a1 : "/") ? "OK ls" : "ERR ls: busy or no such directory");
    } else if (!strcmp(cmd, "xfer")) {
        usb_action_xfer();
    } else if (!strcmp(cmd, "status")) {
        print_status();
    } else {
        Serial.println("ERR unknown command (rec, play, stoprec, stopplay, stop, time, sync, smoke, dump, ls, xfer, status)");
    }
}

void USB_Control::update() {
    // commands
    while (Serial.available() > 0) {
        const char ch = (char)Serial.read();
        if (ch == '\n' || ch == '\r') {
            if (_len) {
                _line[_len] = 0;
                _len = 0;
                handle_line(_line);
            }
        } else if (_len < sizeof(_line) - 1) {
            _line[_len++] = ch;
        }
    }

    // synchronisation records collected by the audio interrupts
    uint8_t printed = 0;
    while (ring_r != ring_w && printed < 8) {
        const SyncRecord r = ring[ring_r & (RING - 1)];
        ring_r++;
        printed++;
        Serial.print("Y ");
        Serial.print(r.block);
        Serial.print(' ');
        Serial.print(r.t_block);
        Serial.print(' ');
        Serial.print(r.frame);
        Serial.print(' ');
        Serial.println(r.t_sof);
    }
}
