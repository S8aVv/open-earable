#ifndef OPEN_EARABLE_USB_CONTROL_H
#define OPEN_EARABLE_USB_CONTROL_H

#include <Arduino.h>

/*
 * Control over the USB serial port, as an alternative to BLE, plus sample-accurate
 * synchronisation records for aligning the recordings of two devices.
 *
 * Commands (one per line, answered with "OK ..." or "ERR ..."):
 *   rec <rate> [gain]   start recording to the SD card (gain 0..80 = -20..+20 dB, default 40)
 *   play <file.wav>     play a WAV file from the SD card
 *   stoprec             stop recording
 *   stopplay            stop playback
 *   stop                stop both
 *   time <utc_ms>       set the clock used in recording file names
 *   sync on|off         print one synchronisation record per recorded block
 *   smoke [rate] [amplitude %]
 *                       loopback smoke test (default 50000 Hz); prints a SMOKE result line
 *   dump <path>         send a file: "DUMP <size>" line, raw bytes, "CRC <hex>" line (tools/earable_dump.py)
 *   ls [directory]      list files with their sizes
 *   xfer                diagnostics of the last BLE transfer ("XFER ..." lines)
 *   status              print the current state
 *
 * Synchronisation: the USB host sends a start-of-frame (SOF) packet every millisecond,
 * numbered with an 11 bit frame counter. Devices on the same hub see the same packets.
 * A hardware timer (16 MHz, derived from the same crystal as the audio clocks) latches
 * the arrival of each SOF and the start of each recorded block, so every record says
 * "block N of my file started at timer tick T; USB frame F arrived at tick S":
 *   Y <file_block> <t_block> <frame> <t_sof>
 * Matching frame numbers between two devices gives their sample offset and clock drift.
 */
class USB_Control {
public:
    void update();   // call from the main loop

    // --- called from the audio interrupts ---
    // Timer tick latched at the last "block boundary" hardware event (PDM STARTED / I2S RXPTRUPD).
    uint32_t block_event_ticks();
    // A block that will be written to the file has been completed; it started at t_start.
    void block_committed(uint32_t t_start);
    // A new recording starts: reset the block counter and route the block event to the timer.
    void recording_started(volatile uint32_t * block_event, int sample_rate, int block_samples);

    bool sync_enabled() const { return _sync; }

private:
    void handle_line(char * line);
    void sync_setup();
    void print_status();

    char _line[72];
    uint8_t _len = 0;
    bool _sync = false;
    bool _timer_ready = false;
};

extern USB_Control usb_control;

#endif // OPEN_EARABLE_USB_CONTROL_H
