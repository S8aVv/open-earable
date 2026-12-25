#include "I2S_Player.h"
#include "Arduino.h"
#include "Audio_Player.h"
#include "audio_pdm/pdm_fir_tables.h"
#include "usb_control/USB_Control.h"

void i2s_irq_handler(void);

// ---------------------------------------------------------------------------------------------
// EXPERIMENTAL 100 kHz duplex mode
//
// The nRF52840 PDM peripheral can only decimate by 64 or 80, so 100 kHz would need a 6.4 MHz
// microphone clock (the SPH0641LU4H-1 allows 4.8 MHz at most). Instead the I2S peripheral runs
// with MCK = SCK = 3.2 MHz and LRCK = 100 kHz:
//   * SCK/LRCK/SDOUT drive the speaker amplifier as usual (100 kHz is inside its 83.8-100.8 kHz range),
//   * MCK is routed to the microphone clock pin (3.2 MHz = ultrasonic mode),
//   * SDIN is routed to the microphone data pin, so every 32 bit stereo frame holds 32 raw PDM bits,
//   * the PDM bits are decimated by 32 in software (sinc^4 lookup-table filter) -> 100 kHz PCM.
// Playback and recording share one clock, so both are exactly 100000 Hz.
// ---------------------------------------------------------------------------------------------
namespace {
const int DUPLEX_RATE = 100000;
const int DUPLEX_WORDS = 256;                  // frames per I2S transfer (2.56 ms)
const int DUPLEX_TX_PARTS = 8;                 // 8 x 256 samples = one 4096 byte player block
const int DUPLEX_RX_PARTS = 12;                // 12 x 256 samples = one 6144 byte microphone block
volatile int32_t duplex_gain_q8 = 256;         // microphone gain, 256 = 0 dB (filter sum +-2^20 -> +-2^15)
volatile uint32_t duplex_isr_us = 0;           // time spent in the duplex interrupt (diagnostics)
unsigned long duplex_report_ms = 0;

// Fallback buffer used when audio stream temporarily underruns.
// 4096 bytes / WORD_SIZE(4) = 1024 words.
uint32_t I2S_SILENCE_BLOCK[audio_b_size / WORD_SIZE] = {0};

// The firmware has almost no free RAM (about 75 KB of heap is needed at start-up), so the duplex
// mode must not add static buffers. It borrows the silence block, which normal playback does not
// use while duplex mode is active, and clears it again when duplex mode stops.
uint32_t * const duplex_tx[2] = {I2S_SILENCE_BLOCK, I2S_SILENCE_BLOCK + DUPLEX_WORDS};                       // stereo frames
uint32_t * const duplex_rx[2] = {I2S_SILENCE_BLOCK + 2 * DUPLEX_WORDS, I2S_SILENCE_BLOCK + 3 * DUPLEX_WORDS}; // raw PDM bits

volatile bool duplex_running = false;          // I2S engine active in duplex configuration
volatile bool duplex_playing = false;          // feed TX from the player stream (else silence)
volatile bool duplex_capturing = false;        // decimate RX into the microphone stream
BufferedStream * duplex_mic_stream = NULL;

uint8_t  tx_cur = 0;                           // TX buffer handed to the peripheral last
uint8_t  tx_part = 0;                          // which 256-sample part of the player block is next
bool     tx_has_block = false;
int16_t *tx_block = NULL;

uint8_t  rx_latched = 0;                       // RX buffer the running transfer writes into
bool     rx_first = true;
uint8_t  rx_part = 0;                          // which 256-sample part of the microphone block is next
bool     rx_writable = false;
uint32_t pdm_hist[3] = {0, 0, 0};              // previous 96 PDM bits
int32_t  comp_x1 = 0, comp_x2 = 0;             // droop compensation state
uint32_t rx_t_prev = 0;                        // timer tick at which the transfer before the current one started
uint32_t rx_t_block = 0;                       // timer tick at which the block being assembled started
volatile unsigned long duplex_rx_dropped = 0;  // microphone blocks dropped because the buffer was full
unsigned long duplex_rx_dropped_reported = 0;
}

namespace {
// Incremented in the I2S interrupt, reported from the main loop (never print from an ISR:
// with a serial monitor attached, Serial blocks inside the interrupt and the firmware hangs).
volatile unsigned long g_i2s_underrun_count = 0;
unsigned long g_i2s_underrun_reported = 0;
}

I2S_Player::I2S_Player(bool use_eq) {
    this->use_eq = use_eq;

    eq = new Equalizer();
    stream = new BufferedInputStream();
}

I2S_Player::~I2S_Player() {
    delete eq;
    delete stream;
}

void I2S_Player::setBlockBufferSizes(int blockSize, int blockCount) {
    stream->buffer.setSizes(blockSize, blockCount);
}

/**
 * TODO: check at and of FILE
*/
bool I2S_Player::consume() {
    stream->consume(true);
    return stream->available();
}

bool I2S_Player::begin() {
    if (_available) return true;
    if (!sample_rate) return false;

    if (sample_rate == DUPLEX_RATE) {
        // the engine itself is started on demand in start() / capture_start()
        _available = true;
        return true;
    }
    if (duplex_running) {
        Serial.println("Error: I2S is busy recording at 100 kHz; only 100 kHz playback is possible now.");
        return false;
    }

    //initializing i2s pins
    nrf_i2s_pins_set(NRF_I2S,
                     digitalPinToPinName(_sckPin),
                     digitalPinToPinName(_lrckPin),
                     NC,
                     digitalPinToPinName(_sdoutPin),
                     NC);

    //if (!play_mode_file) mode = &const_freq;


    /* I2S MASTER CONFIGURATION */
    bool _i2s_config_status = nrf_i2s_configure(NRF_I2S,                            //I2S instance
                                          NRF_I2S_MODE_MASTER,                //I2S configured as master
                                          NRF_I2S_FORMAT_I2S,                 //I2S frame format
                                          NRF_I2S_ALIGN_LEFT,                 //Alignment of sample within a frame
                                          NRF_I2S_SWIDTH_16BIT,               //Sample width
                                          NRF_I2S_CHANNELS_LEFT,            //Enabled channels
                                          clock.nrf_i2s_mck,                //Master clock generator setup
                                          clock.nrf_i2s_ratio                  //MCK/LRCK ratio
    );

    //setting up the I2S transfer
    nrf_i2s_transfer_set(NRF_I2S, stream->buffer.getBlockSize()/WORD_SIZE, NULL, (uint32_t const *)stream->buffer.getReadPointer());

    if (use_eq) eq->update((int16_t *)stream->buffer.getReadPointer(), stream->buffer.getBlockSize() / sizeof(int16_t));

    //enable i2s peripheral
    nrf_i2s_enable(NRF_I2S);

    //enable i2s tx event interrupt
    nrf_i2s_int_enable(NRF_I2S, NRF_I2S_INT_TXPTRUPD_MASK);

    //assigning i2s_irq_handler as i2s interrupt handler
    __NVIC_SetVector(I2S_IRQn, (uint32_t)i2s_irq_handler);

    //setting I2S interrupt priority
    NRFX_IRQ_PRIORITY_SET(I2S_IRQn, NRFX_I2S_CONFIG_IRQ_PRIORITY);

    //enabling I2S interrupt in NVIC
    NRFX_IRQ_ENABLE(I2S_IRQn);

    _available = _i2s_config_status;

    return _available;
}

void I2S_Player::end() {
    if (sample_rate == DUPLEX_RATE && (_available || duplex_running)) {
        duplex_playing = false;
        _running = false;
        _available = false;
        if (!duplex_capturing) duplex_engine_stop();
        stream->buffer.clear();
        return;
    }
    NRFX_IRQ_DISABLE(I2S_IRQn);
    nrf_i2s_int_disable(NRF_I2S, NRF_I2S_INT_TXPTRUPD_MASK);
    nrf_i2s_disable(NRF_I2S);

    _running = false;
    _available = false;

    stream->buffer.clear();
}

void I2S_Player::start() {
    if (!_available || _running) return;
    g_i2s_underrun_count = 0;
    g_i2s_underrun_reported = 0;
    if (sample_rate == DUPLEX_RATE) {
        tx_part = 0;
        tx_has_block = false;
        if (!duplex_engine_start()) return;
        duplex_playing = true;
        _running = true;
        return;
    }
    nrf_i2s_tx_buffer_set(NRF_I2S, (uint32_t const *)stream->buffer.getReadPointer());
    if (use_eq) {
        static bool once = true;
        if (once) {
            Serial.println("I2S_Player start (EQ on)");
            Serial.flush();
            once = false;
        }
        eq->update((int16_t *)stream->buffer.getReadPointer(), stream->buffer.getBlockSize() / sizeof(int16_t));
    }

    nrf_i2s_task_trigger(NRF_I2S, NRF_I2S_TASK_START);
    _running = true;
}

void I2S_Player::stop() {
    if (!_available || !_running) return;
    if (sample_rate == DUPLEX_RATE) {
        duplex_playing = false;
        _running = false;
        if (!duplex_capturing) duplex_engine_stop();
        return;
    }
    nrf_i2s_task_trigger(NRF_I2S, NRF_I2S_TASK_STOP);
    _running = false;
}

bool I2S_Player::available() {
    return _available;
}

bool I2S_Player::duplex_engine_start() {
    if (duplex_running) return true;
    if (_available && sample_rate != DUPLEX_RATE) {
        Serial.println("Error: I2S is busy playing at another sample rate; 100 kHz recording needs 100 kHz playback.");
        return false;
    }

    pinMode(EPIN_PDMCLK, OUTPUT);
    digitalWrite(EPIN_PDMCLK, LOW);
    pinMode(EPIN_PDMDIN, INPUT);

    nrf_i2s_pins_set(NRF_I2S,
                     digitalPinToPinName(_sckPin),
                     digitalPinToPinName(_lrckPin),
                     digitalPinToPinName(EPIN_PDMCLK),   // MCK -> microphone clock (3.2 MHz)
                     digitalPinToPinName(_sdoutPin),
                     digitalPinToPinName(EPIN_PDMDIN));  // SDIN <- microphone PDM data

    bool ok = nrf_i2s_configure(NRF_I2S,
                                NRF_I2S_MODE_MASTER,
                                NRF_I2S_FORMAT_I2S,
                                NRF_I2S_ALIGN_LEFT,
                                NRF_I2S_SWIDTH_16BIT,
                                NRF_I2S_CHANNELS_STEREO,
                                NRF_I2S_MCK_32MDIV10,    // 3.2 MHz
                                NRF_I2S_RATIO_32X);      // LRCK = 100 kHz, SCK = 3.2 MHz
    if (!ok) return false;

    memset(I2S_SILENCE_BLOCK, 0, sizeof(I2S_SILENCE_BLOCK));
    tx_cur = 0;
    rx_latched = 0;
    rx_first = true;

    nrf_i2s_transfer_set(NRF_I2S, DUPLEX_WORDS, duplex_rx[0], duplex_tx[0]);
    nrf_i2s_enable(NRF_I2S);

    nrf_i2s_event_clear(NRF_I2S, NRF_I2S_EVENT_TXPTRUPD);
    nrf_i2s_event_clear(NRF_I2S, NRF_I2S_EVENT_RXPTRUPD);
    nrf_i2s_int_enable(NRF_I2S, NRF_I2S_INT_TXPTRUPD_MASK | NRF_I2S_INT_RXPTRUPD_MASK);
    __NVIC_SetVector(I2S_IRQn, (uint32_t)i2s_irq_handler);
    NRFX_IRQ_PRIORITY_SET(I2S_IRQn, NRFX_I2S_CONFIG_IRQ_PRIORITY);
    NRFX_IRQ_ENABLE(I2S_IRQn);

    duplex_running = true;
    nrf_i2s_task_trigger(NRF_I2S, NRF_I2S_TASK_START);
    return true;
}

void I2S_Player::duplex_engine_stop() {
    if (!duplex_running) return;
    nrf_i2s_task_trigger(NRF_I2S, NRF_I2S_TASK_STOP);
    nrf_i2s_int_disable(NRF_I2S, NRF_I2S_INT_TXPTRUPD_MASK | NRF_I2S_INT_RXPTRUPD_MASK);
    NRFX_IRQ_DISABLE(I2S_IRQn);
    nrf_i2s_disable(NRF_I2S);
    duplex_running = false;
    pinMode(EPIN_PDMCLK, INPUT);
    memset(I2S_SILENCE_BLOCK, 0, sizeof(I2S_SILENCE_BLOCK));   // give the silence block back
}

bool I2S_Player::capture_begin(BufferedStream * mic_stream) {
    if (_available && sample_rate != DUPLEX_RATE) {
        Serial.println("Error: I2S is busy playing at another sample rate; 100 kHz recording needs 100 kHz playback.");
        return false;
    }
    duplex_mic_stream = mic_stream;
    return mic_stream != NULL;
}

bool I2S_Player::capture_start() {
    if (!duplex_mic_stream) return false;
    duplex_capturing = false;
    rx_part = 0;
    rx_writable = false;
    pdm_hist[0] = pdm_hist[1] = pdm_hist[2] = 0;
    comp_x1 = comp_x2 = 0;
    duplex_rx_dropped = 0;
    duplex_rx_dropped_reported = 0;
    usb_control.recording_started(&NRF_I2S->EVENTS_RXPTRUPD, DUPLEX_RATE, DUPLEX_WORDS * DUPLEX_RX_PARTS);
    if (!duplex_engine_start()) return false;
    duplex_capturing = true;
    return true;
}

// gain in the units of the PDM peripheral: 0x28 = 0 dB, 0.5 dB per step, 0x00..0x50 = -20..+20 dB
void I2S_Player::capture_set_gain(int pdm_gain) {
    const float db = (constrain(pdm_gain, 0x00, 0x50) - 0x28) * 0.5f;
    duplex_gain_q8 = (int32_t)(256.0f * powf(10.0f, db / 20.0f) + 0.5f);
}

void I2S_Player::capture_end() {
    duplex_capturing = false;
    if (!duplex_playing) duplex_engine_stop();
}

// Fill one stereo TX buffer (256 frames) from the mono player stream, or with silence.
__attribute__((optimize("O3"))) void I2S_Player::duplex_fill_tx(uint32_t * buf) {
    bool finished = false;

    if (duplex_playing) {
        if (tx_part == 0) {
            if (stream->remaining() > 0) {
                tx_block = (int16_t *)stream->buffer.getReadPointer();
                tx_has_block = true;
            } else if (stream->available()) {
                tx_has_block = false;      // temporary starvation: 2.56 ms of silence
                g_i2s_underrun_count++;
            } else {
                tx_has_block = false;      // stream closed and drained: playback complete
                finished = true;
            }
        }
        if (tx_has_block) {
            const int16_t * s = tx_block + tx_part * DUPLEX_WORDS;
            // The equalizer is skipped at 100 kHz: together with the PDM decimation it takes more
            // than half of the CPU inside this interrupt and the SD card can no longer keep up.
            // Its coefficients are also not designed for 100 kHz. Only its broadband gain
            // (0.095 * 0.8 = 0.076, here 39/512) is applied so the level stays comparable.
            for (int i = 0; i < DUPLEX_WORDS; i++) {
                const uint32_t v = (uint16_t)(int16_t)(use_eq ? ((int32_t)s[i] * 39) >> 9 : s[i]);
                buf[i] = v | (v << 16);
            }
            if (++tx_part == DUPLEX_TX_PARTS) {
                tx_part = 0;
                tx_has_block = false;
                stream->buffer.incrementReadPointer(1, false);
            }
        } else {
            memset(buf, 0, DUPLEX_WORDS * sizeof(uint32_t));
        }
    } else {
        memset(buf, 0, DUPLEX_WORDS * sizeof(uint32_t));
    }

    if (finished) {
        duplex_playing = false;
        _running = false;
        audio_player.completed();
        if (!duplex_capturing) duplex_engine_stop();
    }
}

// Decimate one RX buffer (256 frames x 32 PDM bits) into 256 PCM samples.
__attribute__((optimize("O3"))) void I2S_Player::duplex_process_rx(const uint32_t * buf, uint32_t t_start) {
    if (!duplex_capturing || !duplex_mic_stream) return;

    CircularBlockBuffer & mic = duplex_mic_stream->buffer;
    if (rx_part == 0) {
        rx_writable = mic.available_write() > 0;
        rx_t_block = t_start;
    }

    uint32_t h0 = pdm_hist[0], h1 = pdm_hist[1], h2 = pdm_hist[2];
    int32_t x1 = comp_x1, x2 = comp_x2;
    const int32_t gain = duplex_gain_q8;
    int16_t * dst = rx_writable ? ((int16_t *)mic.getWritePointer()) + rx_part * DUPLEX_WORDS : NULL;

    for (int i = 0; i < DUPLEX_WORDS; i++) {
        // memory layout: left sample in bits 15..0, right in 31..16; left is clocked in first, MSB first
        const uint32_t w = buf[i];
        const uint32_t h3 = (w << 16) | (w >> 16);

        int32_t acc = PDM_FIR_TABLE[0][h0 >> 24]  + PDM_FIR_TABLE[1][(h0 >> 16) & 0xFF]
                    + PDM_FIR_TABLE[2][(h0 >> 8) & 0xFF]  + PDM_FIR_TABLE[3][h0 & 0xFF]
                    + PDM_FIR_TABLE[4][h1 >> 24]  + PDM_FIR_TABLE[5][(h1 >> 16) & 0xFF]
                    + PDM_FIR_TABLE[6][(h1 >> 8) & 0xFF]  + PDM_FIR_TABLE[7][h1 & 0xFF]
                    + PDM_FIR_TABLE[8][h2 >> 24]  + PDM_FIR_TABLE[9][(h2 >> 16) & 0xFF]
                    + PDM_FIR_TABLE[10][(h2 >> 8) & 0xFF] + PDM_FIR_TABLE[11][h2 & 0xFF]
                    + PDM_FIR_TABLE[12][h3 >> 24] + PDM_FIR_TABLE[13][(h3 >> 16) & 0xFF]
                    + PDM_FIR_TABLE[14][(h3 >> 8) & 0xFF] + PDM_FIR_TABLE[15][h3 & 0xFF];
        h0 = h1; h1 = h2; h2 = h3;

        const int32_t x0 = (int32_t)(((int64_t)acc * gain) >> 13);   // >>5 for unity, >>8 for the Q8 gain
        // 3 tap droop compensation for the sinc^4 response: (-x0 + 6*x1 - x2) / 4
        int32_t y = (6 * x1 - x0 - x2) >> 2;
        x2 = x1; x1 = x0;

        // No DC removal on purpose: the response is flat down to 0 Hz so that infrasound is
        // kept. The microphone's own DC offset therefore stays in the recording.

        if (dst) dst[i] = (int16_t)constrain(y, -32768, 32767);
    }

    pdm_hist[0] = h0; pdm_hist[1] = h1; pdm_hist[2] = h2;
    comp_x1 = x1; comp_x2 = x2;

    if (++rx_part == DUPLEX_RX_PARTS) {
        rx_part = 0;
        if (rx_writable) {
            mic.incrementWritePointer(1, false);
            usb_control.block_committed(rx_t_block);
        } else {
            duplex_rx_dropped++;
        }
    }
}

void I2S_Player::duplex_interrupt() {
    const uint32_t t_start = micros();
    duplex_interrupt_body();
    duplex_isr_us += micros() - t_start;
}

void I2S_Player::duplex_interrupt_body() {
    if (nrf_i2s_event_check(NRF_I2S, NRF_I2S_EVENT_TXPTRUPD)) {
        nrf_i2s_event_clear(NRF_I2S, NRF_I2S_EVENT_TXPTRUPD);
        const uint8_t n = tx_cur ^ 1;
        duplex_fill_tx(duplex_tx[n]);
        if (duplex_running) {
            nrf_i2s_tx_buffer_set(NRF_I2S, duplex_tx[n]);
            tx_cur = n;
        }
    }
    if (duplex_running && nrf_i2s_event_check(NRF_I2S, NRF_I2S_EVENT_RXPTRUPD)) {
        nrf_i2s_event_clear(NRF_I2S, NRF_I2S_EVENT_RXPTRUPD);
        const uint32_t t_now = usb_control.block_event_ticks();   // start of the transfer beginning now
        if (rx_first) {
            // the first transfer (into buffer 0) has just started
            rx_first = false;
            rx_latched = 0;
            nrf_i2s_rx_buffer_set(NRF_I2S, duplex_rx[1]);
        } else {
            const uint8_t done = rx_latched;          // completed buffer, also the one to reuse next
            rx_latched = done ^ 1;
            nrf_i2s_rx_buffer_set(NRF_I2S, duplex_rx[done]);
            duplex_process_rx(duplex_rx[done], rx_t_prev);   // it started at the previous event
        }
        rx_t_prev = t_now;
    }
}

void I2S_Player::i2s_interrupt() {
    if (duplex_running) {
        duplex_interrupt();
        return;
    }
    //Checking TXPTRUPD event
    if (nrf_i2s_event_check(NRF_I2S, NRF_I2S_EVENT_TXPTRUPD)) {
        //clear TXPTRUPD event
        nrf_i2s_event_clear(NRF_I2S, NRF_I2S_EVENT_TXPTRUPD);

        bool stream_available = consume();

        if (stream->remaining() > 0) {
            nrf_i2s_tx_buffer_set(NRF_I2S, (uint32_t const *)stream->buffer.getReadPointer());
            if (use_eq) eq->update((int16_t *)stream->buffer.getReadPointer(), stream->buffer.getBlockSize() / sizeof(int16_t));
        } else if (stream_available) {
            // Temporary starvation / non-contiguous state:
            // output one block of silence to avoid random clicks/pops.
            nrf_i2s_tx_buffer_set(NRF_I2S, (uint32_t const *)I2S_SILENCE_BLOCK);
            g_i2s_underrun_count++;
        } else if (!stream_available) {
            stop();
            audio_player.completed();
        }
    }
}

void I2S_Player::report_underruns() {
    const unsigned long count = g_i2s_underrun_count;
    if (count == g_i2s_underrun_reported) return;
    if (duplex_running) {
        // duplex mode counts 2.56 ms slots; report_capture_drops() prints a summary once per second
        return;
    }
    // same cadence as before: the first underrun, then every 20th
    if (g_i2s_underrun_reported == 0 || count / 20 != g_i2s_underrun_reported / 20) {
        Serial.print("I2S underrun (silence injected), count = ");
        Serial.println(count);
    }
    g_i2s_underrun_reported = count;
}

// 100 kHz duplex mode: one status line per second while it runs (main loop only).
void I2S_Player::report_capture_drops() {
    if (!duplex_running) return;
    const unsigned long now = millis();
    if (now - duplex_report_ms < 1000) return;
    const unsigned long dt = now - duplex_report_ms;
    duplex_report_ms = now;

    noInterrupts();
    const uint32_t isr_us = duplex_isr_us;
    duplex_isr_us = 0;
    interrupts();

    const unsigned long under = g_i2s_underrun_count;
    const unsigned long drops = duplex_rx_dropped;
    if (dt > 5000) return;   // first call after a pause: the interval is not meaningful
    Serial.print("100k duplex: isr load ");
    Serial.print(isr_us / (dt * 10));
    Serial.print("%, play underruns +");
    Serial.print(under - g_i2s_underrun_reported);
    Serial.print(", mic blocks dropped +");
    Serial.print(drops - duplex_rx_dropped_reported);
    Serial.print(", mic buffer ");
    Serial.print(duplex_mic_stream ? duplex_mic_stream->buffer.available_read() : -1);
    Serial.print("/8, play buffer ");
    Serial.print(stream->buffer.available_read());
    Serial.println("/8");
    g_i2s_underrun_reported = under;
    duplex_rx_dropped_reported = drops;
}

CircularBlockBuffer *I2S_Player::get_buffer() {
    return &(stream->buffer);
}

void I2S_Player::reset_buffer() {
    // reset the buffer
    stream->buffer.reset();
    eq->reset();
}

void i2s_irq_handler(void) {
    i2s_player.i2s_interrupt();
}

bool I2S_Player::is_running() {
    return _running;
}

int I2S_Player::setSampleRate(int _sampleRate) {
    sample_rate = _sampleRate;
    switch (_sampleRate)
    {
    case 16000: case (int)1e6/63:
        clock = {NRF_I2S_MCK_32MDIV63, NRF_I2S_RATIO_32X};
        break;
    case 32000: case (int)1e6/31:
        clock = {NRF_I2S_MCK_32MDIV31, NRF_I2S_RATIO_32X};
        break;
    case 41667:
        clock = {NRF_I2S_MCK_32MDIV3, NRF_I2S_RATIO_256X};
        break;
    case 44100: case (int)1e6/23:
        clock = {NRF_I2S_MCK_32MDIV23, NRF_I2S_RATIO_32X};
        //clock = {NRF_I2S_MCK_32MDIV15, NRF_I2S_RATIO_48X};
        break;
    case 48000:
        clock = {NRF_I2S_MCK_32MDIV21, NRF_I2S_RATIO_32X};
        break;
    case 50000:
        clock = {NRF_I2S_MCK_32MDIV10, NRF_I2S_RATIO_64X};
        break;
    case (int)1e6/18: //55555
        //clock = {NRF_I2S_MCK_32MDIV10, NRF_I2S_RATIO_64X};
        clock = {NRF_I2S_MCK_32MDIV6, NRF_I2S_RATIO_96X};
        break;
    case 62500:
        // 32 MHz / 8 / 64 = 62500 Hz. The speaker amplifier (MAX98357A) stays silent at this
        // rate with every clock setting (32MDIV16 x 32, 32MDIV8 x 64, 32MDIV4 x 128).
        // Its datasheet only specifies LRCLK ranges 7.6-8.4, 15.2-16.8, 30.4-50.4 and
        // 83.8-100.8 kHz, so 62.5 kHz is outside what the amplifier supports.
        // 50000 Hz is the highest playback rate that is in range and matches a microphone rate.
        clock = {NRF_I2S_MCK_32MDIV8, NRF_I2S_RATIO_64X};
        break;
    case (int)1e6/15: // 66666
        clock = {NRF_I2S_MCK_32MDIV15, NRF_I2S_RATIO_32X};
        break;
    case 100000:
        // 32 MHz / 10 / 32 = 100000 Hz, inside the MAX98357A range 83.8-100.8 kHz.
        // Runs in the duplex mode described at the top of this file.
        clock = {NRF_I2S_MCK_32MDIV10, NRF_I2S_RATIO_32X};
        break;
    case (int)1e6/12: // 83333
        clock = {NRF_I2S_MCK_32MDIV3, NRF_I2S_RATIO_128X};
        break;

    default:
        Serial.print("Error: Unsupported I2S sampling rate: ");
        Serial.println(_sampleRate);
        sample_rate = 0;
        break;
    }

    return sample_rate;
}

int I2S_Player::getSampleRate() {
    return sample_rate;
}

I2S_Player i2s_player(true);
// I2S_Player i2s_player(false);