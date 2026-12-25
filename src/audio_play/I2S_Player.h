#ifndef OPEN_EARABLE_I2S_PLAYER_H
#define OPEN_EARABLE_I2S_PLAYER_H

#include <Arduino.h>

#include "Earable_Pins.h"
#include "Equalizer.h"

#ifndef analogPinToPinName
#include <pinDefinitions.h>
#endif

#include <nrf_i2s.h>
#include "utils/CircularBlockBuffer.h"
#include "utils/BufferedInputStream.h"
#include "OutputDevice.h"

#define NC 0xFFFFFFFF   //Not connected
#define WORD_SIZE 4     // 1 word = 4 bytes

struct clock_ratio {
    nrf_i2s_mck_t nrf_i2s_mck;
    nrf_i2s_ratio_t nrf_i2s_ratio;
};

class I2S_Player : public OutputDevice {
public:
    I2S_Player(bool use_eq = false);
    ~I2S_Player();

    Equalizer * eq;

    void setBlockBufferSizes(int blockSize, int blockCount);

    void start() override;
    void stop() override;

    void reset_buffer();

    bool begin() override;
    void end() override;

    bool available() override;
    void clear_buffer();

    int setSampleRate(int _sampleRate) override;
    int getSampleRate() override;

    CircularBlockBuffer * get_buffer();

    bool is_running();

    void i2s_interrupt();

    // Print pending underrun messages; call from the main loop only.
    void report_underruns();
    void report_capture_drops();

    // EXPERIMENTAL 100 kHz duplex mode: the microphone is captured through I2S (see I2S_Player.cpp)
    bool capture_begin(BufferedStream * mic_stream);
    bool capture_start();
    void capture_end();
    void capture_set_gain(int pdm_gain);

private:
    int _sckPin = EPIN_BCLK;    //23  P0_16
    int _lrckPin = EPIN_LRCLK;  //13  P0_13
    int _sdoutPin = EPIN_DIN;   //32  P1_0

    bool _available = false;         // End of playback, buffer is empty
    bool _running = false;    // Request end, will play rest of buffer

    bool consume() override;

    bool duplex_engine_start();
    void duplex_engine_stop();
    void duplex_interrupt();
    void duplex_interrupt_body();
    void duplex_fill_tx(uint32_t * buf);
    void duplex_process_rx(const uint32_t * buf, uint32_t t_start);

    bool use_eq = false;

    //int sample_rate = 44100;
    //clock_ratio clock = {NRF_I2S_MCK_32MDIV23, NRF_I2S_RATIO_32X};
    int sample_rate = 62500;
    clock_ratio clock = {NRF_I2S_MCK_32MDIV8, NRF_I2S_RATIO_64X};
};

extern I2S_Player i2s_player;


#endif //OPEN_EARABLE_I2S_PLAYER_H
