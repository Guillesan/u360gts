#include <Arduino.h>
#include <Wire.h>
#include <ESP_I2S.h>
#include <math.h>
#include "audio_ui.h"

#define AUDIO_I2S_MCLK  13
#define AUDIO_I2S_BCLK  12
#define AUDIO_I2S_WS    10
#define AUDIO_I2S_DOUT  9
#define AUDIO_PA_EN     11
#define ES8311_ADDR     0x18
#define SAMPLE_RATE     16000

static I2SClass i2s;
static QueueHandle_t audioQueue = nullptr;
static bool audioReady = false;

static void es8311_write_reg(uint8_t reg, uint8_t val)
{
    Wire.beginTransmission(ES8311_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

static bool es8311_init_codec(void)
{
    // Probe ES8311 on I2C_NUM_0 (GPIO 7/8)
    Wire.beginTransmission(ES8311_ADDR);
    if (Wire.endTransmission() != 0) {
        return false;
    }

    // Soft reset and power-up sequence for 16kHz / MCLK = 256 * Fs (4.096 MHz)
    es8311_write_reg(0x00, 0x1F);
    delay(10);
    es8311_write_reg(0x00, 0x80); // Power on, slave mode
    es8311_write_reg(0x01, 0x3F); // Enable all clocks, MCLK from pin
    es8311_write_reg(0x02, 0x00); // MCLK pre-div = 1
    es8311_write_reg(0x03, 0x10);
    es8311_write_reg(0x04, 0x10); // DAC OSR
    es8311_write_reg(0x05, 0x00);
    es8311_write_reg(0x06, 0x03); // BCLK div
    es8311_write_reg(0x07, 0x00);
    es8311_write_reg(0x08, 0xFF); // LRCK div
    es8311_write_reg(0x09, 0x0C); // SDP in: 16-bit I2S
    es8311_write_reg(0x0A, 0x0C); // SDP out: 16-bit I2S
    es8311_write_reg(0x0D, 0x01); // Power up analog
    es8311_write_reg(0x0E, 0x02);
    es8311_write_reg(0x12, 0x00); // Enable DAC
    es8311_write_reg(0x13, 0x10); // Enable output to HP/SPK
    es8311_write_reg(0x14, 0x1F); // Max analog output driver gain
    es8311_write_reg(0x31, 0x00); // Unmute DAC
    es8311_write_reg(0x32, 0xD2); // Higher DAC volume (+9.5 dB over 0xBF)
    es8311_write_reg(0x37, 0x08); // DAC ramp/EQ bypass
    return true;
}

static void play_tone(float freqHz, uint16_t durationMs, float peakAmp)
{
    const int totalSamples = (SAMPLE_RATE * durationMs) / 1000;
    const int chunkSamples = 128;
    int16_t buf[chunkSamples * 2]; // Stereo 16-bit

    int idx = 0;
    const int attackSamples = (SAMPLE_RATE * 5) / 1000; // 5ms soft attack

    while (idx < totalSamples) {
        int count = totalSamples - idx;
        if (count > chunkSamples) count = chunkSamples;

        for (int i = 0; i < count; i++) {
            int n = idx + i;
            float t = (float)n / (float)SAMPLE_RATE;
            float env = 1.0f;
            if (n < attackSamples) {
                env = 0.5f * (1.0f - cosf(3.1415926f * (float)n / (float)attackSamples));
            } else {
                float progress = (float)(n - attackSamples) / (float)(totalSamples - attackSamples);
                env = expf(-3.8f * progress);
            }
            float s = sinf(2.0f * 3.1415926f * freqHz * t) * env * peakAmp;
            int16_t sample = (int16_t)(s * 32767.0f);
            buf[i * 2] = sample;
            buf[i * 2 + 1] = sample;
        }
        i2s.write((const uint8_t *)buf, (size_t)(count * 4));
        idx += count;
    }

    // Small silence tail to flush DMA cleanly
    memset(buf, 0, sizeof(buf));
    i2s.write((const uint8_t *)buf, 256);
}

static void audio_task(void *arg)
{
    (void)arg;
    uint8_t snd = 0;
    while (true) {
        if (xQueueReceive(audioQueue, &snd, portMAX_DELAY) == pdTRUE) {
            if (!audioReady) continue;
            if (snd == 1) {
                // Clear, pleasant marimba-like tap (784 Hz G5, 65ms)
                play_tone(784.0f, 65, 0.80f);
            } else if (snd == 2) {
                // Two-note confirmation chime (E5 -> A5)
                play_tone(659.25f, 75, 0.85f);
                play_tone(880.0f, 110, 0.85f);
            }
        }
    }
}

void audio_ui_init(void)
{
    pinMode(AUDIO_PA_EN, OUTPUT);
    digitalWrite(AUDIO_PA_EN, HIGH); // Enable NS4150 amplifier

    i2s.setPins(AUDIO_I2S_BCLK, AUDIO_I2S_WS, AUDIO_I2S_DOUT, -1, AUDIO_I2S_MCLK);
    if (!i2s.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO)) {
        Serial.println("[audio] I2S begin failed");
        return;
    }

    if (!es8311_init_codec()) {
        Serial.println("[audio] ES8311 not detected on 0x18");
        return;
    }

    audioQueue = xQueueCreate(4, sizeof(uint8_t));
    if (audioQueue) {
        xTaskCreate(audio_task, "audio_ui", 3072, NULL, 2, NULL);
        audioReady = true;
        Serial.println("[audio] ES8311 + NS4150 ready");
    }
}

void audio_play_tap(void)
{
    if (!audioReady || !audioQueue) return;
    uint8_t snd = 1;
    xQueueSend(audioQueue, &snd, 0);
}

void audio_play_confirm(void)
{
    if (!audioReady || !audioQueue) return;
    uint8_t snd = 2;
    xQueueSend(audioQueue, &snd, 0);
}
