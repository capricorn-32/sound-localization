/**
 * Dual MAX4466 Microphone Reader - ESP32-S3
 * Uses ESP-IDF v5.x ADC Continuous (DMA) driver
 * 
 * Wiring:
 *   MIC 1 OUT --> GPIO1  (ADC1_CH0)
 *   MIC 2 OUT --> GPIO2  (ADC1_CH1)
 *   Both VCC  --> 3.3V
 *   Both GND  --> GND
 */

#include <Arduino.h>
#include "esp_adc/adc_continuous.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <math.h>

// ─── Pin / Channel Config ─────────────────────────────────────────────────────
#define MIC1_CHANNEL        ADC_CHANNEL_0       // GPIO1
#define MIC2_CHANNEL        ADC_CHANNEL_1       // GPIO2
#define ADC_UNIT            ADC_UNIT_1
#define ADC_ATTEN           ADC_ATTEN_DB_12     // Full 3.3V range (was DB_11 in old API)
#define ADC_BIT_WIDTH       ADC_BITWIDTH_12

// ─── Sampling Config ──────────────────────────────────────────────────────────
#define SAMPLE_RATE_HZ      16000
#define BUFFER_SIZE         512                 // Frames per read
// Each frame = 2 bytes (ADC_DIGI_OUTPUT_FORMAT_TYPE2 = 4 bytes per result)
#define ADC_POOL_SIZE       (BUFFER_SIZE * SOC_ADC_DIGI_RESULT_BYTES * 2)

// ─── Globals ──────────────────────────────────────────────────────────────────
static adc_continuous_handle_t  adc_handle = NULL;
static adc_cali_handle_t        cali_handle_mic1 = NULL;
static adc_cali_handle_t        cali_handle_mic2 = NULL;

static int16_t mic1_buffer[BUFFER_SIZE];
static int16_t mic2_buffer[BUFFER_SIZE];
static uint8_t raw_pool[ADC_POOL_SIZE];

// ─── ADC Continuous (DMA) Init ───────────────────────────────────────────────
void setupADC_Continuous() {
    // 1. Create handle
    adc_continuous_handle_cfg_t handle_cfg = {
        .max_store_buf_size = ADC_POOL_SIZE * 4,  // Internal DMA ring buffer
        .conv_frame_size    = ADC_POOL_SIZE,
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&handle_cfg, &adc_handle));

    // 2. Configure channels
    adc_continuous_config_t cont_cfg = {
        .pattern_num    = 2,                              // 2 channels
        .adc_pattern    = {},
        .sample_freq_hz = SAMPLE_RATE_HZ * 2,            // *2 because 2 channels share the clock
        .conv_mode      = ADC_CONV_SINGLE_UNIT_1,
        .format         = ADC_DIGI_OUTPUT_FORMAT_TYPE2,   // Gives channel ID + 12-bit value
    };

    adc_digi_pattern_config_t patterns[2] = {
        {
            .atten     = ADC_ATTEN,
            .channel   = MIC1_CHANNEL,
            .unit      = ADC_UNIT,
            .bit_width = ADC_BIT_WIDTH,
        },
        {
            .atten     = ADC_ATTEN,
            .channel   = MIC2_CHANNEL,
            .unit      = ADC_UNIT,
            .bit_width = ADC_BIT_WIDTH,
        },
    };
    cont_cfg.adc_pattern = patterns;

    ESP_ERROR_CHECK(adc_continuous_config(adc_handle, &cont_cfg));
    ESP_ERROR_CHECK(adc_continuous_start(adc_handle));

    Serial.println("[ADC] Continuous DMA mode started — 2 channels @ 16kHz each");
}

// ─── ADC Calibration Init ────────────────────────────────────────────────────
void setupCalibration() {
    // ESP32-S3 supports curve fitting calibration
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id  = ADC_UNIT,
        .chan     = MIC1_CHANNEL,
        .atten    = ADC_ATTEN,
        .bitwidth = ADC_BIT_WIDTH,
    };

    esp_err_t err = adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali_handle_mic1);
    if (err == ESP_OK) {
        Serial.println("[CAL] MIC1 curve-fitting calibration ready");
    } else {
        Serial.printf("[CAL] MIC1 calibration failed: %s\n", esp_err_to_name(err));
    }

    cali_cfg.chan = MIC2_CHANNEL;
    err = adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali_handle_mic2);
    if (err == ESP_OK) {
        Serial.println("[CAL] MIC2 curve-fitting calibration ready");
    } else {
        Serial.printf("[CAL] MIC2 calibration failed: %s\n", esp_err_to_name(err));
    }
}

// ─── Read & Demux Both Channels ──────────────────────────────────────────────
/**
 * ADC continuous mode interleaves samples from all configured channels.
 * We demux by reading the channel field in each result frame.
 * Returns total frames read.
 */
uint32_t readAndDemux() {
    uint32_t bytes_read = 0;
    uint32_t mic1_count = 0;
    uint32_t mic2_count = 0;

    esp_err_t err = adc_continuous_read(
        adc_handle,
        raw_pool,
        ADC_POOL_SIZE,
        &bytes_read,
        pdMS_TO_TICKS(100)
    );

    if (err != ESP_OK || bytes_read == 0) return 0;

    uint32_t frame_count = bytes_read / SOC_ADC_DIGI_RESULT_BYTES;

    for (uint32_t i = 0; i < frame_count; i++) {
        // TYPE2 output: use the provided struct to parse
        adc_digi_output_data_t *frame =
            (adc_digi_output_data_t *)&raw_pool[i * SOC_ADC_DIGI_RESULT_BYTES];

        uint8_t  ch  = frame->type2.channel;
        uint16_t val = frame->type2.data;         // 12-bit raw value

        // Re-center: MAX4466 biases output to VCC/2 → ADC ~2048 = silence
        int16_t centered = (int16_t)(val - 2048) * 16;

        if (ch == MIC1_CHANNEL && mic1_count < BUFFER_SIZE) {
            mic1_buffer[mic1_count++] = centered;
        } else if (ch == MIC2_CHANNEL && mic2_count < BUFFER_SIZE) {
            mic2_buffer[mic2_count++] = centered;
        }
    }

    return frame_count;
}

// ─── Signal Metrics ──────────────────────────────────────────────────────────
float computeRMS(int16_t* buf, size_t len) {
    if (len == 0) return 0.0f;
    double sum = 0.0;
    for (size_t i = 0; i < len; i++) sum += (double)buf[i] * buf[i];
    return sqrtf((float)(sum / len));
}

int16_t computePeak(int16_t* buf, size_t len) {
    int16_t peak = 0;
    for (size_t i = 0; i < len; i++) {
        int16_t a = abs(buf[i]);
        if (a > peak) peak = a;
    }
    return peak;
}

float toDBFS(float rms) {
    return (rms <= 0) ? -96.0f : 20.0f * log10f(rms / 32767.0f);
}

// ─── Setup ───────────────────────────────────────────────────────────────────
void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println("╔══════════════════════════════════════════╗");
    Serial.println("║  Dual MAX4466 — ESP32-S3 ADC Continuous  ║");
    Serial.println("║  ESP-IDF v5.x  |  DMA  |  16kHz x2      ║");
    Serial.println("╚══════════════════════════════════════════╝");

    setupCalibration();
    setupADC_Continuous();
}

// ─── Loop ────────────────────────────────────────────────────────────────────
void loop() {
    uint32_t frames = readAndDemux();

    if (frames > 0) {
        float rms1  = computeRMS(mic1_buffer, BUFFER_SIZE);
        float rms2  = computeRMS(mic2_buffer, BUFFER_SIZE);
        int16_t pk1 = computePeak(mic1_buffer, BUFFER_SIZE);
        int16_t pk2 = computePeak(mic2_buffer, BUFFER_SIZE);

        Serial.printf("MIC1 | RMS: %6.1f | Peak: %6d | dBFS: %5.1f\n",
                      rms1, pk1, toDBFS(rms1));
        Serial.printf("MIC2 | RMS: %6.1f | Peak: %6d | dBFS: %5.1f\n",
                      rms2, pk2, toDBFS(rms2));
        Serial.println("──────────────────────────────────────────");
    }

    delay(10);
}