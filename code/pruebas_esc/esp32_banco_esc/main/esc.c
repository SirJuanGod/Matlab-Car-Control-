#include "esc.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "ESC";

#define ESC_MODE        LEDC_LOW_SPEED_MODE
#define ESC_TIMER       LEDC_TIMER_1       // el mismo timer que usaba el ventilador en el carro
#define ESC_CHANNEL     LEDC_CHANNEL_0
#define ESC_RES         LEDC_TIMER_16_BIT  // a 50 Hz: 20 ms / 65536 = 0.3 us por paso
#define ESC_MAX_COUNT   65535.0f
#define ESC_PERIOD_US   (1e6f / (float)ESC_FREQ_HZ)

_Static_assert(ESC_US_MAX < 1e6f / ESC_FREQ_HZ, "ESC_US_MAX no cabe en el periodo: baja ESC_FREQ_HZ");
_Static_assert(ESC_LIMITE_PCT > 0.0f && ESC_LIMITE_PCT <= 100.0f, "ESC_LIMITE_PCT fuera de (0, 100]");

static int64_t s_t_init_us = -1;   // -1: sin inicializar
static float s_us = ESC_US_MIN;
static float s_percent = 0.0f;

void esc_write_us(float us) {
    if (s_t_init_us < 0) return;
    if (us < ESC_US_MIN) us = ESC_US_MIN;
    if (us > ESC_US_MAX) us = ESC_US_MAX;
    s_us = us;
    s_percent = (us - ESC_US_MIN) / (ESC_US_MAX - ESC_US_MIN) * 100.0f;
    uint32_t duty = (uint32_t)(us / ESC_PERIOD_US * ESC_MAX_COUNT + 0.5f);
    ledc_set_duty(ESC_MODE, ESC_CHANNEL, duty);
    ledc_update_duty(ESC_MODE, ESC_CHANNEL);
}

esp_err_t esc_init(void) {
    ledc_timer_config_t timer = {
        .speed_mode = ESC_MODE,
        .duty_resolution = ESC_RES,
        .timer_num = ESC_TIMER,
        .freq_hz = ESC_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) return err;

    ledc_channel_config_t ch = {
        .gpio_num = ESC_PIN,
        .speed_mode = ESC_MODE,
        .channel = ESC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = ESC_TIMER,
        // Arranca ya con el pulso minimo: ni un solo periodo sin senal o con un pulso alto
        .duty = (uint32_t)(ESC_US_MIN / ESC_PERIOD_US * ESC_MAX_COUNT + 0.5f),
        .hpoint = 0,
    };
    err = ledc_channel_config(&ch);
    if (err != ESP_OK) return err;

    s_t_init_us = esp_timer_get_time();
    esc_write_us(ESC_US_MIN);
    ESP_LOGI(TAG, "ESC en GPIO%d: %d Hz, %.0f-%.0f us, limite %.0f %%. Armando %d ms...",
             ESC_PIN, ESC_FREQ_HZ, ESC_US_MIN, ESC_US_MAX, ESC_LIMITE_PCT, ESC_ARM_MS);
    return ESP_OK;
}

bool esc_armado(void) {
    return s_t_init_us >= 0 && (esp_timer_get_time() - s_t_init_us) >= (int64_t)ESC_ARM_MS * 1000;
}

void esc_set_percent(float percent) {
    if (!esc_armado() || !(percent > 0.0f)) {   // !(>0) tambien atrapa NaN
        esc_stop();
        return;
    }
    if (percent > ESC_LIMITE_PCT) percent = ESC_LIMITE_PCT;
    esc_write_us(ESC_US_MIN + percent / 100.0f * (ESC_US_MAX - ESC_US_MIN));
}

void esc_stop(void) {
    esc_write_us(ESC_US_MIN);
}

float esc_get_percent(void) { return s_percent; }
float esc_get_us(void) { return s_us; }
