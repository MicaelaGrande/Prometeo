#include "servo_camara.h"

#include "driver/ledc.h"
#include "esp_log.h"

static const char *TAG = "SERVO_CAMARA";

#define SERVO_GPIO      14
#define SERVO_TIMER     LEDC_TIMER_1
#define SERVO_CANAL     LEDC_CHANNEL_1
#define SERVO_MODO      LEDC_LOW_SPEED_MODE
#define SERVO_RES       LEDC_TIMER_14_BIT
#define SERVO_FREQ_HZ   50
#define SERVO_US_MIN    500     // pulso a 0 grados (igual que el MG90S del micro-ROS)
#define SERVO_US_MAX    2400    // pulso a 180 grados
#define SERVO_HOME      90

static volatile int s_grados = SERVO_HOME;
static bool s_listo = false;

static uint32_t grados_a_duty(int grados)
{
    uint32_t us = SERVO_US_MIN + (uint32_t)grados * (SERVO_US_MAX - SERVO_US_MIN) / 180;
    // periodo de 20000 us = 2^14 cuentas
    return (us * (1u << 14) + 10000) / 20000;
}

esp_err_t servo_camara_init(void)
{
    if (s_listo) {
        return ESP_OK;
    }

    ledc_timer_config_t timer = {
        .speed_mode = SERVO_MODO,
        .duty_resolution = SERVO_RES,
        .timer_num = SERVO_TIMER,
        .freq_hz = SERVO_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Timer LEDC: %s", esp_err_to_name(err));
        return err;
    }

    ledc_channel_config_t canal = {
        .gpio_num = SERVO_GPIO,
        .speed_mode = SERVO_MODO,
        .channel = SERVO_CANAL,
        .timer_sel = SERVO_TIMER,
        .duty = grados_a_duty(SERVO_HOME),   // arranca en home: sin salto
        .hpoint = 0,
    };
    err = ledc_channel_config(&canal);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Canal LEDC: %s", esp_err_to_name(err));
        return err;
    }

    s_listo = true;
    ESP_LOGI(TAG, "Servo en GPIO%d, inicio en %d grados", SERVO_GPIO, SERVO_HOME);
    return ESP_OK;
}

esp_err_t servo_camara_set(int grados)
{
    if (!s_listo) {
        return ESP_ERR_INVALID_STATE;
    }
    if (grados < 0) grados = 0;
    if (grados > 180) grados = 180;

    esp_err_t err = ledc_set_duty(SERVO_MODO, SERVO_CANAL, grados_a_duty(grados));
    if (err == ESP_OK) {
        err = ledc_update_duty(SERVO_MODO, SERVO_CANAL);
    }
    if (err == ESP_OK) {
        s_grados = grados;
    }
    return err;
}

int servo_camara_get(void)
{
    return s_grados;
}
