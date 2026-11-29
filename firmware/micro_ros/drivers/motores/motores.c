#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include "motores.h"
#include "encoder.h"
#include "sdkconfig.h"

static const char *TAG = "motores";

typedef struct { ledc_channel_t ia, ib; float trim; float speed; int last_dir; } motor_t;

// {pin IA, pin IB} de cada motor
static const int pines[CANT_MOTORES][2] = {
    {MOTOR_A1, MOTOR_A2},
    {MOTOR_B1, MOTOR_B2},
    {MOTOR_C1, MOTOR_C2},
    {MOTOR_D1, MOTOR_D2},
};

// {IA, IB, trim} de cada motor
static motor_t motors[CANT_MOTORES] = {
    {LEDC_CHANNEL_0, LEDC_CHANNEL_1, 1.0f, 0.0f, 1},  // front-left
    {LEDC_CHANNEL_2, LEDC_CHANNEL_3, 1.0f, 0.0f, 1},  // rear-left
    {LEDC_CHANNEL_4, LEDC_CHANNEL_5, 1.0f, 0.0f, 1},  // front-right
    {LEDC_CHANNEL_6, LEDC_CHANNEL_7, 1.0f, 0.0f, 1},  // rear-right
};

static volatile uint32_t STATUS = MOTORES_LOCKED;   // arranca frenado hasta la primera orden

#define PWM_FREC_HZ CONFIG_PROMETEO_PWM_FREQ_HZ
#define PWM_RES_BIT CONFIG_PROMETEO_PWM_RES_BIT

static void _set_duty(ledc_channel_t canal, uint32_t valor)
{
    ledc_set_duty(LEDC_LOW_SPEED_MODE, canal, valor);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, canal); // Necesario para LOW_SPEED_MODE
}

int _direccion(int new_speed){
    if (new_speed > 0) return 1;
    if (new_speed < 0) return -1;
    return 0;
};

int _clamp(int new_speed){
    // Clamps
    if (new_speed >  MOTORES_PWM_MAX) new_speed =  MOTORES_PWM_MAX;
    if (new_speed < -MOTORES_PWM_MAX) new_speed = -MOTORES_PWM_MAX;
    return new_speed;
};

/*
 * @brief Devuelve el duty que quedo aplicado (0..1, sin signo).
 * Aplica el duty de manera progresiva.
 */
static int _quick_set(motor_t * mot_s, int new_speed)
{
    new_speed = (int)(new_speed * mot_s->trim);
    new_speed = _clamp(new_speed);
    // Set
    if (new_speed >= 0) {
        _set_duty(mot_s->ib, 0);
        _set_duty(mot_s->ia, new_speed);
    } else {
        _set_duty(mot_s->ia, 0);
        _set_duty(mot_s->ib, -new_speed);
    }
    mot_s->last_dir = _direccion(new_speed);
    mot_s->speed = new_speed;
    return new_speed;
}

static int _ramp(int current, int target) {
    int old = current;
    bool reversing = (target > 0 && current < 0) || (target < 0 && current > 0);
    bool slowing   = reversing || abs(target) < abs(current);
    int step = slowing ? DECEL_STEP : ACCEL_STEP;

    if (current == 0 && target != 0)                      // skip dead zone
        current = target > 0 ? MOTORES_MIN_PWM : -MOTORES_MIN_PWM;

    if (target > current) current = (current + step > target) ? target : current + step;
    else if (target < current) current = (current - step < target) ? target : current - step;

    // Never cross zero in one step: stop at 0 for one period first
    if ((old > 0 && current < 0) || (old < 0 && current > 0)) current = 0;

    // Slowing into the dead zone (to stop or reverse): go to 0 instead of humming
    if (abs(current) < MOTORES_MIN_PWM && (abs(target) < MOTORES_MIN_PWM || reversing)) current = 0;

    return current;
}

static int _ramp_set(motor_t * mot_s, int new_speed)
{
    int a = abs(new_speed);
    int pwm = (a == 0) ? 0
            : MOTORES_MIN_PWM + (int)((int64_t)a * (MOTORES_PWM_MAX - MOTORES_MIN_PWM) / MOTORES_PWM_MAX);
    new_speed = _ramp(mot_s->speed, new_speed < 0 ? -pwm : pwm);
    return _quick_set(mot_s, new_speed);
}

/*
 * @brief Funcion que configura los perifericos para
 * poder utilizar los motores.
 */
void motores_init(void)
{
    // Configurar timer del periferico
    ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = (ledc_timer_bit_t)PWM_RES_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREC_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    // Configurar canales del periferico
    for (int i = 0; i < CANT_MOTORES * 2; i++) {
        ledc_channel_config_t canal = {
            .gpio_num = pines[i / 2][i % 2],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = (ledc_channel_t)i,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0
        };
        ESP_ERROR_CHECK(ledc_channel_config(&canal));
    }
    // bloquear los motores
    motores_lock();
}

/*
 * @brief funcion que setea un duty en un motor particular
 */
void motores_ramp_step(motor_id_t m, float v)
{
    if (STATUS != MOTORES_OK) return;
    if (m < 0 || m >= CANT_MOTORES) return;
    if (!(v == v)) v = 0.0f;              // NaN -> parado
    if (v >  1.0f) v =  1.0f;
    if (v < -1.0f) v = -1.0f;
    _ramp_set(&(motors[m]), (int)(v * MOTORES_PWM_MAX));
    STATUS = MOTORES_OK;
}

/*
 * @brief funcion que setea un duty en un motor particular
 */
void motores_set_duty(motor_id_t m, float v)
{
    if (STATUS != MOTORES_OK) return;
    if (m < 0 || m >= CANT_MOTORES) return;
    if (!(v == v)) v = 0.0f;              // NaN -> parado
    if (v >  1.0f) v =  1.0f;
    if (v < -1.0f) v = -1.0f;
    _quick_set(&(motors[m]), (int)(v * MOTORES_PWM_MAX));
    STATUS = MOTORES_OK;
}

/*
 * @brief Funcion que intenta liberar motores bloqueados
 * por falla o falta de inrtrucciones
 */
uint32_t motores_unlock(void){
    uint32_t freed_falla = STATUS;
    STATUS = MOTORES_OK;
    return freed_falla;
}

void motores_lock(void)
{
    for (int m = 0; m < CANT_MOTORES; m++) {
        _quick_set(&(motors[m]), 0);
    }
    STATUS = MOTORES_LOCKED;
}

void motores_stall(motor_id_t m) {
    if (m < 0 || m > CANT_MOTORES) return;
    if (m == CANT_MOTORES) { // stall todos
        motores_lock();
        STATUS |= MOTORES_FALLA_STALL_TODOS;
    } else {
        _quick_set(&(motors[m]), 0);
        STATUS |= MOTORES_FALLA_STALL(m);
    }
}

uint32_t motores_get_status(void) { return STATUS; }

int motores_get_sentido(motor_id_t m)
{
    if ((int)m < 0 || m >= CANT_MOTORES) return 1;
    return motors[m].last_dir;   // ultimo sentido pedido: sigue valiendo con el motor frenado (la rueda gira por inercia)
}

float motores_get_duty(motor_id_t m)
{
    if ((int)m < 0 || m >= CANT_MOTORES) return 0.0f;
    return (float)motors[m].speed / (float)MOTORES_PWM_MAX;
}

// Duty REAL de cada pin (lo que lee el periferico LEDC): para tests, no depende de las variables del driver
void motores_get_pwm(motor_id_t m, uint32_t *ia, uint32_t *ib)
{
    if ((int)m < 0 || m >= CANT_MOTORES) { *ia = *ib = 0; return; }
    *ia = ledc_get_duty(LEDC_LOW_SPEED_MODE, motors[m].ia);
    *ib = ledc_get_duty(LEDC_LOW_SPEED_MODE, motors[m].ib);
}
