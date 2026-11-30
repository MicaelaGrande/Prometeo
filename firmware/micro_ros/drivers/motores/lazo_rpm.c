#include "lazo_rpm.h"
#include <math.h>
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "pid.h"
#include "encoder.h"
#include "sdkconfig.h"

#define LAZO_KP        (CONFIG_PROMETEO_LAZO_KP_E4  / 10000.0f)
#define LAZO_KI        (CONFIG_PROMETEO_LAZO_KI_E4  / 10000.0f)
#define LAZO_KD        (CONFIG_PROMETEO_LAZO_KD_E4  / 10000.0f)
#define LAZO_KFF       (CONFIG_PROMETEO_LAZO_KFF_E4 / 10000.0f)
#define LAZO_DUTY_MAX  (CONFIG_PROMETEO_LAZO_DUTY_MAX_PCT / 100.0f)
#define LAZO_D_TAU_S   (CONFIG_PROMETEO_LAZO_D_TAU_MS / 1000.0f)

// Fraccion de duty por debajo de la cual el motor no arranca (la misma que saltaba la rampa)
#define ZONA_MUERTA    ((float)MOTORES_MIN_PWM / (float)MOTORES_PWM_MAX)
#define PERIODO_S      ((float)ENC_VENTANA_MIN_MS / 1000.0f)

// Encoder de la rueda que mueve cada motor (A delantero izq, B trasero izq, C delantero der, D trasero der)
// Con PROMETEO_LAZO_SOLO_ENC_TRASEROS cada lado usa su encoder trasero para las dos ruedas: en el piso
// las ruedas de un lado giran juntas (skid-steer) y los encoders delanteros cuentan de mas con carga.
#ifdef CONFIG_PROMETEO_LAZO_SOLO_ENC_TRASEROS
static const encoder_id_t ENCODER_DE[CANT_MOTORES] = {
    [MOTOR_A] = ENC_TRAS_IZQ, [MOTOR_B] = ENC_TRAS_IZQ,
    [MOTOR_C] = ENC_TRAS_DER, [MOTOR_D] = ENC_TRAS_DER,
};
#else
static const encoder_id_t ENCODER_DE[CANT_MOTORES] = {
    [MOTOR_A] = ENC_DEL_IZQ, [MOTOR_B] = ENC_TRAS_IZQ,
    [MOTOR_C] = ENC_DEL_DER, [MOTOR_D] = ENC_TRAS_DER,
};
#endif

// Todo lo de abajo se protege con 'mtx'. La tarea lo toma durante el paso COMPLETO (encoders, PID y
// motores_set_duty): cuando lazo_rpm_parar() vuelve, la tarea ya no escribe los motores.
static SemaphoreHandle_t mtx;
static TaskHandle_t tarea;

static pid_ctrl_t pid[CANT_MOTORES];
static float obj[CANT_MOTORES];          // rpm pedida, con signo
static float salida[CANT_MOTORES];       // duty aplicado (con signo, con zona muerta)
static int   signo_prev[CANT_MOTORES];   // sentido del objetivo en el paso anterior (0 = sin objetivo)
static int   sentido_giro[CANT_MOTORES]; // sentido del ultimo duty != 0 (no se borra al parar: la rueda sigue por inercia)
static float med[CANT_MOTORES];
static float med_raw[CANT_MOTORES];
static float quieta_ms[CANT_MOTORES];
static float freno_ms[CANT_MOTORES];     // > 0: frenando antes de invertir el sentido
static int   alarma = -1;
static bool  proteccion = true;
static bool  activo = false;

#define LOCK()   xSemaphoreTake(mtx, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(mtx)

static float limitar(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// Salida del PID (0..1) -> duty del motor, saltando la zona muerta. 0 sigue siendo 0.
static float con_zona_muerta(float out) { return out > 0.0f ? ZONA_MUERTA + out * (1.0f - ZONA_MUERTA) : 0.0f; }

static void limpiar(int m)
{
    pid_reset(&pid[m]);
    salida[m] = 0.0f;
    signo_prev[m] = 0;
    quieta_ms[m] = 0.0f;
    freno_ms[m] = 0.0f;
}

// Un paso del PID de UN motor. Llamar con mtx tomado.
static void paso(int m, float dt)
{
    // El encoder se lee SIEMPRE (tambien sin objetivo): asi su ventana no queda vieja y la telemetria
    // muestra la rpm real aunque la rueda este parada o girando por inercia.
    med[m] = encoder_get_rpm(ENCODER_DE[m]);
    med_raw[m] = encoder_get_rpm_raw(ENCODER_DE[m]);   // misma ventana: no vuelve a leer el PCNT
    if (obj[m] == 0.0f) {                       // sin objetivo: parado y PID limpio
        limpiar(m);
        return;
    }
    const int signo = obj[m] > 0 ? 1 : -1;
    if (signo != signo_prev[m]) {               // arranque o cambio de sentido: sin historia
        limpiar(m);
        signo_prev[m] = signo;
        // La rueda gira (o giraba) para el otro lado: sin rampa, invertir de golpe es un pico de
        // corriente en el L9110S. Se frena primero.
        if (sentido_giro[m] == -signo) freno_ms[m] = LAZO_RPM_FRENO_MAX_MS;
    }
    if (freno_ms[m] > 0.0f) {
        freno_ms[m] -= dt * 1000.0f;
        if (med_raw[m] >= LAZO_RPM_QUIETO && freno_ms[m] > 0.0f) {
            salida[m] = 0.0f;
            return;
        }
        freno_ms[m] = 0.0f;
        pid_reset(&pid[m]);                     // la derivada no debe ver la caida de rpm del freno
    }

    // El encoder mide solo magnitud: el PID trabaja con |objetivo| y |rpm|; el signo se aplica a la salida
    salida[m] = signo * con_zona_muerta(pid_step(&pid[m], fabsf(obj[m]), med[m], dt));
    if (salida[m] != 0.0f) sentido_giro[m] = signo;

    if (med[m] < LAZO_RPM_QUIETO) quieta_ms[m] += dt * 1000.0f;
    else                          quieta_ms[m] = 0.0f;
    if (proteccion && alarma < 0 && quieta_ms[m] >= CONFIG_PROMETEO_LAZO_TRABADA_MS) alarma = m;
}

static void lazo_task(void *arg)
{
    (void)arg;
    TickType_t t_ultimo = xTaskGetTickCount();
    TickType_t periodo = pdMS_TO_TICKS(ENC_VENTANA_MIN_MS);
    if (periodo == 0) periodo = 1;
    int64_t t_prev_us = 0;                      // 0 = primer paso despues de activar

    for (;;) {
        vTaskDelayUntil(&t_ultimo, periodo);
        const int64_t ahora = esp_timer_get_time();
        LOCK();
        if (!activo) {
            t_prev_us = 0;
            UNLOCK();
            continue;
        }
        const float dt = t_prev_us == 0 ? PERIODO_S : (float)(ahora - t_prev_us) / 1.0e6f;
        t_prev_us = ahora;

        if (alarma < 0) {
            for (int m = 0; m < CANT_MOTORES; m++) paso(m, dt);
        }
        if (alarma >= 0) {                      // al salir de la alarma el primer paso arranca limpio
            for (int m = 0; m < CANT_MOTORES; m++) limpiar(m);
            t_prev_us = 0;
        }
        for (int m = 0; m < CANT_MOTORES; m++) motores_set_duty((motor_id_t)m, salida[m]);
        UNLOCK();
    }
}

void lazo_rpm_init(void)
{
    if (mtx == NULL) {
        mtx = xSemaphoreCreateMutex();
        configASSERT(mtx != NULL);
    }
    LOCK();
    for (int m = 0; m < CANT_MOTORES; m++) {
        pid_init(&pid[m], LAZO_KP, LAZO_KI, LAZO_KD, LAZO_KFF, 0.0f, LAZO_DUTY_MAX, LAZO_D_TAU_S);
        limpiar(m);
        obj[m] = med[m] = med_raw[m] = 0.0f;
        sentido_giro[m] = 0;
    }
    alarma = -1;
    proteccion = true;
    activo = false;
    UNLOCK();
    if (tarea == NULL) {
        BaseType_t ok = xTaskCreate(lazo_task, "lazo_rpm", CONFIG_PROMETEO_LAZO_TASK_STACK, NULL,
                                    CONFIG_PROMETEO_LAZO_TASK_PRIO, &tarea);
        configASSERT(ok == pdPASS);
    }
}

void lazo_rpm_set_obj(int motor, float rpm)
{
    if (!isfinite(rpm)) rpm = 0.0f;
    rpm = limitar(rpm, -LAZO_RPM_MAX, LAZO_RPM_MAX);
    LOCK();
    for (int m = 0; m < CANT_MOTORES; m++) {
        if (motor != -1 && motor != m) continue;
        if (fabsf(rpm) >= LAZO_RPM_MIN_OBJ) alarma = -1;   // un movimiento nuevo borra la alarma anterior
        obj[m] = fabsf(rpm) >= LAZO_RPM_MIN_OBJ ? rpm : 0.0f;
    }
    activo = true;
    UNLOCK();
}

float lazo_rpm_get_obj(motor_id_t m)
{
    if ((int)m < 0 || m >= CANT_MOTORES) return 0.0f;
    LOCK();
    const float o = obj[m];
    UNLOCK();
    return o;
}

void lazo_rpm_set_gains(int motor, float kp, float ki, float kd, float kff)
{
    if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd) || !isfinite(kff)) return;
    if (kp < 0 || ki < 0 || kd < 0 || kff < 0) return;
    LOCK();
    for (int m = 0; m < CANT_MOTORES; m++) {
        if (motor == -1 || motor == m) pid_set_gains(&pid[m], kp, ki, kd, kff);
    }
    UNLOCK();
}

void lazo_rpm_get_gains(motor_id_t m, float *kp, float *ki, float *kd, float *kff)
{
    if ((int)m < 0 || m >= CANT_MOTORES) { *kp = *ki = *kd = *kff = 0.0f; return; }
    LOCK();
    *kp = pid[m].kp; *ki = pid[m].ki; *kd = pid[m].kd; *kff = pid[m].kff;
    UNLOCK();
}

void lazo_rpm_parar(void)
{
    LOCK();
    const bool estaba = activo;
    for (int m = 0; m < CANT_MOTORES; m++) {
        obj[m] = 0.0f;
        med[m] = med_raw[m] = 0.0f;   // si no, al reactivar se publica la medida vieja hasta el primer paso
        limpiar(m);
        if (estaba) motores_set_duty((motor_id_t)m, 0.0f);   // inactivo la tarea ya no los toca: dejarlos en 0
    }
    alarma = -1;
    activo = false;
    UNLOCK();
}

bool lazo_rpm_activo(void)
{
    LOCK();
    const bool a = activo;
    UNLOCK();
    return a;
}

void lazo_rpm_info(motor_id_t m, lazo_rpm_info_t *o)
{
    if ((int)m < 0 || m >= CANT_MOTORES) { *o = (lazo_rpm_info_t){0}; return; }
    LOCK();
    o->obj = obj[m];
    o->med = med[m];
    o->med_raw = med_raw[m];
    o->out = salida[m];
    o->p = pid[m].p; o->i = pid[m].i; o->d = pid[m].d; o->ff = pid[m].ff;
    UNLOCK();
}

void lazo_rpm_proteccion(bool activa)
{
    LOCK();
    proteccion = activa;
    if (!activa) { for (int m = 0; m < CANT_MOTORES; m++) quieta_ms[m] = 0.0f; }
    UNLOCK();
}

bool lazo_rpm_proteccion_activa(void)
{
    LOCK();
    const bool p = proteccion;
    UNLOCK();
    return p;
}

int lazo_rpm_alarma(void)
{
    LOCK();
    const int a = alarma;
    UNLOCK();
    return a;
}
