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
#define LAZO_KP_W      (CONFIG_PROMETEO_LAZO_KP_W_E4 / 10000.0f)
#define LAZO_KI_W      (CONFIG_PROMETEO_LAZO_KI_W_E4 / 10000.0f)
#define LAZO_RAMPA     ((float)CONFIG_PROMETEO_LAZO_RAMPA_RPM_S)   // rpm/s, 0 = sin rampa
#define LAZO_W_MAX     0.25f    // tope de la correccion de sincronia (diferencia de salida entre lados)

// Salida minima con la rueda quieta (patada de arranque), en unidades de salida del PID (= M01 del selftest).
// Es donde ARRANCA la patada: mientras la rueda siga quieta sube LAZO_PATADA_SUBE por segundo (en el piso hace
// falta mucho mas que en el aire) y cuando se mueve baja a la misma velocidad, para que el PID tome el control
// sin un escalon hacia abajo que la vuelva a frenar.
#define LAZO_PATADA_SUBE (CONFIG_PROMETEO_LAZO_ARRANQUE_SUBE_PCT_S / 100.0f)   // salida/s, 0 = patada fija
static const float ARRANQUE[CANT_MOTORES] = {
    [MOTOR_A] = CONFIG_PROMETEO_LAZO_ARRANQUE_A_PCT / 100.0f, [MOTOR_B] = CONFIG_PROMETEO_LAZO_ARRANQUE_B_PCT / 100.0f,
    [MOTOR_C] = CONFIG_PROMETEO_LAZO_ARRANQUE_C_PCT / 100.0f, [MOTOR_D] = CONFIG_PROMETEO_LAZO_ARRANQUE_D_PCT / 100.0f,
};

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

static pid_ctrl_t pid[CANT_MOTORES];     // modo por rueda
static pid_ctrl_t pid_v;                 // modo por lado: velocidad media de los dos lados
static pid_ctrl_t pid_w;                 // modo por lado: sincronia (diferencia de rpm entre lados). Con IMU: giro
static float obj[CANT_MOTORES];          // rpm pedida, con signo
static float rampa[CANT_MOTORES];        // |objetivo| con la rampa aplicada (lo que persigue el PID, sin corr)
static float sp[CANT_MOTORES];           // setpoint del paso actual (rampa * corr); 0 = motor sin manejar
static float u_w = 0.0f;                 // ultima salida de sincronia (telemetria)
static bool  por_lado = false;           // el ultimo paso uso el modo por lado (telemetria)
static float salida[CANT_MOTORES];       // duty aplicado (con signo, con zona muerta)
static int   signo_prev[CANT_MOTORES];   // sentido del objetivo en el paso anterior (0 = sin objetivo)
static int   sentido_giro[CANT_MOTORES]; // sentido del ultimo duty != 0 (no se borra al parar: la rueda sigue por inercia)
static float med[CANT_MOTORES];
static float med_raw[CANT_MOTORES];
static float quieta_ms[CANT_MOTORES];
static float freno_ms[CANT_MOTORES];     // > 0: frenando antes de invertir el sentido
static float patada[CANT_MOTORES];       // salida minima actual de la patada de arranque (0 = sin patada)
static float corr_pct[2];               // correccion de rpm por lado: [0] izquierdo, [1] derecho
static int   alarma = -1;
static bool  proteccion = true;
static bool  activo = false;

#define LOCK()   xSemaphoreTake(mtx, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(mtx)

static float limitar(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

// Salida del PID (0..1) -> duty del motor, saltando la zona muerta. 0 sigue siendo 0.
static float con_zona_muerta(float out) { return out > 0.0f ? ZONA_MUERTA + out * (1.0f - ZONA_MUERTA) : 0.0f; }

static int lado_de(int m) { return (m == MOTOR_A || m == MOTOR_B) ? 0 : 1; }

static void limpiar(int m)
{
    pid_reset(&pid[m]);
    salida[m] = 0.0f;
    rampa[m] = 0.0f;
    sp[m] = 0.0f;
    signo_prev[m] = 0;
    quieta_ms[m] = 0.0f;
    freno_ms[m] = 0.0f;
    patada[m] = 0.0f;
}

// Parte 1 del paso de UN motor: encoder, freno al invertir y rampa. Deja sp[m] (0 = este paso no se maneja:
// sin objetivo o frenando, salida[m] ya queda en 0). Llamar con mtx tomado.
static void preparar(int m, float dt)
{
    // El encoder se lee SIEMPRE (tambien sin objetivo): asi su ventana no queda vieja y la telemetria
    // muestra la rpm real aunque la rueda este parada o girando por inercia.
    med[m] = encoder_get_rpm(ENCODER_DE[m]);
    med_raw[m] = encoder_get_rpm_raw(ENCODER_DE[m]);   // misma ventana: no vuelve a leer el PCNT
    sp[m] = 0.0f;
    if (obj[m] == 0.0f) {                       // sin objetivo: parado y PID limpio
        limpiar(m);
        return;
    }
    const int signo = obj[m] > 0 ? 1 : -1;
    if (signo != signo_prev[m]) {               // arranque o cambio de sentido: sin historia, rampa desde 0
        limpiar(m);
        signo_prev[m] = signo;
        // La rueda gira (o giraba) para el otro lado: invertir de golpe es un pico de corriente en el
        // L9110S. Se frena primero.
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

    // Rampa del objetivo: los dos lados suben juntos y el integrador no se carga durante la subida
    const float meta = fabsf(obj[m]);
    if (LAZO_RAMPA <= 0.0f) rampa[m] = meta;
    else if (rampa[m] < meta) rampa[m] = fminf(meta, rampa[m] + LAZO_RAMPA * dt);
    else                      rampa[m] = fmaxf(meta, rampa[m] - LAZO_RAMPA * dt);

    // El encoder mide solo magnitud: los PID trabajan con |objetivo| y |rpm|; el signo se aplica a la salida
    sp[m] = limitar(rampa[m] * (1.0f + corr_pct[lado_de(m)] / 100.0f), 0.0f, LAZO_RPM_MAX);
    if (sp[m] <= 0.0f) sp[m] = 1e-3f;           // primer paso de la rampa: sigue "manejado"
}

// Parte 3: salida del PID (0..1) -> patada de arranque, zona muerta, signo; proteccion de rueda quieta
static void aplicar(int m, float o, float dt)
{
    // Patada: con la rueda quieta sube desde ARRANQUE[m] hasta que se mueva; despues baja. Sin LAZO_PATADA_SUBE
    // es la patada fija de antes. Se usa la medida filtrada: una sola cuenta ya la pasa de LAZO_RPM_QUIETO
    // (15 rpm cruda -> ~4 filtrada) y, a diferencia de la cruda, no vuelve a 0 entre cuentas a baja velocidad.
    if (o > 0.0f) {
        if (med[m] < LAZO_RPM_QUIETO) {
            patada[m] = (patada[m] < ARRANQUE[m]) ? ARRANQUE[m]
                                                  : fminf(LAZO_DUTY_MAX, patada[m] + LAZO_PATADA_SUBE * dt);
        } else {
            patada[m] = fmaxf(0.0f, patada[m] - LAZO_PATADA_SUBE * dt);
        }
        o = fmaxf(o, patada[m]);
    }
    salida[m] = signo_prev[m] * con_zona_muerta(o);
    if (salida[m] != 0.0f) sentido_giro[m] = signo_prev[m];

    if (med[m] < LAZO_RPM_QUIETO) quieta_ms[m] += dt * 1000.0f;
    else                          quieta_ms[m] = 0.0f;
    if (proteccion && alarma < 0 && quieta_ms[m] >= CONFIG_PROMETEO_LAZO_TRABADA_MS) alarma = m;
}

#ifdef CONFIG_PROMETEO_LAZO_MODO_POR_LADO
// Medida de la sincronia: diferencia de rpm derecha - izquierda. Con la IMU se cambia por la velocidad de giro
// (con su setpoint del twist) y el resto del lazo queda igual.
static float medir_omega(float v_izq, float v_der) { return v_der - v_izq; }

// Parte 2, modo por lado: un PID de velocidad media + uno de sincronia que reparte la diferencia entre lados.
// Devuelve false si no se puede (algun lado sin manejar: un solo lado, frenando): se usa el modo por rueda.
static bool control_por_lado(float o[CANT_MOTORES], float dt)
{
    static const int RUEDAS[2][2] = { { MOTOR_A, MOTOR_B }, { MOTOR_C, MOTOR_D } };
    float sp_l[2], v_l[2];
    for (int l = 0; l < 2; l++) {
        const int a = RUEDAS[l][0], b = RUEDAS[l][1];
        if (sp[a] <= 0.0f || sp[b] <= 0.0f) return false;
        sp_l[l] = 0.5f * (sp[a] + sp[b]);
        v_l[l]  = 0.5f * (med[a] + med[b]);     // con encoders traseros las dos son la misma medida
    }
    const float u_v = pid_step(&pid_v, 0.5f * (sp_l[0] + sp_l[1]), 0.5f * (v_l[0] + v_l[1]), dt);
    u_w = pid_step(&pid_w, sp_l[1] - sp_l[0], medir_omega(v_l[0], v_l[1]), dt);

    // Prioridad al rumbo: si un lado se pasa del tope (o de 0) se corren los dos, no se recorta la diferencia
    float ol = u_v - 0.5f * u_w, od = u_v + 0.5f * u_w;
    const float exceso = fmaxf(ol, od) - LAZO_DUTY_MAX;
    if (exceso > 0.0f) { ol -= exceso; od -= exceso; }
    const float falta = -fminf(ol, od);
    if (falta > 0.0f) { ol += falta; od += falta; }
    ol = limitar(ol, 0.0f, LAZO_DUTY_MAX);
    od = limitar(od, 0.0f, LAZO_DUTY_MAX);
    o[MOTOR_A] = o[MOTOR_B] = ol;
    o[MOTOR_C] = o[MOTOR_D] = od;
    return true;
}
#endif

// Un paso de los 4 motores. Llamar con mtx tomado.
static void paso(float dt)
{
    float o[CANT_MOTORES] = { 0 };
    for (int m = 0; m < CANT_MOTORES; m++) preparar(m, dt);

    bool hecho = false;
#ifdef CONFIG_PROMETEO_LAZO_MODO_POR_LADO
    hecho = control_por_lado(o, dt);
    if (!hecho) { pid_reset(&pid_v); pid_reset(&pid_w); u_w = 0.0f; }
    else        { for (int m = 0; m < CANT_MOTORES; m++) pid_reset(&pid[m]); }   // si se vuelve a por rueda, limpio
#endif
    por_lado = hecho;
    for (int m = 0; m < CANT_MOTORES; m++) {
        if (sp[m] <= 0.0f) continue;            // sin objetivo o frenando: salida[m] ya esta en 0
        if (!hecho) o[m] = pid_step(&pid[m], sp[m], med[m], dt);
        aplicar(m, o[m], dt);
    }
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

        if (alarma < 0) paso(dt);
        if (alarma >= 0) {                      // al salir de la alarma el primer paso arranca limpio
            for (int m = 0; m < CANT_MOTORES; m++) limpiar(m);
            pid_reset(&pid_v); pid_reset(&pid_w); u_w = 0.0f;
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
    pid_init(&pid_v, LAZO_KP, LAZO_KI, LAZO_KD, LAZO_KFF, 0.0f, LAZO_DUTY_MAX, LAZO_D_TAU_S);
    pid_init(&pid_w, LAZO_KP_W, LAZO_KI_W, 0.0f, 0.0f, -LAZO_W_MAX, LAZO_W_MAX, 0.0f);
    u_w = 0.0f;
    corr_pct[0] = limitar(CONFIG_PROMETEO_LAZO_CORR_IZQ_E1 / 10.0f, -LAZO_RPM_CORR_MAX_PCT, LAZO_RPM_CORR_MAX_PCT);
    corr_pct[1] = limitar(CONFIG_PROMETEO_LAZO_CORR_DER_E1 / 10.0f, -LAZO_RPM_CORR_MAX_PCT, LAZO_RPM_CORR_MAX_PCT);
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
    if (motor == -1) pid_set_gains(&pid_v, kp, ki, kd, kff);   // el de velocidad del modo por lado
    UNLOCK();
}

void lazo_rpm_set_gains_w(float kp, float ki)
{
    if (!isfinite(kp) || !isfinite(ki) || kp < 0 || ki < 0) return;
    LOCK();
    pid_set_gains(&pid_w, kp, ki, 0.0f, 0.0f);
    UNLOCK();
}

void lazo_rpm_get_gains_w(float *kp, float *ki)
{
    LOCK();
    *kp = pid_w.kp; *ki = pid_w.ki;
    UNLOCK();
}

void lazo_rpm_get_gains(motor_id_t m, float *kp, float *ki, float *kd, float *kff)
{
    if ((int)m < 0 || m >= CANT_MOTORES) { *kp = *ki = *kd = *kff = 0.0f; return; }
    LOCK();
    *kp = pid[m].kp; *ki = pid[m].ki; *kd = pid[m].kd; *kff = pid[m].kff;
    UNLOCK();
}

void lazo_rpm_set_correccion(float izq_pct, float der_pct)
{
    if (!isfinite(izq_pct) || !isfinite(der_pct)) return;
    LOCK();
    corr_pct[0] = limitar(izq_pct, -LAZO_RPM_CORR_MAX_PCT, LAZO_RPM_CORR_MAX_PCT);
    corr_pct[1] = limitar(der_pct, -LAZO_RPM_CORR_MAX_PCT, LAZO_RPM_CORR_MAX_PCT);
    UNLOCK();
}

void lazo_rpm_get_correccion(float *izq_pct, float *der_pct)
{
    LOCK();
    *izq_pct = corr_pct[0];
    *der_pct = corr_pct[1];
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
    pid_reset(&pid_v); pid_reset(&pid_w); u_w = 0.0f;
    por_lado = false;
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
    o->obj_r = signo_prev[m] * rampa[m];
#ifdef CONFIG_PROMETEO_LAZO_MODO_POR_LADO
    if (por_lado) {                             // modo por lado en uso: terminos del PID de velocidad
        o->p = pid_v.p; o->i = pid_v.i; o->d = pid_v.d; o->ff = pid_v.ff;
        o->w = (lado_de(m) == 0 ? -0.5f : 0.5f) * u_w;
    } else
#endif
    {
        o->p = pid[m].p; o->i = pid[m].i; o->d = pid[m].d; o->ff = pid[m].ff;
        o->w = 0.0f;
    }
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
