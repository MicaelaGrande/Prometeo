#include "traccion.h"

#include <math.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "sdkconfig.h"

#include "motores.h"
#include "lazo_rpm.h"
#include "ruedas.h"

static const char *TAG = "traccion";

#define TRACCION_TASK_STACK 2048
#define TRACCION_TASK_PRIO  6      // arriba de micro-ROS (5): el failsafe no espera al WiFi
#define TRACCION_PERIODO_MS 50

// ===== CINEMATICA DIFERENCIAL (4 ruedas, skid-steer) =====
// Las ruedas de cada lado giran juntas. Al girar patinan, por eso el ancho
// efectivo es mayor que el real: se corrige con PROMETEO_TURN_FACTOR_PCT.
#define ANCHO_EFECT_M  (CONFIG_PROMETEO_WHEEL_SEPARATION_MM / 1000.0f * CONFIG_PROMETEO_TURN_FACTOR_PCT / 100.0f)
#define VEL_MAX_MPS    (CONFIG_PROMETEO_VEL_MAX_MM_S / 1000.0f)
#define RUEDA_PERIMETRO_M (3.14159265f * CONFIG_PROMETEO_DIAMETRO_RUEDA_MM / 1000.0f)
#define GIRO_MIN_RADS  0.01f   // por debajo de esto se considera recto
#define GIRO_VEL_MIN   (CONFIG_PROMETEO_TURN_MIN_DUTY_PCT / 100.0f)   // fraccion de VEL_MAX

static const motor_id_t lado_izq[] = { MOTOR_A, MOTOR_B };
static const motor_id_t lado_der[] = { MOTOR_C, MOTOR_D };

static volatile int64_t ultima_orden_us = 0;
static volatile bool    en_falla = false;

// Velocidad de cada lado (m/s, con signo) para un movimiento del robot.
// Al girar (w != 0) el giro se refuerza PROMETEO_TURN_BOOST_PCT % para vencer el patinaje.
// Si un lado se pasa de VEL_MAX se escala todo: se conserva el radio de giro.
static void twist_a_lados(float v_mps, float w_rads, float *v_izq_out, float *v_der_out)
{
    bool girando = fabsf(w_rads) > GIRO_MIN_RADS;
    if (girando) w_rads *= 1.0f + CONFIG_PROMETEO_TURN_BOOST_PCT / 100.0f;

    float v_izq = v_mps - w_rads * ANCHO_EFECT_M / 2.0f;
    float v_der = v_mps + w_rads * ANCHO_EFECT_M / 2.0f;

    // Al girar EN EL LUGAR las 4 ruedas patinan: despacio no se mueven. Se sube el lado mas rapido
    // hasta PROMETEO_TURN_MIN_DUTY_PCT de VEL_MAX (y el otro en proporcion). Solo si los lados van en
    // sentido contrario: si avanza y gira un poco (por ejemplo el centrado) no se toca.
    float mayor = fmaxf(fabsf(v_izq), fabsf(v_der)) / VEL_MAX_MPS;
    bool en_el_lugar = girando && (v_izq * v_der <= 0.0f);
    if (en_el_lugar && mayor > 0.0f && mayor < GIRO_VEL_MIN) {
        v_izq *= GIRO_VEL_MIN / mayor;
        v_der *= GIRO_VEL_MIN / mayor;
        mayor = GIRO_VEL_MIN;
    }
    if (mayor > 1.0f) {
        v_izq /= mayor;
        v_der /= mayor;
    }
    *v_izq_out = v_izq;
    *v_der_out = v_der;
}

static float mps_a_rpm(float v_mps) { return v_mps / RUEDA_PERIMETRO_M * 60.0f; }

void traccion_set_twist(float v_mps, float w_rads)
{
    if (!isfinite(v_mps))  v_mps = 0.0f;
    if (!isfinite(w_rads)) w_rads = 0.0f;

    ultima_orden_us = esp_timer_get_time();
    en_falla = false;
    if (motores_get_status() != MOTORES_OK) motores_unlock();   // una orden nueva vuelve a habilitar

    float v_izq, v_der;
    twist_a_lados(v_mps, w_rads, &v_izq, &v_der);
    if (v_izq == 0.0f && v_der == 0.0f) {   // parar: inmediato, sin rampa
        lazo_rpm_parar();
        return;
    }
    // lazo_rpm_set_obj() limita a +-LAZO_RPM_MAX y toma |rpm| < LAZO_RPM_MIN_OBJ como "parar"
    for (int i = 0; i < 2; i++) {
        lazo_rpm_set_obj(lado_izq[i], mps_a_rpm(v_izq));
        lazo_rpm_set_obj(lado_der[i], mps_a_rpm(v_der));
    }
}

void traccion_frenar(void)
{
    lazo_rpm_parar();
    motores_lock();
}

bool traccion_liberar(void)
{
    lazo_rpm_parar();     // borra la alarma de rueda trabada
    motores_unlock();
    en_falla = false;
    return true;
}

bool traccion_en_falla(void) { return en_falla; }

int traccion_alarma(void) { return lazo_rpm_alarma(); }

void traccion_get_velocidad(float *v_mps, float *w_rads)
{
    float r[RUEDAS_TELEMETRIA_LEN];
    ruedas_leer(r);
    *v_mps  = (r[0] + r[1]) / 2.0f;
    *w_rads = (r[1] - r[0]) / ANCHO_EFECT_M;
}

// FAILSAFE: con el lazo andando y sin ordenes por TRACCION_TIMEOUT_MS -> freno
static void traccion_task(void *arg)
{
    (void)arg;
    TickType_t t = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&t, pdMS_TO_TICKS(TRACCION_PERIODO_MS));
        if (en_falla || !lazo_rpm_activo()) continue;
        if (esp_timer_get_time() - ultima_orden_us > (int64_t)TRACCION_TIMEOUT_MS * 1000) {
            ESP_LOGW(TAG, "Sin ordenes por %d ms -> FRENO", TRACCION_TIMEOUT_MS);
            traccion_frenar();
            en_falla = true;
        }
    }
}

void traccion_init(void)
{
    lazo_rpm_init();
    xTaskCreate(traccion_task, "traccion", TRACCION_TASK_STACK, NULL, TRACCION_TASK_PRIO, NULL);
}
