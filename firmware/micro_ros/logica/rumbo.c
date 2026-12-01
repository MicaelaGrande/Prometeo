#include "rumbo.h"

#include "sdkconfig.h"

#ifdef CONFIG_PROMETEO_RUMBO

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include "esp_timer.h"
#include "esp_log.h"

#include "imu.h"            // imu_lista(), imu_angulo_grados()
#include "imu_calculo.h"    // imu_normalizar_grados()
#include "centrado.h"       // centrado_activo()
#include "centrado_pid.h"   // el PID (reutilizamos el del centrado)

static const char *TAG = "rumbo";

#define VEL_MIN_MPS     (CONFIG_PROMETEO_RUMBO_VEL_MIN_MM_S / 1000.0f)
#define GIRO_PEDIDO_MAX 0.05f      // rad/s: si piden girar mas que esto, no se mete (igual que el centrado)
#define PAUSA_MAX_US    500000     // sin llamadas por esto (0,5 s): se reinicia el PID
#define DT_MIN_S        0.02f      // llamadas muy seguidas: se mantiene la ultima salida
#define GRADOS_A_RAD    (3.14159265f / 180.0f)

static const centrado_gan_t gan = {
    .kp    = CONFIG_PROMETEO_RUMBO_KP_X100 / 100.0f,
    .ki    = CONFIG_PROMETEO_RUMBO_KI_X100 / 100.0f,
    .kd    = CONFIG_PROMETEO_RUMBO_KD_X100 / 100.0f,
    .w_max = CONFIG_PROMETEO_RUMBO_W_MAX_X100 / 100.0f,
};

static centrado_pid_t pid;
static bool    hay_objetivo = false;   // true = ya anoto hacia donde tiene que mirar
static float   objetivo_grados = 0.0f; // hacia donde tiene que mirar
static int64_t hora_prev_us = 0;       // hora de la ultima cuenta del PID (0 = primera)
static float   salida = 0.0f;          // ultima correccion

// Borra la historia del PID (el objetivo no lo toca)
static void reiniciar_pid(void)
{
    centrado_pid_reiniciar(&pid);
    hora_prev_us = 0;
    salida = 0.0f;
}

float rumbo_corregir(float lineal_mps, float angular_pedido)
{
    // 1) ¿Corresponde mantener el rumbo?
    if (!imu_lista() || lineal_mps < VEL_MIN_MPS || fabsf(angular_pedido) > GIRO_PEDIDO_MAX) {
        hay_objetivo = false;          // sin IMU, parado o girando a proposito: olvida el rumbo
        reiniciar_pid();
        return 0.0f;
    }

    float actual = imu_angulo_grados();

    // 2) Recta nueva, o el centrado esta manejando: anota hacia donde mira ahora y no corrige
    if (!hay_objetivo || centrado_activo()) {
        objetivo_grados = actual;
        hay_objetivo = true;
        reiniciar_pid();
        return 0.0f;
    }

    // 3) Tiempo desde la ultima cuenta (el PID lo necesita)
    int64_t ahora = esp_timer_get_time();
    if (hora_prev_us == 0 || (ahora - hora_prev_us) > PAUSA_MAX_US) {
        reiniciar_pid();               // primera cuenta o despues de una pausa
        hora_prev_us = ahora;
        return 0.0f;
    }
    float dt = (ahora - hora_prev_us) / 1e6f;
    if (dt < DT_MIN_S) return salida;  // muy seguido: mantiene la ultima
    hora_prev_us = ahora;

    // 4) ¿Cuanto se torcio? Por el camino mas corto (179 y -179 estan a 2 grados)
    float error_rad = imu_normalizar_grados(objetivo_grados - actual) * GRADOS_A_RAD;

    // 5) El PID decide cuanto girar para volver
    salida = centrado_pid_paso(&pid, &gan, error_rad, dt);
    ESP_LOGD(TAG, "objetivo %.1f actual %.1f error %+.2f grados -> w %+.3f rad/s",
             (double)objetivo_grados, (double)actual, (double)(error_rad / GRADOS_A_RAD), (double)salida);
    return salida;
}

#else   // PROMETEO_RUMBO apagado

float rumbo_corregir(float lineal_mps, float angular_pedido)
{
    (void)lineal_mps; (void)angular_pedido;
    return 0.0f;                       // rumbo apagado: nunca corrige
}

#endif