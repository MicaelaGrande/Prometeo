#include "imu.h"

#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"

#include "imu_calculo.h"
#include "motores.h"
#include "lazo_rpm.h"
#include "mpu6050.h"

static const char *TAG = "imu";

static const char *NOMBRES[] = {
    [IMU_APAGADA]    = "APAGADA",
    [IMU_SIN_IMU]    = "SIN_IMU",
    [IMU_CALIBRANDO] = "CALIBRANDO",
    [IMU_LISTA]      = "LISTA",
    [IMU_PERDIDA]    = "PERDIDA",
};

const char *imu_estado_nombre(imu_estado_t estado)
{
    return NOMBRES[estado];
}

#ifdef CONFIG_PROMETEO_IMU_HABILITADA

#define IMU_TASK_STACK  3072
#define IMU_TASK_PRIO   6      // como el freno: corta y puntual, si se atrasa el angulo pierde giro

#define US_POR_S        1000000
#define US_POR_MS       1000
#define PERIODO_US      (US_POR_S / CONFIG_PROMETEO_IMU_FRECUENCIA_HZ)   // 200 Hz -> 5000 us
#define AVISO_CADA_US   US_POR_S   // avisos repetidos (saturado) como mucho 1 por segundo

#define TOLERANCIA_G    (CONFIG_PROMETEO_IMU_TOLERANCIA_GRAVEDAD_PCT / 100.0f)
#define QUIETO_MAX_DPS  (CONFIG_PROMETEO_IMU_QUIETO_MAX_DPS_X10 / 10.0f)
#define ESPERA_US       ((int64_t)CONFIG_PROMETEO_IMU_PARADA_ESPERA_MS * US_POR_MS)

// Lo que la tarea deja para los demas (micro-ROS lo lee): se copia entero con el mux
typedef struct {
    float angulo;
    imu_estado_t estado;
    float deriva_dps;
    uint32_t mediciones;
    int64_t calibrada_us;      // hora de la ultima calibracion buena (0 = ninguna)
} compartido_t;

static TaskHandle_t tarea = NULL;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static compartido_t compartido = { .estado = IMU_SIN_IMU, .deriva_dps = NAN };
static bool pedido_calibrar = false;
static bool pedido_cero = false;

// Lo llama esp_timer cada PERIODO_US. Solo despierta a la tarea: leer por I2C aca
// atrasaria a los demas timers del firmware.
static void al_sonar_timer(void *arg)
{
    xTaskNotifyGive(tarea);
}

static void guardar(const compartido_t *datos)
{
    taskENTER_CRITICAL(&mux);
    compartido = *datos;
    taskEXIT_CRITICAL(&mux);
}

static compartido_t leer_compartido(void)
{
    taskENTER_CRITICAL(&mux);
    compartido_t copia = compartido;
    taskEXIT_CRITICAL(&mux);
    return copia;
}

// true si a los motores no se les pide nada: el lazo de rpm esta parado (sin objetivo, failsafe o
// freno) y los 4 duty aplicados son exactamente 0. Es lo que manda el firmware, no una medicion.
static bool motores_parados(void)
{
    if (lazo_rpm_activo()) return false;
    for (int m = 0; m < CANT_MOTORES; m++) {
        if (motores_get_duty((motor_id_t)m) != 0.0f) return false;
    }
    return true;
}

static void imu_task(void *arg)
{
    compartido_t yo = { .estado = IMU_CALIBRANDO, .deriva_dps = NAN };
    imu_cal_suma_t ventana;        // lecturas quietas seguidas (para calibrar o medir deriva)
    imu_cal_t cal;                 // la calibracion en uso
    imu_cal_t nueva;
    bool calibrando = true;        // hay un pedido de calibrar sin terminar (al prender, si)
    bool avise_movimiento = false;
    bool hay_calibracion = false;  // alguna vez salio bien
    bool perdida = false;
    int errores_seguidos = 0;
    int64_t parado_desde_us = -1;  // desde cuando los motores estan en 0 (-1 = andando)
    int64_t antes_us = 0;
    int64_t ultimo_aviso_us = 0;

    imu_cal_empezar(&ventana);
    ESP_LOGI(TAG, "Calibrando: hace falta el robot quieto %d lecturas seguidas",
             CONFIG_PROMETEO_IMU_MUESTRAS_CALIBRAR);

    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   // dormir hasta que suene el timer

        // ¿Pidieron algo?
        taskENTER_CRITICAL(&mux);
        bool pedido_cal = pedido_calibrar;
        bool pedido_0 = pedido_cero;
        pedido_calibrar = false;
        pedido_cero = false;
        taskEXIT_CRITICAL(&mux);
        if (pedido_cal) {
            calibrando = true;
            avise_movimiento = false;
            imu_cal_empezar(&ventana);
            ESP_LOGI(TAG, "Calibrando: hace falta el robot quieto %d lecturas seguidas",
                     CONFIG_PROMETEO_IMU_MUESTRAS_CALIBRAR);
        }
        if (pedido_0) {
            yo.angulo = 0.0f;
            ESP_LOGI(TAG, "Angulo en 0");
        }

        // Leer
        mpu6050_lectura_t lectura;
        int64_t ahora_us = esp_timer_get_time();
        if (mpu6050_leer(&lectura) != ESP_OK) {
            errores_seguidos++;
            if (errores_seguidos == CONFIG_PROMETEO_IMU_ERRORES_SEGUIDOS_MAX && !perdida) {
                ESP_LOGE(TAG, "Se perdio la IMU (%d lecturas fallidas): angulo no confiable",
                         errores_seguidos);
                perdida = true;
                yo.estado = IMU_PERDIDA;
                guardar(&yo);
            }
            continue;
        }
        if (perdida) {
            // Volvio, pero lo que giro sin IMU se perdio: el angulo puede estar corrido
            ESP_LOGW(TAG, "Volvio la IMU: el angulo puede tener error, conviene enderezar o poner en cero");
            perdida = false;
            antes_us = ahora_us;   // no sumar el rato sin datos con una sola lectura
        }
        errores_seguidos = 0;

        if (lectura.saturado && ahora_us - ultimo_aviso_us > AVISO_CADA_US) {
            ESP_LOGW(TAG, "Saturada: giro o golpe mas grande que el rango (ver menuconfig)");
            ultimo_aviso_us = ahora_us;
        }

        // 1) Sumar el giro con la calibracion en uso (tambien mientras espera para calibrar).
        //    Con el tiempo real desde la lectura anterior: si se perdio una, esta cubre las dos.
        if (hay_calibracion) {
            float dt_s = (float)(ahora_us - antes_us) / US_POR_S;
            yo.angulo = imu_normalizar_grados(yo.angulo + imu_vel_yaw_dps(&cal, lectura.giro_dps) * dt_s);
        }
        antes_us = ahora_us;

        // 2) ¿Esta quieto? Motores en 0 hace un rato (para que se asiente) y giroscopio sin variar
        if (!motores_parados()) {
            parado_desde_us = -1;
        } else if (parado_desde_us < 0) {
            parado_desde_us = ahora_us;
        }
        bool asentado = parado_desde_us >= 0 && ahora_us - parado_desde_us >= ESPERA_US;

        if (!asentado) {
            imu_cal_empezar(&ventana);   // se mueve: lo juntado no sirve
        } else if (!imu_cal_agregar(&ventana, lectura.giro_dps, lectura.acel_g, QUIETO_MAX_DPS)) {
            // Motores en 0 pero el giroscopio vario: lo movieron con la mano o un golpe
            if (calibrando && !avise_movimiento) {
                ESP_LOGI(TAG, "Se esta moviendo: calibro cuando quede quieto");
                avise_movimiento = true;
            }
            imu_cal_empezar(&ventana);   // la cuenta arranca de nuevo con esta lectura
            imu_cal_agregar(&ventana, lectura.giro_dps, lectura.acel_g, QUIETO_MAX_DPS);
        } else {
            int necesarias = calibrando ? CONFIG_PROMETEO_IMU_MUESTRAS_CALIBRAR
                                        : CONFIG_PROMETEO_IMU_PARADA_MUESTRAS;
            if (ventana.muestras >= necesarias) {
                if (calibrando) {
                    if (imu_cal_terminar(&ventana, TOLERANCIA_G, &nueva)) {
                        cal = nueva;
                        calibrando = false;
                        hay_calibracion = true;
                        yo.calibrada_us = ahora_us;
                        yo.deriva_dps = NAN;     // la deriva vieja era de la calibracion anterior
                        yo.mediciones = 0;
                        ESP_LOGI(TAG, "Calibrada: gravedad %.3f g, arriba = (%.2f, %.2f, %.2f), "
                                      "error giro = (%.2f, %.2f, %.2f) grados/s",
                                 cal.gravedad_g, cal.arriba[0], cal.arriba[1], cal.arriba[2],
                                 cal.error_giro_dps[0], cal.error_giro_dps[1], cal.error_giro_dps[2]);
                    } else {
                        ESP_LOGW(TAG, "La gravedad dio %.3f g (tiene que ser 1 +- %d %%): reintento",
                                 nueva.gravedad_g, CONFIG_PROMETEO_IMU_TOLERANCIA_GRAVEDAD_PCT);
                    }
                } else if (hay_calibracion) {
                    yo.deriva_dps = imu_deriva_dps(&ventana, &cal);
                    yo.mediciones++;
                    float segundos = (float)(ahora_us - yo.calibrada_us) / US_POR_S;
                    ESP_LOGI(TAG, "Deriva: %.3f grados/s (medicion %lu, error estimado ~%.1f grados en %.0f s)",
                             yo.deriva_dps, (unsigned long)yo.mediciones,
                             fabsf(yo.deriva_dps) * segundos, segundos);
                }
                imu_cal_empezar(&ventana);   // si sigue parado, vuelve a medir
            }
        }

        // 3) Estado: con una calibracion buena el angulo vale, aunque se este recalibrando
        if (perdida) {
            yo.estado = IMU_PERDIDA;
        } else if (hay_calibracion) {
            yo.estado = IMU_LISTA;
        } else {
            yo.estado = IMU_CALIBRANDO;
        }
        guardar(&yo);
    }
}

esp_err_t imu_init(void)
{
    esp_err_t err = mpu6050_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Sin IMU: el robot sigue, pero sin angulo (%s)", esp_err_to_name(err));
        return err;
    }

    if (xTaskCreate(imu_task, "imu_task", IMU_TASK_STACK, NULL, IMU_TASK_PRIO, &tarea) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    const esp_timer_create_args_t config_timer = {
        .callback = al_sonar_timer,
        .name = "imu",
    };
    esp_timer_handle_t timer;
    ESP_RETURN_ON_ERROR(esp_timer_create(&config_timer, &timer), TAG, "no se pudo crear el timer");
    ESP_RETURN_ON_ERROR(esp_timer_start_periodic(timer, PERIODO_US), TAG, "no se pudo arrancar el timer");
    return ESP_OK;
}

void imu_calibrar(void)
{
    taskENTER_CRITICAL(&mux);
    pedido_calibrar = true;
    taskEXIT_CRITICAL(&mux);
}

void imu_poner_en_cero(void)
{
    taskENTER_CRITICAL(&mux);
    pedido_cero = true;
    taskEXIT_CRITICAL(&mux);
}

bool imu_lista(void)
{
    return leer_compartido().estado == IMU_LISTA;
}

float imu_angulo_grados(void)
{
    return leer_compartido().angulo;
}

void imu_diagnostico(imu_diagnostico_t *diag)
{
    compartido_t c = leer_compartido();
    diag->estado = c.estado;
    diag->deriva_dps = c.deriva_dps;
    diag->mediciones = c.mediciones;
    diag->segundos_calibrada = c.calibrada_us > 0
        ? (float)(esp_timer_get_time() - c.calibrada_us) / US_POR_S : 0.0f;
    diag->error_estimado_grados = isnan(c.deriva_dps)
        ? NAN : fabsf(c.deriva_dps) * diag->segundos_calibrada;
}

#else   // IMU apagada en menuconfig: las funciones existen pero no hacen nada

esp_err_t imu_init(void)
{
    ESP_LOGW(TAG, "IMU apagada en menuconfig: no hay angulo");
    return ESP_OK;
}

void imu_calibrar(void) {}

void imu_poner_en_cero(void) {}

bool imu_lista(void)
{
    return false;
}

float imu_angulo_grados(void)
{
    return 0.0f;
}

void imu_diagnostico(imu_diagnostico_t *diag)
{
    *diag = (imu_diagnostico_t){
        .estado = IMU_APAGADA,
        .deriva_dps = NAN,
        .error_estimado_grados = NAN,
    };
}

#endif   // CONFIG_PROMETEO_IMU_HABILITADA
