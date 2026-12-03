/*
 * FIRMWARE DE TEST DE TRACCION (reemplaza a main.c cuando PROMETEO_BUILD_TRACCION_TEST=y).
 *
 * Igual que main.c para moverse (/cmd_vel -> traccion -> lazo de rpm), pero SIN sensores, freno de
 * emergencia, centrado ni servos: sirve para sintonizar el lazo de rpm en el piso y comparar el rumbo de
 * los encoders con el de la IMU. Las ganancias se cambian en caliente por ROS (sin recompilar).
 *
 * micro-ROS (namespace prometeo, nodo traccion_test):
 *   se suscribe  /prometeo/cmd_vel                    geometry_msgs/Twist (best effort). linear.x m/s, angular.z rad/s.
 *                FAILSAFE: si no llega nada por TRACCION_TIMEOUT_MS (300 ms) frena -> publicar seguido (>= 5 Hz).
 *   publica      /prometeo/traccion_test/ruedas       std_msgs/Float32MultiArray (best effort, cada ENC_VENTANA_MIN_MS)
 *                [0..3]   rpm pedida A..D (con signo)
 *                [4..7]   rpm medida A..D (filtrada, con el signo del sentido del motor)
 *                [8..11]  duty aplicado A..D (-1..1, ya con la zona muerta)
 *                [12..15] rpm sin filtrar A..D (magnitud)
 *   publica      /prometeo/traccion_test/pid          std_msgs/Float32MultiArray (best effort, cada ENC_VENTANA_MIN_MS)
 *                [0..3] objetivo con rampa, [4..7] P, [8..11] I, [12..15] D, [16..19] FF, [20..23] sincronia (w)
 *                A..D en cada bloque (ver lazo_rpm_info_t)
 *   publica      /prometeo/traccion_test/rumbo        std_msgs/Float32MultiArray (best effort, RUMBO_PUB_MS)
 *                [0] rumbo por encoders (grados, -180..180, + izquierda)
 *                [1] rumbo de la IMU (grados, -180..180; NaN si la IMU no esta lista)
 *                [2] giro acumulado por encoders (grados, sin dar la vuelta)
 *                [3] velocidad medida v (m/s)   [4] giro medido por encoders w (rad/s)
 *                [5] estado de la IMU (imu_estado_t: 0 apagada, 1 sin imu, 2 calibrando, 3 lista, 4 perdida)
 *   publica      /prometeo/traccion_test/estado       std_msgs/String (JSON, cada 500 ms)
 *   publica      /prometeo/traccion_test/pid/actual   std_msgs/Float32MultiArray (reliable: al cambiar y cada 2 s)
 *                los PID_PARAMS_LEN valores en uso, en el orden de pid/set, y al final [9] = id de arranque
 *                (numero al azar fijo hasta el proximo reinicio: si cambia, el firmware volvio a menuconfig)
 *   se suscribe  /prometeo/traccion_test/pid/set      std_msgs/Float32MultiArray (reliable)
 *                [kp, ki, kd, kff, kp_w, ki_w, corr_izq_pct, corr_der_pct, proteccion]
 *                NaN = no cambiar ese valor; puede venir mas corto (los que faltan no se cambian).
 *                kp..kff van a los 4 PID por rueda y al de velocidad del modo por lado; kp_w/ki_w al de
 *                sincronia; proteccion: 1 = alarma de rueda trabada activa, 0 = apagada.
 *                Lo usa scripts/traccion_tuner.py (parametros de ROS -> este topic).
 *   se suscribe  /prometeo/traccion_test/rumbo_cero   std_msgs/Empty: rumbo de encoders e IMU a 0
 *   se suscribe  /prometeo/imu/calibrar               std_msgs/Empty: recalibrar la IMU (con el robot quieto)
 *   se suscribe  /prometeo/motores/liberar            std_msgs/Empty: borra la alarma de rueda trabada
 *
 * Motores (igual que menuconfig): A delantero izq, B trasero izq, C delantero der, D trasero der
 */
#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "sdkconfig.h"

#include "motores.h"
#include "encoder.h"
#include "lazo_rpm.h"
#include "traccion.h"
#include "imu.h"
#include "imu_calculo.h"   // imu_normalizar_grados()
#include "red.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/string.h>
#include <std_msgs/msg/empty.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <geometry_msgs/msg/twist.h>

#define MICRO_ROS_TASK_STACK 16000
#define MICRO_ROS_TASK_PRIO  5
#define RUMBO_TASK_STACK     3072
#define RUMBO_TASK_PRIO      4       // debajo de micro-ROS y del lazo: solo integra
#define RUMBO_PERIODO_MS     10      // integracion del rumbo por encoders
#define RUMBO_PUB_MS         50
#define ESTADO_PERIODO_MS    500
#define PID_ACTUAL_MS        2000
#define ENTIDAD_TIMEOUT_MS   5000
#define PING_PERIODO_MS      1000
#define ROSDOMAIN_ID         33
// Identifica a este firmware ante el agente micro-ROS (no puede ser 0). Distinta en cada
// imagen: dos firmwares distintos no se pisan la sesion si coinciden en el agente.
#define CLIENT_KEY_TEST_TRACCION 0x50524F43U /* "PROC" */

#define RUEDAS_LEN      16
#define PID_LEN         24
#define RUMBO_LEN       6
#define PID_PARAMS_LEN  9
#define PID_ACTUAL_LEN  (PID_PARAMS_LEN + 1)   // + id de arranque
#define ESTADO_LARGO    256

// Ancho usado para el giro medido. Es el mismo que usa traccion (con PROMETEO_TURN_FACTOR_PCT): si el
// rumbo de encoders gira MAS que el de la IMU, el ancho efectivo real es mayor -> subir TURN_FACTOR_PCT
// en la proporcion rumbo_enc / rumbo_imu.
#define ANCHO_EFECT_M  (CONFIG_PROMETEO_WHEEL_SEPARATION_MM / 1000.0f * CONFIG_PROMETEO_TURN_FACTOR_PCT / 100.0f)
#define RAD_A_GRADOS   (180.0f / 3.14159265f)

static const char *TAG = "traccion_test";

static char micro_ros_agent_ip_buf[16] = CONFIG_MICRO_ROS_AGENT_IP;
char * micro_ros_agent_ip = micro_ros_agent_ip_buf;

// =========================================================
// RUMBO POR ENCODERS (tarea propia: sigue integrando aunque se corte el WiFi)
// =========================================================
static portMUX_TYPE rumbo_mux = portMUX_INITIALIZER_UNLOCKED;
static float rumbo_total_grados = 0.0f;   // acumulado, sin normalizar
static float rumbo_v = 0.0f, rumbo_w = 0.0f;

static void rumbo_task(void *arg)
{
    (void)arg;
    TickType_t t = xTaskGetTickCount();
    int64_t prev_us = esp_timer_get_time();
    for (;;) {
        vTaskDelayUntil(&t, pdMS_TO_TICKS(RUMBO_PERIODO_MS));
        const int64_t ahora = esp_timer_get_time();
        const float dt = (float)(ahora - prev_us) / 1.0e6f;
        prev_us = ahora;

        // ruedas_leer (via traccion_get_velocidad) usa la medida del lazo si esta activo (sin tocar los encoders)
        float v, w;
        traccion_get_velocidad(&v, &w);
        if (!isfinite(v) || !isfinite(w)) continue;
        portENTER_CRITICAL(&rumbo_mux);
        rumbo_total_grados += w * dt * RAD_A_GRADOS;
        rumbo_v = v;
        rumbo_w = w;
        portEXIT_CRITICAL(&rumbo_mux);
    }
}

static void rumbo_leer(float *total_grados, float *v, float *w)
{
    portENTER_CRITICAL(&rumbo_mux);
    *total_grados = rumbo_total_grados;
    *v = rumbo_v;
    *w = rumbo_w;
    portEXIT_CRITICAL(&rumbo_mux);
}

static void rumbo_cero(void)
{
    portENTER_CRITICAL(&rumbo_mux);
    rumbo_total_grados = 0.0f;
    portEXIT_CRITICAL(&rumbo_mux);
    imu_poner_en_cero();
}

// =========================================================
// OBJETOS DE MICRO-ROS
// =========================================================
static rcl_allocator_t allocator;
static rcl_init_options_t init_options;
static rmw_init_options_t *rmw_options;
static rclc_support_t support;
static rcl_node_t node;
static rclc_executor_t executor;

static rcl_publisher_t pub_ruedas, pub_pid, pub_rumbo, pub_estado, pub_pid_actual;
static rcl_subscription_t sub_cmd_vel, sub_pid_set, sub_rumbo_cero, sub_imu_calibrar, sub_liberar;

static std_msgs__msg__Float32MultiArray msg_ruedas, msg_pid, msg_rumbo, msg_pid_actual, msg_pid_set;
static float buf_ruedas[RUEDAS_LEN], buf_pid[PID_LEN], buf_rumbo[RUMBO_LEN];
static float buf_pid_actual[PID_ACTUAL_LEN], buf_pid_set[PID_PARAMS_LEN];
static float id_arranque;   // < 2^24: exacto en un float
static std_msgs__msg__String msg_estado;
static char buf_estado[ESTADO_LARGO];
static geometry_msgs__msg__Twist msg_cmd_vel;
static std_msgs__msg__Empty msg_rumbo_cero, msg_imu_calibrar, msg_liberar;

static volatile bool pid_cambio = true;   // publicar pid/actual cuanto antes
static volatile uint32_t cmd_vel_recibidos = 0;

#define RCRET(fn) { rcl_ret_t temp_rc = fn; if (temp_rc != RCL_RET_OK) { \
    ESP_LOGE(TAG, "Fallo en linea %d: rc=%d", __LINE__, (int)temp_rc); return false; } }
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if ((temp_rc != RCL_RET_OK)) { \
    ESP_LOGW(TAG, "Fallo en linea %d: %d. Continuando.", __LINE__, (int)temp_rc); } }

static void msg_fijo(std_msgs__msg__Float32MultiArray *m, float *buf, size_t n, size_t size)
{
    m->data.data = buf;
    m->data.capacity = n;
    m->data.size = size;
}

// =========================================================
// CALLBACKS
// =========================================================
static void cmd_vel_callback(const void *msgin)
{
    const geometry_msgs__msg__Twist *m = (const geometry_msgs__msg__Twist *)msgin;
    if (!isfinite(m->linear.x) || !isfinite(m->angular.z)) {
        ESP_LOGW(TAG, "/cmd_vel con NaN/inf: ignorado");
        return;
    }
    traccion_set_twist((float)m->linear.x, (float)m->angular.z);
    cmd_vel_recibidos++;
}

static void leer_pid_actual(float p[PID_PARAMS_LEN])
{
    float kp, ki, kd, kff, kpw, kiw, ci, cd;
    lazo_rpm_get_gains(MOTOR_A, &kp, &ki, &kd, &kff);   // con "all" los 4 quedan iguales
    lazo_rpm_get_gains_w(&kpw, &kiw);
    lazo_rpm_get_correccion(&ci, &cd);
    p[0] = kp; p[1] = ki; p[2] = kd; p[3] = kff;
    p[4] = kpw; p[5] = kiw;
    p[6] = ci; p[7] = cd;
    p[8] = lazo_rpm_proteccion_activa() ? 1.0f : 0.0f;
}

// Valor nuevo si vino y es un numero; si no, el actual
static float o_actual(const std_msgs__msg__Float32MultiArray *m, size_t i, float actual)
{
    return (i < m->data.size && isfinite(m->data.data[i])) ? m->data.data[i] : actual;
}

static void pid_set_callback(const void *msgin)
{
    const std_msgs__msg__Float32MultiArray *m = (const std_msgs__msg__Float32MultiArray *)msgin;
    float a[PID_PARAMS_LEN];
    leer_pid_actual(a);
    float n[PID_PARAMS_LEN];
    for (size_t i = 0; i < PID_PARAMS_LEN; i++) n[i] = o_actual(m, i, a[i]);

    // Las funciones del lazo ignoran ganancias negativas: avisar en vez de fallar callado
    for (size_t i = 0; i < 6; i++) {
        if (n[i] < 0.0f) {
            ESP_LOGW(TAG, "pid/set: ganancia [%u] = %f negativa, se ignora", (unsigned)i, n[i]);
            n[i] = a[i];
        }
    }
    lazo_rpm_set_gains(-1, n[0], n[1], n[2], n[3]);
    lazo_rpm_set_gains_w(n[4], n[5]);
    lazo_rpm_set_correccion(n[6], n[7]);
    lazo_rpm_proteccion(n[8] >= 0.5f);

    ESP_LOGI(TAG, "PID: kp=%.5f ki=%.5f kd=%.5f kff=%.5f | w: kp=%.5f ki=%.5f | corr izq=%+.1f%% der=%+.1f%% | prot=%d",
             n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7], n[8] >= 0.5f);
    pid_cambio = true;
}

static void rumbo_cero_callback(const void *msgin)
{
    (void)msgin;
    rumbo_cero();
    ESP_LOGI(TAG, "Rumbo en cero (encoders e IMU)");
}

static void imu_calibrar_callback(const void *msgin)
{
    (void)msgin;
    imu_calibrar();
}

static void liberar_callback(const void *msgin)
{
    (void)msgin;
    traccion_liberar();
    ESP_LOGW(TAG, "Liberar: alarma de rueda trabada borrada");
}

// =========================================================
// PUBLICACIONES (desde micro_ros_task: rcl no se usa desde otra tarea)
// =========================================================
static bool toca(TickType_t *ultima, uint32_t periodo_ms)
{
    const TickType_t ahora = xTaskGetTickCount();
    if ((ahora - *ultima) < pdMS_TO_TICKS(periodo_ms)) return false;
    *ultima = ahora;
    return true;
}

static void publicar_lazo_si_toca(void)
{
    static TickType_t ultima = 0;
    if (!toca(&ultima, ENC_VENTANA_MIN_MS)) return;

    for (int m = 0; m < CANT_MOTORES; m++) {
        lazo_rpm_info_t li;
        lazo_rpm_info((motor_id_t)m, &li);
        buf_ruedas[m]      = li.obj;
        buf_ruedas[4 + m]  = (float)motores_get_sentido((motor_id_t)m) * li.med;
        buf_ruedas[8 + m]  = li.out;
        buf_ruedas[12 + m] = li.med_raw;

        buf_pid[m]      = li.obj_r;
        buf_pid[4 + m]  = li.p;
        buf_pid[8 + m]  = li.i;
        buf_pid[12 + m] = li.d;
        buf_pid[16 + m] = li.ff;
        buf_pid[20 + m] = li.w;
    }
    RCSOFTCHECK(rcl_publish(&pub_ruedas, &msg_ruedas, NULL));
    RCSOFTCHECK(rcl_publish(&pub_pid, &msg_pid, NULL));
}

static void publicar_rumbo_si_toca(void)
{
    static TickType_t ultima = 0;
    if (!toca(&ultima, RUMBO_PUB_MS)) return;

    float total, v, w;
    rumbo_leer(&total, &v, &w);
    imu_diagnostico_t d;
    imu_diagnostico(&d);
    buf_rumbo[0] = imu_normalizar_grados(total);
    buf_rumbo[1] = imu_lista() ? imu_angulo_grados() : NAN;
    buf_rumbo[2] = total;
    buf_rumbo[3] = v;
    buf_rumbo[4] = w;
    buf_rumbo[5] = (float)d.estado;
    RCSOFTCHECK(rcl_publish(&pub_rumbo, &msg_rumbo, NULL));
}

static void publicar_pid_actual_si_toca(void)
{
    static TickType_t ultima = 0;
    if (!toca(&ultima, PID_ACTUAL_MS) && !pid_cambio) return;
    pid_cambio = false;
    ultima = xTaskGetTickCount();
    leer_pid_actual(buf_pid_actual);
    buf_pid_actual[PID_PARAMS_LEN] = id_arranque;
    RCSOFTCHECK(rcl_publish(&pub_pid_actual, &msg_pid_actual, NULL));
}

static void publicar_estado_si_toca(void)
{
    static TickType_t ultima = 0;
    if (!toca(&ultima, ESTADO_PERIODO_MS)) return;

    const int alarma = traccion_alarma();
    const char *estado = traccion_en_falla() ? "FAILSAFE"
                       : alarma >= 0         ? "RUEDA TRABADA"
                       : lazo_rpm_activo()   ? "MOVIENDO"
                       :                       "QUIETO";
#ifdef CONFIG_PROMETEO_LAZO_MODO_POR_LADO
    const char *modo = "por_lado";
#else
    const char *modo = "por_rueda";
#endif
    imu_diagnostico_t d;
    imu_diagnostico(&d);
    int n = snprintf(buf_estado, sizeof(buf_estado),
                     "{\"estado\":\"%s\",\"alarma\":%d,\"modo\":\"%s\",\"cmd_vel\":%lu,"
                     "\"motores\":%lu,\"imu\":\"%s\",\"ancho_efect_mm\":%.1f}",
                     estado, alarma, modo, (unsigned long)cmd_vel_recibidos,
                     (unsigned long)motores_get_status(), imu_estado_nombre(d.estado),
                     ANCHO_EFECT_M * 1000.0f);
    if (n < 0) return;
    if (n >= (int)sizeof(buf_estado)) n = sizeof(buf_estado) - 1;
    msg_estado.data.data = buf_estado;
    msg_estado.data.size = n;
    msg_estado.data.capacity = sizeof(buf_estado);
    RCSOFTCHECK(rcl_publish(&pub_estado, &msg_estado, NULL));
}

// =========================================================
// CREAR / DESTRUIR micro-ROS
// =========================================================
static bool crear_entidades(void)
{
    RCRET(rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator));
    rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
    (void) rmw_uros_set_context_entity_creation_session_timeout(rmw_context, ENTIDAD_TIMEOUT_MS);

    RCRET(rclc_node_init_default(&node, "traccion_test", "prometeo", &support));

    RCRET(rclc_subscription_init_best_effort(&sub_cmd_vel, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
    RCRET(rclc_subscription_init_default(&sub_pid_set, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "traccion_test/pid/set"));
    RCRET(rclc_subscription_init_default(&sub_rumbo_cero, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Empty), "traccion_test/rumbo_cero"));
    RCRET(rclc_subscription_init_default(&sub_imu_calibrar, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Empty), "imu/calibrar"));
    RCRET(rclc_subscription_init_default(&sub_liberar, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Empty), "motores/liberar"));

    // Telemetria rapida: best effort (escuchar con qos_profile_sensor_data / Best Effort en PlotJuggler)
    RCRET(rclc_publisher_init_best_effort(&pub_ruedas, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "traccion_test/ruedas"));
    RCRET(rclc_publisher_init_best_effort(&pub_pid, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "traccion_test/pid"));
    RCRET(rclc_publisher_init_best_effort(&pub_rumbo, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "traccion_test/rumbo"));
    RCRET(rclc_publisher_init_default(&pub_estado, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "traccion_test/estado"));
    RCRET(rclc_publisher_init_default(&pub_pid_actual, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "traccion_test/pid/actual"));

    executor = rclc_executor_get_zero_initialized_executor();
    RCRET(rclc_executor_init(&executor, &support.context, 5, &allocator));   // 5 suscripciones
    RCRET(rclc_executor_add_subscription(&executor, &sub_cmd_vel, &msg_cmd_vel, &cmd_vel_callback, ON_NEW_DATA));
    RCRET(rclc_executor_add_subscription(&executor, &sub_pid_set, &msg_pid_set, &pid_set_callback, ON_NEW_DATA));
    RCRET(rclc_executor_add_subscription(&executor, &sub_rumbo_cero, &msg_rumbo_cero, &rumbo_cero_callback, ON_NEW_DATA));
    RCRET(rclc_executor_add_subscription(&executor, &sub_imu_calibrar, &msg_imu_calibrar, &imu_calibrar_callback, ON_NEW_DATA));
    RCRET(rclc_executor_add_subscription(&executor, &sub_liberar, &msg_liberar, &liberar_callback, ON_NEW_DATA));

    pid_cambio = true;   // al (re)conectar se publican las ganancias en uso
    return true;
}

static void destruir_entidades(void)
{
    rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
    (void) rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

    RCSOFTCHECK(rcl_subscription_fini(&sub_cmd_vel, &node));
    RCSOFTCHECK(rcl_subscription_fini(&sub_pid_set, &node));
    RCSOFTCHECK(rcl_subscription_fini(&sub_rumbo_cero, &node));
    RCSOFTCHECK(rcl_subscription_fini(&sub_imu_calibrar, &node));
    RCSOFTCHECK(rcl_subscription_fini(&sub_liberar, &node));
    RCSOFTCHECK(rcl_publisher_fini(&pub_ruedas, &node));
    RCSOFTCHECK(rcl_publisher_fini(&pub_pid, &node));
    RCSOFTCHECK(rcl_publisher_fini(&pub_rumbo, &node));
    RCSOFTCHECK(rcl_publisher_fini(&pub_estado, &node));
    RCSOFTCHECK(rcl_publisher_fini(&pub_pid_actual, &node));
    RCSOFTCHECK(rclc_executor_fini(&executor));
    RCSOFTCHECK(rcl_node_fini(&node));
    RCSOFTCHECK(rclc_support_fini(&support));
}

// =========================================================
// TAREA DE MICRO-ROS con reconexion (igual que main.c)
// =========================================================
typedef enum { ESPERANDO_AGENTE, AGENTE_DISPONIBLE, CONECTADO, DESCONECTADO } estado_uros_t;

static void micro_ros_task(void *arg)
{
    (void)arg;
    allocator = rcl_get_default_allocator();
    init_options = rcl_get_zero_initialized_init_options();
    RCSOFTCHECK(rcl_init_options_init(&init_options, allocator));
    RCSOFTCHECK(rcl_init_options_set_domain_id(&init_options, ROSDOMAIN_ID));
    rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
    rmw_uros_options_set_udp_address(micro_ros_agent_ip, CONFIG_MICRO_ROS_AGENT_PORT, rmw_options);
    // Clave fija: al reconectar, el agente reemplaza la sesion anterior (y sus nodos y
    // publicadores) en vez de acumular una nueva por cada reconexion
    rmw_uros_options_set_client_key(CLIENT_KEY_TEST_TRACCION, rmw_options);

    // Buffers fijos: sin memoria dinamica. pid/set: quien publique no debe llenar el layout.
    msg_fijo(&msg_ruedas, buf_ruedas, RUEDAS_LEN, RUEDAS_LEN);
    msg_fijo(&msg_pid, buf_pid, PID_LEN, PID_LEN);
    msg_fijo(&msg_rumbo, buf_rumbo, RUMBO_LEN, RUMBO_LEN);
    msg_fijo(&msg_pid_actual, buf_pid_actual, PID_ACTUAL_LEN, PID_ACTUAL_LEN);
    msg_fijo(&msg_pid_set, buf_pid_set, PID_PARAMS_LEN, 0);

    estado_uros_t estado = ESPERANDO_AGENTE;
    int ms_desde_ping = 0;

    while (1) {
        switch (estado) {
        case ESPERANDO_AGENTE:
            if (rmw_uros_ping_agent_options(200, 1, rmw_options) == RMW_RET_OK) {
                ESP_LOGI(TAG, "Agente encontrado");
                estado = AGENTE_DISPONIBLE;
            } else {
                ESP_LOGW(TAG, "Buscando agente en %s:%s ...", micro_ros_agent_ip, CONFIG_MICRO_ROS_AGENT_PORT);
#ifdef CONFIG_PROMETEO_AGENTE_AUTO
                if (red_buscar_agente(rmw_options, micro_ros_agent_ip_buf, sizeof(micro_ros_agent_ip_buf))) {
                    ESP_LOGI(TAG, "Agente encontrado por barrida en %s", micro_ros_agent_ip);
                    estado = AGENTE_DISPONIBLE;
                    break;
                }
                rmw_uros_options_set_udp_address(micro_ros_agent_ip, CONFIG_MICRO_ROS_AGENT_PORT, rmw_options);
#endif
                vTaskDelay(pdMS_TO_TICKS(500));
            }
            break;

        case AGENTE_DISPONIBLE:
            if (crear_entidades()) {
                ESP_LOGI(TAG, "CONECTADO. Escuchando /cmd_vel y traccion_test/pid/set");
                estado = CONECTADO;
                ms_desde_ping = 0;
            } else {
                destruir_entidades();
                estado = ESPERANDO_AGENTE;
            }
            break;

        case CONECTADO:
            if (ms_desde_ping >= PING_PERIODO_MS) {
                ms_desde_ping = 0;
                if (rmw_uros_ping_agent(100, 3) != RMW_RET_OK) {
                    estado = DESCONECTADO;
                    break;
                }
            }
            rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
            publicar_lazo_si_toca();
            publicar_rumbo_si_toca();
            publicar_pid_actual_si_toca();
            publicar_estado_si_toca();
            vTaskDelay(pdMS_TO_TICKS(5));
            ms_desde_ping += 10;
            break;

        case DESCONECTADO:
            ESP_LOGE(TAG, "Agente PERDIDO -> FRENO y reconexion");
            traccion_frenar();
            destruir_entidades();
            estado = ESPERANDO_AGENTE;
            break;
        }
    }
}

void app_main(void)
{
    id_arranque = (float)(esp_random() & 0xFFFFFF);
    motores_init();
    encoders_init();
    traccion_init();          // lazo de rpm + failsafe
    (void) imu_init();        // si no esta, sigue sin rumbo de IMU (NaN)
    xTaskCreate(rumbo_task, "rumbo", RUMBO_TASK_STACK, NULL, RUMBO_TASK_PRIO, NULL);
    ESP_ERROR_CHECK(red_wifi_init());
    xTaskCreate(micro_ros_task, "micro_ros_task", MICRO_ROS_TASK_STACK, NULL, MICRO_ROS_TASK_PRIO, NULL);
}
