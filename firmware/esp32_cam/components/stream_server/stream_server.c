
#include "stream_server.h"
#include "camera_manager.h"
#include "servo_camara.h"

#include <stdio.h>
#include <stdlib.h>
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "STREAM_SERVER";
static httpd_handle_t server = NULL;          // /stream (puerto 80)
static httpd_handle_t status_server = NULL;   // /status (puerto 81)

#define STREAM_TYPE \
    "multipart/x-mixed-replace;boundary=frame"

#define STREAM_BOUNDARY "\r\n--frame\r\n"

// Tope de imagenes por segundo del video: manda a ritmo parejo y no "lo mas rapido que
// pueda" (menos trabajo y menos calor; el panel y la vision usan hasta 15).
#define STREAM_FPS_MAX     15
#define STREAM_PERIODO_US  (1000000 / STREAM_FPS_MAX)

const char *stream_server_razon_reinicio(void)
{
    switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXT";
    case ESP_RST_SW:        return "SW";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "DESCONOCIDO";
    }
}

// Estado de la placa en JSON: sirve para revisar la camara sin cable serie.
//   curl http://<ip-de-la-camara>:81/status
// rssi_dbm: senal del router como la recibe la camara (mas cerca de 0 = mejor; por debajo
// de -70 el video puede llegar lento). clientes_wifi queda en 0: era del hotspot, se deja
// para no romper el panel.
static esp_err_t status_handler(httpd_req_t *req)
{
    wifi_ap_record_t router = {0};
    int rssi = (esp_wifi_sta_get_ap_info(&router) == ESP_OK) ? router.rssi : 0;

    char json[384];
    snprintf(json, sizeof(json),
             "{\"uptime_s\":%lld,\"ultimo_reinicio\":\"%s\",\"camara\":\"%s\","
             "\"camara_inicios_fallidos\":%u,\"camara_fallos_seguidos\":%u,"
             "\"clientes_wifi\":0,\"rssi_dbm\":%d,\"heap_libre\":%u,\"servo\":%d}\n",
             (long long)(esp_timer_get_time() / 1000000),
             stream_server_razon_reinicio(),
             camera_manager_lista() ? "ok" : "error",
             camera_manager_inicios_fallidos(),
             camera_manager_fallos_seguidos(),
             rssi,
             (unsigned)esp_get_free_heap_size(),
             servo_camara_get());

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

// Servo de la camara:
//   curl "http://<ip-de-la-camara>:81/servo?angulo=120"   mueve a 120 grados (0-180)
//   curl  http://<ip-de-la-camara>:81/servo               solo informa el ultimo angulo pedido
// Siempre contesta {"angulo":N}. Va en el puerto 81 para que ande mientras se mira el video.
static esp_err_t servo_handler(httpd_req_t *req)
{
    char query[48];
    char valor[12];

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "angulo", valor, sizeof(valor)) == ESP_OK) {
        char *fin = NULL;
        long grados = strtol(valor, &fin, 10);

        if (fin == valor || *fin != '\0') {
            httpd_resp_set_status(req, "400 Bad Request");
            return httpd_resp_sendstr(req, "angulo invalido (entero 0-180)\n");
        }
        if (servo_camara_set((int)grados) != ESP_OK) {
            httpd_resp_set_status(req, "503 Service Unavailable");
            return httpd_resp_sendstr(req, "servo no disponible\n");
        }
    }

    char json[32];
    snprintf(json, sizeof(json), "{\"angulo\":%d}\n", servo_camara_get());
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t stream_handler(httpd_req_t *req)
{
    if (!camera_manager_lista()) {
        // La camara todavia no arranco o se esta reiniciando: el cliente reintenta
        httpd_resp_set_status(req, "503 Service Unavailable");
        return httpd_resp_sendstr(req, "camara no disponible\n");
    }

    esp_err_t res = httpd_resp_set_type(req, STREAM_TYPE);

    if (res != ESP_OK) {
        return res;
    }

    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");

    ESP_LOGI(TAG, "Cliente conectado al streaming (tope %d img/s)", STREAM_FPS_MAX);

    int64_t proxima_us = esp_timer_get_time();

    while (1) {
        // Esperar el turno de la proxima imagen. Si la red viene atrasada no se acumulan
        // turnos: se sigue desde ahora (sin rafagas para "recuperar").
        int64_t ahora_us = esp_timer_get_time();
        if (proxima_us > ahora_us) {
            vTaskDelay(pdMS_TO_TICKS((proxima_us - ahora_us + 999) / 1000));
        } else if (ahora_us - proxima_us > STREAM_PERIODO_US) {
            proxima_us = ahora_us;
        }
        proxima_us += STREAM_PERIODO_US;

        camera_fb_t *frame = camera_manager_capture();

        if (frame == NULL) {
            ESP_LOGE(TAG, "No se pudo capturar frame");
            res = ESP_FAIL;
            break;
        }

        if (frame->format != PIXFORMAT_JPEG) {
            ESP_LOGE(TAG, "Frame no es JPEG");
            camera_manager_release(frame);
            res = ESP_FAIL;
            break;
        }

        char header[96];

        int len = snprintf(
            header,
            sizeof(header),
            "Content-Type: image/jpeg\r\n"
            "Content-Length: %u\r\n\r\n",
            (unsigned)frame->len
        );

        if (len < 0 || len >= sizeof(header)) {
            camera_manager_release(frame);
            res = ESP_FAIL;
            break;
        }

        res = httpd_resp_send_chunk(
            req,
            STREAM_BOUNDARY,
            sizeof(STREAM_BOUNDARY) - 1
        );

        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(
                req, header, len
            );
        }

        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(
                req,
                (const char *)frame->buf,
                frame->len
            );
        }

        camera_manager_release(frame);

        if (res != ESP_OK) {
            ESP_LOGW(TAG, "Cliente desconectado");
            break;
        }
    }

    return res;
}

esp_err_t stream_server_start(void)
{
    if (server != NULL) {
        return ESP_OK;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.stack_size = 8192;
    config.send_wait_timeout = 5;

    esp_err_t err = httpd_start(&server, &config);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Error iniciando servidor HTTP");
        return err;
    }

    httpd_uri_t stream_uri = {
        .uri = "/stream",
        .method = HTTP_GET,
        .handler = stream_handler,
        .user_ctx = NULL
    };

    err = httpd_register_uri_handler(server, &stream_uri);

    if (err != ESP_OK) {
        httpd_stop(server);
        server = NULL;
        return err;
    }

    ESP_LOGI(TAG, "Streaming disponible en /stream");

    // /status va en un segundo servidor (puerto 81): el de /stream atiende un pedido a la
    // vez y mientras alguien mira el video no contestaria.
    httpd_config_t cfg_status = HTTPD_DEFAULT_CONFIG();
    cfg_status.server_port = 81;
    cfg_status.ctrl_port = cfg_status.ctrl_port + 1;
    cfg_status.stack_size = 4096;

    httpd_uri_t status_uri = {
        .uri = "/status",
        .method = HTTP_GET,
        .handler = status_handler,
        .user_ctx = NULL
    };

    httpd_uri_t servo_uri = {
        .uri = "/servo",
        .method = HTTP_GET,
        .handler = servo_handler,
        .user_ctx = NULL
    };

    if (httpd_start(&status_server, &cfg_status) == ESP_OK &&
        httpd_register_uri_handler(status_server, &status_uri) == ESP_OK &&
        httpd_register_uri_handler(status_server, &servo_uri) == ESP_OK) {
        ESP_LOGI(TAG, "Estado y servo disponibles en el puerto 81: /status, /servo");
    } else {
        ESP_LOGW(TAG, "No se pudo iniciar /status (el video sigue funcionando)");
    }

    return ESP_OK;
}
