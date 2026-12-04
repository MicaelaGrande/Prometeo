#include "wifi_manager.h"

#include <string.h>

#include "sdkconfig.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif_ip_addr.h"

static const char *TAG = "WIFI_MANAGER";

static volatile bool s_conectado = false;

// Eventos de Wi-Fi: conecta al arrancar, reconecta siempre que se corta (nunca se rinde)
// y avisa cuando el router le da la IP.
static void wifi_event_handler(
    void *arg,
    esp_event_base_t base,
    int32_t id,
    void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        ESP_LOGI(TAG, "Conectando a la red '%s'...", CONFIG_PROMETEO_WIFI_SSID);
        esp_wifi_connect();
    }
    else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *e = data;
        if (s_conectado) {
            ESP_LOGW(TAG, "Se corto el Wi-Fi (motivo %d). Reconectando...", e->reason);
        } else {
            ESP_LOGW(TAG, "No se pudo conectar a '%s' (motivo %d). Reintentando...",
                     CONFIG_PROMETEO_WIFI_SSID, e->reason);
        }
        s_conectado = false;
        esp_wifi_connect();
    }
    else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        s_conectado = true;
        ESP_LOGI(TAG, "Conectada a '%s'. IP de la camara: " IPSTR,
                 CONFIG_PROMETEO_WIFI_SSID, IP2STR(&e->ip_info.ip));
    }
}

bool wifi_manager_conectado(void)
{
    return s_conectado;
}

// Inicializacion de Wi-Fi: la camara se conecta como cliente al router de la red del
// robot (CONFIG_PROMETEO_WIFI_SSID) y el router le da la IP por DHCP.
// No espera a estar conectada: vuelve enseguida y la conexion sigue en segundo plano,
// reintentando para siempre (asi el servidor de video arranca igual y queda listo en
// cuanto hay red).
esp_err_t wifi_manager_init(void)
{
    if (strlen(CONFIG_PROMETEO_WIFI_PASSWORD) > 0 &&
        strlen(CONFIG_PROMETEO_WIFI_PASSWORD) < 8) {
        ESP_LOGE(TAG, "La contrasena del Wi-Fi debe tener al menos 8 caracteres (o vacia)");
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }

    if (err != ESP_OK) {
        return err;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL));

    wifi_config_t wifi_config = { 0 };
    strlcpy((char *)wifi_config.sta.ssid, CONFIG_PROMETEO_WIFI_SSID,
            sizeof(wifi_config.sta.ssid));
    strlcpy((char *)wifi_config.sta.password, CONFIG_PROMETEO_WIFI_PASSWORD,
            sizeof(wifi_config.sta.password));
    wifi_config.sta.threshold.authmode =
        strlen(CONFIG_PROMETEO_WIFI_PASSWORD) ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    // Sin ahorro de energia: la radio queda siempre encendida. Consume algo mas en
    // promedio, pero el video sale sin las demoras de despertar la radio.
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    // Potencia de transmision (la unidad es 0,25 dBm). Mas potencia = mejor senal hacia
    // el router, pero picos de corriente mas altos.
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(CONFIG_PROMETEO_WIFI_TX_POWER_DBM * 4));

    ESP_LOGI(TAG, "Wi-Fi cliente de '%s', %d dBm, sin ahorro de energia",
             CONFIG_PROMETEO_WIFI_SSID, CONFIG_PROMETEO_WIFI_TX_POWER_DBM);

    return ESP_OK;
}
