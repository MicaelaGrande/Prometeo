#include "wifi_manager.h"

#include <string.h>

#include "sdkconfig.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_mac.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif_ip_addr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"

static const char *TAG = "WIFI_MANAGER";

#define BIT_CONECTADO   BIT0
#define BUSQUEDAS_RED   3       // la busqueda a veces no ve la red de una: se repite

static EventGroupHandle_t s_eventos;
static volatile bool s_reconectar = false;   // cliente de la red: reintentar si se corta
static bool s_es_hotspot = false;

static void wifi_event_handler(
    void *arg,
    esp_event_base_t base,
    int32_t id,
    void *data)
{
    static uint32_t cortes = 0;

    if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *e = data;
        ESP_LOGI(TAG, "Cliente conectado: " MACSTR " (aid=%d)",
                 MAC2STR(e->mac), e->aid);
    }
    else if (base == WIFI_EVENT && id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *e = data;
        ESP_LOGW(TAG, "Cliente desconectado: " MACSTR " (aid=%d)",
                 MAC2STR(e->mac), e->aid);
    }
    else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_eventos, BIT_CONECTADO);
        if (s_reconectar) {
            if (cortes++ % 20 == 0) {   // no llenar el log: solo avisa cada tanto
                ESP_LOGW(TAG, "Sin conexion a '%s': reintentando (intentos: %u)",
                         CONFIG_PROMETEO_RED_SSID, (unsigned)cortes);
            }
            esp_wifi_connect();
        }
    }
    else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        cortes = 0;
        ESP_LOGI(TAG, "Conectada a '%s'. IP de la camara: " IPSTR,
                 CONFIG_PROMETEO_RED_SSID, IP2STR(&e->ip_info.ip));
        xEventGroupSetBits(s_eventos, BIT_CONECTADO);
    }
}

// Busca la red externa (solo ese SSID). true si aparece en alguna de las busquedas.
static bool red_disponible(void)
{
    wifi_scan_config_t busqueda = {
        .ssid = (uint8_t *)CONFIG_PROMETEO_RED_SSID,
        .show_hidden = true,
    };

    for (int i = 0; i < BUSQUEDAS_RED; i++) {
        uint16_t encontradas = 0;
        if (esp_wifi_scan_start(&busqueda, true) == ESP_OK) {
            esp_wifi_scan_get_ap_num(&encontradas);
            esp_wifi_clear_ap_list();
        }
        if (encontradas > 0) {
            return true;
        }
    }
    return false;
}

// Se une a la red externa. true si consigue IP dentro de PROMETEO_RED_ESPERA_S.
// Si lo logra, queda reconectandose sola para siempre si el router se corta.
static bool conectar_red(void)
{
    wifi_config_t sta = { 0 };
    strlcpy((char *)sta.sta.ssid, CONFIG_PROMETEO_RED_SSID, sizeof(sta.sta.ssid));
    strlcpy((char *)sta.sta.password, CONFIG_PROMETEO_RED_PASSWORD, sizeof(sta.sta.password));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta));

    s_reconectar = true;
    esp_wifi_connect();

    EventBits_t bits = xEventGroupWaitBits(s_eventos, BIT_CONECTADO, pdFALSE, pdTRUE,
                                           pdMS_TO_TICKS(CONFIG_PROMETEO_RED_ESPERA_S * 1000));
    if (bits & BIT_CONECTADO) {
        // Sin ahorro de energia: si no, la radio duerme entre escuchas y el video se traba
        esp_wifi_set_ps(WIFI_PS_NONE);
        return true;
    }

    s_reconectar = false;
    esp_wifi_disconnect();
    return false;
}

// Crea el hotspot propio. Los clientes reciben IP por DHCP; la camara queda en 192.168.4.1.
static esp_err_t iniciar_hotspot(void)
{
    if (strlen(CONFIG_PROMETEO_WIFI_PASSWORD) > 0 && strlen(CONFIG_PROMETEO_WIFI_PASSWORD) < 8) {
        ESP_LOGE(TAG, "La contrasena del hotspot debe tener al menos 8 caracteres");
        return ESP_ERR_INVALID_ARG;
    }

    wifi_config_t wifi_config = {
        .ap = {
            .channel = CONFIG_PROMETEO_WIFI_CHANNEL,
            .max_connection = CONFIG_PROMETEO_WIFI_MAX_CLIENTES,
            .authmode = WIFI_AUTH_WPA2_PSK,
        }
    };

    strlcpy((char *)wifi_config.ap.ssid, CONFIG_PROMETEO_WIFI_SSID,
            sizeof(wifi_config.ap.ssid));
    wifi_config.ap.ssid_len = strlen((char *)wifi_config.ap.ssid);
    strlcpy((char *)wifi_config.ap.password, CONFIG_PROMETEO_WIFI_PASSWORD,
            sizeof(wifi_config.ap.password));

    if (strlen(CONFIG_PROMETEO_WIFI_PASSWORD) == 0) {
        wifi_config.ap.authmode = WIFI_AUTH_OPEN;
    }

    ESP_ERROR_CHECK(esp_wifi_stop());
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(CONFIG_PROMETEO_WIFI_TX_POWER_DBM * 4));
    s_es_hotspot = true;

    esp_netif_ip_info_t ip;
    esp_netif_t *ap = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (ap && esp_netif_get_ip_info(ap, &ip) == ESP_OK) {
        ESP_LOGI(TAG, "Hotspot '%s' activo (canal %d, %d dBm). IP de la camara: " IPSTR,
                 CONFIG_PROMETEO_WIFI_SSID, CONFIG_PROMETEO_WIFI_CHANNEL,
                 CONFIG_PROMETEO_WIFI_TX_POWER_DBM, IP2STR(&ip.ip));
    }
    return ESP_OK;
}

bool wifi_manager_es_hotspot(void)
{
    return s_es_hotspot;
}

// Inicializacion de Wi-Fi: primero intenta unirse a la red externa (PROMETEO_RED_SSID).
// El hotspot propio se crea SOLO si esa red no aparece o no se logra conectar.
esp_err_t wifi_manager_init(void)
{
    esp_err_t err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }

    if (err != ESP_OK) {
        return err;
    }

    s_eventos = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL));

    if (strlen(CONFIG_PROMETEO_RED_SSID) == 0) {
        ESP_LOGI(TAG, "Sin red externa configurada: se crea el hotspot");
        return iniciar_hotspot();
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(CONFIG_PROMETEO_WIFI_TX_POWER_DBM * 4));

    ESP_LOGI(TAG, "Buscando la red '%s'...", CONFIG_PROMETEO_RED_SSID);
    if (!red_disponible()) {
        ESP_LOGW(TAG, "La red '%s' no aparece: se crea el hotspot", CONFIG_PROMETEO_RED_SSID);
        return iniciar_hotspot();
    }

    if (!conectar_red()) {
        ESP_LOGW(TAG, "La red '%s' esta pero no hubo conexion en %d s (contrasena?): se crea el hotspot",
                 CONFIG_PROMETEO_RED_SSID, CONFIG_PROMETEO_RED_ESPERA_S);
        return iniciar_hotspot();
    }

    return ESP_OK;
}
