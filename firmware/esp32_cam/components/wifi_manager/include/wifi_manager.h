#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <stdbool.h>
#include "esp_err.h"

// Busca la red configurada (PROMETEO_RED_SSID) y se une a ella. Solo si no la encuentra,
// o no consigue conectarse, crea el hotspot propio (PROMETEO_WIFI_SSID).
esp_err_t wifi_manager_init(void);

// true = la camara creo su hotspot; false = esta unida a la red externa.
bool wifi_manager_es_hotspot(void);

#endif
