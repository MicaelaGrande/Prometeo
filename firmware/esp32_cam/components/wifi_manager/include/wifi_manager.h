#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <stdbool.h>

#include "esp_err.h"

// Arranca el Wi-Fi como cliente del router (no espera a conectarse).
esp_err_t wifi_manager_init(void);

// true si esta conectada al router y tiene IP.
bool wifi_manager_conectado(void);

#endif
