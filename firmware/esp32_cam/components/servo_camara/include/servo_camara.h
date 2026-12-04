#ifndef SERVO_CAMARA_H
#define SERVO_CAMARA_H

#include "esp_err.h"

// Servo (tipo MG90S/SG90) de la ESP32-CAM, señal en el GPIO 14.
// Usa LEDC_TIMER_1 / CANAL_1 (el timer 0 / canal 0 es el reloj del sensor de la camara).
// Conexion: señal a GPIO14, rojo a 5 V (fuente aparte), marron a GND comun.

esp_err_t servo_camara_init(void);

// Mueve el servo a `grados` (se limita a 0-180). ESP_ERR_INVALID_STATE si no se inicio.
esp_err_t servo_camara_set(int grados);

// Ultimo angulo pedido (el servo no informa su posicion real).
int servo_camara_get(void);

#endif
