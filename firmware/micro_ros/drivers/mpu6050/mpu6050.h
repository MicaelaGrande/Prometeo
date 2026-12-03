/*
 * Driver de la IMU MPU6050 (acelerometro + giroscopio), por I2C.
 *
 * Solo habla con el chip: lo configura y traduce sus bytes a unidades (g y grados/s).
 * No calcula angulos: eso lo hace logica/imu.c.
 * Opciones (pines, direccion, rangos, filtro) en Kconfig.projbuild, aca al lado.
 */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

// Una lectura del chip: los 3 ejes del acelerometro y del giroscopio
typedef struct {
    float acel_g[3];     // aceleracion en x, y, z (g). Quieto mide la gravedad: ~1 g en total
    float giro_dps[3];   // velocidad de giro en x, y, z (grados por segundo)
    bool  saturado;      // true si algun eje llego al tope de su rango: el dato no es confiable
} mpu6050_lectura_t;

// Arranca el bus I2C, chequea que el chip conteste (WHO_AM_I) y lo configura.
// Devuelve ESP_OK, o un error si el chip no responde (cable suelto, otra direccion).
esp_err_t mpu6050_init(void);

// Lee de una vez acelerometro y giroscopio (14 bytes) y los pasa a g y grados/s.
esp_err_t mpu6050_leer(mpu6050_lectura_t *lectura);
