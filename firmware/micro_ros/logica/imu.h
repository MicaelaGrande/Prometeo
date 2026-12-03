/*
 * Angulo del robot sobre el piso (yaw), con la IMU MPU6050.
 *
 * Una tarea propia lee la IMU PROMETEO_IMU_FRECUENCIA_HZ veces por segundo y va sumando
 * el giro (cuentas en imu_calculo.h). Opciones en Kconfig.projbuild, menu "Prometeo - IMU (angulo)".
 *
 * Angulo: grados, -180..180, + = a la izquierda.
 *
 * Calibrar y poner en cero son cosas distintas:
 *   calibrar      = medir el error del giroscopio quieto (la "tara"). El angulo no cambia.
 *   poner en cero = angulo = 0 (en la salida, mirando "adelante").
 * Solo se calibra con el robot quieto: motores en 0 (lo que manda el firmware) y el
 * giroscopio sin variar. Si se mueve, espera y calibra en cuanto quede quieto.
 *
 * Deriva: en cada parada mide cuanto se mueve el angulo con el robot quieto (no corrige
 * nada, solo avisa). Sirve para decidir si hace falta recalibrar durante la partida.
 *
 * Mejoras posibles (no hechas):
 *   - recalibrar sola en las paradas si la deriva lo justifica (descartando saltos grandes)
 *   - pedir que el robot frene para calibrarse si hace mucho que no para
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef enum {
    IMU_APAGADA,      // apagada en menuconfig
    IMU_SIN_IMU,      // no contesto al prender: revisar cables
    IMU_CALIBRANDO,   // primera calibracion: esperando que quede quieto
    IMU_LISTA,        // calibrada: angulo confiable
    IMU_PERDIDA,      // dejo de contestar: angulo no confiable
} imu_estado_t;

typedef struct {
    imu_estado_t estado;
    float deriva_dps;              // ultima deriva medida en una parada (NAN = todavia no midio)
    uint32_t mediciones;           // cuantas veces midio la deriva desde que se calibro
    float segundos_calibrada;      // desde la ultima calibracion buena (0 si no hay)
    float error_estimado_grados;   // |deriva| x segundos_calibrada (NAN si no midio)
} imu_diagnostico_t;

// Busca la IMU y arranca la tarea, que primero calibra (robot quieto 2 s).
// Vuelve enseguida. Si la IMU no contesta, devuelve error y el robot sigue igual.
esp_err_t imu_init(void);

// Pide calibrar de nuevo. Vuelve enseguida: calibra en cuanto el robot este quieto.
// Mientras tanto sigue sumando el giro con la calibracion anterior: el angulo no se corta.
void imu_calibrar(void);

// Angulo = 0. No calibra.
void imu_poner_en_cero(void);

// true si el angulo es confiable (estado IMU_LISTA).
bool imu_lista(void);

// Angulo actual. No tiene sentido si imu_lista() es false.
float imu_angulo_grados(void);

// Estado, deriva y error estimado, para mostrar en el panel.
void imu_diagnostico(imu_diagnostico_t *diag);

// Nombre del estado para mensajes: "LISTA", "CALIBRANDO", etc.
const char *imu_estado_nombre(imu_estado_t estado);
