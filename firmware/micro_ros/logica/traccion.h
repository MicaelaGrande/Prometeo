/*
 * Traccion: une las ordenes de movimiento del robot (m/s, rad/s) con el lazo de rpm de las
 * 4 ruedas (drivers/motores/lazo_rpm.h). No sabe nada de micro-ROS.
 *
 *   motores_init(); encoders_init();
 *   traccion_init();                 // arranca el lazo de rpm y el failsafe
 *   traccion_set_twist(0.3f, 0.0f);  // 0,3 m/s adelante (alimenta el failsafe)
 *   traccion_frenar();               // freno de emergencia (desde cualquier tarea)
 *
 * FAILSAFE: si el lazo esta andando y no llega ninguna orden por TRACCION_TIMEOUT_MS, frena.
 * La siguiente orden lo vuelve a habilitar.
 */
#pragma once

#include <stdbool.h>

#define TRACCION_TIMEOUT_MS 300   // sin ordenes por mas de esto -> freno

/** @brief Arranca el lazo de rpm (lazo_rpm_init) y la tarea del failsafe. Despues de motores_init() y encoders_init(). */
void traccion_init(void);

/**
 * @brief Movimiento del robot: cinematica diferencial de 4 ruedas (skid-steer) -> rpm de cada rueda.
 * @param v_mps   avance en m/s (+ adelante)
 * @param w_rads  giro en rad/s (+ izquierda)
 * Habilita los motores si estaban frenados (arranque, failsafe, freno de emergencia) y alimenta el failsafe.
 */
void traccion_set_twist(float v_mps, float w_rads);

/** @brief Freno de emergencia inmediato: lazo parado y motores bloqueados hasta la proxima orden. */
void traccion_frenar(void);

/** @brief Suelta la alarma de rueda trabada y desbloquea los motores (quedan parados). Siempre true. */
bool traccion_liberar(void);

/** @brief true si frenó el failsafe (falta de ordenes) y todavia no llego una nueva. */
bool traccion_en_falla(void);

/** @brief Motor que disparo la alarma de rueda trabada del lazo, o -1. */
int traccion_alarma(void);

/** @brief Velocidad MEDIDA con los encoders (ver ruedas_leer): m/s y rad/s (+ adelante, + izquierda). */
void traccion_get_velocidad(float *v_mps, float *w_rads);
