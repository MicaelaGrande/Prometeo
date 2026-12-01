/*
 * Rumbo con la IMU: mantiene al robot mirando hacia el mismo lado cuando va derecho.
 *
 * Al avanzar sin que nadie pida girar, anota hacia donde mira (angulo de la IMU) y devuelve
 * el giro que hay que SUMAR para seguir mirando hacia ahi, aunque las ruedas patinen.
 * Si el centrado esta corrigiendo (ve las dos paredes), no se mete y toma su rumbo.
 * Se prende en menuconfig: "Prometeo - Rumbo con la IMU" (PROMETEO_RUMBO).
 */
#pragma once

/**
 * @brief Correccion de velocidad angular (rad/s, + izquierda) para mantener el rumbo.
 *        Llamar desde el callback de /cmd_vel, igual que centrado_corregir().
 * @param lineal_mps      Avance pedido (despues del freno de emergencia).
 * @param angular_pedido  Giro pedido por quien maneja (rad/s), SIN la correccion del centrado.
 * @return Lo que hay que SUMAR al giro; 0 si el rumbo no esta activo.
 */
float rumbo_corregir(float lineal_mps, float angular_pedido);