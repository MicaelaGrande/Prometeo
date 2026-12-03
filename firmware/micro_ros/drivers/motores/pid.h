#pragma once
// PID generico de un solo lazo (C puro, sin dependencias del ESP: se prueba en la PC).
//
//   err = setpoint - medida
//   P   = kp * err
//   I  += ki * err * dt                  (anti-windup: integracion condicional + tope)
//   D   = -kd * d(medida)/dt             (derivada de la MEDIDA, filtrada: sin golpe al cambiar el setpoint)
//   FF  = kff * setpoint                 (prealimentacion, 0 = apagada)
//   out = clamp(FF + P + I + D, out_min, out_max)
//
// Unidades cuando la medida son rpm y la salida es duty (0..1):
//   kp [duty/rpm], ki [duty/(rpm*s)], kd [duty*s/rpm], kff [duty/rpm]
#include <stdbool.h>

typedef struct {
    // parametros (se pueden cambiar en caliente; pid_set_gains no borra el estado)
    float kp, ki, kd, kff;
    float out_min, out_max;
    float d_tau;            // constante del filtro de la derivada [s]; 0 = sin filtro
    // estado
    float integ;            // termino integral (ya multiplicado por ki: esta en unidades de salida)
    float d_filt;           // termino derivativo filtrado
    float meas_prev;
    bool  primera;          // true hasta el primer pid_step despues de un reset
    // ultimos terminos, para telemetria
    float p, i, d, ff, out;
} pid_ctrl_t;

void  pid_init(pid_ctrl_t *c, float kp, float ki, float kd, float kff,
               float out_min, float out_max, float d_tau_s);
void  pid_set_gains(pid_ctrl_t *c, float kp, float ki, float kd, float kff);
void  pid_reset(pid_ctrl_t *c);                       // borra integral, derivada y la salida
float pid_step(pid_ctrl_t *c, float setpoint, float medida, float dt);   // dt en segundos
