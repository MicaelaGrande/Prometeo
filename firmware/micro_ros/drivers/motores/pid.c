#include "pid.h"
#include <math.h>

static float limitar(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

void pid_init(pid_ctrl_t *c, float kp, float ki, float kd, float kff,
              float out_min, float out_max, float d_tau_s)
{
    c->kp = kp; c->ki = ki; c->kd = kd; c->kff = kff;
    c->out_min = out_min; c->out_max = out_max;
    c->d_tau = d_tau_s;
    pid_reset(c);
}

void pid_set_gains(pid_ctrl_t *c, float kp, float ki, float kd, float kff)
{
    c->kp = kp; c->ki = ki; c->kd = kd; c->kff = kff;
    // Con las ganancias nuevas la integral actual podria quedar fuera de rango
    c->integ = limitar(c->integ, c->out_min, c->out_max);
}

void pid_reset(pid_ctrl_t *c)
{
    c->integ = 0.0f;
    c->d_filt = 0.0f;
    c->meas_prev = 0.0f;
    c->primera = true;
    c->p = c->i = c->d = c->ff = c->out = 0.0f;
}

float pid_step(pid_ctrl_t *c, float setpoint, float medida, float dt)
{
    if (!(dt > 0.0f) || !isfinite(setpoint) || !isfinite(medida)) return c->out;   // dato malo: se mantiene la salida

    const float err = setpoint - medida;

    // Derivada de la medida (no del error). La primera muestra no tiene previa: D = 0.
    if (c->primera) {
        c->meas_prev = medida;
        c->d_filt = 0.0f;
        c->primera = false;
    } else {
        const float d_crudo = -c->kd * (medida - c->meas_prev) / dt;
        const float a = c->d_tau > 0.0f ? dt / (c->d_tau + dt) : 1.0f;
        c->d_filt += a * (d_crudo - c->d_filt);
        c->meas_prev = medida;
    }

    const float p = c->kp * err;
    const float ff = c->kff * setpoint;

    // Anti-windup: integracion condicional. Si la salida ya esta saturada y el error empuja mas hacia
    // el mismo lado, no se integra. Ademas la integral nunca sale de [out_min, out_max].
    const float integ_nuevo = limitar(c->integ + c->ki * err * dt, c->out_min, c->out_max);
    const float sin_limitar = ff + p + integ_nuevo + c->d_filt;
    const bool satura_arriba = sin_limitar > c->out_max && err > 0.0f;
    const bool satura_abajo  = sin_limitar < c->out_min && err < 0.0f;
    if (!satura_arriba && !satura_abajo) c->integ = integ_nuevo;

    c->p = p; c->i = c->integ; c->d = c->d_filt; c->ff = ff;
    c->out = limitar(ff + p + c->integ + c->d_filt, c->out_min, c->out_max);
    return c->out;
}
