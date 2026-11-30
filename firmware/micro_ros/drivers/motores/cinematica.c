
// ===== CINEMÁTICA DIFERENCIAL (4 ruedas, skid-steer) =====
// Las ruedas de cada lado giran juntas. Al girar patinan, por eso el ancho
// efectivo es mayor que el real: se corrige con PROMETEO_TURN_FACTOR_PCT.
#define ANCHO_EFECT_M (CONFIG_PROMETEO_WHEEL_SEPARATION_MM / 1000.0f * CONFIG_PROMETEO_TURN_FACTOR_PCT / 100.0f)

// Velocidad de cada rueda (m/s, con signo) para un movimiento del robot.
// Siempre las 4 ruedas; las de un lado piden lo mismo. Al girar (w != 0) el giro se refuerza
// PROMETEO_TURN_BOOST_PCT % (mas duty, mas giro) para vencer el patinaje.
// Si un lado se pasa de VEL_MAX se escala todo: se conserva el radio de giro.
#define GIRO_MIN_RADS 0.01f   // por debajo de esto se considera recto
#define GIRO_DUTY_MIN (CONFIG_PROMETEO_TURN_MIN_DUTY_PCT / 100.0f)
void motores_twist_a_ruedas(float v_mps, float w_rads, float v_rueda_mps[CANT_MOTORES])
{
    bool girando = fabsf(w_rads) > GIRO_MIN_RADS;
    if (girando) w_rads *= 1.0f + CONFIG_PROMETEO_TURN_BOOST_PCT / 100.0f;

    float v_izq = v_mps - w_rads * ANCHO_EFECT_M / 2.0f;
    float v_der = v_mps + w_rads * ANCHO_EFECT_M / 2.0f;

    // Al girar EN EL LUGAR las 4 ruedas patinan: con poco duty no se mueven. Se sube el lado
    // mas rapido hasta PROMETEO_TURN_MIN_DUTY_PCT (y el otro en proporcion: se conserva el
    // radio de giro). Solo si los lados van en sentido contrario: si el robot avanza y gira
    // un poco (por ejemplo una correccion de centrado) no se toca, o saldria disparado.
    float mayor = fmaxf(fabsf(v_izq), fabsf(v_der)) / VEL_MAX_MPS;
    bool en_el_lugar = girando && (v_izq * v_der <= 0.0f);
    if (en_el_lugar && mayor > 0.0f && mayor < GIRO_DUTY_MIN) {
        v_izq *= GIRO_DUTY_MIN / mayor;
        v_der *= GIRO_DUTY_MIN / mayor;
        mayor = GIRO_DUTY_MIN;
    }
    if (mayor > 1.0f) {
        v_izq /= mayor;
        v_der /= mayor;
    }
    for (int i = 0; i < 2; i++) {
        v_rueda_mps[lado_izq[i]] = v_izq;
        v_rueda_mps[lado_der[i]] = v_der;
    }
}

// Pone la velocidad de CADA rueda por separado y alimenta el failsafe. El duty inicial sale de
// VEL_MAX; el lazo de encoders (si esta prendido) lo corrige rueda por rueda.
void motores_set_ruedas(const float v_rueda_mps[CANT_MOTORES])
{
    for (int m = 0; m < CANT_MOTORES; m++) {
        float v = v_rueda_mps[m];
        if (isnan(v)) v = 0.0f;
        float duty = v / VEL_MAX_MPS;
        motores_single_set_obj((motor_id_t)m, duty);
#ifdef CONFIG_PROMETEO_MOTORES_SPEED_LOOP
        vel_obj[m] = fabsf(objetivo[m]) * VEL_MAX_MPS;   // ya con el limite de -1..1
#endif
    }
    ultima_orden_us = (uint32_t)esp_timer_get_time();
    en_falla = false;
}

void motores_set_twist(float v_mps, float w_rads)
{
    float v[CANT_MOTORES];
    motores_twist_a_ruedas(v_mps, w_rads, v);
    motores_set_ruedas(v);
}

// Velocidad estimada a partir del duty que se está aplicando (no hay encoders):
// replica la zona muerta de aplicar() y usa la misma cinemática que motores_set_twist().
static float velocidad_motor_mps(motor_id_t m)
{
    float a = actual[m];
    float mag = (a < 0) ? -a : a;
    if (mag <= 0.001f) return 0.0f;
    float v = (ZONA_MUERTA + mag * (1.0f - ZONA_MUERTA)) * VEL_MAX_MPS;
    // 'invertido' ya está compensado en aplicar(): la rueda gira físicamente según el signo de 'actual'
    if (a < 0) v = -v;
    return v;
}

void motores_get_velocidad(float *v_mps, float *w_rads)
{
    float vi = 0, vd = 0;
    int n = sizeof(lado_izq) / sizeof(lado_izq[0]);
    for (int i = 0; i < n; i++) {
        vi += velocidad_motor_mps(lado_izq[i]);
        vd += velocidad_motor_mps(lado_der[i]);
    }
    vi /= n;
    vd /= n;
    *v_mps  = (vi + vd) / 2.0f;
    *w_rads = (vd - vi) / ANCHO_EFECT_M;
}
