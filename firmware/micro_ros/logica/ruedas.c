#include "ruedas.h"

#include "motores.h"
#include "encoder.h"

// Que motor mueve cada rueda con encoder (segun los nombres del Kconfig).
// VERIFICAR en el robot: con /cmd_vel angular.z > 0, izq tiene que dar - y der +.
static const motor_id_t MOTOR_DE_RUEDA[ENC_CANTIDAD] = {
    [ENC_DEL_IZQ]  = MOTOR_A,
    [ENC_TRAS_IZQ] = MOTOR_B,
    [ENC_DEL_DER]  = MOTOR_C,
    [ENC_TRAS_DER] = MOTOR_D,
};

static float con_signo(encoder_id_t e, float valor)
{
    return (float)motor_get_sentido(MOTOR_DE_RUEDA[e]) * valor;
}

// La libreria de encoders solo da rpm: la velocidad lineal sale de ahi (rpm/60 * perimetro).
#define RUEDA_PERIMETRO_M  (3.14159265f * CONFIG_PROMETEO_DIAMETRO_RUEDA_MM / 1000.0f)

void ruedas_leer(float out[RUEDAS_TELEMETRIA_LEN])
{
    // Una lectura por rueda, con el sentido del motor
    float rpm[ENC_CANTIDAD];
    for (int e = 0; e < ENC_CANTIDAD; e++)
        rpm[e] = con_signo((encoder_id_t)e, encoder_get_rpm((encoder_id_t)e));

    float rpm_izq = (rpm[ENC_DEL_IZQ] + rpm[ENC_TRAS_IZQ]) / 2.0f;
    float rpm_der = (rpm[ENC_DEL_DER] + rpm[ENC_TRAS_DER]) / 2.0f;
    out[0] = rpm_izq / 60.0f * RUEDA_PERIMETRO_M;
    out[1] = rpm_der / 60.0f * RUEDA_PERIMETRO_M;
    out[2] = rpm_izq;
    out[3] = rpm_der;
}
