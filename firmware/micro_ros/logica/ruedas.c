#include "ruedas.h"

#include "motores.h"
#include "lazo_rpm.h"
#include "encoder.h"

// Que encoder mide cada motor (segun los nombres del Kconfig).
// VERIFICAR en el robot: con /cmd_vel angular.z > 0, izq tiene que dar - y der +.
static const encoder_id_t ENCODER_DE[CANT_MOTORES] = {
    [MOTOR_A] = ENC_DEL_IZQ,
    [MOTOR_B] = ENC_TRAS_IZQ,
    [MOTOR_C] = ENC_DEL_DER,
    [MOTOR_D] = ENC_TRAS_DER,
};

// rpm de la rueda de ese motor, con el sentido del motor (el encoder tiene un solo canal).
// Con el lazo andando su tarea es la unica que lee los encoders (no tienen candados): se usa
// la medida que guarda el lazo, que ademas ya resuelve el caso de solo encoders traseros.
static float rpm_motor(motor_id_t m, bool lazo)
{
    float rpm;
    if (lazo) {
        lazo_rpm_info_t li;
        lazo_rpm_info(m, &li);
        rpm = li.med;
    } else {
        rpm = encoder_get_rpm(ENCODER_DE[m]);
    }
    return (float)motores_get_sentido(m) * rpm;
}

// La libreria de encoders solo da rpm: la velocidad lineal sale de ahi (rpm/60 * perimetro).
#define RUEDA_PERIMETRO_M  (3.14159265f * CONFIG_PROMETEO_DIAMETRO_RUEDA_MM / 1000.0f)

void ruedas_leer(float out[RUEDAS_TELEMETRIA_LEN])
{
    const bool lazo = lazo_rpm_activo();
    float rpm_izq = (rpm_motor(MOTOR_A, lazo) + rpm_motor(MOTOR_B, lazo)) / 2.0f;
    float rpm_der = (rpm_motor(MOTOR_C, lazo) + rpm_motor(MOTOR_D, lazo)) / 2.0f;
    out[0] = rpm_izq / 60.0f * RUEDA_PERIMETRO_M;
    out[1] = rpm_der / 60.0f * RUEDA_PERIMETRO_M;
    out[2] = rpm_izq;
    out[3] = rpm_der;
}
