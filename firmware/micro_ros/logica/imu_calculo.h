/*
 * Cuentas de la IMU: calibracion (donde esta "arriba" y el error del giroscopio) y
 * velocidad de giro del robot sobre el piso. Solo matematica (sin ESP-IDF), asi se prueba
 * en la compu. La usa imu.c.
 *
 * Con el robot quieto, el acelerometro mide solo la gravedad: un vector de ~1 g que apunta
 * para arriba (asi lo mide el chip). Su direccion es "arriba", este como este montada la IMU.
 * El giro del robot sobre el piso (yaw) es la parte del giroscopio que gira alrededor de arriba:
 *     vel_yaw = (giro - error) . arriba        (producto escalar)
 * Positivo = giro a la izquierda (visto desde arriba, contra el reloj).
 */
#pragma once

#include <math.h>
#include <stdbool.h>

// Lo que se va juntando mientras el robot esta quieto
typedef struct {
    double suma_giro[3];
    double suma_acel[3];
    float giro_min[3];     // lo mas bajo y lo mas alto que marco cada eje: si se separan
    float giro_max[3];     // mucho, el robot se esta moviendo
    int muestras;
} imu_cal_suma_t;

// El resultado de calibrar
typedef struct {
    float error_giro_dps[3];   // lo que mide el giroscopio quieto (bias): se resta siempre
    float arriba[3];           // vector de largo 1 que apunta para arriba
    float gravedad_g;          // cuanto midio la gravedad (tendria que dar ~1)
} imu_cal_t;

static inline void imu_cal_empezar(imu_cal_suma_t *s)
{
    for (int i = 0; i < 3; i++) {
        s->suma_giro[i] = 0.0;
        s->suma_acel[i] = 0.0;
    }
    s->muestras = 0;
}

// Agrega una lectura. Devuelve false si con ella algun eje del giroscopio se separo mas de
// quieto_max_dps entre su minimo y su maximo: el robot se esta moviendo. Ahi la suma ya no
// sirve y hay que empezar de nuevo.
static inline bool imu_cal_agregar(imu_cal_suma_t *s, const float giro_dps[3],
                                   const float acel_g[3], float quieto_max_dps)
{
    for (int i = 0; i < 3; i++) {
        if (s->muestras == 0) {
            s->giro_min[i] = giro_dps[i];
            s->giro_max[i] = giro_dps[i];
        } else {
            s->giro_min[i] = fminf(s->giro_min[i], giro_dps[i]);
            s->giro_max[i] = fmaxf(s->giro_max[i], giro_dps[i]);
        }
        if (s->giro_max[i] - s->giro_min[i] > quieto_max_dps) {
            return false;
        }
    }
    for (int i = 0; i < 3; i++) {
        s->suma_giro[i] += giro_dps[i];
        s->suma_acel[i] += acel_g[i];
    }
    s->muestras++;
    return true;
}

// Saca los promedios. Devuelve false si no hay muestras o si la gravedad no dio 1 g +- la
// tolerancia (ej. 0.1 = 10 %): la IMU lee mal o hubo un golpe.
static inline bool imu_cal_terminar(const imu_cal_suma_t *s, float tolerancia_g, imu_cal_t *cal)
{
    if (s->muestras <= 0) {
        return false;
    }
    float acel[3];
    for (int i = 0; i < 3; i++) {
        cal->error_giro_dps[i] = (float)(s->suma_giro[i] / s->muestras);
        acel[i] = (float)(s->suma_acel[i] / s->muestras);
    }
    float largo = sqrtf(acel[0] * acel[0] + acel[1] * acel[1] + acel[2] * acel[2]);
    cal->gravedad_g = largo;
    if (fabsf(largo - 1.0f) > tolerancia_g) {
        return false;
    }
    for (int i = 0; i < 3; i++) {
        cal->arriba[i] = acel[i] / largo;
    }
    return true;
}

// Velocidad de giro del robot sobre el piso (grados/s, + izquierda)
static inline float imu_vel_yaw_dps(const imu_cal_t *cal, const float giro_dps[3])
{
    float vel = 0.0f;
    for (int i = 0; i < 3; i++) {
        vel += (giro_dps[i] - cal->error_giro_dps[i]) * cal->arriba[i];
    }
    return vel;
}

// Deriva: con el robot quieto, cuanto gira el angulo por segundo con la calibracion en uso.
// Usa el promedio del giroscopio de lo juntado en 's'. 0 si no hay muestras.
static inline float imu_deriva_dps(const imu_cal_suma_t *s, const imu_cal_t *cal)
{
    if (s->muestras <= 0) {
        return 0.0f;
    }
    float promedio[3];
    for (int i = 0; i < 3; i++) {
        promedio[i] = (float)(s->suma_giro[i] / s->muestras);
    }
    return imu_vel_yaw_dps(cal, promedio);
}

// Lleva un angulo a -180..180 (ej. 190 -> -170)
static inline float imu_normalizar_grados(float grados)
{
    grados = fmodf(grados + 180.0f, 360.0f);
    if (grados < 0.0f) {
        grados += 360.0f;
    }
    return grados - 180.0f;
}
