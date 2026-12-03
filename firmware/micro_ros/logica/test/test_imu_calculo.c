/*
 * Pruebas en la compu de logica/imu_calculo.h (solo matematica, sin ESP-IDF).
 * Correr con: firmware/scripts/test_logica.sh
 */
#include <math.h>
#include <stdio.h>

#include "../imu_calculo.h"

static int fallas = 0;
static int pruebas = 0;

#define CERCA(real, esperado, nombre) do {                                          \
    pruebas++;                                                                      \
    double r_ = (real), e_ = (esperado);                                            \
    if (fabs(r_ - e_) > 1e-3) {                                                     \
        printf("FALLA %s: dio %.6f, esperaba %.6f\n", nombre, r_, e_);              \
        fallas++;                                                                   \
    }                                                                               \
} while (0)

#define VERDAD(cond, nombre) do {                                                   \
    pruebas++;                                                                      \
    if (!(cond)) { printf("FALLA %s\n", nombre); fallas++; }                        \
} while (0)

#define QUIETO_MAX 3.0f
#define TOLERANCIA 0.1f

// Calibra con 'n' lecturas iguales (giro y acel fijos). Devuelve lo que da imu_cal_terminar
static bool calibrar_fijo(const float giro[3], const float acel[3], int n, imu_cal_t *cal)
{
    imu_cal_suma_t s;
    imu_cal_empezar(&s);
    for (int i = 0; i < n; i++) {
        imu_cal_agregar(&s, giro, acel, QUIETO_MAX);
    }
    return imu_cal_terminar(&s, TOLERANCIA, cal);
}

static void prueba_plana(void)
{
    const float cero[3] = { 0, 0, 0 };
    const float acel[3] = { 0, 0, 1 };
    imu_cal_t cal;
    VERDAD(calibrar_fijo(cero, acel, 100, &cal), "plana: calibra");
    const float giro[3] = { 0, 0, 10 };
    CERCA(imu_vel_yaw_dps(&cal, giro), 10.0, "plana: 10 en z = yaw 10");
}

static void prueba_dada_vuelta(void)
{
    // IMU montada boca abajo: el robot gira a la izquierda y el chip mide -10 en z
    const float cero[3] = { 0, 0, 0 };
    const float acel[3] = { 0, 0, -1 };
    imu_cal_t cal;
    VERDAD(calibrar_fijo(cero, acel, 100, &cal), "dada vuelta: calibra");
    const float giro[3] = { 0, 0, -10 };
    CERCA(imu_vel_yaw_dps(&cal, giro), 10.0, "dada vuelta: -10 en z = yaw +10");
}

static void prueba_inclinada(void)
{
    // Inclinada 45 grados: arriba = (0.707, 0, 0.707). Un giro de 10 alrededor de arriba
    // se reparte igual entre x y z
    const float cero[3] = { 0, 0, 0 };
    const float acel[3] = { 0.70710678f, 0, 0.70710678f };
    imu_cal_t cal;
    VERDAD(calibrar_fijo(cero, acel, 100, &cal), "inclinada: calibra");
    const float giro[3] = { 7.0710678f, 0, 7.0710678f };
    CERCA(imu_vel_yaw_dps(&cal, giro), 10.0, "inclinada: yaw 10");
}

static void prueba_bias(void)
{
    const float bias[3] = { 0.5f, -0.3f, 0.8f };
    const float acel[3] = { 0, 0, 1 };
    imu_cal_t cal;
    VERDAD(calibrar_fijo(bias, acel, 100, &cal), "bias: calibra");
    CERCA(cal.error_giro_dps[2], 0.8, "bias: guarda el error de z");
    CERCA(imu_vel_yaw_dps(&cal, bias), 0.0, "bias: quieto da yaw 0");
    const float giro[3] = { 0.5f, -0.3f, 10.8f };
    CERCA(imu_vel_yaw_dps(&cal, giro), 10.0, "bias: se resta");
}

static void prueba_gravedad(void)
{
    const float cero[3] = { 0, 0, 0 };
    imu_cal_t cal;
    const float media[3] = { 0, 0, 0.5f };
    VERDAD(!calibrar_fijo(cero, media, 100, &cal), "gravedad 0,5 g: falla");
    const float casi[3] = { 0, 0, 1.05f };
    VERDAD(calibrar_fijo(cero, casi, 100, &cal), "gravedad 1,05 g: pasa con 10 %");
    CERCA(cal.arriba[2], 1.0, "gravedad 1,05 g: arriba queda de largo 1");

    imu_cal_suma_t vacia;
    imu_cal_empezar(&vacia);
    VERDAD(!imu_cal_terminar(&vacia, TOLERANCIA, &cal), "sin muestras: falla");
}

static void prueba_quieto(void)
{
    const float acel[3] = { 0, 0, 1 };
    imu_cal_suma_t s;
    imu_cal_empezar(&s);
    bool todas = true;
    for (int i = 0; i < 400; i++) {
        float ruido = (i % 2 == 0) ? 0.5f : -0.5f;   // +-0,5: max - min = 1 < 3
        const float giro[3] = { 0.8f + ruido, -ruido, 0.3f + ruido };
        todas = todas && imu_cal_agregar(&s, giro, acel, QUIETO_MAX);
    }
    VERDAD(todas, "quieto con ruido +-0,5: acepta las 400");
    VERDAD(s.muestras == 400, "quieto: cuenta 400");

    imu_cal_empezar(&s);
    const float cero[3] = { 0, 0, 0 };
    for (int i = 0; i < 10; i++) {
        imu_cal_agregar(&s, cero, acel, QUIETO_MAX);
    }
    const float empujon[3] = { 0, 0, 5 };
    VERDAD(!imu_cal_agregar(&s, empujon, acel, QUIETO_MAX), "se mueve: 5 despues de 0 corta");
}

static void prueba_deriva(void)
{
    const float bias[3] = { 0, 0, 0.8f };
    const float acel[3] = { 0, 0, 1 };
    imu_cal_t cal;
    calibrar_fijo(bias, acel, 100, &cal);

    imu_cal_suma_t s;
    imu_cal_empezar(&s);
    const float ahora[3] = { 0, 0, 0.85f };   // el bias se corrio 0,05
    for (int i = 0; i < 100; i++) {
        imu_cal_agregar(&s, ahora, acel, QUIETO_MAX);
    }
    CERCA(imu_deriva_dps(&s, &cal), 0.05, "deriva: 0,85 con bias 0,8 = 0,05");

    imu_cal_empezar(&s);
    CERCA(imu_deriva_dps(&s, &cal), 0.0, "deriva: sin muestras = 0");
}

static void prueba_normalizar(void)
{
    CERCA(imu_normalizar_grados(0), 0, "normalizar 0");
    CERCA(imu_normalizar_grados(190), -170, "normalizar 190");
    CERCA(imu_normalizar_grados(-190), 170, "normalizar -190");
    CERCA(imu_normalizar_grados(540), -180, "normalizar 540");
    CERCA(imu_normalizar_grados(90), 90, "normalizar 90");
}

int main(void)
{
    prueba_plana();
    prueba_dada_vuelta();
    prueba_inclinada();
    prueba_bias();
    prueba_gravedad();
    prueba_quieto();
    prueba_deriva();
    prueba_normalizar();

    printf("imu_calculo: %d pruebas, %d fallas\n", pruebas, fallas);
    return fallas == 0 ? 0 : 1;
}
