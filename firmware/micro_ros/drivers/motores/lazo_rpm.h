#pragma once
// Lazo de velocidad de las 4 ruedas, en UNA tarea propia, con la rpm FILTRADA de los encoders. Dos estructuras
// (Kconfig PROMETEO_LAZO_MODO):
//   - por rueda: un PID por motor (pid.h).
//   - por lado (requiere PROMETEO_LAZO_SOLO_ENC_TRASEROS): un PID de velocidad media de los dos lados y uno de
//     sincronia sobre la diferencia de rpm der - izq, que reparte +-u_w/2 entre los lados. Ata los dos lados
//     tambien durante la subida (rumbo). Si un lado no tiene objetivo o esta frenando se usa el modo por rueda.
// Ademas: rampa del objetivo (PROMETEO_LAZO_RAMPA_RPM_S) y patada de arranque por motor con la rueda quieta
// (PROMETEO_LAZO_ARRANQUE_x_PCT, = M01 del selftest).
//
// La tarea aplica el duty DIRECTO con motores_set_duty() (sin rampa). Como no hay rampa:
//   - La zona muerta del motor se compensa aca: salida del PID 0..1 -> duty ZM + out * (1 - ZM),
//     con ZM = MOTORES_MIN_PWM / MOTORES_PWM_MAX (el mismo mapeo que hacia la rampa: las ganancias valen).
//   - Al cambiar de sentido se frena primero (duty 0) hasta que la rueda casi pare o pase
//     LAZO_RPM_FRENO_MAX_MS; recien ahi se arranca para el otro lado (el encoder no mide sentido).
//
//   motores_init(); encoders_init();
//   lazo_rpm_init();                      // una vez: ganancias de menuconfig y arranca la tarea
//   lazo_rpm_set_obj(MOTOR_A, 60.0f);     // 60 rpm hacia adelante (el signo es el sentido). Activa el lazo
//   ...
//   lazo_rpm_parar();                     // objetivos a 0 y lazo INACTIVO: deja de escribir los motores
//
// Mientras el lazo esta activo la tarea es DUENA de los motores: nadie mas debe llamar a
// motores_set_duty()/motores_ramp_step(). Inactivo, no toca nada.
//
// Los PID corren cada ENC_VENTANA_MIN_MS (Kconfig PROMETEO_ENC_RPM_HZ): es lo que tarda el encoder en dar
// una medida nueva.
// OJO: encoder_get_rpm() no tiene candados. Con el lazo activo, solo esta tarea deberia leer los encoders.
#include <stdbool.h>
#include "motores.h"

#define LAZO_RPM_MAX          200.0f   // tope de la rpm pedida
#define LAZO_RPM_MIN_OBJ      5.0f     // por debajo de esto el objetivo se toma como "parar"
#define LAZO_RPM_QUIETO       3.0f     // rueda con objetivo y por debajo de esto = quieta (alarma / fin del freno)
#define LAZO_RPM_FRENO_MAX_MS 400      // cambio de sentido: maximo tiempo frenando antes de invertir

typedef struct {
    float obj;          // rpm pedida (con signo)
    float med;          // rpm filtrada que midio el encoder (magnitud)
    float med_raw;      // rpm sin filtrar (magnitud)
    float out;          // duty aplicado al motor (con signo, ya con la zona muerta)
    float obj_r;        // objetivo con la rampa (con signo, sin la correccion por lado)
    float p, i, d, ff;  // terminos del PID (magnitud, antes del signo y de la zona muerta)
    float w;            // modo por lado: parte de la sincronia que le toca a este lado (0 en modo por rueda)
} lazo_rpm_info_t;

void  lazo_rpm_init(void);                              // ganancias de menuconfig, objetivos en 0, crea la tarea
void  lazo_rpm_set_obj(int motor, float rpm);           // motor 0..3 o -1 = todos; rpm con signo, 0 = parar. Activa el lazo
float lazo_rpm_get_obj(motor_id_t m);
void  lazo_rpm_set_gains(int motor, float kp, float ki, float kd, float kff);   // motor 0..3 o -1 = todos
void  lazo_rpm_get_gains(motor_id_t m, float *kp, float *ki, float *kd, float *kff);
// Modo por lado (PROMETEO_LAZO_MODO_POR_LADO): con motor = -1, set_gains tambien cambia el PID de velocidad.
// El de sincronia (diferencia de rpm der - izq, salida +-0,25) tiene sus propias ganancias:
void  lazo_rpm_set_gains_w(float kp, float ki);
void  lazo_rpm_get_gains_w(float *kp, float *ki);
// Correccion por lado (%): la rpm que persigue cada PID es |objetivo| * (1 + pct/100). Para compensar que el
// robot tire para un lado con las mismas rpm (diametro de rueda, patinaje, peso). izq = A, B; der = C, D.
// Limitada a +-LAZO_RPM_CORR_MAX_PCT. Arranca con los valores de menuconfig.
#define LAZO_RPM_CORR_MAX_PCT 20.0f
void  lazo_rpm_set_correccion(float izq_pct, float der_pct);
void  lazo_rpm_get_correccion(float *izq_pct, float *der_pct);
void  lazo_rpm_parar(void);                             // objetivos a 0, PID reseteados, alarma borrada, lazo inactivo
bool  lazo_rpm_activo(void);                            // true = la tarea esta escribiendo los motores
void  lazo_rpm_info(motor_id_t m, lazo_rpm_info_t *out);

// Proteccion: motor con objetivo, rueda a menos de LAZO_RPM_QUIETO durante PROMETEO_LAZO_TRABADA_MS ->
// alarma. Con alarma la tarea pone duty 0 en los 4 motores y no corre los PID.
void  lazo_rpm_proteccion(bool activa);                 // arranca activa
bool  lazo_rpm_proteccion_activa(void);
int   lazo_rpm_alarma(void);                            // motor que la disparo, o -1. Se borra con parar() o un objetivo nuevo
