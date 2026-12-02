#ifndef PID_CASCADA_H
#define PID_CASCADA_H

#include <stdbool.h>
#include <stdint.h>

/**
 * Lazos 1 y 2 de la cascada, igual al bloque Controlador_PID de modelo_miso_compuerta.slx
 * y a code/MATLAB/pid_cascada.m:
 *   Lazo 1  Control de angulo: theta_ref - theta_meas -> PWM del ventilador. Tres leyes a elegir
 *           (ctrl_tipo_t). La referencia pasa antes por el gobernador y un prefiltro de primer
 *           orden con limite de rampa.
 *   Lazo 2  PI de punto medio: demanda de PWM del lazo 1 -> d_ref del carro. Solo actua cuando la
 *           demanda sale de [MR_U_LO, MR_U_HI]: acerca el carro si el ventilador no alcanza y lo
 *           aleja si le sobra. Es el mismo con cualquier controlador del lazo 1.
 * El lazo 3 (PID de posicion del carro) esta en car_controller.c.
 * Ganancias en pid_params.h (generado por code/MATLAB/exportar_pid_c.m).
 */

/** Controlador del lazo 1 (el mismo numero que ctrl_tipo en init_parametros.m). */
typedef enum {
    CTRL_PID = 1,              // PID paralelo, D sobre la medida, anti-windup por back-calculation
    CTRL_ADELANTO_ATRASO = 2,  // compensador de adelanto-atraso + prealimentacion de gravedad
    CTRL_ESTADOS = 3,          // realimentacion de estados por ubicacion de polos + accion integral
} ctrl_tipo_t;

typedef struct {
    float u_pwm;      // PWM del ventilador saturado [PID_PWM_MIN, PID_PWM_MAX] %
    float u_raw;      // demanda del lazo 1 antes de saturar [%]
    float d_ref_m;    // consigna de distancia para el lazo 3 [m]
    float theta_ref;  // referencia prefiltrada que sigue el lazo 1 [rad]
} pid_cascada_out_t;

/**
 * @brief Reinicia los estados (integrales, filtros, referencia) en reposo.
 *        Llamar al arrancar y mientras el ventilador este deshabilitado. Conserva el tipo elegido.
 * @param theta_meas Angulo medido actual [rad].
 */
void pid_cascada_reset(float theta_meas);

/**
 * @brief Cambia el controlador del lazo 1 sin salto en el PWM (bumpless): en el ciclo siguiente
 *        el estado integral del nuevo controlador se ajusta para que arranque con el ultimo PWM.
 *        Un tipo fuera de [1, 3] se toma como CTRL_PID.
 */
void pid_cascada_set_tipo(ctrl_tipo_t tipo);

/** @brief Controlador del lazo 1 en uso. */
ctrl_tipo_t pid_cascada_get_tipo(void);

/**
 * @brief Un paso de los lazos 1 y 2 (Euler, periodo dt).
 * @param theta_cmd    Consigna de angulo pedida por el usuario [rad].
 * @param theta_meas   Angulo medido por el potenciometro [rad].
 * @param d_m          Distancia carro-compuerta estimada [m] (prealimentacion del adelanto-atraso).
 * @param carro_activo Motores habilitados: si no, la integral del lazo 2 se congela.
 * @param dt           Periodo de muestreo [s].
 */
pid_cascada_out_t pid_cascada_step(float theta_cmd, float theta_meas, float d_m, bool carro_activo, float dt);

#endif // PID_CASCADA_H
