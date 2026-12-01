#ifndef PID_CASCADA_H
#define PID_CASCADA_H

#include <stdbool.h>

/**
 * Lazos 1 y 2 de la cascada de PID, igual al bloque Controlador_PID de modelo_miso_compuerta.slx
 * y a code/MATLAB/pid_cascada.m:
 *   Lazo 1  PID de angulo: theta_ref - theta_meas -> PWM del ventilador. Paralelo, derivada sobre
 *           la medida con filtro N, anti-windup por back-calculation. La referencia pasa antes por
 *           el gobernador y un prefiltro de primer orden con limite de rampa.
 *   Lazo 2  PI de punto medio: demanda de PWM del lazo 1 -> d_ref del carro. Solo actua cuando la
 *           demanda sale de [MR_U_LO, MR_U_HI]: acerca el carro si el ventilador no alcanza y lo
 *           aleja si le sobra.
 * El lazo 3 (PID de posicion del carro) esta en car_controller.c.
 * Ganancias en pid_params.h (generado por code/MATLAB/exportar_pid_c.m).
 */

typedef struct {
    float u_pwm;      // PWM del ventilador saturado [PID_PWM_MIN, PID_PWM_MAX] %
    float u_raw;      // demanda del PID antes de saturar [%]
    float d_ref_m;    // consigna de distancia para el lazo 3 [m]
    float theta_ref;  // referencia prefiltrada que sigue el PID [rad]
} pid_cascada_out_t;

/**
 * @brief Reinicia los estados (integrales, filtros, referencia) en reposo.
 *        Llamar al arrancar y mientras el ventilador este deshabilitado.
 * @param theta_meas Angulo medido actual [rad].
 */
void pid_cascada_reset(float theta_meas);

/**
 * @brief Un paso de los lazos 1 y 2 (Euler, periodo dt).
 * @param theta_cmd    Consigna de angulo pedida por el usuario [rad].
 * @param theta_meas   Angulo medido por el potenciometro [rad].
 * @param carro_activo Motores habilitados: si no, la integral del lazo 2 se congela.
 * @param dt           Periodo de muestreo [s].
 */
pid_cascada_out_t pid_cascada_step(float theta_cmd, float theta_meas, bool carro_activo, float dt);

#endif // PID_CASCADA_H
