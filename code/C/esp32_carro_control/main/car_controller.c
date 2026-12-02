#include "car_controller.h"
#include "pid_cascada.h"
#include "pid_params.h"
#include <math.h>

#define DEG2RAD 0.0174532925f

// Lazo 3: PID de posicion del carro (ganancias en pid_params.h: CAR_KP, CAR_KI, CAR_KD)
static const float DEADBAND_M = 0.010f;   // 10 mm: el ruido/deriva de la IMU no debe mover el carro
// Los motores solo vencen la friccion con >= 80 % de PWM, asi que cualquier u_car pequeno produce un
// arranque brusco. Histeresis: se encienden con |u| >= U_CAR_ON y se apagan con |u| < U_CAR_OFF.
static const float U_CAR_ON = 8.0f;       // %
static const float U_CAR_OFF = 4.0f;      // %
static bool s_car_moving = false;
static const float INT_DIST_LIM = 30.0f / CAR_KI; // integral limitada a +-30 %, como el .slx

static float s_int_error_dist = 0.0f;

void car_controller_init(float theta_meas_deg) {
    s_int_error_dist = 0.0f;
    s_car_moving = false;
    pid_cascada_reset(theta_meas_deg * DEG2RAD);
}

void car_controller_set_tipo(uint8_t tipo) {
    pid_cascada_set_tipo((ctrl_tipo_t)tipo);   // valida el rango; sin salto en el PWM
}

uint8_t car_controller_get_tipo(void) {
    return (uint8_t)pid_cascada_get_tipo();
}

controller_output_t car_controller_step(float d_est_cm,
                                        float v_est_ms,
                                        float theta_meas_deg,
                                        float theta_ref_deg,
                                        bool fan_on,
                                        bool motors_on,
                                        float dt_s)
{
    controller_output_t out;

    // 1. Lazos 1 y 2: control de angulo (PID, adelanto-atraso o estados) -> PWM del ventilador;
    //    PI de punto medio -> consigna de distancia
    float d_ref_m = d_est_cm / 100.0f; // ventilador apagado: el carro se queda donde esta
    out.u_fan_percent = 0.0f;
    if (fan_on) {
        pid_cascada_out_t pc = pid_cascada_step(theta_ref_deg * DEG2RAD, theta_meas_deg * DEG2RAD,
                                                d_est_cm / 100.0f, motors_on, dt_s);
        out.u_fan_percent = pc.u_pwm;
        d_ref_m = pc.d_ref_m;
    } else {
        pid_cascada_reset(theta_meas_deg * DEG2RAD); // sin acumular error: arranca suave al encender
    }
    out.d_ref_cm = d_ref_m * 100.0f;

    // 2. Lazo 3: posicion del carro. e_a = d_est - d_ref (> 0 pide avanzar), derivada sobre v
    float e_dist_m = (d_est_cm - out.d_ref_cm) / 100.0f;
    out.error_dist_cm = d_est_cm - out.d_ref_cm;
    bool en_banda = fabsf(e_dist_m) < DEADBAND_M;
    if (en_banda) e_dist_m = 0.0f;

    if (motors_on && !en_banda) {
        // Dentro de la banda muerta la integral se congela: si siguiera acumulando
        // terminaria disparando un avance aunque el carro ya este en su sitio
        s_int_error_dist += e_dist_m * dt_s;
        if (s_int_error_dist > INT_DIST_LIM) s_int_error_dist = INT_DIST_LIM;
        if (s_int_error_dist < -INT_DIST_LIM) s_int_error_dist = -INT_DIST_LIM;
    } else if (!motors_on) {
        s_int_error_dist = 0.0f;
    }

    float u_car = CAR_KP * e_dist_m + CAR_KI * s_int_error_dist - CAR_KD * v_est_ms;
    if (u_car > 100.0f) u_car = 100.0f;
    if (u_car < -100.0f) u_car = -100.0f;

    // Histeresis de arranque/parada de los motores
    float mag = fabsf(u_car);
    if (!motors_on || en_banda) {
        s_car_moving = false;
    } else if (s_car_moving) {
        if (mag < U_CAR_OFF) s_car_moving = false;
    } else if (mag >= U_CAR_ON) {
        s_car_moving = true;
    }
    out.u_car_percent = s_car_moving ? u_car : 0.0f;

    // Proteccion contra NaN / Inf (p. ej. una consigna corrupta): actuadores al minimo seguro
    if (!isfinite(out.u_fan_percent)) {
        out.u_fan_percent = fan_on ? PID_PWM_MIN : 0.0f;
        pid_cascada_reset(theta_meas_deg * DEG2RAD);
    }
    if (!isfinite(out.u_car_percent)) {
        out.u_car_percent = 0.0f;
        s_int_error_dist = 0.0f;
    }
    return out;
}
