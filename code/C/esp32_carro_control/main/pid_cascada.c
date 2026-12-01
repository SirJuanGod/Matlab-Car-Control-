#include "pid_cascada.h"
#include "pid_params.h"
#include <math.h>

// Estados de los lazos 1 y 2 (integradores del bloque Controlador_PID del .slx)
static float s_thr;   // referencia prefiltrada [rad]
static float s_zd;    // estado del filtro de la derivada [rad]
static float s_xi;    // integral del error de angulo [rad*s]
static float s_uf;    // demanda de PWM filtrada [%]
static float s_xm;    // integral del error del lazo 2 [%*s]

static float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

void pid_cascada_reset(float theta_meas) {
    s_thr = theta_meas;                    // la referencia arranca donde esta la compuerta: sin escalon
    s_zd = theta_meas;                     // derivada = 0
    s_xi = 0.0f;
    s_uf = 0.5f * (MR_U_LO + MR_U_HI);     // centro de la banda: el carro no se mueve al encender
    s_xm = 0.0f;
}

pid_cascada_out_t pid_cascada_step(float theta_cmd, float theta_meas, bool carro_activo, float dt) {
    pid_cascada_out_t out;
    float th = theta_meas, thr = s_thr;

    // ---- Lazo 1: PID de angulo ----
    float e = thr - th;
    float u_d = -PID_KD * PID_N * (th - s_zd);          // Kd*N*s/(s+N) sobre -theta_meas
    out.u_raw = PID_KP * e + PID_KI * s_xi + u_d;
    out.u_pwm = clampf(out.u_raw, PID_PWM_MIN, PID_PWM_MAX);
    out.theta_ref = thr;

    // ---- Lazo 2: PI de punto medio sobre la demanda filtrada ----
    float u_clip = clampf(out.u_raw, MR_U_CLIP_LO, MR_U_CLIP_HI);
    float em = 0.0f;                                     // zona muerta [MR_U_LO, MR_U_HI]
    if (s_uf > MR_U_HI) em = s_uf - MR_U_HI;
    else if (s_uf < MR_U_LO) em = s_uf - MR_U_LO;
    const float dd_lo = (MR_D_INI_M - MR_D_MAX_M) * 100.0f;   // [cm] alejamiento maximo
    const float dd_hi = (MR_D_INI_M - MR_D_MIN_M) * 100.0f;   // [cm] acercamiento maximo
    // [cm] acercamiento pedido (> 0 = avanzar). Con los motores apagados el lazo queda retenido en su
    // ultimo valor: el carro no puede responder, asi que ni el termino P ni la integral deben moverse.
    float dd = carro_activo ? MR_KP * em + MR_KI * s_xm : MR_KI * s_xm;
    dd = clampf(dd, dd_lo, dd_hi);
    out.d_ref_m = MR_D_INI_M - dd / 100.0f;

    // ---- Referencia: gobernador + prefiltro de primer orden con limite de rampa ----
    float r_gov = fminf(theta_cmd, th + PID_GOV_RAD);
    float dthr = clampf((r_gov - thr) / PID_TAU_REF, -PID_REF_RATE, PID_REF_RATE);

    // ---- Integracion de Euler ----
    s_thr = thr + dt * dthr;
    s_xi += dt * (e + (PID_KT / PID_KI) * (out.u_pwm - out.u_raw));   // back-calculation
    s_zd += dt * PID_N * (th - s_zd);
    s_uf += dt * (u_clip - s_uf) / MR_TAU;
    // Anti-windup: la integral se limita para que su aporte no pase de [dd_lo, dd_hi] (como el
    // Integrator con limites del .slx) y se congela con el carro apagado
    if (carro_activo) s_xm = clampf(s_xm + dt * em, dd_lo / MR_KI, dd_hi / MR_KI);
    return out;
}
