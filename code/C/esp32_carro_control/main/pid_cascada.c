#include "pid_cascada.h"
#include "pid_params.h"
#include <math.h>

// Estados de los lazos 1 y 2 (integradores del bloque Controlador_PID del .slx)
static float s_thr;   // referencia prefiltrada [rad]
static float s_zd;    // estado del filtro de la derivada [rad] (PID y realimentacion de estados)
static float s_xi;    // integral del error de angulo [rad*s] (PID y realimentacion de estados)
static float s_xl;    // estado del adelanto (adelanto-atraso)
static float s_xg;    // estado del atraso (adelanto-atraso)
static float s_vh;    // estado del ventilador estimado con su modelo 1/(tau s + 1) [%]
static float s_uf;    // demanda de PWM filtrada [%]
static float s_xm;    // integral del error del lazo 2 [%*s]
static float s_u_prev;           // ultimo PWM aplicado [%] (para el cambio sin salto)
static bool s_igualar = false;   // ajustar el estado integral en el proximo paso (cambio de tipo)
static ctrl_tipo_t s_tipo = (ctrl_tipo_t)CTRL_TIPO_DEFECTO;

static float clampf(float x, float lo, float hi) {
    return x < lo ? lo : (x > hi ? hi : x);
}

void pid_cascada_reset(float theta_meas) {
    s_thr = theta_meas;                    // la referencia arranca donde esta la compuerta: sin escalon
    s_zd = theta_meas;                     // derivada = 0
    s_xi = 0.0f;
    s_xl = 0.0f;
    s_xg = 0.0f;
    s_vh = 0.0f;                           // ventilador apagado
    s_uf = 0.5f * (MR_U_LO + MR_U_HI);     // centro de la banda: el carro no se mueve al encender
    s_xm = 0.0f;
    s_u_prev = 0.0f;
    s_igualar = false;                     // tras un reinicio no hay PWM previo que conservar
}

void pid_cascada_set_tipo(ctrl_tipo_t tipo) {
    if (tipo != CTRL_PID && tipo != CTRL_ADELANTO_ATRASO && tipo != CTRL_ESTADOS) tipo = CTRL_PID;
    if (tipo == s_tipo) return;
    s_tipo = tipo;
    s_xl = 0.0f;                           // el adelanto arranca sin historia
    s_igualar = (s_u_prev > 0.0f);         // solo si el ventilador estaba controlando
}

ctrl_tipo_t pid_cascada_get_tipo(void) {
    return s_tipo;
}

pid_cascada_out_t pid_cascada_step(float theta_cmd, float theta_meas, float d_m, bool carro_activo, float dt) {
    pid_cascada_out_t out;
    float th = theta_meas, thr = s_thr;
    float e = thr - th;
    float w_hat = PID_N * (th - s_zd);                   // derivada filtrada N s/(s+N) de theta_meas

    // ---- Lazo 1: control de angulo. u_raw = u_base + termino integral ----
    // El termino integral (xi o el estado del atraso) es el que se ajusta al cambiar de tipo.
    float u_base, y1 = 0.0f;
    if (s_tipo == CTRL_ADELANTO_ATRASO) {
        // Prealimentacion de gravedad: PWM de equilibrio u_eq(theta_ref, d) del modelo
        float d = clampf(d_m, 0.03f, 0.30f);
        float r = d / FF_D0_M;
        float u_ff = FF_MGL_KM * sinf(thr) * r * r;
        y1 = LL_K * (e + (LL_ZL - LL_PL) * s_xl);        // adelanto K (s+zl)/(s+pl) sobre el error
        u_base = u_ff + y1;
        if (s_igualar) s_xg = clampf((s_u_prev - u_base) / (LL_ZG - LL_PG), -LL_XG_LIM, LL_XG_LIM);
        out.u_raw = u_base + (LL_ZG - LL_PG) * s_xg;     // atraso (s+zg)/(s+pg) = 1 + (zg-pg)/(s+pg)
    } else if (s_tipo == CTRL_ESTADOS) {
        // u = ki*xi - k1*theta - k2*omega_hat - k3*v_fan_hat
        u_base = -EP_K1 * th - EP_K2 * w_hat - EP_K3 * s_vh;
        if (s_igualar) s_xi = (s_u_prev - u_base) / EP_KI;
        out.u_raw = u_base + EP_KI * s_xi;
    } else {
        u_base = PID_KP * e - PID_KD * w_hat;            // derivada sobre la medida
        if (s_igualar) s_xi = (s_u_prev - u_base) / PID_KI;
        out.u_raw = u_base + PID_KI * s_xi;
    }
    s_igualar = false;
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
    if (s_tipo == CTRL_ADELANTO_ATRASO) {
        // x' = -p x + v con v constante en el periodo (exacta): el polo del adelanto es rapido
        // (LL_PL*dt = 0.6 a 100 Hz) y Euler lo desplazaria
        s_xl += (1.0f - expf(-LL_PL * dt)) / LL_PL * (e - LL_PL * s_xl);
        // Anti-windup: el aporte del atraso se limita al rango del PWM
        s_xg = clampf(s_xg + (1.0f - expf(-LL_PG * dt)) / LL_PG * (y1 - LL_PG * s_xg),
                      -LL_XG_LIM, LL_XG_LIM);
    } else if (s_tipo == CTRL_ESTADOS) {
        s_xi += dt * (e + (EP_KT / EP_KI) * (out.u_pwm - out.u_raw));     // back-calculation
    } else {
        s_xi += dt * (e + (PID_KT / PID_KI) * (out.u_pwm - out.u_raw));   // back-calculation
    }
    s_zd += dt * PID_N * (th - s_zd);
    s_vh += dt * (out.u_pwm - s_vh) / FAN_TAU;          // el modelo del ventilador ve el PWM aplicado
    s_u_prev = out.u_pwm;
    s_uf += dt * (u_clip - s_uf) / MR_TAU;
    // Anti-windup: la integral se limita para que su aporte no pase de [dd_lo, dd_hi] (como el
    // Integrator con limites del .slx) y se congela con el carro apagado
    if (carro_activo) s_xm = clampf(s_xm + dt * em, dd_lo / MR_KI, dd_hi / MR_KI);
    return out;
}
