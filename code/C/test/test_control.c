// Pruebas del controlador y del observador del carro, sin hardware.
// En PC con gcc, desde code/C:
//   gcc -I esp32_carro_control/main test/test_control.c esp32_carro_control/main/car_controller.c esp32_carro_control/main/pid_cascada.c esp32_carro_control/main/kalman_observer.c -lm -o test_control && ./test_control
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "car_controller.h"
#include "kalman_observer.h"

static const float DT = 0.01f;

// Lazo cerrado: PID de angulo del carro contra la compuerta no lineal de init_parametros.m (carro quieto en d).
// El angulo llega con un ciclo de retardo (base -> ESP-NOW -> carro) y cuantizado como el ADC.
typedef struct { float t_sub; float sobrepico; float final; float pwm_min; float pwm_max; float d_ref; } resultado_t;

static resultado_t lazo_cerrado_m(float theta_ref_deg, float d_cm, float t_fin, bool motores) {
    const float J = 2e-4f, B = 1e-3f, TF = 1e-4f, MGL = 0.014715f, KM = 3e-4f, TFAN = 0.15f;
    const float Q = 180.0f / 4095.0f; // grados por cuenta del ADC
    float th = 0.0f, om = 0.0f, vf = 0.0f, th_meas = 0.0f;
    resultado_t r = {-1.0f, 0.0f, 0.0f, 100.0f, 0.0f, 0.0f};
    car_controller_init(0.0f);
    for (int k = 0; k < (int)(t_fin / DT); k++) {
        controller_output_t o = car_controller_step(d_cm, 0.0f, th_meas, theta_ref_deg, true, motores, DT);
        th_meas = roundf(th * 57.2957795f / Q) * Q; // se usa en el ciclo siguiente
        for (int s = 0; s < 10; s++) { // planta integrada a 1 kHz
            float tau = KM * vf * (0.10f / (d_cm / 100.0f)) * (0.10f / (d_cm / 100.0f));
            float acc = (tau - MGL * sinf(th) - B * om - TF * tanhf(50.0f * om)) / J;
            om += 0.001f * acc;
            th += 0.001f * om;
            vf += 0.001f * (o.u_fan_percent - vf) / TFAN;
        }
        float th_deg = th * 57.2957795f, t = (k + 1) * DT;
        if (r.t_sub < 0 && th_deg >= 0.9f * theta_ref_deg) r.t_sub = t;
        if (th_deg - theta_ref_deg > r.sobrepico) r.sobrepico = th_deg - theta_ref_deg;
        if (o.u_fan_percent < r.pwm_min) r.pwm_min = o.u_fan_percent;
        if (o.u_fan_percent > r.pwm_max) r.pwm_max = o.u_fan_percent;
        r.final = th_deg;
        r.d_ref = o.d_ref_cm;
    }
    return r;
}

static resultado_t lazo_cerrado(float theta_ref_deg, float d_cm, float t_fin) {
    return lazo_cerrado_m(theta_ref_deg, d_cm, t_fin, false);
}

int main(void) {
    setvbuf(stdout, NULL, _IONBF, 0); // que los printf salgan aunque falle un assert
    // Signo del lazo de distancia: con el ventilador apagado d_ref = d_est, asi que no hay esfuerzo
    car_controller_init(0.0f);
    controller_output_t o = car_controller_step(15.0f, 0.0f, 0.0f, 35.0f, false, true, DT);
    assert(o.u_fan_percent == 0.0f && fabsf(o.error_dist_cm) < 1e-4f && o.u_car_percent == 0.0f);

    // Motores apagados: sin esfuerzo aunque haya error
    car_controller_init(0.0f);
    o = car_controller_step(15.0f, 0.0f, 0.0f, 35.0f, true, false, DT);
    assert(o.u_car_percent == 0.0f);

    // Ventilador encendido: PWM siempre en [10, 90] % y NaN en la consigna no se propaga
    car_controller_init(0.0f);
    o = car_controller_step(10.0f, 0.0f, 0.0f, NAN, true, false, DT);
    assert(o.u_fan_percent >= 10.0f && o.u_fan_percent <= 90.0f);

    // Lazo 1 (PID de angulo) en lazo cerrado, a 100 Hz y con 1 ciclo de retardo del angulo.
    // La simulacion continua (pid_cascada.m) da sobrepico 0.24 deg y asentamiento a 1 deg en 1.3 s.
    resultado_t r = lazo_cerrado(35.0f, 10.0f, 4.0f);
    printf("35 deg / 10 cm: t90 %.2f s, sobrepico %.2f deg, final %.3f deg, PWM %.1f-%.1f %%\n",
           r.t_sub, r.sobrepico, r.final, r.pwm_min, r.pwm_max);
    assert(r.t_sub > 0.0f && r.t_sub < 1.2f);
    assert(r.sobrepico < 1.5f);
    assert(fabsf(r.final - 35.0f) < 0.2f);
    assert(r.pwm_min >= 10.0f && r.pwm_max <= 90.0f);

    // Otro punto de operacion: angulo bajo con el carro lejos (menos ganancia aerodinamica)
    r = lazo_cerrado(20.0f, 15.0f, 5.0f);
    printf("20 deg / 15 cm: t90 %.2f s, sobrepico %.2f deg, final %.3f deg, PWM %.1f-%.1f %%\n",
           r.t_sub, r.sobrepico, r.final, r.pwm_min, r.pwm_max);
    assert(r.t_sub > 0.0f && fabsf(r.final - 20.0f) < 0.2f && r.sobrepico < 1.5f);

    // Peor caso de robustez del lazo 1: angulo alto con el carro cerca (ganancia aerodinamica x2).
    // Con el ventilador sano el lazo 2 no lleva el carro ahi (a 60 deg la demanda es 42 %, dentro de
    // la banda); solo pasa si el carro arranca a 7 cm. A 100 Hz y con el retardo de ESP-NOW el
    // sobrepico sube a ~8.5 deg (PM ~21 deg), pero el lazo sigue estable y converge.
    r = lazo_cerrado(60.0f, 7.0f, 5.0f);
    printf("60 deg /  7 cm: t90 %.2f s, sobrepico %.2f deg, final %.3f deg, PWM %.1f-%.1f %%\n",
           r.t_sub, r.sobrepico, r.final, r.pwm_min, r.pwm_max);
    assert(r.t_sub > 0.0f && fabsf(r.final - 60.0f) < 0.3f && r.sobrepico < 10.0f);

    // Lazo 2 (punto medio): a 35 deg el PWM de equilibrio (28 %) esta dentro de la banda y el carro
    // no se mueve aunque los motores esten habilitados (el carro se deja quieto en la planta de prueba)
    r = lazo_cerrado_m(35.0f, 10.0f, 6.0f, true);
    assert(fabsf(r.d_ref - 10.0f) < 1e-3f && fabsf(r.final - 35.0f) < 0.2f);

    // Si la compuerta no sube (ventilador sin fuerza) el PWM satura y el lazo 2 acerca el carro,
    // sin pasar del limite MR_D_MIN_M
    car_controller_init(0.0f);
    for (int i = 0; i < 3000; i++) o = car_controller_step(10.0f, 0.0f, 0.0f, 35.0f, true, true, DT);
    printf("ventilador sin fuerza: PWM %.1f %%, d_ref %.2f cm\n", o.u_fan_percent, o.d_ref_cm);
    assert(o.u_fan_percent == 90.0f && o.d_ref_cm < 9.0f && o.d_ref_cm >= 7.0f - 1e-3f);

    // Mismo caso con los motores apagados: el lazo 2 queda retenido (no acumula una consigna que el
    // carro no puede cumplir)
    car_controller_init(0.0f);
    for (int i = 0; i < 3000; i++) o = car_controller_step(10.0f, 0.0f, 0.0f, 35.0f, true, false, DT);
    assert(fabsf(o.d_ref_cm - 10.0f) < 1e-3f);

    // Si la compuerta queda por encima de la consigna con el PWM minimo, el lazo 2 aleja el carro
    car_controller_init(20.0f);
    for (int i = 0; i < 3000; i++) o = car_controller_step(10.0f, 0.0f, 20.0f, 5.0f, true, true, DT);
    printf("ventilador con fuerza de sobra: PWM %.1f %%, d_ref %.2f cm\n", o.u_fan_percent, o.d_ref_cm);
    assert(o.u_fan_percent == 10.0f && o.d_ref_cm > 11.0f && o.d_ref_cm <= 25.0f + 1e-3f);

    // Observador en reposo (u = 0, a = 0): la distancia no deriva de 10 cm
    kalman_observer_init();
    kalman_state_t k = kalman_observer_get_state();
    for (int i = 0; i < 1000; i++) k = kalman_observer_update(0.0f, 0.0f, DT);
    assert(fabsf(k.d_est_cm - CAR_D0_NOMINAL_CM) < 1e-3f && k.v_est == 0.0f);

    // Empuje positivo con aceleracion medida positiva: el carro avanza y d disminuye
    kalman_observer_init();
    for (int i = 0; i < 10; i++) k = kalman_observer_update(1.0f, 50.0f, DT); // corto: sin llegar al tope de 5 cm
    assert(k.v_est > 0.0f && k.d_est_cm < CAR_D0_NOMINAL_CM);

    puts("OK: test_control");
    return 0;
}

#ifdef ESP_PLATFORM
// Sin gcc para PC: idf.py -C code/C/test qemu (o flash en un ESP32) ejecuta la misma prueba
void app_main(void) { main(); }
#endif
