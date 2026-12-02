// Generado por code/MATLAB/exportar_pid_c.m desde init_parametros.m: no editar a mano.
#ifndef PID_PARAMS_H
#define PID_PARAMS_H

// Selector del lazo 1: 1 = PID, 2 = adelanto-atraso, 3 = realimentacion de estados
#define CTRL_TIPO_DEFECTO 1  // controlador del lazo 1 al encender (la interfaz lo puede cambiar)

// Lazo 1, tipo 1: PID de angulo (theta -> PWM del ventilador)
#define PID_KP         15.0000000f  // ganancia proporcional [%/rad]
#define PID_KI         100.000000f  // ganancia integral [%/(rad*s)]
#define PID_KD         2.50000000f  // ganancia derivativa [%*s/rad]
#define PID_N          30.0000000f  // polo del filtro de la derivada [rad/s]
#define PID_KT         10.0000000f  // ganancia de tracking del anti-windup [1/s]
#define PID_PWM_MIN    10.0000000f  // saturacion del PWM [%]
#define PID_PWM_MAX    90.0000000f  // saturacion del PWM [%]
#define PID_TAU_REF    0.150000000f  // prefiltro de la referencia [s]
#define PID_REF_RATE   3.49065850f  // limite de rampa de la referencia [rad/s]
#define PID_GOV_RAD    1.57079633f  // gobernador: theta_ref <= theta_meas + esto [rad]

// Lazo 1, tipo 2: adelanto-atraso K (s+zl)/(s+pl) (s+zg)/(s+pg) + prealimentacion de gravedad
#define LL_K           444.276989f  // ganancia del compensador [%/rad]
#define LL_ZL          1.71905068f  // cero del adelanto [rad/s]
#define LL_PL          58.1716415f  // polo del adelanto [rad/s]
#define LL_ZG          1.00000000f  // cero del atraso [rad/s]
#define LL_PG          0.0100000000f  // polo del atraso [rad/s]
#define LL_XG_LIM      80.8080808f  // limite del estado del atraso: aporte <= PWM_MAX - PWM_MIN
#define FF_MGL_KM      49.0500000f  // m_g g l_c / k_m: PWM de equilibrio a 90 deg y d0 [%]
#define FF_D0_M        0.100000000f  // distancia de referencia aerodinamica d0 [m]

// Lazo 1, tipo 3: realimentacion de estados u = ki xi - k1 theta - k2 omega - k3 v_fan
#define EP_K1          13.7678924f  // ganancia sobre theta [%/rad]
#define EP_K2          7.95308883f  // ganancia sobre omega [%*s/rad]
#define EP_K3          1.52000000f  // ganancia sobre el estado del ventilador [%/%]
#define EP_KI          194.400000f  // ganancia integral [%/(rad*s)]
#define EP_KT          10.0000000f  // ganancia de tracking del anti-windup [1/s]
#define FAN_TAU        0.150000000f  // constante de tiempo del modelo del ventilador [s]

// Lazo 2: PI de punto medio (demanda de PWM -> d_ref)
#define MR_U_LO        15.0000000f  // por debajo de esta demanda el carro se aleja [%]
#define MR_U_HI        65.0000000f  // por encima de esta demanda el carro se acerca [%]
#define MR_TAU         0.500000000f  // filtro de la demanda de PWM [s]
#define MR_KP          0.0400000000f  // ganancia proporcional [cm/%]
#define MR_KI          0.0500000000f  // ganancia integral [cm/(%*s)]
#define MR_U_CLIP_LO   -10.0000000f  // recorte de la demanda antes del filtro [%]
#define MR_U_CLIP_HI   130.000000f  // recorte de la demanda antes del filtro [%]
#define MR_D_MIN_M     0.0700000000f  // el lazo 2 no acerca el carro a menos de esto [m]
#define MR_D_MAX_M     0.250000000f  // el lazo 2 no aleja el carro a mas de esto [m]
#define MR_D_INI_M     0.100000000f  // distancia de arranque, centro del lazo 2 [m]

// Lazo 3: PID de posicion del carro (d_ref -> u_car)
#define CAR_KP         130.000000f  // ganancia proporcional [%/m]
#define CAR_KI         10.0000000f  // ganancia integral [%/(m*s)]
#define CAR_KD         5.00000000f  // ganancia derivativa sobre la velocidad [%*s/m]

#endif // PID_PARAMS_H
