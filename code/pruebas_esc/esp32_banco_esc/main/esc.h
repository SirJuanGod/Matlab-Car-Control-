#ifndef ESC_H
#define ESC_H

/**
 * Driver de un ESC de motor brushless (senal de servo RC) con el LEDC del ESP32.
 *
 * El ESC no entiende ciclo de trabajo: lee el ANCHO de un pulso que se repite cada 1/ESC_FREQ_HZ.
 *   ESC_US_MIN (1000 us) = motor parado,  ESC_US_MAX (2000 us) = potencia maxima.
 * La potencia se pide en % (0-100) y se mapea linealmente a [ESC_US_MIN, ESC_US_MAX].
 *
 * Seguridad:
 *   * Desde esc_init() el pin nunca queda sin pulsos: "apagado" es ESC_US_MIN, no duty 0
 *     (sin pulsos algunos ESC se quedan con la ultima orden o pitan sin parar).
 *   * Durante el armado (ESC_ARM_MS tras esc_init) se ignoran las ordenes: el ESC tiene que ver
 *     el minimo al encender, o entra en modo calibracion y puede arrancar a fondo.
 *   * La potencia se limita a ESC_LIMITE_PCT (subelo solo cuando el lazo este probado).
 *
 * Pensado para pasar tal cual al firmware del carro (ver code/pruebas_esc/README.md).
 */

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifndef ESC_PIN
#define ESC_PIN          18      // cable de senal del ESC (blanco/amarillo); el negro a GND
#endif
#define ESC_FREQ_HZ      50      // 50 Hz = 20 ms: lo aceptan todos los ESC. Algunos llegan a 400 Hz
#define ESC_US_MIN       1000.0f // pulso de motor parado [us] (igual al calibrado en el ESC)
#define ESC_US_MAX       2000.0f // pulso de potencia maxima [us]
#define ESC_ARM_MS       3000    // tiempo en el minimo tras encender para que el ESC se arme [ms]
#ifndef ESC_LIMITE_PCT
#define ESC_LIMITE_PCT   40.0f   // potencia maxima permitida [%]: un brushless con LiPo empuja mucho
#endif

/** Configura el LEDC y empieza a mandar ESC_US_MIN. No bloquea: el armado corre en segundo plano. */
esp_err_t esc_init(void);

/** true cuando ya paso el tiempo de armado y el ESC acepta ordenes. */
bool esc_armado(void);

/** Pide potencia 0-100 % (limitada a ESC_LIMITE_PCT). Antes de armarse se queda en el minimo. */
void esc_set_percent(float percent);

/** Motor parado (ESC_US_MIN). Usar en paradas de seguridad y perdida de comunicacion. */
void esc_stop(void);

/** Escribe un ancho de pulso directo [us], sin limite ni armado. Solo para calibrar el ESC. */
void esc_write_us(float us);

/** Potencia aplicada [%] y ancho de pulso aplicado [us]. */
float esc_get_percent(void);
float esc_get_us(void);

#endif // ESC_H
