// Banco de pruebas del ventilador brushless (ESC) para identificar el modelo del lazo 1.
//
// Va en la placa de la ESTACION BASE, que ya tiene el potenciometro de la compuerta en GPIO34
// (se reutiliza adc_reader.c del firmware de la base). Del ESC solo se conectan la senal (GPIO18)
// y la tierra; el rojo del BEC se deja suelto mientras la placa este en USB.
//
// Protocolo por el USB (UART0, 115200 baudios), una orden por linea:
//   PC -> banco   $ESC,<pct>   potencia 0-100 % (limitada a ESC_LIMITE_PCT de esc.h)
//                 $STOP        motor parado
//                 $CALMIN      solo en modo calibracion: pasa ya del maximo al minimo
//   banco -> PC   $ID,<t_ms>,<estado>,<pct>,<us>,<theta_deg>   a 100 Hz
//                 estado: 0 armando, 1 listo, 2 calibrando, 3 parado por falta de ordenes
// Si no llega ninguna orden en CMD_TIMEOUT_MS el motor se para (el script reenvia cada 100 ms).
//
// MODO_CALIBRACION 1 ensena al ESC el rango ESC_US_MIN-ESC_US_MAX (una sola vez, SIN HELICE).
// Las instrucciones salen por el monitor serie: idf.py -p PUERTO flash monitor

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "esc.h"
#include "adc_reader.h"

#define MODO_CALIBRACION   0        // 1: calibrar el rango del ESC (ver README); 0: banco normal

#define UART_PORT          UART_NUM_0
#define UART_BAUD          115200
#define PERIODO_MS         10       // telemetria a 100 Hz, como el ADC
#define CMD_TIMEOUT_MS     500      // sin ordenes durante este tiempo -> motor parado
#define CAL_MAX_MS         15000    // calibracion: tiempo maximo en el pulso maximo

enum { EST_ARMANDO = 0, EST_LISTO = 1, EST_CALIBRANDO = 2, EST_SIN_ORDENES = 3 };

static volatile float s_pct_pedido = 0.0f;
static volatile int64_t s_t_ultima_orden_us = 0;
static volatile bool s_cal_min = false;

static void decir(const char *texto) {
    uart_write_bytes(UART_PORT, texto, strlen(texto));
}

static void procesar_linea(const char *l) {
    if (strncmp(l, "$ESC,", 5) == 0) {
        char *fin = NULL;
        float pct = strtof(l + 5, &fin);
        if (fin != l + 5 && pct >= 0.0f && pct <= 100.0f) {   // descarta "nan" y fuera de rango
            s_pct_pedido = pct;
            s_t_ultima_orden_us = esp_timer_get_time();
        }
    } else if (strcmp(l, "$STOP") == 0) {
        s_pct_pedido = 0.0f;
        s_t_ultima_orden_us = esp_timer_get_time();
    } else if (strcmp(l, "$CALMIN") == 0) {
        s_cal_min = true;
    }
}

static void tarea_ordenes(void *arg) {
    uint8_t buf[128];
    char linea[64];
    size_t n = 0;
    while (1) {
        int len = uart_read_bytes(UART_PORT, buf, sizeof(buf), pdMS_TO_TICKS(20));
        for (int i = 0; i < len; i++) {
            char c = (char)buf[i];
            if (c == '\n' || c == '\r') {
                if (n > 0) {
                    linea[n] = '\0';
                    procesar_linea(linea);
                    n = 0;
                }
            } else if (n < sizeof(linea) - 1) {
                linea[n++] = c;
            } else {
                n = 0;   // linea demasiado larga: se descarta
            }
        }
    }
}

static void enviar_telemetria(int estado) {
    char tx[96];
    int len = snprintf(tx, sizeof(tx), "$ID,%lu,%d,%.2f,%.1f,%.2f\n",
                       (unsigned long)(esp_timer_get_time() / 1000), estado,
                       esc_get_percent(), esc_get_us(), adc_reader_get_last_angle());
    if (len > 0 && len < (int)sizeof(tx)) uart_write_bytes(UART_PORT, tx, len);
}

#if MODO_CALIBRACION
static void calibrar(void) {
    char msg[128];
    esc_write_us(ESC_US_MAX);
    decir("\n=== CALIBRACION DEL ESC (SIN HELICE) ===\n"
          "1. La placa manda el pulso MAXIMO. Conecta AHORA la LiPo al ESC.\n"
          "2. Espera los pitidos de 'maximo aprendido' (normalmente 2 tonos).\n"
          "3. Escribe $CALMIN + Enter (o espera) para mandar el MINIMO.\n");
    int64_t t0 = esp_timer_get_time();
    int seg_prev = -1;
    while (!s_cal_min && (esp_timer_get_time() - t0) < (int64_t)CAL_MAX_MS * 1000) {
        int quedan = (int)(CAL_MAX_MS - (esp_timer_get_time() - t0) / 1000) / 1000;
        if (quedan != seg_prev) {
            snprintf(msg, sizeof(msg), "   maximo (%.0f us): %d s para pasar al minimo\n", ESC_US_MAX, quedan);
            decir(msg);
            seg_prev = quedan;
        }
        enviar_telemetria(EST_CALIBRANDO);
        vTaskDelay(pdMS_TO_TICKS(PERIODO_MS));
    }
    esc_write_us(ESC_US_MIN);
    snprintf(msg, sizeof(msg),
             "4. MINIMO (%.0f us). El ESC debe confirmar con pitidos: rango guardado.\n"
             "5. Desconecta la LiPo, pon MODO_CALIBRACION 0 en main.c y vuelve a cargar.\n", ESC_US_MIN);
    decir(msg);
    while (1) {   // se queda en el minimo: nunca vuelve a acelerar en este modo
        esc_write_us(ESC_US_MIN);
        enviar_telemetria(EST_CALIBRANDO);
        vTaskDelay(pdMS_TO_TICKS(PERIODO_MS));
    }
}
#endif

void app_main(void) {
    // 1. Lo primero: el ESC recibe el minimo desde el arranque (si ve un pulso alto al encender
    //    entra en calibracion). En modo calibracion es justo lo contrario, por eso va en calibrar().
    ESP_ERROR_CHECK(esc_init());

    // 2. USB serie con driver (lectura de ordenes y telemetria por el mismo puerto)
    uart_config_t cfg = {
        .baud_rate = UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, 1024, 2048, 0, NULL, 0));
    xTaskCreatePinnedToCore(tarea_ordenes, "ordenes", 3072, NULL, 4, NULL, 0);

    // 3. Potenciometro de la compuerta (mismo filtro que la base)
    ESP_ERROR_CHECK(adc_reader_init());
    ESP_ERROR_CHECK(adc_reader_start());

    // UART0 es el canal de datos: sin logs que corten las tramas $ID
    esp_log_level_set("*", ESP_LOG_NONE);

#if MODO_CALIBRACION
    calibrar();
#else
    decir("\nBanco ESC listo. Ordenes: $ESC,<pct> | $STOP\n");
    TickType_t t_ciclo = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&t_ciclo, pdMS_TO_TICKS(PERIODO_MS));
        int estado;
        if (!esc_armado()) {
            esc_stop();
            estado = EST_ARMANDO;
        } else if (esp_timer_get_time() - s_t_ultima_orden_us > (int64_t)CMD_TIMEOUT_MS * 1000) {
            esc_stop();   // el PC se cerro o se colgo: parada de seguridad
            estado = EST_SIN_ORDENES;
        } else {
            esc_set_percent(s_pct_pedido);
            estado = EST_LISTO;
        }
        enviar_telemetria(estado);
    }
#endif
}
