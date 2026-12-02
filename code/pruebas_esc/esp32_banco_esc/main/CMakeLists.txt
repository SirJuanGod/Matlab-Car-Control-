# Reutiliza el lector del potenciometro de la estacion base (mismo pin y mismo filtro)
idf_component_register(SRCS "main.c"
                            "esc.c"
                            "../../../C/esp32_base_potenciometro/main/adc_reader.c"
                       INCLUDE_DIRS "." "../../../C/esp32_base_potenciometro/main"
                       REQUIRES driver esp_driver_ledc esp_driver_uart esp_adc esp_timer)
