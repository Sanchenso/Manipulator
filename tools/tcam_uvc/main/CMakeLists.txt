idf_component_register(SRCS "main.c" "axp2101.c"
                       INCLUDE_DIRS "."
                       REQUIRES driver esp_driver_i2c)
