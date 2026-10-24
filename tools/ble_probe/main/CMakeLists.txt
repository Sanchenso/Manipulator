# esp_hid_gap.c / .h взяты из ESP-IDF:
#   examples/bluetooth/esp_hid_host/main/
# Лицензия Unlicense OR CC0-1.0, шапки оставлены на месте.
#
# Скопированы, а не подключены по пути в IDF, намеренно: это файл примера,
# а не компонент, и от версии к версии он меняется. Разведка должна
# собираться так же через полгода.
#
# esp_hid_gap.c ПРАВЛЕН — см. пометку «ПРАВКА ПРОЕКТА» в нём самом:
# NimBLE-ветка примера отбирала устройства по захардкоженным именам демок
# Espressif и настоящий геймпад не находила. Правка одна, помечена в коде.
set(srcs "ble_probe_main.c"
         "esp_hid_gap.c")

idf_component_register(SRCS "${srcs}"
                       INCLUDE_DIRS "."
                       REQUIRES esp_hid
                       PRIV_REQUIRES nvs_flash)
