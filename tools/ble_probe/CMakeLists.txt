# Разведка BLE — ОТДЕЛЬНЫЙ проект, не часть прошивки манипулятора.
# Собирается и заливается сам по себе; firmware/ при этом не трогается.
cmake_minimum_required(VERSION 3.16)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Собираем минимальный набор компонентов: здесь нет ни Wi-Fi, ни I2C,
# ни UART к Maestro, и тащить их в образ незачем — весь смысл затеи
# в том, чтобы померить, сколько места просит один только BLE.
idf_build_set_property(MINIMAL_BUILD ON)

project(ble_probe)
