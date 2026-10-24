idf_component_register(
    SRCS
        "main.c"
        "i2c_scan.c"
        "lcd1602.c"
        "maestro.c"
        "joints.c"
        "kin.c"
        "arm.c"
        "wifi.c"
        "link.c"
        "ble_pad.c"
        "ble_link.c"
        "selftest.c"
        "battery.c"
    INCLUDE_DIRS "."
)
