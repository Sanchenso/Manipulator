// Оживление платы по шагам: диагностика, дисплей, опрос Maestro
// и слой управления по скорости (arm.c).
//
// Команды движения уходят только из arm.c. Источников у них два, и они
// ВЗАИМОИСКЛЮЧАЮЩИЕ: геймпад по BLE (ble_link.c) либо кадры с ПК
// по Wi-Fi (link.c). Какой поднимется — решает константа в transport.h.
// Плюс selftest, который живёт мимо транспорта и подтверждает разрешение
// замкнутым ARM_ENABLE_GPIO.

#include <ctype.h>
#include <inttypes.h>
#include <stdio.h>

#include "arm.h"
#include "battery.h"
#include "ble_link.h"
#include "board.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "driver/i2c_master.h"
#include "i2c_scan.h"
#include "joints.h"
#include "lcd1602.h"
#include "link.h"
#include "maestro.h"
#include "net_config.h"
#include "selftest.h"
#include "transport.h"
#include "wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "boot";

static void log_chip_info(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);

    ESP_LOGI(TAG, "чип: %s, ядер %d, ревизия v%d.%d",
             CONFIG_IDF_TARGET, chip.cores,
             chip.revision / 100, chip.revision % 100);

    uint32_t flash_size = 0;
    if (esp_flash_get_size(NULL, &flash_size) == ESP_OK) {
        ESP_LOGI(TAG, "flash: %" PRIu32 " МБ", flash_size / (1024 * 1024));
    }

    uint8_t mac[6] = {0};
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK) {
        ESP_LOGI(TAG, "MAC: %02x:%02x:%02x:%02x:%02x:%02x",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    }
}

static void log_pinout(void)
{
    ESP_LOGI(TAG, "Maestro UART2: TX=GPIO%d, RX=GPIO%d",
             MAESTRO_UART_TX_GPIO, MAESTRO_UART_RX_GPIO);
    ESP_LOGI(TAG, "LCD I2C: SDA=GPIO%d, SCL=GPIO%d, адрес 0x%02X",
             LCD_I2C_SDA_GPIO, LCD_I2C_SCL_GPIO, LCD_I2C_ADDR);
    ESP_LOGI(TAG, "разрешение selftest: GPIO%d", ARM_ENABLE_GPIO);
    ESP_LOGI(TAG, "каналы Maestro: grip=%d reach=%d lift=%d base=%d",
             MAESTRO_CH_GRIP, MAESTRO_CH_REACH, MAESTRO_CH_LIFT, MAESTRO_CH_BASE);
}

// Единственная шина I2C в проекте. Создаётся один раз и живёт до перезагрузки:
// драйвер i2c_master плохо переносит пересоздание порта, после серии
// i2c_new/i2c_del транзакции начинают падать с ESP_ERR_INVALID_STATE.
static esp_err_t bring_up_i2c(i2c_master_bus_handle_t *bus)
{
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = LCD_I2C_SDA_GPIO,
        .scl_io_num = LCD_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        // Подтяжки внешние: R4/R5 на 3.3 В и R6/R7 на 5 В по обе стороны BSS138.
        // Предупреждение драйвера «check pull-up resistances» здесь ожидаемо.
        .flags.enable_internal_pullup = false,
    };

    const esp_err_t err = i2c_new_master_bus(&bus_cfg, bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "шина I2C не поднялась: %s", esp_err_to_name(err));
    }
    return err;
}

// Второй слой ограничения скорости — тот, что в самой Maestro.
// Первый (velocity-модель в коде) появится вместе с управлением.
// Значения не задаются вручную: они выводятся из max_speed_us_per_s каждого
// сустава, иначе программный и аппаратный пределы разъехались бы при первой
// же правке конфига.
static void apply_maestro_limits(void)
{
    for (size_t i = 0; i < JOINT_COUNT; i++) {
        const joint_t *j = &JOINTS[i];
        const uint16_t speed = joint_maestro_speed_units(j);
        const uint16_t accel = joint_maestro_accel_units(j);

        esp_err_t err = maestro_set_speed(j->channel, speed);
        if (err == ESP_OK) {
            err = maestro_set_acceleration(j->channel, accel);
        }
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "канал %u %s: ограничения не выставились (%s)",
                     j->channel, j->name, esp_err_to_name(err));
            continue;
        }

        ESP_LOGI(TAG, "канал %u %-5s: speed=%u (%u мкс/с), accel=%u, "
                      "рабочий ход %u..%u мкс",
                 j->channel, j->name, speed, (unsigned)(speed * 25), accel,
                 joint_safe_min_us(j), joint_safe_max_us(j));
    }
}

static bool s_battery_ok;

// Батарея: в лог — напряжение, процент и напряжение на выводе (по нему
// видно, врёт ли делитель или калибровка, если сверять с мультиметром).
// В field — четыре знака для правого края верхней строки экрана:
// « 87%», «100%», « --%» без делителя, пусто — если АЦП не поднялся.
//
// Без сглаживания: просадки под током серв должны быть видны.
static void read_battery(char *field, size_t size)
{
    // Ошибку чтения пишем один раз: повторяться она будет каждую секунду,
    // и одна строка скажет всё.
    static bool s_warned;

    field[0] = '\0';
    if (!s_battery_ok) {
        return;
    }

    battery_reading_t bat;
    const esp_err_t err = battery_read(&bat);
    if (err != ESP_OK) {
        if (!s_warned) {
            s_warned = true;
            ESP_LOGW(TAG, "батарея: не прочиталась (%s), дальше молчу",
                     esp_err_to_name(err));
        }
        return;
    }
    s_warned = false;

    if (!battery_present(&bat)) {
        ESP_LOGI(TAG, "батарея: делителя нет (на выводе %" PRIu32 " мВ)", bat.pin_mv);
        snprintf(field, size, " --%%");
        return;
    }

    const int percent = battery_percent(&bat);
    ESP_LOGI(TAG, "батарея: %" PRIu32 ".%02" PRIu32 " В, %d%% (на выводе %" PRIu32 " мВ)",
             bat.input_mv / 1000, (bat.input_mv % 1000) / 10, percent, bat.pin_mv);
    snprintf(field, size, "%3d%%", percent);
}

// Один цикл опроса: флаги ошибок и позиции всех четырёх каналов.
// Только чтение. lcd может быть NULL, если дисплей не поднялся.
static void poll_maestro(lcd1602_t *lcd)
{
    char line[LCD1602_COLS + 1];

    uint16_t flags = 0;
    const esp_err_t err = maestro_get_errors(&flags);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Maestro не отвечает (%s). Проверить: режим "
                      "UART fixed baud rate, скорость %d, питание VIN, "
                      "провода TX/RX", esp_err_to_name(err), MAESTRO_BAUDRATE);
        if (lcd) {
            lcd1602_line(lcd, 0, "Maestro: no link");
            lcd1602_line(lcd, 1, "check UART mode");
        }
        return;
    }

    char decoded[96];
    ESP_LOGI(TAG, "ошибки: %s (0x%03X), разрешение GPIO%d=%d%s",
             maestro_errors_to_string(flags, decoded, sizeof(decoded)), flags,
             ARM_ENABLE_GPIO, selftest_armed() ? 0 : 1,
             selftest_armed() ? "  <-- замкнуто" : "");

    // Взведённая защёлка RB показывается выше всего остального, включая
    // ошибки Maestro: человек, нажавший остановку, должен видеть на экране
    // её, а не сообщение о чём-то ещё. И сразу — как её снять.
    bool stop_latched = false;

    // Строка состояния для дисплея — словами, не числами. Частота
    // отчётов осталась только в логе: на экране она была шумом —
    // геймпад в покое молчит, и честный ноль выглядел как обрыв связи.
    //
    // Слева — состояние, в последних четырёх знаках — заряд батареи.
    // Размеры подобраны так, чтобы GCC видел: склейка влезает в status,
    // а status — в top ниже. Обрезает по ширине экрана lcd1602_line.
    char state[LCD1602_COLS + 1];
    char battery[16];
    read_battery(battery, sizeof(battery));

#if TRANSPORT == TRANSPORT_BLE
    ble_link_stats_t tr;
    ble_link_take_stats(&tr);
    // Отчётов ноль при живом пульте — норма: в покое геймпад молчит,
    // отчёт идёт только по изменению. Кадры в arm.c при этом всё равно
    // идут, их генерирует ble_link.c.
    ESP_LOGI(TAG, "пульт: %s, отчётов %" PRIu32 "/с, мусора %" PRIu32
                  ", разрывов %" PRIu32 "%s, разрешение %s",
             tr.connected ? "на связи" : "нет",
             tr.reports, tr.bad, tr.drops,
             tr.latched ? ", RB ЗАЩЁЛКНУЛ СТОП" : "",
             arm_motion_allowed() ? "подтверждено" : "нет");
    stop_latched = tr.latched;
    if (tr.connected) {
        snprintf(state, sizeof(state), "pad ok %s", arm_motion_allowed() ? "GO" : "--");
    } else {
        snprintf(state, sizeof(state), "BLE: no pad");
    }
#else
    link_stats_t tr;
    link_take_stats(&tr);
    ESP_LOGI(TAG, "канал: %s, кадров %" PRIu32 "/с, потеряно %" PRIu32
                  ", мусора %" PRIu32 ", разрешение %s",
             tr.client ? "клиент есть" : "клиента нет",
             tr.frames, tr.lost, tr.bad,
             arm_motion_allowed() ? "подтверждено" : "нет");
    if (tr.client) {
        snprintf(state, sizeof(state), "link ok %s", arm_motion_allowed() ? "GO" : "--");
    } else {
        snprintf(state, sizeof(state), "%s", NET_AP_IP);
    }
#endif

    char status[LCD1602_COLS + 16];
    snprintf(status, sizeof(status), "%-12s%s", state, battery);

    // Размер по JOINT_MAX, а не по четырём: циклы ходят до JOINT_COUNT,
    // а потолок у него именно JOINT_MAX — это проверяет arm_init().
    // Пятый сустав в joints.c иначе молча писал бы мимо массива.
    uint16_t pos_us[JOINT_MAX];
    for (size_t i = 0; i < JOINT_COUNT; i++) {
        pos_us[i] = 0;
        const esp_err_t perr = maestro_get_position_us(JOINTS[i].channel, &pos_us[i]);
        if (perr != ESP_OK) {
            ESP_LOGW(TAG, "канал %u (%s): %s",
                     JOINTS[i].channel, JOINTS[i].name, esp_err_to_name(perr));
            continue;
        }
        ESP_LOGI(TAG, "  канал %u %-5s = %4u мкс (цель %4.0f)%s",
                 JOINTS[i].channel, JOINTS[i].name, pos_us[i],
                 arm_target_us(i),
                 pos_us[i] == 0 ? "  выход отключён, серва обмякла" : "");
    }

    if (!lcd) {
        return;
    }

    // Верхняя строка: пока источника нет — что с ним, как пошли кадры —
    // их частота и разрешение. Флаги Maestro показываем только когда они
    // ненулевые: в норме там всегда нули, и строка тратилась впустую.
    // Только латиница: HD44780 кириллицу не знает.
    char top[LCD1602_COLS + 16];
    if (stop_latched) {
#if TRANSPORT == TRANSPORT_BLE
        snprintf(top, sizeof(top), "STOP: hold RB %ds", BLE_LINK_REARM_MS / 1000);
#endif
    } else if (flags != 0) {
        snprintf(top, sizeof(top), "Maestro err %04X", flags);
    } else {
        snprintf(top, sizeof(top), "%s", status);
    }
    lcd1602_line(lcd, 0, top);

    // Вся поза разом, в долях хода каждого сустава: B45 L12 R78 G03.
    //
    // Микросекунды отсюда убраны намеренно. Все четыре значения
    // в мкс на 16 знаков не влезают («1654 1568 1178 1104» — это 19),
    // а по одному в секунду они успевали смениться раньше, чем
    // сообразишь, чей это сустав. Само число тоже молчит: 1654 мкс —
    // это много или мало, зависит от пределов КОНКРЕТНОГО сустава.
    // Проценты сравнимы между собой, а микросекунды остались в логе,
    // где есть место их читать. Единицы проекта это не меняет: процент
    // здесь — способ показа, а не единица хранения.
    //
    // Буква — первая от имени сустава: base, lift, reach, grip дают
    // B, L, R, G. Отдельной таблицы букв нет намеренно — это был бы
    // ещё один дубль к joints.h. Два сустава на одну букву станут
    // неразличимы — вот тогда и заводить.
    size_t used = 0;
    line[0] = '\0';
    for (size_t i = 0; i < JOINT_COUNT; i++) {
        const joint_t *j = &JOINTS[i];
        const uint16_t lo = joint_safe_min_us(j);
        const uint16_t hi = joint_safe_max_us(j);

        char value[3];
        if (pos_us[i] == 0 || hi <= lo) {
            // Ноль означает отключённый выход, а не позицию у нижнего
            // предела. Показать там 0 % было бы враньём.
            snprintf(value, sizeof(value), "--");
        } else {
            int percent = (int)(((int32_t)pos_us[i] - (int32_t)lo) * 100 /
                                ((int32_t)hi - (int32_t)lo));
            if (percent < 0) {
                percent = 0;
            } else if (percent > 99) {
                percent = 99;   // две цифры, иначе строка расползётся
            }
            snprintf(value, sizeof(value), "%02d", percent);
        }

        const int written = snprintf(line + used, sizeof(line) - used, "%s%c%s",
                                     i ? " " : "",
                                     (char)toupper((unsigned char)j->name[0]),
                                     value);
        if (written < 0 || (size_t)written >= sizeof(line) - used) {
            break;   // не влезло — лучше обрезать, чем врать
        }
        used += (size_t)written;
    }
    lcd1602_line(lcd, 1, line);
}

void app_main(void)
{
    log_chip_info();
    log_pinout();

    i2c_scan_check_idle(LCD_I2C_SDA_GPIO, LCD_I2C_SCL_GPIO);

    i2c_master_bus_handle_t i2c_bus = NULL;
    ESP_ERROR_CHECK(bring_up_i2c(&i2c_bus));
    i2c_scan_bus(i2c_bus);

    lcd1602_t lcd;
    const esp_err_t lcd_err = lcd1602_init(&lcd, i2c_bus, LCD_I2C_ADDR);
    const bool lcd_ok = (lcd_err == ESP_OK);
    if (lcd_ok) {
        lcd1602_line(&lcd, 0, "Manipulator");
        lcd1602_line(&lcd, 1, "starting...");
    } else {
        ESP_LOGE(TAG, "дисплей не поднялся: %s", esp_err_to_name(lcd_err));
    }

    // Без измерения батареи плата работает, поэтому не ESP_ERROR_CHECK.
    s_battery_ok = (battery_init() == ESP_OK);

    ESP_ERROR_CHECK(maestro_init(MAESTRO_UART_TX_GPIO, MAESTRO_UART_RX_GPIO,
                                 MAESTRO_BAUDRATE));

    // Первое чтение сбрасывает флаг signal, который Maestro успевает
    // поймать от мусора с плавающего входа 74AHCT125 за время загрузки ESP32.
    uint16_t boot_flags = 0;
    bool maestro_ok = false;
    if (maestro_get_errors(&boot_flags) == ESP_OK) {
        char decoded[96];
        ESP_LOGI(TAG, "ошибки на старте: %s (0x%03X)",
                 maestro_errors_to_string(boot_flags, decoded, sizeof(decoded)),
                 boot_flags);
        apply_maestro_limits();
        maestro_ok = true;
    } else {
        ESP_LOGE(TAG, "Maestro не отвечает — ограничения НЕ выставлены");
        if (lcd_ok) {
            lcd1602_line(&lcd, 0, "Maestro: no link");
            lcd1602_line(&lcd, 1, "check UART mode");
        }
    }

    const gpio_config_t led_cfg = {
        .pin_bit_mask = 1ULL << BOARD_LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&led_cfg));

    // Без связи с Maestro двигать нечем: arm.c не прочитает стартовые
    // позиции и поедет от домашней позы, то есть первым же движением
    // дёрнет руку. Лучше остаться диагностическим стендом.
    // Вывод разрешения настраиваем всегда: его уровень печатается в логе
    // каждую секунду, и без настроенного входа эта строка врала бы.
    selftest_init();

    if (maestro_ok) {
        ESP_ERROR_CHECK(arm_init());

        // Радио поднимаем только вместе со слоем управления: без него
        // кадры некому отдавать, а лишний стек на стенде — лишний ток
        // и лишние 55 КБ DRAM. Поднимается РОВНО ОДИН транспорт.
#if TRANSPORT == TRANSPORT_BLE
        if (ble_link_init() != ESP_OK) {
            ESP_LOGE(TAG, "BLE не поднялся, управление только по кнопке");
        }
#else
        if (wifi_start_ap() == ESP_OK) {
            ESP_ERROR_CHECK(link_init());
        } else {
            ESP_LOGE(TAG, "точка доступа не поднялась, управление только "
                          "по кнопке");
        }
#endif
    } else {
        ESP_LOGE(TAG, "слой управления не поднят: нет связи с Maestro");
    }

    ESP_LOGI(TAG, "живой, опрашиваю Maestro раз в секунду");

    // Шаг цикла 100 мс: разрешение движения надо ловить быстрее, чем раз
    // в секунду, иначе короткое касание перемычкой пройдёт мимо.
    bool led = false;
    unsigned tick = 0;
    while (true) {
        if (tick % 10 == 0) {
            gpio_set_level(BOARD_LED_GPIO, led);
            led = !led;
            poll_maestro(lcd_ok ? &lcd : NULL);
        }

        if (maestro_ok) {
            selftest_poll(lcd_ok ? &lcd : NULL);
        }

        vTaskDelay(pdMS_TO_TICKS(100));
        tick++;
    }
}
