#include "selftest.h"

#include <math.h>
#include <stdio.h>

#include "arm.h"
#include "board.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "joints.h"
#include "maestro.h"

static const char *TAG = "selftest";

// Требуем разомкнуть разрешение перед каждым новым запуском.
static bool s_rearmed = false;

// Кого двигаем. Захват выбран потому, что при любом исходе он не роняет
// руку и не машет ей: в худшем случае щёлкнет губками по воздуху.
#define TEST_JOINT_NAME "grip"

// Насколько отходим от текущей позиции. 56 мкс — это около 5° у SG90.
#define TEST_TRAVEL_US 56

// С какой долей максимальной скорости сустава едем. Раньше скорость резалась
// через Set Speed в самой Maestro; теперь движением заведует arm.c, и доля
// скорости — это и есть его единственный орган управления.
//
// Число выбрано по величине кванта, а не по времени хода. Задача управления
// двигает цель шагами ratio * max_speed * dt; у захвата (2500 мкс/с) на шаге
// 10 мс доля 0.06 даёт 1.5 мкс за шаг. Остановиться ровно на цели нельзя,
// встаём на первом шаге за ней — и этот перебег должен быть заметно меньше
// допуска TEST_TOLERANCE_US, иначе тест начнёт врать. Ход 56 мкс при этом
// проходится примерно за 0.37 с — время хода от частоты цикла не зависит.
//
// На 50 Гц перебег был 3 мкс; после перехода на 100 Гц он вдвое меньше,
// то есть запас до допуска только вырос.
#define TEST_RATIO 0.06f

// Как часто смотрим, не приехали ли. Должно быть заметно меньше шага
// задачи управления (10 мс на 100 Гц), иначе проскочим цель.
// Было 10 мс при ARM_LOOP_HZ = 50; после перехода на 100 Гц сравнялось
// бы с шагом, поэтому уполовинено.
#define TEST_POLL_MS 5

// Сколько ждём приезда, прежде чем считать, что что-то не так.
#define TEST_MOVE_TIMEOUT_MS 3000

// Насколько близко к цели считается «приехали» при обратном чтении.
// Maestro округляет до четверти микросекунды, да и серва встаёт не идеально.
#define TEST_TOLERANCE_US 8

static int find_test_joint(void)
{
    return arm_joint_index(TEST_JOINT_NAME);
}

static void configure_button(void)
{
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << ARM_ENABLE_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));
}

// Замкнут на землю — разрешено. Вывод принадлежит этому модулю: для arm.c
// он всего лишь один из возможных источников разрешения, наравне с битом
// удерживаемой кнопки в сетевом кадре.
bool selftest_armed(void)
{
    return gpio_get_level(ARM_ENABLE_GPIO) == 0;
}

// Ехать к цели, пока держат разрешение. Возвращает ESP_OK, если приехали;
// ESP_ERR_NOT_FINISHED, если разрешение сняли по дороге.
//
// Двигаемся не «встань в позицию», а «держи скорость и следи за целью»:
// именно так будет работать управление со страницы или с геймпада, и
// проверять надо тот же тракт, а не отдельный.
static esp_err_t move_to(const joint_t *j, size_t index, float target_us,
                         lcd1602_t *lcd)
{
    uint16_t clamped = (uint16_t)target_us;
    if (joint_clamp_us(j, &clamped)) {
        ESP_LOGW(TAG, "цель поджата до %u мкс пределами сустава", clamped);
    }
    target_us = (float)clamped;

    const float start_us = arm_target_us(index);
    const float ratio = (target_us >= start_us) ? TEST_RATIO : -TEST_RATIO;

    ESP_LOGI(TAG, "%s: едем в %.0f мкс с %.0f, доля скорости %+.2f",
             j->name, target_us, start_us, ratio);

    for (int waited = 0; waited < TEST_MOVE_TIMEOUT_MS; waited += TEST_POLL_MS) {
        if (!selftest_armed()) {
            // Перемычку сняли. Подтверждать разрешение перестаём, и через
            // ARM_COMMAND_TIMEOUT_MS задача управления встанет сама — но
            // ждать этого незачем, обнуляем скорости сразу. Сустав стоит
            // там, где его застали, и продолжает держать момент.
            arm_stop();
            ESP_LOGW(TAG, "%s: разрешение снято, стоим на %.0f мкс",
                     j->name, arm_target_us(index));
            return ESP_ERR_NOT_FINISHED;
        }

        // Оба подтверждения шлём каждый круг: и разрешение, и скорость.
        // Замолчавший selftest для arm.c ничем не отличается от отвалившегося
        // геймпада, и через ARM_COMMAND_TIMEOUT_MS движение встанет.
        arm_hold_enable();
        arm_set_velocity(index, ratio);

        vTaskDelay(pdMS_TO_TICKS(TEST_POLL_MS));

        const float now_us = arm_target_us(index);
        const bool arrived = (ratio > 0.0f) ? (now_us >= target_us)
                                            : (now_us <= target_us);
        if (arrived) {
            arm_set_velocity(index, 0.0f);

            // Останавливаемся не ровно на цели, а на первом шаге за ней:
            // задача управления двигает цель квантами по ratio * max_speed * dt,
            // у захвата это ~7.5 мкс за шаг. Сверять надо с тем, где сустав
            // реально встал, иначе один квант перебега съедает весь допуск.
            ESP_LOGI(TAG, "%s: цель достигнута, %.0f мкс (просили %.0f, "
                          "перебег %+.0f)",
                     j->name, now_us, target_us, now_us - target_us);

            // Даём серве доехать и проверяем обратным чтением. Цель в arm.c
            // и ширина импульса на выходе Maestro — разные вещи: цель
            // доезжает мгновенно, импульс ползёт с оглядкой на Set Speed.
            vTaskDelay(pdMS_TO_TICKS(300));

            uint16_t actual = 0;
            const esp_err_t err = maestro_get_position_us(j->channel, &actual);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "%s: позицию прочитать не смог (%s)",
                         j->name, esp_err_to_name(err));
                return err;
            }

            const int diff = (int)actual - (int)lroundf(now_us);
            ESP_LOGI(TAG, "%s: обратное чтение %u мкс, расхождение %+d",
                     j->name, actual, diff);

            if (lcd) {
                char line[LCD1602_COLS + 8];
                snprintf(line, sizeof(line), "%-5s %4u us", j->name, actual);
                lcd1602_line(lcd, 1, line);
            }

            if (diff > TEST_TOLERANCE_US || diff < -TEST_TOLERANCE_US) {
                ESP_LOGE(TAG, "%s: серва не там, где её просили", j->name);
                return ESP_FAIL;
            }
            return ESP_OK;
        }

        if (lcd && (waited % 100) == 0) {
            char line[LCD1602_COLS + 8];
            snprintf(line, sizeof(line), "%-5s %4d us", j->name, (int)now_us);
            lcd1602_line(lcd, 1, line);
        }
    }

    arm_set_velocity(index, 0.0f);
    ESP_LOGE(TAG, "%s: не доехал до %.0f мкс за %d мс", j->name, target_us,
             TEST_MOVE_TIMEOUT_MS);
    return ESP_ERR_TIMEOUT;
}

static void run_test(const joint_t *j, size_t index, lcd1602_t *lcd)
{
    // Стартуем от того, где сустав стоит сейчас, а не от константы.
    // arm.c держит эту цифру синхронной с железом с самого старта.
    const float start_us = arm_target_us(index);

    uint16_t actual = 0;
    if (maestro_get_position_us(j->channel, &actual) != ESP_OK) {
        ESP_LOGE(TAG, "позицию %s прочитать не удалось, тест отменён", j->name);
        return;
    }
    if (actual == 0) {
        ESP_LOGE(TAG, "выход канала %u отключён (позиция 0), двигать нечего",
                 j->channel);
        return;
    }

    ESP_LOGI(TAG, "старт с %.0f мкс, ход %d мкс", start_us, TEST_TRAVEL_US);
    if (lcd) {
        lcd1602_line(lcd, 0, "self-test: grip");
    }

    // Туда...
    esp_err_t err = move_to(j, index, start_us - TEST_TRAVEL_US, lcd);
    if (err == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        // ...и ровно обратно, откуда взяли.
        err = move_to(j, index, start_us, lcd);
    }

    arm_stop();

    if (lcd) {
        lcd1602_line(lcd, 0, err == ESP_OK ? "self-test: OK" : "self-test: FAIL");
    }
    ESP_LOGI(TAG, "тест завершён: %s", err == ESP_OK ? "успешно" : esp_err_to_name(err));
}

void selftest_init(void)
{
    configure_button();

    // Перед первым запуском разрешение обязано быть снято. Иначе забытая
    // на выводе перемычка выстрелила бы тестом сразу после подачи питания.
    s_rearmed = false;

    ESP_LOGI(TAG, "разрешение движения: GPIO%d, в покое %s%s",
             ARM_ENABLE_GPIO, selftest_armed() ? "замкнут" : "разомкнут",
             selftest_armed() ? "  <-- разомкни, иначе тест не запустится" : "");
    ESP_LOGI(TAG, "чтобы двинуть %s: замкнуть GPIO%d на землю и ДЕРЖАТЬ",
             TEST_JOINT_NAME, ARM_ENABLE_GPIO);
}

void selftest_poll(lcd1602_t *lcd)
{
    if (!selftest_armed()) {
        s_rearmed = true;   // разомкнули — можно будет запускать
        return;
    }
    if (!s_rearmed) {
        return;             // держат с самого начала, ждём размыкания
    }
    s_rearmed = false;

    const int index = find_test_joint();
    if (index < 0) {
        ESP_LOGE(TAG, "сустав %s в таблице не найден", TEST_JOINT_NAME);
        return;
    }

    ESP_LOGI(TAG, "разрешение получено, поехали");
    run_test(&JOINTS[index], (size_t)index, lcd);
}
