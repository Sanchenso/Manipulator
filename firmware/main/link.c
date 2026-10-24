#include "link.h"

#include <string.h>

#include "arm.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "joints.h"
#include "lwip/sockets.h"
#include "net_config.h"
#include "wifi.h"

static const char *TAG = "link";

#define LINK_TASK_STACK 4096
#define LINK_TASK_PRIO  5

// Сколько ждём кадр, прежде чем вернуться в цикл. Не таймаут управления —
// тот живёт в arm.c и вдесятеро короче. Здесь просто чтобы задача
// просыпалась и могла заметить, что клиент замолчал.
#define LINK_RECV_TIMEOUT_MS 200

// Молчание дольше этого пишем в лог один раз. Движение к этому моменту
// давно остановлено сторожем arm.c, это только запись для человека.
#define LINK_SILENCE_MS 1000

#define LINK_FRAME_SIZE    8    // версия 1: доли скорости, int8
#define LINK_FRAME_SIZE_V2 14   // версия 2: скорости или цели, int16 (см. link.h)

// Порядок суставов в кадре. Имена, а не номера: в joints.h строки могут
// переехать, а протокол от этого меняться не должен.
static const char *const FRAME_JOINTS[] = {"base", "lift", "reach", "grip"};
#define FRAME_JOINT_COUNT (sizeof(FRAME_JOINTS) / sizeof(FRAME_JOINTS[0]))

static int s_joint_index[FRAME_JOINT_COUNT];

static SemaphoreHandle_t s_lock;
static link_stats_t s_stats;
static uint8_t s_last_seq;
static bool s_seq_valid;

static esp_err_t resolve_joints(void)
{
    for (size_t i = 0; i < FRAME_JOINT_COUNT; i++) {
        s_joint_index[i] = arm_joint_index(FRAME_JOINTS[i]);
        if (s_joint_index[i] < 0) {
            ESP_LOGE(TAG, "сустава «%s» нет в таблице — протокол и joints.h "
                          "разошлись", FRAME_JOINTS[i]);
            return ESP_ERR_NOT_FOUND;
        }
    }
    return ESP_OK;
}

static void apply_frame(const uint8_t *frame)
{
    const uint8_t flags = frame[2];
    const uint8_t seq = frame[3];

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_stats.frames++;
    s_stats.enabled = (flags & LINK_FLAG_ENABLE) != 0;
    if (s_seq_valid) {
        // Разница больше единицы — столько кадров не доехало. UDP этого
        // не обещает, и знать величину потерь полезнее, чем делать вид,
        // что их нет.
        const uint8_t gap = (uint8_t)(seq - s_last_seq);
        if (gap > 1) {
            s_stats.lost += gap - 1;
        }
    }
    s_last_seq = seq;
    s_seq_valid = true;
    xSemaphoreGive(s_lock);

    // Разрешение подтверждаем ТОЛЬКО пока стоит бит. Отпущенная кнопка
    // на ПК означает, что подтверждение просто перестаёт приходить, и через
    // ARM_COMMAND_TIMEOUT_MS arm.c остановит суставы сам. Команды «запретить»
    // в протоколе нет намеренно: её потеря была бы опасной, а потеря
    // подтверждения — безопасна.
    if (flags & LINK_FLAG_ENABLE) {
        arm_hold_enable();
    }

    if (frame[1] == LINK_FRAME_VERSION_GOALS) {
        const uint8_t modes = frame[4];
        arm_set_goal_cap((float)frame[5] / 100.0f);
        for (size_t i = 0; i < FRAME_JOINT_COUNT; i++) {
            const int16_t raw = (int16_t)((uint16_t)frame[6 + 2 * i] |
                                          ((uint16_t)frame[7 + 2 * i] << 8));
            const float value = (float)raw / 10000.0f;
            if (modes & (1u << i)) {
                arm_set_goal((size_t)s_joint_index[i], value);
            } else {
                arm_set_velocity((size_t)s_joint_index[i], value);
            }
        }
        return;
    }

    for (size_t i = 0; i < FRAME_JOINT_COUNT; i++) {
        const int8_t raw = (int8_t)frame[4 + i];
        arm_set_velocity((size_t)s_joint_index[i], (float)raw / 100.0f);
    }
}

static void link_task(void *arg)
{
    (void)arg;

    const int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "сокет не создался: errno %d", errno);
        vTaskDelete(NULL);
        return;
    }

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(NET_LINK_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "порт %d занять не удалось: errno %d", NET_LINK_PORT, errno);
        close(sock);
        vTaskDelete(NULL);
        return;
    }

    const struct timeval timeout = {
        .tv_sec = LINK_RECV_TIMEOUT_MS / 1000,
        .tv_usec = (LINK_RECV_TIMEOUT_MS % 1000) * 1000,
    };
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

    ESP_LOGI(TAG, "жду кадры на UDP %s:%d", NET_AP_IP, NET_LINK_PORT);

    uint8_t buffer[64];
    TickType_t last_frame = xTaskGetTickCount();
    bool silent = true;

    while (true) {
        struct sockaddr_storage from;
        socklen_t from_len = sizeof(from);
        const int got = recvfrom(sock, buffer, sizeof(buffer), 0,
                                 (struct sockaddr *)&from, &from_len);

        if (got <= 0) {
            // Тишина. Скорости уже обнулены сторожем в arm.c, здесь только
            // запись в лог, и только по переходу.
            if (!silent &&
                (xTaskGetTickCount() - last_frame) > pdMS_TO_TICKS(LINK_SILENCE_MS)) {
                silent = true;
                ESP_LOGW(TAG, "кадров нет, движение остановлено сторожем");
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_seq_valid = false;   // счётчик собеседника начнётся заново
                s_stats.enabled = false;
                xSemaphoreGive(s_lock);
            }
            continue;
        }

        const bool good_length =
            (got == LINK_FRAME_SIZE && buffer[1] == LINK_FRAME_VERSION) ||
            (got == LINK_FRAME_SIZE_V2 && buffer[1] == LINK_FRAME_VERSION_GOALS);
        if (!good_length || buffer[0] != LINK_FRAME_MAGIC) {
            // Мусор с открытого порта: чей-то сканер, старая версия клиента,
            // обрезанный пакет. Молча не исполняем.
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_stats.bad++;
            xSemaphoreGive(s_lock);
            continue;
        }

        last_frame = xTaskGetTickCount();
        if (silent) {
            silent = false;
            ESP_LOGI(TAG, "кадры пошли");
        }

        apply_frame(buffer);
    }
}

void link_take_stats(link_stats_t *out)
{
    if (s_lock == NULL) {
        memset(out, 0, sizeof(*out));
        return;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_stats;
    s_stats.frames = 0;
    s_stats.bad = 0;
    s_stats.lost = 0;
    xSemaphoreGive(s_lock);

    out->client = wifi_has_client();
}

esp_err_t link_init(void)
{
    const esp_err_t err = resolve_joints();
    if (err != ESP_OK) {
        return err;
    }

    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        ESP_LOGE(TAG, "мьютекс не создался");
        return ESP_ERR_NO_MEM;
    }

    memset(&s_stats, 0, sizeof(s_stats));
    s_seq_valid = false;

    if (xTaskCreate(link_task, "link", LINK_TASK_STACK, NULL,
                    LINK_TASK_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "задача приёма не запустилась");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
