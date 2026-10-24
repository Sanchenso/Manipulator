#include "ble_pad.h"

#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_hs.h"
#include "host/ble_hs_adv.h"
#include "host/ble_sm.h"
#include "host/ble_store.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs_flash.h"

static const char *TAG = "ble_pad";

// Привязка (bond) хранится через эту функцию. Прототип объявлен здесь
// намеренно: в ESP-IDF 5.5.4 он не выставлен ни в один публичный
// заголовок, а сам символ есть. Так же делает и пример blecent.
void ble_store_config_init(void);

// ---------------------------------------------------------------------------
// Что ищем в эфире
// ---------------------------------------------------------------------------

// По подстроке имени, а не по индексу: порядок устройств в эфире случайный.
#define WANTED_NAME "Xbox"

// Категория «HID» в перечне appearance от Bluetooth SIG: 0x03C0, младшие
// шесть бит уточняют вид (0x03C4 — геймпад). Проверяем категорию, а не
// точное значение: геймпад другого производителя может назваться
// джойстиком, и отбрасывать его из-за двух бит было бы глупо.
#define APPEARANCE_HID_CATEGORY  0x03C0
#define APPEARANCE_CATEGORY_MASK 0xFFC0

#define UUID_HID_SERVICE 0x1812
#define UUID_REPORT      0x2A4D   // характеристика отчёта
#define UUID_CCC         0x2902   // дескриптор «включить уведомления»
#define UUID_REPORT_REF  0x2908   // дескриптор «какой это отчёт»

// Тип отчёта в дескрипторе Report Reference: 1 = Input, 2 = Output,
// 3 = Feature. Нам нужен входной.
#define REPORT_TYPE_INPUT 1

#define SCAN_MS 5000

// ---------------------------------------------------------------------------
// Параметры соединения
// ---------------------------------------------------------------------------

// Интервал соединения 7.5…15 мс. Это и есть та задержка, ради которой
// уходит звено «геймпад → ПК → Wi-Fi».
#define CONN_ITVL_MIN 6    // единицы 1.25 мс
#define CONN_ITVL_MAX 12

// Supervision timeout — 1 секунда, единицы 10 мс.
//
// В Wi-Fi-пути детектором обрыва был сторож arm.c: ПК слал кадры
// непрерывно, и молчание дольше 300 мс означало беду. Здесь так нельзя:
// геймпад в покое МОЛЧИТ, отчёт идёт только по изменению, и кадры
// генерирует сам ble_link.c. Значит детектором обрыва становится
// канальный уровень BLE — пустые пакеты каждый интервал соединения
// и есть признак жизни.
//
// Секунда выбрана осознанно (16.09.2026). При интервале 15 мс это ~66
// пропущенных событий подряд: случайная помеха столько не длится, ложных
// обрывов не будет. Плата за запас — до секунды движения вслепую, если
// пульт пропал с отклонённым стиком.
#define CONN_SUPERVISION_TIMEOUT 100
#define CONN_LATENCY 0

// ---------------------------------------------------------------------------
// Нормировка
// ---------------------------------------------------------------------------

// Мёртвая зона переносится из config/gamepad_xbox.yaml — единственное,
// что оттуда вообще переносится. Номера осей и rest: -1.0 у курков — нет.
//
// Середина стиков плавает до ±1570 отсчётов между сеансами, то есть
// константой её считать нельзя. 0.15 от ПОЛОВИНЫ шкалы это ±4915
// отсчётов — примерно трёхкратный запас над худшим наблюдавшимся
// смещением. (В docs/ble.md запас назван шестикратным: там 0.15 взяли
// от полной шкалы 65535. Сравнивать надо с половиной — порог отсчитывают
// от центра в одну сторону.)
#define STICK_DEADZONE   0.15f
#define TRIGGER_DEADZONE 0.10f

// Курки десятибитные, хотя и лежат в 16-битных полях: упор даёт ровно
// 1023, а не 65535. Поле шире значения — не путать.
#define TRIGGER_FULL 1023.0f

// ---------------------------------------------------------------------------
// Состояние
// ---------------------------------------------------------------------------

typedef enum {
    ST_IDLE,        // стек ещё не синхронизировался или связи нет
    ST_SCAN,        // слушаем эфир
    ST_CONNECT,     // подключаемся
    ST_SECURE,      // соединились, поднимаем шифрование
    ST_DISCOVER,    // обходим GATT
    ST_READY,       // подписка встала, отчёты идут
} pad_state_e;

#define MAX_CHRS 16

typedef struct {
    uint16_t def_handle;
    uint16_t val_handle;
    uint16_t end_handle;    // где кончаются её дескрипторы
    uint16_t ccc_handle;
    uint16_t ref_handle;
    uint8_t properties;
    uint16_t uuid16;        // 0, если UUID не 16-битный
    uint8_t report_id;
    uint8_t report_type;
    bool ref_valid;
} chr_info_t;

static ble_pad_report_cb_t s_cb;

static volatile pad_state_e s_state = ST_IDLE;
static uint8_t s_own_addr_type;
static uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_notify_handle;

static ble_addr_t s_candidate;      // нашли по appearance, имя не доехало
static bool s_have_candidate;

static uint16_t s_svc_start, s_svc_end;
static chr_info_t s_chrs[MAX_CHRS];
static uint8_t s_chr_count;

static SemaphoreHandle_t s_lock;
static ble_pad_stats_t s_stats;

// Сколько сеансов подряд закончились, не дав ни одного отчёта. Привязка
// стирается только после трёх: разошедшиеся ключи и случайная помеха
// выглядят снаружи одинаково, а лечатся по-разному, и стирать привязку
// от первого же чиха значит терять её на ровном месте.
#define BAD_SESSIONS_BEFORE_CLEAR 3
static uint8_t s_bad_sessions;
static bool s_session_had_reports;

// Дошёл ли сеанс до шифрования. Считать «плохими» надо ТОЛЬКО те сеансы,
// что до него не дошли: привязка лечит ровно этот отказ. Если канал
// зашифровался, а отчётов всё равно нет, ключи ни при чём — дело в GATT,
// и стирание привязки только заставит человека лишний раз спаривать
// геймпад, спрятав настоящую причину.
static bool s_session_encrypted;

// Задача-надзиратель: пересканировать после разрыва. Из обработчика
// событий этого не сделать — там нужна пауза, а спать в колбэке NimBLE
// нельзя, он крутится в задаче хоста.
static SemaphoreHandle_t s_kick;

static int gap_event(struct ble_gap_event *event, void *arg);
static void discover_service(void);
static void walk_descriptors(uint8_t from);
static void walk_report_refs(uint8_t from);
static void choose_and_subscribe(void);

// ---------------------------------------------------------------------------
// Разбор отчёта
// ---------------------------------------------------------------------------

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

// Мёртвая зона с пересчётом остатка на полный диапазон. Без пересчёта
// сустав трогался бы рывком: сразу за границей скорость прыгала бы
// с нуля до deadzone-доли от максимума. Один в один _apply_deadzone()
// из manipulator/gamepad.py.
static float deadzone(float value, float dz)
{
    const float magnitude = value < 0.0f ? -value : value;
    if (magnitude <= dz) {
        return 0.0f;
    }
    const float scaled = (magnitude - dz) / (1.0f - dz);
    return value > 0.0f ? scaled : -scaled;
}

// Стик: сырые 0…65535 в -1…+1. Влево и вверх дают ноль, вправо и вниз
// 65535 — знак получается как у SDL, вправо и вниз положительные.
static float stick(uint16_t raw)
{
    return deadzone((float)raw / 32767.5f - 1.0f, STICK_DEADZONE);
}

// Курок: сырые 0…1023 в 0…1. В покое НОЛЬ. Это прямо противоречит
// config/gamepad_xbox.yaml, где у курков rest: -1.0 — там SDL нормирует
// ход в -1…+1, а сырой HID отсчитывает от нуля. Пересчёта
// (raw - rest) / (1 - rest) здесь не нужно вовсе.
static float trigger(uint16_t raw)
{
    float value = (float)raw / TRIGGER_FULL;
    if (value < 0.0f) {
        value = 0.0f;
    } else if (value > 1.0f) {
        value = 1.0f;
    }
    return deadzone(value, TRIGGER_DEADZONE);
}

static void decode(const uint8_t *d)
{
    const ble_pad_state_t st = {
        .lx = stick(le16(d + 0)),
        .ly = stick(le16(d + 2)),
        .rx = stick(le16(d + 4)),
        .ry = stick(le16(d + 6)),
        // Байты 8–9 — это LT, 10–11 — RT. Подтверждено нажатием
        // 16.09.2026, а не взято из общепринятого порядка: от этого
        // зависит, какой курок открывает захват, а какой закрывает.
        .lt = trigger(le16(d + 8)),
        .rt = trigger(le16(d + 10)),
        .hat = d[12],
        .buttons = d[13],
        .stop = (d[13] & BLE_PAD_BTN_RB) != 0,
    };

    if (s_cb) {
        s_cb(&st);
    }
}

// ---------------------------------------------------------------------------
// Обход GATT
// ---------------------------------------------------------------------------

static uint16_t uuid16_of(const ble_uuid_any_t *uuid)
{
    return uuid->u.type == BLE_UUID_TYPE_16 ? ble_uuid_u16(&uuid->u) : 0;
}

static bool is_input_report(const chr_info_t *c)
{
    return c->uuid16 == UUID_REPORT &&
           (c->properties & BLE_GATT_CHR_PROP_NOTIFY) != 0;
}

static void fail(const char *what, int rc)
{
    ESP_LOGE(TAG, "%s: rc=%d, рву соединение", what, rc);
    if (s_conn != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(s_conn, BLE_ERR_REM_USER_CONN_TERM);
    }
}

static int on_ccc_written(uint16_t conn, const struct ble_gatt_error *error,
                          struct ble_gatt_attr *attr, void *arg)
{
    (void)conn;
    (void)attr;
    const uint8_t idx = (uint8_t)(uintptr_t)arg;

    if (error->status != 0) {
        // Вот ЭТА ошибка настоящая, в отличие от той, что печатает
        // esp_hidh: он пишет 0x0001 в handle самой характеристики
        // (только чтение и уведомления) и получает Write Not Permitted,
        // а в CCC пишет вторым вызовом, чей результат не виден.
        fail("подписка не встала", error->status);
        return 0;
    }

    s_notify_handle = s_chrs[idx].val_handle;
    s_state = ST_READY;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_stats.subscribed = true;
    xSemaphoreGive(s_lock);

    ESP_LOGI(TAG, "подписка встала: отчёт id=%u, значение handle %u, CCC %u",
             s_chrs[idx].report_id, s_chrs[idx].val_handle, s_chrs[idx].ccc_handle);
    ESP_LOGI(TAG, "геймпад готов. RB — стоп, перевзвод — держать RB 2 с");
    return 0;
}

static void choose_and_subscribe(void)
{
    int chosen = -1;

    // Сначала по Report Reference: нужен входной отчёт с нужным номером.
    for (uint8_t i = 0; i < s_chr_count; i++) {
        const chr_info_t *c = &s_chrs[i];
        if (is_input_report(c) && c->ref_valid &&
            c->report_id == BLE_PAD_REPORT_ID &&
            c->report_type == REPORT_TYPE_INPUT) {
            chosen = i;
            break;
        }
    }

    // Запасной признак: единственная характеристика отчёта с уведомлениями.
    // Дескриптор Report Reference по спецификации HOGP обязателен, но если
    // его почему-то не отдали, лучше подписаться на очевидного кандидата,
    // чем встать намертво. Длину отчёта всё равно проверяем при приёме.
    if (chosen < 0) {
        int count = 0, last = -1;
        for (uint8_t i = 0; i < s_chr_count; i++) {
            if (is_input_report(&s_chrs[i])) {
                count++;
                last = i;
            }
        }
        if (count == 1) {
            chosen = last;
            ESP_LOGW(TAG, "Report Reference не прочитался, беру единственный "
                          "отчёт с уведомлениями (handle %u)",
                     s_chrs[last].val_handle);
        }
    }

    if (chosen < 0) {
        fail("подходящего входного отчёта в службе HID нет", 0);
        return;
    }
    if (s_chrs[chosen].ccc_handle == 0) {
        // Отчёт опознан, а включить уведомления нечем. Почти наверняка
        // дескриптор не попал в обход — сверять надо диапазон, а не
        // устройство.
        fail("у отчёта не нашлось CCC, подписываться некуда", 0);
        return;
    }

    const uint8_t value[2] = {0x01, 0x00};   // Notifications = 1
    const int rc = ble_gattc_write_flat(s_conn, s_chrs[chosen].ccc_handle,
                                        value, sizeof(value), on_ccc_written,
                                        (void *)(uintptr_t)chosen);
    if (rc != 0) {
        fail("запись в CCC не пошла", rc);
    }
}

static int on_report_ref(uint16_t conn, const struct ble_gatt_error *error,
                         struct ble_gatt_attr *attr, void *arg)
{
    (void)conn;
    const uint8_t idx = (uint8_t)(uintptr_t)arg;

    if (error->status == 0 && attr != NULL && attr->om != NULL) {
        uint8_t raw[2] = {0, 0};
        uint16_t got = 0;
        if (ble_hs_mbuf_to_flat(attr->om, raw, sizeof(raw), &got) == 0 && got >= 2) {
            s_chrs[idx].report_id = raw[0];
            s_chrs[idx].report_type = raw[1];
            s_chrs[idx].ref_valid = true;
            ESP_LOGI(TAG, "  отчёт handle %u: id=%u, тип=%u",
                     s_chrs[idx].val_handle, raw[0], raw[1]);
        }
    } else if (error->status != 0) {
        // Не повод сдаваться: ниже есть запасной путь по единственному
        // отчёту с уведомлениями.
        ESP_LOGW(TAG, "  Report Reference handle %u не прочитался: rc=%d",
                 s_chrs[idx].ref_handle, error->status);
    }

    walk_report_refs((uint8_t)(idx + 1));
    return 0;
}

static void walk_report_refs(uint8_t from)
{
    for (uint8_t i = from; i < s_chr_count; i++) {
        if (!is_input_report(&s_chrs[i]) || s_chrs[i].ref_handle == 0) {
            continue;
        }
        const int rc = ble_gattc_read(s_conn, s_chrs[i].ref_handle,
                                      on_report_ref, (void *)(uintptr_t)i);
        if (rc != 0) {
            ESP_LOGW(TAG, "чтение Report Reference не пошло: rc=%d", rc);
            continue;
        }
        return;
    }
    choose_and_subscribe();
}

static int on_dsc(uint16_t conn, const struct ble_gatt_error *error,
                  uint16_t chr_val_handle, const struct ble_gatt_dsc *dsc,
                  void *arg)
{
    (void)conn;
    (void)chr_val_handle;
    const uint8_t idx = (uint8_t)(uintptr_t)arg;

    if (error->status == 0 && dsc != NULL) {
        switch (uuid16_of(&dsc->uuid)) {
        case UUID_CCC:
            s_chrs[idx].ccc_handle = dsc->handle;
            break;
        case UUID_REPORT_REF:
            s_chrs[idx].ref_handle = dsc->handle;
            break;
        default:
            break;
        }
        return 0;
    }

    // BLE_HS_EDONE — дескрипторы этой характеристики кончились, это норма.
    if (error->status != BLE_HS_EDONE) {
        ESP_LOGW(TAG, "дескрипторы handle %u: rc=%d",
                 s_chrs[idx].val_handle, error->status);
    }
    walk_descriptors((uint8_t)(idx + 1));
    return 0;
}

static void walk_descriptors(uint8_t from)
{
    for (uint8_t i = from; i < s_chr_count; i++) {
        if (!is_input_report(&s_chrs[i])) {
            continue;
        }
        // Диапазон дескрипторов — от значения до начала следующей
        // характеристики. Именно поэтому обходим ВСЕ характеристики
        // службы, а не только отчёты: иначе в диапазон попали бы чужие
        // дескрипторы, и подписка ушла бы не туда.
        //
        // Первым параметром идёт handle ЗНАЧЕНИЯ, а не первого дескриптора.
        // NimBLE кладёт его в prev_handle и запрашивает с prev_handle + 1
        // сама. Прибавить единицу «чтобы начать после значения» — значит
        // перескочить первый дескриптор, а это ровно CCC: у Xbox значение
        // 30, CCC 31, Report Reference 32. Симптом получается обманчивый —
        // Report Reference читается, отчёт опознан, а подписаться некуда.
        if (s_chrs[i].val_handle >= s_chrs[i].end_handle) {
            continue;   // дескрипторов нет вовсе
        }
        const int rc = ble_gattc_disc_all_dscs(s_conn, s_chrs[i].val_handle,
                                               s_chrs[i].end_handle,
                                               on_dsc, (void *)(uintptr_t)i);
        if (rc != 0) {
            ESP_LOGW(TAG, "обход дескрипторов не пошёл: rc=%d", rc);
            continue;
        }
        return;
    }
    walk_report_refs(0);
}

static int on_chr(uint16_t conn, const struct ble_gatt_error *error,
                  const struct ble_gatt_chr *chr, void *arg)
{
    (void)conn;
    (void)arg;

    if (error->status == 0 && chr != NULL) {
        if (s_chr_count < MAX_CHRS) {
            chr_info_t *c = &s_chrs[s_chr_count++];
            memset(c, 0, sizeof(*c));
            c->def_handle = chr->def_handle;
            c->val_handle = chr->val_handle;
            c->properties = chr->properties;
            c->uuid16 = uuid16_of(&chr->uuid);
        } else {
            ESP_LOGW(TAG, "характеристик больше %d, остальные пропущены", MAX_CHRS);
        }
        return 0;
    }

    if (error->status != BLE_HS_EDONE) {
        fail("характеристики службы HID не обошлись", error->status);
        return 0;
    }

    // Границы дескрипторов считаются здесь, когда известен весь список.
    for (uint8_t i = 0; i < s_chr_count; i++) {
        s_chrs[i].end_handle = (i + 1 < s_chr_count)
                                   ? (uint16_t)(s_chrs[i + 1].def_handle - 1)
                                   : s_svc_end;
    }

    ESP_LOGI(TAG, "служба HID: характеристик %u", s_chr_count);
    walk_descriptors(0);
    return 0;
}

static int on_svc(uint16_t conn, const struct ble_gatt_error *error,
                  const struct ble_gatt_svc *svc, void *arg)
{
    (void)conn;
    (void)arg;

    if (error->status == 0 && svc != NULL) {
        if (s_svc_start == 0) {
            s_svc_start = svc->start_handle;
            s_svc_end = svc->end_handle;
        }
        return 0;
    }

    if (error->status != BLE_HS_EDONE) {
        fail("поиск службы HID не прошёл", error->status);
        return 0;
    }
    if (s_svc_start == 0) {
        fail("службы HID у устройства нет", 0);
        return 0;
    }

    const int rc = ble_gattc_disc_all_chrs(s_conn, s_svc_start, s_svc_end,
                                           on_chr, NULL);
    if (rc != 0) {
        fail("обход характеристик не пошёл", rc);
    }
    return 0;
}

static void discover_service(void)
{
    s_state = ST_DISCOVER;
    s_svc_start = 0;
    s_svc_end = 0;
    s_chr_count = 0;

    // Карту отчётов (0x2A4B) не читаем вовсе: формат отчёта известен
    // замером, а именно её разбор и был главной сложностью в esp_hidh.
    // Protocol Mode (0x2A4E) тоже не трогаем — по спецификации HOGP
    // режим отчётов подразумевается по умолчанию. Заодно исчезает
    // и дефект с неинициализированным protocol_mode: нечему мусорить.
    const int rc = ble_gattc_disc_svc_by_uuid(s_conn,
                                              BLE_UUID16_DECLARE(UUID_HID_SERVICE),
                                              on_svc, NULL);
    if (rc != 0) {
        fail("поиск службы HID не запустился", rc);
    }
}

// ---------------------------------------------------------------------------
// Скан и соединение
// ---------------------------------------------------------------------------

static void start_scan(void)
{
    const struct ble_gap_disc_params params = {
        .itvl = 0,
        .window = 0,
        .filter_policy = 0,
        .limited = 0,
        // Активный скан: полное имя едет отдельным пакетом, в ответе
        // на запрос (SCAN_RSP). Пассивным сканом геймпад виден безымянным.
        .passive = 0,
        .filter_duplicates = 1,
    };

    s_have_candidate = false;
    s_state = ST_SCAN;

    const int rc = ble_gap_disc(s_own_addr_type, SCAN_MS, &params, gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "скан не запустился: rc=%d", rc);
        s_state = ST_IDLE;
        xSemaphoreGive(s_kick);
        return;
    }
    ESP_LOGI(TAG, "слушаю эфир %d с...", SCAN_MS / 1000);
}

static void connect_to(const ble_addr_t *addr, const char *why)
{
    ble_gap_disc_cancel();
    s_state = ST_CONNECT;

    ESP_LOGI(TAG, "подключаюсь к %02x:%02x:%02x:%02x:%02x:%02x (%s)",
             addr->val[5], addr->val[4], addr->val[3],
             addr->val[2], addr->val[1], addr->val[0], why);

    const struct ble_gap_conn_params params = {
        .scan_itvl = 0x0010,
        .scan_window = 0x0010,
        .itvl_min = CONN_ITVL_MIN,
        .itvl_max = CONN_ITVL_MAX,
        .latency = CONN_LATENCY,
        .supervision_timeout = CONN_SUPERVISION_TIMEOUT,
        .min_ce_len = 0,
        .max_ce_len = 0,
    };

    const int rc = ble_gap_connect(s_own_addr_type, addr, 10000, &params,
                                   gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "подключиться не вышло: rc=%d", rc);
        s_state = ST_IDLE;
        xSemaphoreGive(s_kick);
    }
}

// Годится ли устройство в геймпады. Два признака, и оба нужны: имя
// приезжает ОТДЕЛЬНЫМ пакетом и за один заход может не доехать, а
// appearance едет в самой рекламе.
static void look_at_device(const struct ble_gap_disc_desc *disc)
{
    struct ble_hs_adv_fields fields;
    if (ble_hs_adv_parse_fields(&fields, disc->data, disc->length_data) != 0) {
        return;
    }

    bool hid = false;
    for (int i = 0; i < fields.num_uuids16; i++) {
        if (ble_uuid_u16(&fields.uuids16[i].u) == UUID_HID_SERVICE) {
            hid = true;
        }
    }
    if (fields.appearance_is_present &&
        (fields.appearance & APPEARANCE_CATEGORY_MASK) == APPEARANCE_HID_CATEGORY) {
        hid = true;
    }

    char name[32] = {0};
    if (fields.name != NULL && fields.name_len > 0) {
        const size_t n = fields.name_len < sizeof(name) - 1 ? fields.name_len
                                                            : sizeof(name) - 1;
        memcpy(name, fields.name, n);
    }

    // Имя нашлось — берём сразу, не дожидаясь конца скана.
    if (name[0] != 0 && strstr(name, WANTED_NAME) != NULL) {
        ESP_LOGI(TAG, "нашёлся «%s», RSSI %d", name, disc->rssi);
        connect_to(&disc->addr, "по имени");
        return;
    }

    // Иначе запоминаем как запасной вариант. Склеивать рекламу
    // и scan response, как это приходится делать в esp_hid_gap.c,
    // не нужно: нам хватает одного адреса, а не полной карточки.
    if (hid && !s_have_candidate) {
        s_have_candidate = true;
        s_candidate = disc->addr;
        ESP_LOGI(TAG, "кандидат %02x:%02x:%02x:%02x:%02x:%02x, RSSI %d, "
                      "appearance 0x%04x, имя «%s»",
                 disc->addr.val[5], disc->addr.val[4], disc->addr.val[3],
                 disc->addr.val[2], disc->addr.val[1], disc->addr.val[0],
                 disc->rssi, fields.appearance, name[0] ? name : "(нет)");
    }
}

// ---------------------------------------------------------------------------
// События GAP
// ---------------------------------------------------------------------------

static void session_closed(int reason)
{
    s_state = ST_IDLE;
    s_conn = BLE_HS_CONN_HANDLE_NONE;
    s_notify_handle = 0;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_stats.connected = false;
    s_stats.subscribed = false;
    s_stats.drops++;
    xSemaphoreGive(s_lock);

    // Причину печатаем расшифрованной: NimBLE кодирует ошибки HCI как
    // 0x200 + код, и «reason=520» в сыром виде не говорит ничего,
    // а это всего лишь 0x08 — таймаут соединения.
    if (reason >= 0x200 && reason < 0x300) {
        ESP_LOGW(TAG, "связь с геймпадом потеряна: HCI 0x%02X (reason=%d)",
                 reason - 0x200, reason);
    } else {
        ESP_LOGW(TAG, "связь с геймпадом потеряна: reason=%d", reason);
    }

    if (s_session_had_reports) {
        s_bad_sessions = 0;
    } else if (s_session_encrypted) {
        // Спаривание прошло, отчётов нет. Привязка тут ни при чём —
        // смотреть надо строки обхода GATT выше по логу.
        s_bad_sessions = 0;
        ESP_LOGW(TAG, "канал был зашифрован, а отчётов не было: дело "
                      "не в привязке, смотри обход GATT выше");
    } else {
        s_bad_sessions++;
        ESP_LOGW(TAG, "сеанс оборвался до шифрования (%u подряд из %d)",
                 s_bad_sessions, BAD_SESSIONS_BEFORE_CLEAR);
        if (s_bad_sessions >= BAD_SESSIONS_BEFORE_CLEAR) {
            s_bad_sessions = 0;
            // Геймпад помнит ТОЛЬКО ОДИН хост: стоит подключить его к ПК,
            // и он забывает плату, а у платы в NVS остаётся ключ, которым
            // уже никто не откроет. Снаружи это выглядит как таймаут
            // на ровном месте.
            const int rc = ble_store_clear();
            ESP_LOGW(TAG, "стираю привязку (rc=%d). Геймпад перевести "
                          "в режим привязки: держать кнопку сверху "
                          "до ЧАСТОГО мигания", rc);
        }
    }

    xSemaphoreGive(s_kick);
}

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    struct ble_gap_conn_desc desc;
    int rc;

    switch (event->type) {
    case BLE_GAP_EVENT_DISC:
        if (s_state == ST_SCAN) {
            look_at_device(&event->disc);
        }
        return 0;

    case BLE_GAP_EVENT_DISC_COMPLETE:
        // Прилетает и когда скан кончился сам, и когда мы его отменили
        // ради подключения. Различаем по состоянию.
        if (s_state != ST_SCAN) {
            return 0;
        }
        if (s_have_candidate) {
            connect_to(&s_candidate, "по appearance");
        } else {
            ESP_LOGW(TAG, "геймпада в эфире нет. Он должен быть в режиме "
                          "привязки: держать кнопку сверху до ЧАСТОГО мигания");
            s_state = ST_IDLE;
            xSemaphoreGive(s_kick);
        }
        return 0;

    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status != 0) {
            ESP_LOGW(TAG, "соединение не установилось: rc=%d",
                     event->connect.status);
            s_state = ST_IDLE;
            xSemaphoreGive(s_kick);
            return 0;
        }

        s_conn = event->connect.conn_handle;
        s_state = ST_SECURE;
        s_session_had_reports = false;
        s_session_encrypted = false;
        ESP_LOGI(TAG, "соединился, поднимаю шифрование");

        // Шифрование инициируем СРАЗУ и сами. Xbox не отдаёт защищённые
        // характеристики по открытому каналу — чтение возвращает ATT 0x0F,
        // Insufficient Encryption. В esp_hidh этого вызова нет ни одного
        // на весь компонент, и разведке пришлось поднимать шифрование
        // сбоку, отдельной задачей. Здесь клиент свой, и костыль не нужен.
        rc = ble_gap_security_initiate(s_conn);
        if (rc != 0 && rc != BLE_HS_EALREADY) {
            fail("шифрование не инициировалось", rc);
        }
        return 0;

    case BLE_GAP_EVENT_ENC_CHANGE:
        if (event->enc_change.status != 0) {
            fail("шифрование не поднялось", event->enc_change.status);
            return 0;
        }
        if (ble_gap_conn_find(s_conn, &desc) == 0) {
            ESP_LOGI(TAG, "канал зашифрован (bonded=%d, authenticated=%d)",
                     desc.sec_state.bonded, desc.sec_state.authenticated);
        }
        s_session_encrypted = true;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_stats.connected = true;
        xSemaphoreGive(s_lock);
        discover_service();
        return 0;

    case BLE_GAP_EVENT_REPEAT_PAIRING:
        // Геймпад спаривается заново, а у нас на него ещё лежит старый
        // ключ. Точечно убираем именно его и повторяем — это аккуратнее,
        // чем стирать всё хранилище.
        if (ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc) == 0) {
            ble_store_util_delete_peer(&desc.peer_id_addr);
        }
        ESP_LOGW(TAG, "геймпад спаривается заново, старый ключ убран");
        return BLE_GAP_REPEAT_PAIRING_RETRY;

    case BLE_GAP_EVENT_CONN_UPDATE_REQ:
        // Таймингом канала распоряжаемся мы, а не геймпад. Причина
        // не в придирчивости: supervision timeout — это ЕДИНСТВЕННЫЙ
        // детектор обрыва в BLE-пути, и молча согласиться на чужие
        // пять секунд значит отменить решение об 1 секунде, ничего
        // об этом не написав.
        ESP_LOGI(TAG, "геймпад просит интервал %u..%u, latency %u, "
                      "таймаут %u — навязываю свои",
                 event->conn_update_req.peer_params->itvl_min,
                 event->conn_update_req.peer_params->itvl_max,
                 event->conn_update_req.peer_params->latency,
                 event->conn_update_req.peer_params->supervision_timeout);
        event->conn_update_req.self_params->itvl_min = CONN_ITVL_MIN;
        event->conn_update_req.self_params->itvl_max = CONN_ITVL_MAX;
        event->conn_update_req.self_params->latency = CONN_LATENCY;
        event->conn_update_req.self_params->supervision_timeout =
            CONN_SUPERVISION_TIMEOUT;
        event->conn_update_req.self_params->min_ce_len = 0;
        event->conn_update_req.self_params->max_ce_len = 0;
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        session_closed(event->disconnect.reason);
        return 0;

    case BLE_GAP_EVENT_NOTIFY_RX: {
        if (s_notify_handle == 0 ||
            event->notify_rx.attr_handle != s_notify_handle) {
            return 0;
        }

        uint8_t raw[BLE_PAD_REPORT_LEN];
        uint16_t got = 0;
        if (ble_hs_mbuf_to_flat(event->notify_rx.om, raw, sizeof(raw), &got) != 0 ||
            got < BLE_PAD_REPORT_LEN) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_stats.bad++;
            xSemaphoreGive(s_lock);
            return 0;
        }

        s_session_had_reports = true;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_stats.reports++;
        xSemaphoreGive(s_lock);

        decode(raw);
        return 0;
    }

    default:
        return 0;
    }
}

// ---------------------------------------------------------------------------
// Подъём стека
// ---------------------------------------------------------------------------

// Хост договорился с контроллером. Только отсюда можно начинать скан:
// до этого у хоста нет идентификационного адреса, и первый же
// ble_gap_disc() уходит в ble_hs_id_infer_auto() и падает там
// на LoadProhibited. Пример esp_hid_host обходится vTaskDelay(200),
// но это лотерея — ждать надо события, а не среднего времени.
static void on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "адрес не завёлся: rc=%d", rc);
        return;
    }

    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "тип адреса не определился: rc=%d", rc);
        return;
    }

    uint8_t addr[6] = {0};
    ble_hs_id_copy_addr(s_own_addr_type, addr, NULL);
    ESP_LOGI(TAG, "свой адрес %02x:%02x:%02x:%02x:%02x:%02x (тип %u)",
             addr[5], addr[4], addr[3], addr[2], addr[1], addr[0],
             s_own_addr_type);

    xSemaphoreGive(s_kick);
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "контроллер сброшен, причина %d", reason);
    s_state = ST_IDLE;
}

static void nimble_host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

// Надзиратель: держит поиск геймпада живым. Пауза перед сканом нужна,
// чтобы стек успел убрать за разорванным соединением, а спать
// в обработчике событий нельзя — он крутится в задаче хоста.
static void pad_task(void *arg)
{
    (void)arg;
    while (true) {
        xSemaphoreTake(s_kick, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(300));
        start_scan();
    }
}

esp_err_t ble_pad_init(ble_pad_report_cb_t cb)
{
    s_cb = cb;

    // NVS обязателен: в нём NimBLE хранит привязку. Без неё геймпад
    // пришлось бы спаривать заново после каждой перезагрузки, а без
    // шифрованного канала Xbox отчёты просто не шлёт.
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS не поднялся: %s", esp_err_to_name(err));
        return err;
    }

    s_lock = xSemaphoreCreateMutex();
    s_kick = xSemaphoreCreateBinary();
    if (s_lock == NULL || s_kick == NULL) {
        ESP_LOGE(TAG, "примитивы синхронизации не создались");
        return ESP_ERR_NO_MEM;
    }
    memset(&s_stats, 0, sizeof(s_stats));

    err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NimBLE не поднялся: %s", esp_err_to_name(err));
        return err;
    }

    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    // Параметры спаривания. Умолчания NimBLE не хранят привязку вовсе,
    // и для Xbox это приговор: без шифрованного канала он не отдаёт
    // характеристики отчётов.
    //
    // sm_bonding = 1 — хранить ключи в NVS.
    // sm_sc = 1 — LE Secure Connections.
    // sm_mitm = 0 и io_cap = NO_INPUT_OUTPUT — у платы нет ни экрана,
    //   ни клавиатуры, сверять код нечем. Получается Just Works:
    //   от подмены не защищает, но для геймпада на столе это адекватно.
    // Ключ идентификации (ID) нужен обязательно: геймпад ходит
    //   со случайным адресом, и без IRK мы не узнаем его после смены.
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

    ble_store_config_init();

    if (xTaskCreate(pad_task, "ble_pad", 3072, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "задача поиска не запустилась");
        return ESP_ERR_NO_MEM;
    }

    err = esp_nimble_enable(nimble_host_task);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "задача NimBLE не запустилась: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "ищу геймпад «%s» по BLE", WANTED_NAME);
    return ESP_OK;
}

bool ble_pad_connected(void)
{
    return s_state == ST_READY;
}

void ble_pad_take_stats(ble_pad_stats_t *out)
{
    if (s_lock == NULL) {
        memset(out, 0, sizeof(*out));
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_stats;
    s_stats.reports = 0;
    s_stats.bad = 0;
    s_stats.drops = 0;
    xSemaphoreGive(s_lock);
}
