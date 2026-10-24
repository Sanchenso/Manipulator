// Разведка BLE: найти геймпад, спариться и показать сырые HID-отчёты.
//
// ЭТО НЕ ПРОШИВКА МАНИПУЛЯТОРА. Отдельный проект, живёт в tools/ рядом
// с остальной диагностикой и по тому же правилу: НИЧЕГО НЕ ДВИГАЕТ.
// Ни Maestro, ни UART2, ни сервоприводов здесь нет вообще — только радио
// и лог. Основная прошивка в firmware/ не меняется и продолжает работать.
//
// Зачем отдельно. Прямой BLE к ESP32 упирается в три вопроса, и все три
// дешевле проверить до того, как трогать рабочую прошивку:
//
//   1. Согласится ли Xbox Series X вообще спариться с ESP32. Он требует
//      шифрованного bonded-соединения, и поведение менялось между версиями
//      его собственной прошивки. Это самый рискованный пункт этапа.
//   2. Как выглядит СЫРОЙ отчёт. Номера осей 0..5 в config/gamepad_xbox.yaml —
//      это абстракция SDL на стороне ПК, а не то, что лежит в BLE-пакете.
//      Раскладку придётся снимать заново, по байтам.
//   3. Сколько ресурсов съедает стек. Размер сборки здесь и есть ответ.
//
// Внимание: геймпад помнит ТОЛЬКО ОДИН хост. Спарив его с платой, потеряешь
// связь с ПК, пока не спаришь обратно (кнопка привязки на самом геймпаде).

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "esp_err.h"
#include "esp_hid_gap.h"
#include "esp_hidh.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "host/ble_gap.h"
#include "host/ble_hs.h"
#include "host/ble_sm.h"
#include "host/ble_store.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs_flash.h"

static const char *TAG = "ble_probe";

// По какой подстроке имени узнаём геймпад. Как name_contains
// в config/gamepad_xbox.yaml — по той же причине: по индексу в списке
// найденных устройств цепляться нельзя, порядок случайный.
#define WANTED_NAME "Xbox"

// Appearance «геймпад» из перечня Bluetooth SIG. Категория 0x03C0 — HID,
// младшие биты уточняют: 0x03C1 клавиатура, 0x03C2 мышь, 0x03C3 джойстик,
// 0x03C4 геймпад. Xbox Series X рекламируется именно как 0x03C4.
#define BLE_APPEARANCE_GAMEPAD 0x03C4

// Сколько секунд слушаем эфир за один заход.
#define SCAN_SECONDS 5

// Максимальная длина отчёта, которую печатаем. У геймпадов отчёт короткий,
// но обрезать надо осознанно, а не полагаться на «наверное влезет».
#define MAX_REPORT_LEN 32

// Предыдущий отчёт, чтобы показывать не только байты, но и ЧТО ИЗМЕНИЛОСЬ.
// Ради этого всё и затевалось: отличить ось от кнопки по статичному дампу
// нельзя, а по тому, какой байт поехал от движения стика, — можно сразу.
static uint8_t s_prev[MAX_REPORT_LEN];
static size_t s_prev_len;
static bool s_have_prev;

// Сколько отчётов пришло. Нужен, чтобы отличить «подписка не встала»
// от «человек ещё не трогал стики»: снаружи оба выглядят как тишина,
// а лечатся совершенно по-разному.
static volatile uint32_t s_reports;

// Стирали ли уже привязки в этом сеансе. Ровно одна попытка: если и после
// чистки не подключились, причина не в привязке.
static bool s_bonds_cleared;

static void probe_task(void *arg);

// Поднят ли стек настолько, что с ним можно разговаривать.
//
// Начинать скан сразу после esp_nimble_enable() нельзя: хост ещё не
// обменялся с контроллером и не завёл себе адрес. Первый же esp_hid_scan()
// уходит в ble_hs_id_infer_auto() и падает там на LoadProhibited — читает
// идентификационный адрес, которого пока нет.
//
// Пример в ESP-IDF обходится vTaskDelay(200) перед скана, но это лотерея:
// ждать надо события, а не среднего времени. NimBLE такое событие даёт —
// ble_hs_cfg.sync_cb.
static SemaphoreHandle_t s_synced;

// Тот же факт флагом: семафор одноразовый, а проверять готовность
// приходится и при повторных заходах после разрыва.
static volatile bool s_synced_flag;

static void print_report(const uint8_t *data, size_t len)
{
    const size_t n = len > MAX_REPORT_LEN ? MAX_REPORT_LEN : len;

    printf("  ");
    for (size_t i = 0; i < n; i++) {
        printf("%02X ", data[i]);
    }
    if (len > n) {
        printf("... (+%u байт)", (unsigned)(len - n));
    }
    printf("\n");

    // Вторая строка — маркеры под изменившимися байтами. Держим ту же
    // ширину в три знака на байт, чтобы столбцы совпадали с дампом.
    if (s_have_prev && s_prev_len == len) {
        bool any = false;
        printf("  ");
        for (size_t i = 0; i < n; i++) {
            const bool changed = data[i] != s_prev[i];
            any = any || changed;
            printf("%s", changed ? "^^ " : "   ");
        }
        printf("%s\n", any ? "<-- поехало" : "");
    }

    memcpy(s_prev, data, n);
    s_prev_len = len;
    s_have_prev = true;
}

// Разбор известного отчёта Xbox: ID 1, 16 байт.
//
// Шесть аналоговых величин по 16 бит, младшим байтом вперёд, подряд
// с начала отчёта. Стики в покое стоят около 32768 — то есть середины
// диапазона 0…65535. Курки в покое НОЛЬ, а не середина и не минус
// единица, как их подаёт SDL на ПК.
//
// Смещения проверены замером 15.09.2026, а не взяты из документации.
#define XBOX_REPORT_ID  1
#define XBOX_REPORT_LEN 16

// Кнопки живут в байте 13. Замерено 16.09.2026 — нажатием, не по таблице.
//
// Для манипулятора это НЕ просто две кнопки: LB удерживается как разрешение
// движения, RB задуман аварийной остановкой. Ошибка в номере бита здесь
// означает руку, которая едет, когда её не просили. См. docs/roadmap.md,
// этап 4.
#define BTN_LB 0x40   // бит 6
#define BTN_RB 0x80   // бит 7

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

// Крайние значения за сеанс. Ради них и нужен разбор: чтобы снять ход оси,
// достаточно отвести её до упора в обе стороны и прочитать min/max, а не
// ловить нужный кадр глазами в потоке шестнадцатеричных дампов.
static uint16_t s_min[6];
static uint16_t s_max[6];

static void decode_xbox(const uint8_t *d, size_t len)
{
    if (len < XBOX_REPORT_LEN) {
        return;
    }

    static const char *const names[6] = {"LX", "LY", "RX", "RY", "LT", "RT"};
    uint16_t v[6];
    for (int i = 0; i < 6; i++) {
        v[i] = le16(d + i * 2);
        if (v[i] < s_min[i]) {
            s_min[i] = v[i];
        }
        if (v[i] > s_max[i]) {
            s_max[i] = v[i];
        }
    }

    printf("  ");
    for (int i = 0; i < 6; i++) {
        printf("%s=%5u ", names[i], v[i]);
    }

    // Крестовина — классический hat: 0 это покой, 1..8 идут по часовой
    // стрелке от «вверх». Замерено: 1 вверх, 3 вправо, 5 вниз, 7 влево,
    // значит чётные — диагонали.
    static const char *const hat[9] = {
        "-", "вверх", "вв-впр", "вправо", "вн-впр",
        "вниз", "вн-влв", "влево", "вв-влв",
    };
    const uint8_t h = d[12];
    printf(" крест=%-7s", h <= 8 ? hat[h] : "?");

    // Из кнопок нам по делу нужны ровно две, и обе замерены.
    // Остальные биты байта 13 (A, B, X, Y и прочее) не снимались:
    // манипулятору они не нужны, а гадать незачем.
    printf(" %s %s  btn=%02X %02X %02X\n",
           (d[13] & BTN_LB) ? "LB" : "..",
           (d[13] & BTN_RB) ? "RB" : "..",
           d[13], d[14], d[15]);
}

static void print_extremes(void)
{
    static const char *const names[6] = {"LX", "LY", "RX", "RY", "LT", "RT"};
    printf("  крайние за сеанс:");
    for (int i = 0; i < 6; i++) {
        if (s_min[i] > s_max[i]) {
            continue;   // ось ещё ни разу не приезжала
        }
        printf("  %s %u..%u", names[i], s_min[i], s_max[i]);
    }
    printf("\n");
}

static void reset_extremes(void)
{
    for (int i = 0; i < 6; i++) {
        s_min[i] = 0xFFFF;
        s_max[i] = 0;
    }
}

// Пока отчётов нет — напоминать, что их нет. Молчание в логе само по себе
// ничего не значит: его одинаково даёт и не вставшая подписка, и человек,
// не трогавший стики. Задача уходит после первого же отчёта.
static void silence_task(void *arg)
{
    (void)arg;

    for (int i = 0; i < 10 && s_reports == 0; i++) {
        vTaskDelay(pdMS_TO_TICKS(3000));
        if (s_reports == 0) {
            ESP_LOGW(TAG, "отчётов пока не было (%d с). Если стики уже "
                          "двигали — значит подписка на уведомления "
                          "не встала", (i + 1) * 3);
        }
    }
    vTaskDelete(NULL);
}

static void hidh_callback(void *handler_args, esp_event_base_t base,
                          int32_t id, void *event_data)
{
    (void)handler_args;
    (void)base;

    esp_hidh_event_t event = (esp_hidh_event_t)id;
    esp_hidh_event_data_t *param = (esp_hidh_event_data_t *)event_data;

    switch (event) {
    case ESP_HIDH_OPEN_EVENT: {
        if (param->open.status != ESP_OK) {
            ESP_LOGE(TAG, "открыть устройство не удалось: %d", param->open.status);
            break;
        }
        ESP_LOGI(TAG, "ГЕЙМПАД ПОДКЛЮЧЁН: %s",
                 esp_hidh_dev_name_get(param->open.dev));
        // Карта отчётов — это и есть описание раскладки со стороны железа.
        // Печатаем целиком: дальше по ней разбираются длины и номера.
        esp_hidh_dev_dump(param->open.dev, stdout);
        s_have_prev = false;
        s_reports = 0;
        reset_extremes();
        printf("\nОтводи ОДНУ ось до упора в обе стороны и смотри строку\n"
               "«крайние за сеанс» — по ней и снимается ход.\n\n");
        xTaskCreate(silence_task, "silence", 2560, NULL, 2, NULL);
        break;
    }

    case ESP_HIDH_INPUT_EVENT:
        s_reports++;
        printf("отчёт id=%u len=%u\n",
               param->input.report_id, (unsigned)param->input.length);
        print_report(param->input.data, param->input.length);
        if (param->input.report_id == XBOX_REPORT_ID) {
            decode_xbox(param->input.data, param->input.length);
            // Крайние значения раз в 25 отчётов: при 10 отчётах в секунду
            // это примерно раз в две с половиной секунды — достаточно,
            // чтобы увидеть итог отведения оси, и не настолько часто,
            // чтобы забить экран.
            if (s_reports % 25 == 0) {
                print_extremes();
            }
        }
        break;

    case ESP_HIDH_BATTERY_EVENT:
        ESP_LOGI(TAG, "батарея: %d %%", param->battery.level);
        break;

    case ESP_HIDH_CLOSE_EVENT:
        s_have_prev = false;
        // Причину печатаем расшифрованной. NimBLE кодирует ошибки HCI как
        // 0x200 + код, и «reason=520» в сыром виде не говорит ничего,
        // а это всего лишь 0x08 — таймаут соединения.
        if (param->close.reason >= 0x200 && param->close.reason < 0x300) {
            ESP_LOGW(TAG, "геймпад отключился: HCI 0x%02X (reason=%d)",
                     param->close.reason - 0x200, param->close.reason);
        } else {
            ESP_LOGW(TAG, "геймпад отключился: reason=%d", param->close.reason);
        }

        // Отвалились, не увидев ни одного отчёта, — почти наверняка
        // разошлись привязки. Геймпад помнит ТОЛЬКО ОДИН хост: стоит
        // подключить его к ПК, и он забывает плату, а у платы в NVS
        // остаётся ключ, которым уже никто не откроет. Снаружи это выглядит
        // как таймаут на ровном месте.
        //
        // Чистим свою половину и заходим заново. Один раз: если и после
        // этого не вышло, дело не в привязке, и затирать её по кругу
        // бессмысленно.
        if (s_reports == 0 && !s_bonds_cleared) {
            s_bonds_cleared = true;
            const int rc = ble_store_clear();
            ESP_LOGW(TAG, "отчётов не было — стираю привязки (rc=%d) "
                          "и пробую заново. Геймпад перевести в режим "
                          "привязки: держать кнопку сверху до ЧАСТОГО "
                          "мигания", rc);
            xTaskCreate(probe_task, "probe", 6144, NULL, 2, NULL);
        }
        break;

    default:
        break;
    }
}

// Адрес геймпада, к которому идём. Нужен задаче шифрования.
static ble_addr_t s_target;

// Поднять шифрование, как только соединение установится.
//
// Зачем отдельная задача. Xbox отдаёт карту отчётов только по шифрованному
// каналу: без неё чтение защищённой характеристики возвращает ATT-ошибку
// 0x0F, Insufficient Encryption (в логе NimBLE это status=271, то есть
// 0x100 + 0x0F).
//
// А инициировать шифрование некому. esp_hidh в ESP-IDF 5.5.4 на
// BLE_GAP_EVENT_CONNECT только договаривается об MTU и сразу лезет читать
// GATT; ble_gap_security_initiate() он не зовёт ни разу — HID-хост написан
// в расчёте на уже спаренное устройство. Перехватить его callback мы не
// можем, он живёт внутри компонента.
//
// Поэтому действуем сбоку: esp_hidh_dev_open() блокируется на всё время
// обхода GATT, а эта задача параллельно ждёт появления соединения по адресу
// и поднимает шифрование сама. Окно широкое — по логу между «Connection
// established» и первым защищённым чтением прошло больше двух секунд.
static void secure_task(void *arg)
{
    (void)arg;

    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(15000);
    bool initiated = false;

    while (xTaskGetTickCount() < deadline) {
        struct ble_gap_conn_desc desc;
        if (ble_gap_conn_find_by_addr(&s_target, &desc) == 0) {
            if (desc.sec_state.encrypted) {
                ESP_LOGI(TAG, "канал зашифрован (bonded=%d, authenticated=%d)",
                         desc.sec_state.bonded, desc.sec_state.authenticated);
                break;
            }
            if (!initiated) {
                initiated = true;
                const int rc = ble_gap_security_initiate(desc.conn_handle);
                // BLE_HS_EALREADY означает, что процедура уже идёт. Это не
                // ошибка, просто мы успели раньше собеседника.
                if (rc != 0 && rc != BLE_HS_EALREADY) {
                    ESP_LOGE(TAG, "шифрование не инициировалось: rc=%d", rc);
                    break;
                }
                ESP_LOGI(TAG, "запросил шифрование, жду...");
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    if (initiated == false) {
        ESP_LOGW(TAG, "соединение так и не появилось, шифровать нечего");
    }
    vTaskDelete(NULL);
}

// Один заход сканирования. Возвращает true, если нашли и открыли геймпад.
static bool scan_and_open(void)
{
    size_t count = 0;
    esp_hid_scan_result_t *results = NULL;

    ESP_LOGI(TAG, "слушаю эфир %d с...", SCAN_SECONDS);
    esp_hid_scan(SCAN_SECONDS, &count, &results);
    ESP_LOGI(TAG, "устройств с HID: %u", (unsigned)count);

    esp_hid_scan_result_t *by_name = NULL;
    esp_hid_scan_result_t *by_appearance = NULL;

    for (esp_hid_scan_result_t *r = results; r != NULL; r = r->next) {
        const char *name = r->name ? r->name : "(без имени)";
        // Адрес печатаем от старшего байта к младшему. В NimBLE он лежит
        // наоборот, младшим вперёд, и печать «как лежит» даёт задом наперёд
        // относительно строк скана — сравнить глазами невозможно.
        ESP_LOGI(TAG, "  %02x:%02x:%02x:%02x:%02x:%02x  RSSI %4d  "
                      "appearance 0x%04x  %s",
                 r->bda[5], r->bda[4], r->bda[3], r->bda[2], r->bda[1], r->bda[0],
                 r->rssi, r->ble.appearance, name);

        if (by_name == NULL && r->name != NULL && strstr(r->name, WANTED_NAME) != NULL) {
            by_name = r;
        }
        // Запасной признак. Имя приезжает отдельным пакетом и может не
        // доехать за один заход, а appearance «геймпад» — в самой рекламе.
        if (by_appearance == NULL && r->ble.appearance == BLE_APPEARANCE_GAMEPAD) {
            by_appearance = r;
        }
    }

    esp_hid_scan_result_t *found = by_name ? by_name : by_appearance;

    if (found == NULL) {
        ESP_LOGW(TAG, "геймпада нет: ни имени с «%s», ни appearance 0x%04x. "
                      "Геймпад должен быть в режиме привязки: держать кнопку "
                      "сверху, пока логотип не замигает ЧАСТО",
                 WANTED_NAME, BLE_APPEARANCE_GAMEPAD);
        esp_hid_scan_results_free(results);
        return false;
    }

    ESP_LOGI(TAG, "открываю «%s» (нашли %s)",
             found->name ? found->name : "(без имени)",
             by_name ? "по имени" : "по appearance");

    // Запомнить адрес и поднять задачу шифрования ДО открытия: открытие
    // блокирующее, и внутри него уже пойдёт обход GATT.
    s_target.type = found->ble.addr_type;
    memcpy(s_target.val, found->bda, sizeof(s_target.val));
    xTaskCreate(secure_task, "secure", 3072, NULL, 3, NULL);

    // Адрес живёт внутри списка результатов, поэтому открываем ДО того,
    // как список освобождён.
    esp_hidh_dev_open(found->bda, found->transport, found->ble.addr_type);
    esp_hid_scan_results_free(results);
    return true;
}

// Хост синхронизировался с контроллером. Зовётся из задачи NimBLE.
static void on_sync(void)
{
    // Завести идентификационный адрес, если его ещё нет. Именно на его
    // отсутствии падал скан: ble_hs_id_infer_auto() читает то, чего нет.
    const int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "адрес не завёлся: rc=%d", rc);
        return;
    }

    uint8_t type = 0;
    if (ble_hs_id_infer_auto(0, &type) == 0) {
        uint8_t addr[6] = {0};
        ble_hs_id_copy_addr(type, addr, NULL);
        ESP_LOGI(TAG, "свой адрес %02x:%02x:%02x:%02x:%02x:%02x (тип %u)",
                 addr[5], addr[4], addr[3], addr[2], addr[1], addr[0], type);
    }

    s_synced_flag = true;
    xSemaphoreGive(s_synced);
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "контроллер сброшен, причина %d", reason);
}

static void probe_task(void *arg)
{
    (void)arg;

    // Ждём синхронизации, а не «примерно двух секунд». Флаг нужен потому,
    // что задачу перезапускают после разрыва: семафор к тому моменту уже
    // забран, и второй заход завис бы на ровном месте.
    if (!s_synced_flag) {
        if (xSemaphoreTake(s_synced, pdMS_TO_TICKS(10000)) != pdTRUE) {
            ESP_LOGE(TAG, "стек не поднялся за 10 с, сканировать нечем");
            vTaskDelete(NULL);
            return;
        }
    }

    while (true) {
        if (scan_and_open()) {
            // Дальше всё идёт событиями в hidh_callback. Задача больше
            // не нужна: повторный скан при обрыве — отдельный сценарий,
            // и для разведки проще перезагрузить плату, чем городить
            // автопереподключение в одноразовом инструменте.
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    vTaskDelete(NULL);
}

static void nimble_host_task(void *param)
{
    (void)param;
    ESP_LOGI(TAG, "NimBLE пошёл");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void ble_store_config_init(void);

void app_main(void)
{
    // NVS обязателен: в нём NimBLE хранит привязку (bond). Без него
    // геймпад пришлось бы спаривать заново после каждой перезагрузки,
    // а Xbox без шифрованного соединения отчёты просто не шлёт.
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    // Два тега, которые прячут самое интересное на уровне DEBUG.
    //
    // NIMBLE_HIDH — там живёт «Wrong protocol mode, dropping notification»:
    //   уведомление пришло, но было выброшено. Снаружи неотличимо от того,
    //   что его вообще не было.
    // NimBLE — туда уходит результат записи в CCC-дескриптор (on_write),
    //   то есть ответ на вопрос «подписка встала или нет».
    //
    // Без этих строк отладка сводится к гаданию по молчанию.
    esp_log_level_set("NIMBLE_HIDH", ESP_LOG_DEBUG);
    esp_log_level_set("NimBLE", ESP_LOG_DEBUG);

    ESP_ERROR_CHECK(esp_hid_gap_init(HID_HOST_MODE));

    const esp_hidh_config_t config = {
        .callback = hidh_callback,
        .event_stack_size = 4096,
        .callback_arg = NULL,
    };
    ESP_ERROR_CHECK(esp_hidh_init(&config));

    s_synced = xSemaphoreCreateBinary();
    ESP_ERROR_CHECK(s_synced == NULL ? ESP_ERR_NO_MEM : ESP_OK);

    ble_store_config_init();
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    // Обработчики ставим ПОСЛЕ esp_hidh_init(), но ДО esp_nimble_enable().
    //
    // После — потому что esp_ble_hidh_init() ставит сюда свои. Проверено
    // по исходнику nimble_hidh.c (5.5.4): nimble_host_synced() пустой
    // с комментарием «no need to perform anything here», а nimble_host_reset()
    // только пишет в лог. Перекрываем их сознательно и ничего не ломаем;
    // если в будущей версии IDF они обзаведутся телом — это место придётся
    // переделать в цепочку.
    //
    // До — потому что sync прилетает сразу после старта задачи NimBLE,
    // и назначать callback после неё означало бы гонку.
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;

    // Параметры спаривания. Ни esp_hidh, ни пример их не трогают — остаются
    // умолчания, при которых привязка не хранится вовсе. Для Xbox это
    // приговор: без шифрованного канала он не отдаёт карту отчётов.
    //
    // sm_bonding = 1 — сохранять ключи в NVS, чтобы после перезагрузки
    //   не спариваться заново.
    // sm_sc = 1 — LE Secure Connections, современный вариант спаривания.
    // sm_mitm = 0 и io_cap = NO_INPUT_OUTPUT — у платы нет ни экрана,
    //   ни клавиатуры, вводить и сверять код негде. Получается Just Works:
    //   от подмены не защищает, но для геймпада на столе это адекватно.
    // Раздаём и принимаем ключ шифрования и ключ идентификации: второй
    //   нужен, потому что геймпад ходит со случайным адресом.
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_NO_INPUT_OUTPUT;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;

    ESP_ERROR_CHECK(esp_nimble_enable(nimble_host_task));

    ESP_LOGI(TAG, "разведка BLE. Манипулятор не подключён и не двигается.");
    xTaskCreate(probe_task, "probe", 6144, NULL, 2, NULL);
}
