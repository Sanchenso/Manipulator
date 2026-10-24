#include "wifi.h"

#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "net_config.h"
#include "nvs_flash.h"

static const char *TAG = "wifi";

// Сколько станций подключено прямо сейчас. Меняется из обработчика событий,
// читается из главного цикла — отсюда volatile. Значение помещается в байт,
// рвать его на части нечему.
static volatile uint8_t s_clients;

static void on_wifi_event(void *arg, esp_event_base_t base,
                          int32_t id, void *data)
{
    switch (id) {
    case WIFI_EVENT_AP_STACONNECTED: {
        const wifi_event_ap_staconnected_t *e = data;
        s_clients++;
        ESP_LOGI(TAG, "подключился " MACSTR ", станций %u",
                 MAC2STR(e->mac), s_clients);
        break;
    }
    case WIFI_EVENT_AP_STADISCONNECTED: {
        const wifi_event_ap_stadisconnected_t *e = data;
        if (s_clients > 0) {
            s_clients--;
        }
        // Рука при этом не падает и не едет: кадры прекратились, и через
        // ARM_COMMAND_TIMEOUT_MS сторож в arm.c обнулит скорости сам.
        ESP_LOGW(TAG, "отключился " MACSTR ", станций %u",
                 MAC2STR(e->mac), s_clients);
        break;
    }
    default:
        break;
    }
}

bool wifi_has_client(void)
{
    return s_clients > 0;
}

esp_err_t wifi_start_ap(void)
{
    // Wi-Fi хранит калибровку и настройки в NVS, без неё не поднимется.
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS требует очистки (%s), стираю", esp_err_to_name(err));
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS: %s", esp_err_to_name(err));
        return err;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    const wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &on_wifi_event, NULL, NULL));

    wifi_config_t ap_cfg = {
        .ap = {
            .ssid_len = strlen(NET_AP_SSID),
            .channel = NET_AP_CHANNEL,
            .max_connection = NET_AP_MAX_CLIENTS,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .pmf_cfg = { .required = false },
        },
    };
    strncpy((char *)ap_cfg.ap.ssid, NET_AP_SSID, sizeof(ap_cfg.ap.ssid));
    strncpy((char *)ap_cfg.ap.password, NET_AP_PASSWORD, sizeof(ap_cfg.ap.password));

    // Открытая сеть означала бы, что кадры скорости в руку может слать любой
    // желающий в радиусе. Пустой пароль здесь — ошибка настройки, а не выбор.
    if (strlen(NET_AP_PASSWORD) < 8) {
        ESP_LOGE(TAG, "пароль короче 8 знаков, WPA2 его не примет — "
                      "поправить NET_AP_PASSWORD в net_secret.h");
        return ESP_ERR_INVALID_ARG;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));

    // Экономия питания на точке доступа не нужна и вредна: она добавляет
    // задержку кадрам управления. Стенд и так висит на проводе.
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "точка доступа «%s» поднята: канал %d, адрес %s, "
                  "станций не больше %d",
             NET_AP_SSID, NET_AP_CHANNEL, NET_AP_IP, NET_AP_MAX_CLIENTS);
    return ESP_OK;
}
