// T-Camera S3 как USB-веб-камера (UVC, MJPEG).
//
// Картинка идёт по Type-C прямо в ПК, где её читает cv2.VideoCapture.
// Никакой логики жестов здесь нет: прошивка — глупый транспорт кадров,
// как и остальные устройства проекта. Ничего не двигает.
//
// Распиновка камеры — из схемы LilyGO T-Camera S3 (OV2640, PIR + микрофон).
// Заливка ЗАТИРАЕТ голосовую прошивку Otto на этой плате.
#include <stdlib.h>

#include "axp2101.h"
#include "esp_camera.h"
#include "esp_log.h"
#include "usb_device_uvc.h"

static const char *TAG = "tcam";

// PWDN на плате не заведён.
#define CAM_PWDN  (-1)
#define CAM_RESET 39
#define CAM_XCLK  38
#define CAM_SIOD  5
#define CAM_SIOC  4
#define CAM_VSYNC 8
#define CAM_HREF  18
#define CAM_PCLK  12
#define CAM_D2    14
#define CAM_D3    47
#define CAM_D4    48
#define CAM_D5    21
#define CAM_D6    13
#define CAM_D7    11
#define CAM_D8    10
#define CAM_D9    9

// С запасом на один кадр VGA JPEG (обычно 15–40 КБ).
#define UVC_BUF_SIZE (128 * 1024)

static uvc_fb_t s_uvc_fb;
static camera_fb_t *s_cur_pic; // кадр камеры, отданный UVC и ещё не возвращённый

static esp_err_t camera_setup(void)
{
    const camera_config_t cfg = {
        .pin_pwdn = CAM_PWDN,
        .pin_reset = CAM_RESET,
        .pin_xclk = CAM_XCLK,
        .pin_sccb_sda = CAM_SIOD,
        .pin_sccb_scl = CAM_SIOC,
        .pin_d7 = CAM_D9,
        .pin_d6 = CAM_D8,
        .pin_d5 = CAM_D7,
        .pin_d4 = CAM_D6,
        .pin_d3 = CAM_D5,
        .pin_d2 = CAM_D4,
        .pin_d1 = CAM_D3,
        .pin_d0 = CAM_D2,
        .pin_vsync = CAM_VSYNC,
        .pin_href = CAM_HREF,
        .pin_pclk = CAM_PCLK,
        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_VGA,
        .jpeg_quality = 12,
        .fb_count = 2,
        .fb_location = CAMERA_FB_IN_PSRAM,
        // Всегда самый свежий кадр: при управлении жестами лучше
        // пропустить кадр, чем показать устаревший.
        .grab_mode = CAMERA_GRAB_LATEST,
    };
    return esp_camera_init(&cfg);
}

static framesize_t framesize_for(int w, int h)
{
    if (w == 320 && h == 240) return FRAMESIZE_QVGA;
    if (w == 480 && h == 320) return FRAMESIZE_HVGA;
    if (w == 800 && h == 600) return FRAMESIZE_SVGA;
    return FRAMESIZE_VGA;
}

static esp_err_t uvc_start_cb(uvc_format_t format, int width, int height, int rate, void *ctx)
{
    ESP_LOGI(TAG, "хост открыл камеру: %dx%d @%d", width, height, rate);
    sensor_t *s = esp_camera_sensor_get();
    if (s == NULL) {
        return ESP_FAIL;
    }
    return s->set_framesize(s, framesize_for(width, height)) == 0 ? ESP_OK : ESP_FAIL;
}

static uvc_fb_t *uvc_fb_get_cb(void *ctx)
{
    camera_fb_t *pic = esp_camera_fb_get();
    if (pic == NULL) {
        return NULL;
    }
    s_uvc_fb.buf = pic->buf;
    s_uvc_fb.len = pic->len;
    s_uvc_fb.width = pic->width;
    s_uvc_fb.height = pic->height;
    s_uvc_fb.format = UVC_FORMAT_JPEG;
    s_uvc_fb.timestamp = pic->timestamp;
    // Указатель на исходный кадр камеры прячем рядом, чтобы вернуть его
    // в драйвер камеры в fb_return. Кадр один за раз: UVC берёт следующий
    // только после возврата предыдущего.
    s_cur_pic = pic;
    return &s_uvc_fb;
}



static void uvc_fb_return_cb(uvc_fb_t *fb, void *ctx)
{
    if (s_cur_pic != NULL) {
        esp_camera_fb_return(s_cur_pic);
        s_cur_pic = NULL;
    }
}

static void uvc_stop_cb(void *ctx)
{
    ESP_LOGI(TAG, "хост закрыл камеру");
}

void app_main(void)
{
    ESP_ERROR_CHECK(axp2101_camera_power_on());
    ESP_ERROR_CHECK(camera_setup());
    ESP_LOGI(TAG, "камера инициализирована");

    uint8_t *buf = malloc(UVC_BUF_SIZE);
    ESP_ERROR_CHECK(buf ? ESP_OK : ESP_ERR_NO_MEM);

    uvc_device_config_t uvc_cfg = {
        .uvc_buffer = buf,
        .uvc_buffer_size = UVC_BUF_SIZE,
        .start_cb = uvc_start_cb,
        .fb_get_cb = uvc_fb_get_cb,
        .fb_return_cb = uvc_fb_return_cb,
        .stop_cb = uvc_stop_cb,
        .cb_ctx = NULL,
    };
    ESP_ERROR_CHECK(uvc_device_config(0, &uvc_cfg));
    ESP_ERROR_CHECK(uvc_device_init());
    ESP_LOGI(TAG, "UVC-устройство поднято, жду хоста");
}
