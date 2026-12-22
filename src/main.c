#include "esp_video_capture.h"
#include "esp_network.h"
#include "nvs_flash.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "MAIN_APP";

/* Camera lỗi/chưa cắm: chờ tối đa 15 s rồi vẫn mở luồng mạng, task capture
 * tự retry mỗi 5 s và gửi EVT cam=fail xuống PC. */
#define CAM_READY_WAIT_MS 15000

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_LOGE(TAG, "############ Wellcome to ESP32S3-CAM ############");

    wifi_init_sta();
    if (xTaskCreatePinnedToCore(video_stream_task, "video_stream_task", 4096, NULL, 10, NULL, tskNO_AFFINITY) != pdPASS)
    {
        ESP_LOGE(TAG, "Khong tao duoc task mang");
    }

    camera_config_defaults();
    if (xTaskCreatePinnedToCore(camera_capture_individual_task, "indiv_capture_task", 4096, NULL, 10, NULL, tskNO_AFFINITY) != pdPASS)
    {
        ESP_LOGE(TAG, "Khong tao duoc task camera - van chay task mang");
    }
    uint32_t cnt = 0;
    while (1)
    {
        vTaskDelay(pdMS_TO_TICKS(1000));
        cnt++;
        if(cnt > 60*60*24)
        {
            esp_restart();
        }
    }
}
