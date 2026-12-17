#ifndef __ESP_NETWORK_H_
#define __ESP_NETWORK_H_

#include <string.h>
#include <sys/param.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "lwip/sockets.h"
#include "esp_netif_types.h"

// ----- CẤU HÌNH THÔNG SỐ WI-FI & PORT -----
#define WIFI_CONNECTED_BIT    BIT0

#define WIFI_SSID_ACESS     "P 804"
#define WIFI_PASS_ACESS     "16102017"
#define SERVER_PORT_ACCESS   1557
#define CONTROL_PORT_ACCESS  1558   // Kênh điều khiển thông số camera (Python -> ESP32)
#define AUTH_PASSWORD       "pass187631\n"
#define UDP_BROADCAST_PORT   5559
/* IP tĩnh của PC (record.py). Để "" = dùng UDP discovery như bình thường.
 * Chỉ điền khi router bật AP/client isolation chặn broadcast (khi đó discovery
 * không bao giờ thành công). Ví dụ: #define SERVER_IP_FALLBACK "192.168.1.50" */
#define SERVER_IP_FALLBACK  ""

void wifi_init_sta(void);
void video_stream_task(void *pvParameters);

/* Heartbeat cho watchdog treo: task capture/mạng/ctrl gọi khi có hoạt động. */
void app_heartbeat(void);
uint64_t app_heartbeat_age_us(void);

#endif