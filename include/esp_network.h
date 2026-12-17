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
// ----- Chọn mạng WiFi: uu tien LT29, fallback P 804 (thread riêng wifi_net_select_task) -----
#define WIFI_SSID_PRIMARY   "LT291"
#define WIFI_PASS_PRIMARY   "vcld1876317"
#define WIFI_SSID_FALLBACK  WIFI_SSID_ACESS
#define WIFI_PASS_FALLBACK  WIFI_PASS_ACESS
#define WIFI_AUTH_PRIMARY   WIFI_AUTH_WPA2_PSK
#define WIFI_AUTH_FALLBACK  WIFI_AUTH_WPA2_PSK
#define WIFI_PRIMARY_TIMEOUT_MS   5000  // LT29 khong ket noi -> chuyen P 804
#define WIFI_SCAN_INTERVAL_MS     30000 // scan 1 lan / 30s
#define WIFI_LT29_COOLDOWN_MS     30000 // sau khi vao LT29: tam thoi khong scan 30s
#define WIFI_CLIENT_INACTIVE_MS   30000 // khong co client gui frame > 30s -> coi nhu "khong connect python"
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

/* Task rieng chon mang (uu tien LT29, fallback P 804, scan/restart). Dinh nghia
 * o esp_network.c; prototype de wifi_init_sta goi. (Extern, khong static, vi
 * header duoc nhieu TU include.) */
void wifi_net_select_task(void *arg);

/* Task tai xe cho cac task ha tang (supervisor WiFi, quang ba IP, wifi chon
 * mang, watchdog). Tao sau khi WiFi co IP hop le de khong chiem CPU/stack khi
 * chua co mang. Dinh nghia o esp_network.c; wifi_net_select_task goi. */
void wifi_start_aux_tasks(void);

/* Heartbeat cho watchdog treo: task capture/mạng/ctrl gọi khi có hoạt động. */
void app_heartbeat(void);
uint64_t app_heartbeat_age_us(void);

#endif