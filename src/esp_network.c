#include "esp_network.h"
#include "esp_video_capture.h"
#include "esp_heap_caps.h"
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <limits.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <fcntl.h>
#include "esp_timer.h"
#include <lwip/inet.h>


static const char *TAG = "NETWORK";

void app_heartbeat(void);

/* Boot grace 30 s / hang reboot 60 s, đơn vị MICROSECOND (esp_timer_get_time
 * trả µs). Watchdog chỉ bắn khi ứng dụng THỀOI (không có heartbeat), không
 * liên quan wifi mất mát ngắn -> ESP32 retry WiFi không reboot. */
#define APP_HANG_REBOOT_US    60000000ULL  /* 60 s */
#define APP_BOOT_GRACE_US     30000000ULL  /* 30 s */

/* ================= HEARTBEAT + WATCHDOG TREO =================
 * app_heartbeat() được gọi khi có hoạt động (frame, send, ctrl). Nếu 60 s không
 * có heartbeat (treo block/DMA/ctrl) -> reboot. Boot grace 30 s để không bắn
 * oan lúc init camera/PSRAM. Đơn vị MICROSECOND (esp_timer_get_time trả µs).
 */
static volatile uint64_t _last_heartbeat_us = 0;
static uint64_t _boot_us = 0;

void app_heartbeat(void)
{
    _last_heartbeat_us = esp_timer_get_time();
}

static void app_boot_mark(void)
{
    _boot_us = esp_timer_get_time();
    _last_heartbeat_us = _boot_us;
}

static void system_hang_watchdog_task(void *arg)
{
    (void)arg;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        if (esp_timer_get_time() - _boot_us < APP_BOOT_GRACE_US)
            continue;
        if (_last_heartbeat_us == 0 ||
            esp_timer_get_time() - _last_heartbeat_us > APP_HANG_REBOOT_US) {
            ESP_LOGE(TAG, "TREO: khong heartbeat -> reboot (watchdog treo)");
            vTaskDelay(pdMS_TO_TICKS(1000));
            esp_restart();
        }
    }
}

static EventGroupHandle_t _wifi_event_group;
static esp_netif_t *sta_netif_global = NULL;

/* Restart ĐÚNG 1 LẦN sau khi mất client quá lâu: chỉ khi đã từng có client
 * kết nối (_ever_client). Sau khi reboot cờ reset về false -> nếu vẫn không
 * có ai kết nối thì chỉ chờ, không restart nữa. Đúng yêu cầu: "restart một
 * lần để đổi kết nối, chỉ restart nếu đã từng kết nối". */
#define CLIENT_LOST_RESTART_MS  300000   /* 5 phút không có dữ liệu client */
static bool          _ever_client     = false;
static TickType_t    _last_client_tick = 0;

static void note_client_alive(void)
{
    _ever_client = true;
    _last_client_tick = xTaskGetTickCount();
}

static bool client_restart_due(void)
{
    return _ever_client &&
        (xTaskGetTickCount() - _last_client_tick) >=pdMS_TO_TICKS(CLIENT_LOST_RESTART_MS);
}

static volatile bool _wifi_link_up        = false;  /* đang có kết nối */
/* Tick của sự kiện WiFi gần nhất (disconnect / got IP / STA_START). Dùng để
 * supervisor chỉ gọi esp_wifi_connect() khi thật sự không còn sự kiện nào
 * (driver kẹt) — tránh gọi chồng lúc driver đang connect ("sta is connecting"). */
static volatile TickType_t _wifi_last_event_tick = 0;
static ip4_addr_t _last_server_ip;
static bool       _have_last_server_ip   = false;
static bool       _force_discovery       = false;
static uint32_t   _discover_fail_count   = 0;

/* Mã lý do ngắt kết nối của ESP-IDF, in ra log cho dễ chẩn đoán */
static const char *wifi_disc_reason_str(uint8_t reason)
{
    switch (reason) {
    case 2:   return "AUTH_EXPIRE - sai mật khẩu / hết thời gian xác thực";
    case 3:   return "AUTH_LEAVE";
    case 8:   return "ASSOC_LEAVE - AP chủ động ngắt";
    case 15:  return "4WAY_HANDSHAKE_TIMEOUT - sai mật khẩu WPA2";
    case 17:  return "IE_INVALID";
    case 201: return "NO_AP_FOUND - không tìm thấy SSID";
    case 202: return "AUTH_FAIL - sai mật khẩu";
    case 203: return "ASSOC_FAIL";
    case 204: return "HANDSHAKE_TIMEOUT";
    case 205: return "CONNECTION_FAIL - AP từ chối";
    default:  return "không rõ";
    }
}

/* ================= CÔNG SUẤT PHÁT TỐI ĐA =================
 * esp_wifi_set_max_tx_power() dùng đơn vị 0.25 dBm: 80 = 20 dBm.
 * sdkconfig.esp32cam đã có CONFIG_ESP_PHY_MAX_WIFI_TX_POWER=20 và
 * CONFIG_ESP_PHY_REDUCE_TX_POWER đang tắt, nên 20 dBm là mức cao nhất mà
 * phần cứng/PHY cho phép — đặt cao hơn sẽ bị kẹp về 20 dBm.
 *
 * Hàm này đặt rồi ĐỌC LẠI để xác nhận. Gọi sau esp_wifi_start() và gọi lại
 * mỗi khi kết nối lại (một số bản IDF điều chỉnh công suất theo tốc độ sau
 * khi connect xong). Lưu ý: công suất phát tối đa chỉ có ích khi nguồn 5 V
 * đủ khỏe; nguồn yếu làm sụt áp và giảm công suất RF thực tế. */
#define WIFI_MAX_TX_POWER_QDBM 80
#define WIFI_TX_POWER_IS_MAX(qdbm) ((qdbm) >= WIFI_MAX_TX_POWER_QDBM)

static void wifi_apply_max_tx_power(void)
{
    esp_err_t err = esp_wifi_set_max_tx_power(WIFI_MAX_TX_POWER_QDBM);
    int8_t actual = 0;
    if (err == ESP_OK)
        err = esp_wifi_get_max_tx_power(&actual);

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "TX power: loi %s", esp_err_to_name(err));
        return;
    }

    if (WIFI_TX_POWER_IS_MAX(actual)) {
        ESP_LOGI(TAG, "TX power toi da: %d (0.25 dBm/don vi) = %d dBm",
                 (int)actual, (int)actual / 4);
    } else {
        ESP_LOGW(TAG, "TX power bi gioi han: %d (0.25 dBm/don vi) < %d "
                      "-> kiem tra nguon 5V/2A, antenna, CONFIG_ESP_PHY_*",
                 (int)actual, WIFI_MAX_TX_POWER_QDBM);
    }
}

static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data)
{
    static uint32_t s_retry_num = 0;
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        _wifi_last_event_tick = xTaskGetTickCount();
        esp_wifi_connect();
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        _wifi_last_event_tick = xTaskGetTickCount();
        const wifi_event_sta_disconnected_t *ev =
            (const wifi_event_sta_disconnected_t *)event_data;
        uint8_t reason = ev ? ev->reason : 0;
        s_retry_num++;

        /* Đánh dấu mốc mất kết nối (chỉ lấy lần đầu của chuỗi rớt liên tiếp)
         * để task giám sát reboot sau WIFI_DROP_REBOOT_MS. */
        if (_wifi_link_up) {
            _wifi_link_up = false;
        }

        // Log 3 lần đầu và sau đó mỗi 10 lần để không ngập UART
        if (s_retry_num <= 3 || (s_retry_num % 10) == 0) {
            ESP_LOGW(TAG, "WiFi ngắt kết nối (lần %u): reason=%u -> %s",
                     (unsigned)s_retry_num, (unsigned)reason,
                     wifi_disc_reason_str(reason));
        }

        // Ngắt dot ngot: thử lại nhanh. Không vTaskDelay trong event handler
        // (đây là context của event loop, delay sẽ làm treo xử lý sự kiện).
        // IDF tự rate-limit; s_retry_num chỉ để log.
        esp_wifi_connect();
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        s_retry_num = 0;
        _wifi_link_up = true;
        _wifi_last_event_tick = xTaskGetTickCount();
        /* Đặt lại công suất phát tối đa sau khi bắt tay xong: một số bản IDF
         * điều chỉnh mức phát theo rate/điều kiện kênh sau khi connect. */
        wifi_apply_max_tx_power();
        xEventGroupSetBits(_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

/* Supervisor WiFi không reboot: nếu link xuống và KHÔNG có sự kiện WiFi nào
 * trong 15 s (driver kẹt, event handler không chạy), task này chủ động
 * esp_wifi_connect() một lần rồi chờ tiếp. Bình thường event handler đã tự
 * connect lại sau mỗi disconnect nên supervisor không gọi chồng (trước đây nó
 * gọi mỗi 5 s -> driver in "sta is connecting, return error" liên tục). */
static void wifi_recover_task(void *arg)
{
    (void)arg;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        if (_wifi_link_up)
            continue;
        if ((xTaskGetTickCount() - _wifi_last_event_tick) < pdMS_TO_TICKS(15000))
            continue;
        _wifi_last_event_tick = xTaskGetTickCount();
        ESP_LOGW(TAG, "Supervisor WiFi: khong co su kien WiFi > 15 s -> thu connect lai");
        esp_wifi_connect();
    }
}

/* Broadcaster IP ESP32 qua UDP 5006 để PC "quét & lưu" IP trước/khi cần.
 * Chênh lệch: video vẫn là ESP32 -> PC (TCP 1557) sau AUTH_OK; gói này chỉ
 * để PC biết IP/port của camera (và phục vụ các công cụ quét mạng).
 */
#define UDP_ANNOUNCE_PORT   5006
#define ANNOUNCE_INTERVAL_MS 5000

static void ip_announce_task(void *arg)
{
    (void)arg;
    int sock = -1;
    struct sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_port = htons(UDP_ANNOUNCE_PORT);
    dst.sin_addr.s_addr = INADDR_BROADCAST;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(ANNOUNCE_INTERVAL_MS));
        esp_netif_ip_info_t ip;
        if (esp_netif_get_ip_info(sta_netif_global, &ip) != ESP_OK || ip.ip.addr == 0)
            continue;   // chưa có IP -> không quảng bá

        if (sock < 0) {
            sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
            if (sock >= 0) {
                int bc = 1;
                setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &bc, sizeof(bc));
            }
        }
        if (sock < 0)
            continue;

        char msg[64];
        char ipstr[16];
        inet_ntop(AF_INET, &ip.ip, ipstr, sizeof(ipstr));
        int n = snprintf(msg, sizeof(msg), "ESP32 %s %d", ipstr, SERVER_PORT_ACCESS);
        sendto(sock, msg, n, 0, (struct sockaddr *)&dst, sizeof(dst));
    }
}

void wifi_init_sta(void)
{
    if(_wifi_event_group == NULL)
        _wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t *sta_netif = esp_netif_create_default_wifi_sta();
    sta_netif_global = sta_netif;

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID_ACESS,
            .password = WIFI_PASS_ACESS,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* Supervisor retry: không block, đảm bảo luôn có thể connect lại dù event
     * handler kẹt. Chạy song song với vòng chờ IP bên dưới. */
    if (xTaskCreate(wifi_recover_task, "wifi_recover", 3072, NULL, 3, NULL) != pdPASS)
        ESP_LOGE(TAG, "Khong tao duoc task supervisor WiFi");
    if (xTaskCreate(ip_announce_task, "ip_announce", 3072, NULL, 1, NULL) != pdPASS)
        ESP_LOGE(TAG, "Khong tao duoc task quang ba IP");

    /* Watchdog treo ứng dụng: 60 s không heartbeat -> reboot (chỉ khi thật sự
     * treo, không phải wifi mất ngắn). Boot grace 30 s. */
    app_boot_mark();
    if (xTaskCreate(system_hang_watchdog_task, "hang_wd", 3072, NULL, 2, NULL) != pdPASS)
        ESP_LOGE(TAG, "Khong tao duoc task watchdog treo");

    // Tắt power saving để tăng độ ổn định kết nối
    esp_wifi_set_ps(WIFI_PS_NONE);

    /* Cấu hình PHY một lần lúc khởi động (KHÔNG gọi trong vòng lặp gửi frame):
     * - TX power tối đa 20 dBm (80 x 0.25 dBm), có đọc lại xác nhận
     *   (wifi_apply_max_tx_power()).
     * - Ép băng thông 20 MHz: ổn định hơn 40 MHz khi tín hiệu yếu/nhiều nhiễu,
     *   đúng với nhu cầu stream MJPEG (không cần throughput đỉnh).
     * Trước đây TX power được đặt trong video_stream_task mỗi lần discovery;
     * đặt ở đây vừa đủ và tránh ghi lại thanh ghi PHY lặp lại. */
    wifi_apply_max_tx_power();
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);

    esp_netif_ip_info_t ip_info;
    bool is_assigned_ip = false;
    uint32_t wait_rounds = 0;

    while (!is_assigned_ip) {
        /* Chờ tín hiệu từ event handler. Có timeout thay vì portMAX_DELAY để
         * task mạng không "chết lặng" khi router tắt: mỗi 10 giây in 1 dòng
         * cảnh báo, và vẫn tiếp tục chờ vô hạn (event handler tự gọi
         * esp_wifi_connect() lại). */
        EventBits_t bits = xEventGroupWaitBits(
                _wifi_event_group,
                WIFI_CONNECTED_BIT,
                pdTRUE,    // Clear bits on exit
                pdFALSE,   // Wait for any bit
                pdMS_TO_TICKS(10000));

        if ((bits & WIFI_CONNECTED_BIT) == 0) {
            if ((++wait_rounds % 3) == 1) {
                ESP_LOGW(TAG, "Chua co IP sau %u s - kiem tra SSID/mat khau/router (van dang thu lai)",
                         (unsigned)(wait_rounds * 10));
            }
            continue;
        }
        wait_rounds = 0;

        // Lấy thông tin IP thực tế từ giao diện mạng
        if (esp_netif_get_ip_info(sta_netif, &ip_info) == ESP_OK) {

            // KIỂM TRA: Nếu IP nhận được vẫn là 0.0.0.0
            if (ip_info.ip.addr == 0) {
                ESP_LOGW(TAG, "Warning: Connected to AP but IP is 0.0.0.0 (DHCP delay).");
                ESP_LOGE(TAG, "Reconnecting to network in 3 seconds...");

                // Thực hiện ngắt kết nối và dọn dẹp để chuẩn bị kết nối lại
                esp_wifi_disconnect();
                vTaskDelay(pdMS_TO_TICKS(3000));
                esp_wifi_connect();
            }
            else {
                // Nhận được IP hợp lệ hợp pháp (Khác 0.0.0.0) -> Thoát vòng lặp
                is_assigned_ip = true;
            }
        }
    }

    // --- CHỈ IN BẢNG NÀY KHI ĐÃ CÓ IP HỢP LỆ (KHÁC 0.0.0.0) ---
    ESP_LOGI(TAG, "==============================================");
    ESP_LOGI(TAG, " Wi-Fi Login and Verification Successful!");
    ESP_LOGI(TAG, "==============================================");
    ESP_LOGI(TAG, "ESP32 IPv4 Address : " IPSTR, IP2STR(&ip_info.ip));
    ESP_LOGI(TAG, "Subnet Mask        : " IPSTR, IP2STR(&ip_info.netmask));
    ESP_LOGI(TAG, "Gateway (Router)   : " IPSTR, IP2STR(&ip_info.gw));
    ESP_LOGI(TAG, "==============================================");
}

/* Function to discover server IP via UDP request-response
 *
 * Cải tiến cho môi trường sóng yếu / "cùng mạng mà không thấy nhau":
 *  - Bind socket vào UDP_BROADCAST_PORT (5559) để nhận được cả gói broadcast
 *    "KEY-IP ..." mà PC chủ động phát định kỳ (announcement), không chỉ gói
 *    reply unicast cho broadcast DISCOVER_SERVER của mình.
 *  - Thu thập gói trong suốt 4 s thay vì chỉ 1 lần recv: announcement của PC
 *    phát mỗi ~2 s nên gần như luôn bắt được trong cửa sổ này.
 *  - Luôn ưu tiên IP NGUỒN của gói (from_addr) thay vì IP nhúng trong payload:
 *    địa chỉ nguồn là interface thật sự đang nói chuyện với ESP32 — đúng cả
 *    khi PC có nhiều NIC/VPN (IP nhúng có thể là interface khác, không tới
 *    được). Payload chỉ cần bắt đầu bằng "KEY-IP".
 *  - SERVER_IP_FALLBACK trong esp_network.h: điền IP tĩnh của PC vào đây để
 *    bỏ qua discovery hoàn toàn (dùng khi AP isolation chặn mọi broadcast). */
static bool discover_server_ip(ip4_addr_t *target_ip) {
#ifdef SERVER_IP_FALLBACK
    if (SERVER_IP_FALLBACK[0] != '\0') {
        if (ip4addr_aton(SERVER_IP_FALLBACK, target_ip) == 0) {
            ESP_LOGI(TAG, "Server IP tu SERVER_IP_FALLBACK: " IPSTR,
                     IPSTR, IP2STR(target_ip));
            return true;
        }
        ESP_LOGE(TAG, "SERVER_IP_FALLBACK khong hop le: %s", SERVER_IP_FALLBACK);
    }
#endif

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Failed to create UDP socket");
        return false;
    }

    int reuse = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    int broadcast = 1;
    setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof(broadcast));

    /* Bind cổng 5559: để nhận announcement broadcast của PC. Lỗi bind không
     * chí mạng — vẫn gửi discovery bình thường (reply unicast vẫn về được). */
    struct sockaddr_in bind_addr;
    memset(&bind_addr, 0, sizeof(bind_addr));
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_port = htons(UDP_BROADCAST_PORT);
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) != 0) {
        ESP_LOGW(TAG, "UDP bind :%d failed (errno=%d), chi dung broadcast",
                 UDP_BROADCAST_PORT, errno);
    }

    // Set timeout for receiving
    struct timeval timeout;
    timeout.tv_sec = 1;
    timeout.tv_usec = 0;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

    // Prepare discovery request
    const char *discovery_msg = "DISCOVER_SERVER";

    // Send broadcast discovery request
    struct sockaddr_in broadcast_addr;
    broadcast_addr.sin_family = AF_INET;
    broadcast_addr.sin_port = htons(UDP_BROADCAST_PORT);
    broadcast_addr.sin_addr.s_addr = INADDR_BROADCAST;

    int sent = sendto(sock, discovery_msg, strlen(discovery_msg), 0,
                     (struct sockaddr *)&broadcast_addr, sizeof(broadcast_addr));

    if (sent < 0) {
        ESP_LOGE(TAG, "Failed to send discovery request");
        close(sock);
        return false;
    }

    ESP_LOGI(TAG, "Discovery request sent. Waiting for response...");

    /* Thu thập gói tối đa 4 s: reply "KEY-IP <ip>" của PC hoặc announcement
     * broadcast "KEY-IP ..." định kỳ — đủ nhanh để reconnect, vẫn bắt được
     * announcement ~2 s. */
    char rx_buffer[128];
    struct sockaddr_in from_addr;
    socklen_t from_len;
    int rounds = 0;

    while (rounds++ < 4) {
        from_len = sizeof(from_addr);
        int len = recvfrom(sock, rx_buffer, sizeof(rx_buffer) - 1, 0,
                          (struct sockaddr *)&from_addr, &from_len);
        if (len <= 0)
            continue;   // timeout 1 s -> thử lại (tổng 4 s)

        rx_buffer[len] = '\0';
        if (strncmp(rx_buffer, "KEY-IP", 6) != 0)
            continue;

        /* Dùng IP nguồn của gói — luôn là interface đúng của PC. */
        target_ip->addr = from_addr.sin_addr.s_addr;
        ESP_LOGI(TAG, "Server discovered: " IPSTR " (tu %s:%u)",
                 IP2STR(target_ip),
                 ip4addr_ntoa((const ip4_addr_t *)&from_addr.sin_addr),
                 (unsigned)ntohs(from_addr.sin_port));
        close(sock);
        return true;
    }

    ESP_LOGE(TAG, "Khong tim thay PC sau 4 s broadcast - thu lai sau");
    close(sock);
    return false;
}

/* ============================================================================
 * KÊNH ĐIỀU KHIỂN (TCP 1558): Python gửi lệnh dạng text, ESP32 trả lời OK/ERR
 * Tách riêng khỏi cổng 1557 vì cổng đó đang truyền frame nhị phân
 * [uint32 len][JPEG], chèn text vào sẽ làm hỏng bộ đếm khung của client.
 * ========================================================================== */
#define CTRL_RX_MAX 512      // đủ cho 1 dòng "CFG" chứa toàn bộ tham số

static char _ctrl_rx[CTRL_RX_MAX];
static int  _ctrl_rx_len = 0;
/* Đang bỏ phần đuôi của một dòng quá dài? Khi buffer đầy mà chưa gặp '\n',
 * phần còn lại của dòng đó (tới '\n' kế tiếp) bị bỏ hẳn thay vì được ghép
 * thành một lệnh "may mắn" hợp lệ. */
static bool _ctrl_skip_line = false;
static uint64_t _ctrl_last_open_us = 0;

/* Số thứ tự frame đã gửi thành công — dùng để bỏ qua frame cũ. */
static uint32_t _last_seq = 0;
static uint32_t _last_send_ms = 0;

typedef struct {
    const char *key;
    int min;
    int max;
    size_t offset;
} cam_cfg_field_t;

/* Bảng key -> trường trong cam_config_t, kèm miền giá trị hợp lệ */
static const cam_cfg_field_t s_cfg_fields[] = {
    {"brightness", -2,    2, offsetof(cam_config_t, brightness)},
    {"contrast",   -2,    2, offsetof(cam_config_t, contrast)},
    {"saturation", -2,    2, offsetof(cam_config_t, saturation)},
    {"sharpness",  -2,    2, offsetof(cam_config_t, sharpness)},
    {"ae_level",   -2,    2, offsetof(cam_config_t, ae_level)},
    {"denoise",     0,    8, offsetof(cam_config_t, denoise)},
    {"quality",     0,   63, offsetof(cam_config_t, quality)},
    {"framesize",   0,   13, offsetof(cam_config_t, framesize)},
    {"gainceiling", 0,    6, offsetof(cam_config_t, gainceiling)},
    {"wb_mode",     0,    4, offsetof(cam_config_t, wb_mode)},
    {"effect",      0,    6, offsetof(cam_config_t, effect)},
    {"hmirror",     0,    1, offsetof(cam_config_t, hmirror)},
    {"vflip",       0,    1, offsetof(cam_config_t, vflip)},
    {"aec",         0,    1, offsetof(cam_config_t, aec)},
    {"agc",         0,    1, offsetof(cam_config_t, agc)},
    {"aec_value",   0, 1200, offsetof(cam_config_t, aec_value)},
    {"agc_gain",    0,   30, offsetof(cam_config_t, agc_gain)},
    {"bpc",         0,    1, offsetof(cam_config_t, bpc)},
    {"wpc",         0,    1, offsetof(cam_config_t, wpc)},
    {"lenc",        0,    1, offsetof(cam_config_t, lenc)},
    {"raw_gma",     0,    1, offsetof(cam_config_t, raw_gma)},
    {"aec2",        0,    1, offsetof(cam_config_t, aec2)},
    {"clkdiv",      0,    7, offsetof(cam_config_t, clkdiv)},
    {"night",       0,    3, offsetof(cam_config_t, night)},
    {"banding",     0,    1, offsetof(cam_config_t, banding)},
    {"fps",         1,   30, offsetof(cam_config_t, fps)},
    /* Cửa sổ RAW (crop) theo pixel khung ra; firmware kẹp lại lần nữa theo
     * kích thước resolution nên không thể cắt quá khung. */
    {"crop_left",   0,  800, offsetof(cam_config_t, crop_left)},
    {"crop_right",  0,  800, offsetof(cam_config_t, crop_right)},
    {"crop_top",    0,  600, offsetof(cam_config_t, crop_top)},
    {"crop_bottom", 0,  600, offsetof(cam_config_t, crop_bottom)},
};

#define CFG_FIELD_COUNT (sizeof(s_cfg_fields) / sizeof(s_cfg_fields[0]))

/* Đọc số nguyên thập phân MỘT CÁCH CHẶT CHẼ.
 *
 * atoi() không phân biệt được "abc"/"12abc" (đều trả 0/12) và tràn số nguyên
 * là hành vi không xác định — một giá trị lỗi từ PC có thể lọt qua kiểm tra
 * miền hoặc sinh kết quả ngẫu nhiên tuỳ mức tối ưu hoá. Ở đây yêu cầu:
 *   - chuỗi không rỗng và chỉ gồm số (dấu +/- ở đầu vẫn hợp lệ),
 *   - phải tiêu thụ hết token (không chấp nhận "12abc", "1.5", "0x10"),
 *   - không tràn long / int.
 * Trả false để caller từ chối nguyên dòng CFG (không áp dụng nửa vời).
 */
static bool ctrl_parse_int(const char *text, int *out)
{
    if (text == NULL || out == NULL || *text == '\0')
        return false;

    errno = 0;
    char *end = NULL;
    long v = strtol(text, &end, 10);
    if (end == text || end == NULL || *end != '\0' || errno == ERANGE)
        return false;
    if (v < INT_MIN || v > INT_MAX)
        return false;

    *out = (int)v;
    return true;
}

/* Cú pháp: "CFG key=value key=value ..."  (chỉ cần gửi các key muốn đổi) */
static bool ctrl_apply_cfg(char *line, bool *need_restart)
{
    cam_config_t cfg;
    camera_config_get(&cfg);

    char *saveptr = NULL;
    char *tok = strtok_r(line, " \t\r\n", &saveptr);
    if (tok == NULL || strcasecmp(tok, "CFG") != 0)
        return false;

    int fields = 0;
    int tokens = 0;
    while ((tok = strtok_r(NULL, " \t\r\n", &saveptr)) != NULL) {
        /* Chặn dòng rác khổng lồ: tối đa 1 token cho mỗi trường + restart. */
        if (++tokens > (int)CFG_FIELD_COUNT + 1)
            return false;

        char *eq = strchr(tok, '=');
        if (eq == NULL || eq == tok)
            return false;
        *eq = '\0';

        const char *key = tok;
        const char *val = eq + 1;

        int v;
        if (!ctrl_parse_int(val, &v)) {
            ESP_LOGW(TAG, "CFG invalid number: %s=%s", key, val);
            return false;
        }

        if (strcasecmp(key, "restart") == 0) {
            if (v != 0) *need_restart = true;
            continue;
        }

        bool known = false;
        for (size_t i = 0; i < CFG_FIELD_COUNT; i++) {
            if (strcasecmp(key, s_cfg_fields[i].key) != 0)
                continue;

            if (v < s_cfg_fields[i].min || v > s_cfg_fields[i].max) {
                ESP_LOGW(TAG, "CFG value out of range: %s=%d", key, v);
                return false;
            }
            *(int *)((uint8_t *)&cfg + s_cfg_fields[i].offset) = v;
            known = true;
            fields++;
            break;
        }
        if (!known) {
            ESP_LOGW(TAG, "CFG unknown key: %s", key);
            return false;
        }
    }

    if (fields > 0)
        camera_config_set(&cfg);   // task capture sẽ áp dụng vào sensor

    return (fields > 0) || *need_restart;
}

/* Gửi đủ len byte. send() trên socket block có thể trả về THIẾU byte khi WiFi
 * chậm; trước đây header 4 byte có thể chỉ đi 1-2 byte làm lệch hoàn toàn bộ
 * đếm frame phía client. Trả 0 nếu đủ, -1 nếu lỗi/timeout.
 *
 * Lưu ý: KHÔNG thử lại sau khi send() trả -1. lwIP có thể đã nhận một phần dữ
 * liệu rồi mới timeout (lwip_send trả -1 dù đã ghi một phần), nên gửi lại từ
 * vị trí cũ sẽ nhân đôi byte và làm hỏng JPEG. Cách an toàn là đóng kết nối để
 * client nối lại (frame dở bị bỏ, frame sau nguyên vẹn). */
static int send_all(int sock, const void *buf, size_t len)
{
    const uint8_t *p = (const uint8_t *)buf;
    size_t done = 0;
    while (done < len) {
        ssize_t n = send(sock, p + done, len - done, 0);
        if (n <= 0)
            return -1;
        done += (size_t)n;
    }
    return 0;
}

/* ================= TỐI ƯU SOCKET VIDEO CHO TÍN HIỆU YẾU =================
 * - TCP_NODELAY: đẩy header + payload đi ngay, không chờ Nagle gom gói.
 * - SO_KEEPALIVE: phát hiện peer đã chết mà không phải chờ ghi timeout.
 * - SO_SNDTIMEO 10 s (mặc định 3 s): khi WiFi yếu, vài chục KB/s vẫn là kết
 *   nối sống; 3 s dễ làm send() timeout giữa frame và ngắt kết nối oan. Chỉ
 *   khi không nhích được byte nào trong 10 s mới coi là đứt và nối lại.
 * Buffer TCP lớn hơn được đặt trong sdkconfig.esp32s3cam
 * (CONFIG_LWIP_TCP_SND_BUF_DEFAULT / WND_DEFAULT) — đó là yếu tố quyết định
 * thông lượng trên link có RTT cao/nhiều retransmit. */
static void video_socket_tune(int sock)
{
    int one = 1;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    setsockopt(sock, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));

    struct timeval tv = { .tv_sec = 10, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    // Tăng buffer gửi để giảm EAGAIN khi frame lớn
    int sndbuf = 65536;  // 64KB
    setsockopt(sock, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
}

static void ctrl_send_str(int sock, const char *msg)
{
    if (sock >= 0) send_all(sock, msg, strlen(msg));
}

/* Trả về số liệu chẩn đoán của cả 2 phía: capture (fps, exposure, gain) và mạng
 * (thời gian send, RSSI). Dùng để phân biệt "FPS thấp do thiếu sáng" với
 * "FPS thấp do WiFi yếu". */
static void ctrl_send_stats(int sock)
{
    cam_stats_t  st;
    cam_config_t cfg;
    camera_stats_get(&st);
    camera_config_get(&cfg);

    int rssi = 0;
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK)
        rssi = ap.rssi;

    /* Công suất phát đang cấu hình (0.25 dBm/đơn vị; 80 = 20 dBm). */
    int8_t txp = 0;
    if (esp_wifi_get_max_tx_power(&txp) != ESP_OK)
        txp = 0;

    char buf[320];
    snprintf(buf, sizeof(buf),
             "STAT fps=%u.%u frames=%u bad=%u len=%u exp=%d maxexp=%d gain=%d ae=%d send=%ums "
             "fs=%d q=%d gc=%d res=%dx%d cam=%d rssi=%d txp=%d heap=%u min=%u psram=%u stream=%d "
             "crop=%d,%d,%d,%d\n",
             (unsigned)(st.fps_x10 / 10), (unsigned)(st.fps_x10 % 10),
             (unsigned)st.frames, (unsigned)st.invalid, (unsigned)st.last_len,
             st.exposure, st.aec_max, st.gain, st.ae_manual,
             (unsigned)_last_send_ms, cfg.framesize, cfg.quality, cfg.gainceiling,
             st.out_w, st.out_h, camera_is_ready() ? 1 : 0,
             rssi, (int)txp, (unsigned)st.heap_free, (unsigned)st.heap_min,
             (unsigned)st.psram_free, camera_stream_active() ? 1 : 0,
             cfg.crop_left, cfg.crop_right, cfg.crop_top, cfg.crop_bottom);
    ctrl_send_str(sock, buf);
}

/* Xử lý 1 dòng lệnh nhận được từ client */
static void ctrl_handle_line(int sock, char *line)
{
    /* Mọi lệnh từ PC (PING/STAT/CFG/...) đều chứng tỏ client còn sống —
     * tính vào note_client_alive() để rule "restart sau 5 phút mất client"
     * không bắn oan khi camera lỗi không sinh frame nhưng PC vẫn đang kết
     * nối và điều khiển bình thường. Restart chỉ nên do MẤT WIFI hoặc PC
     * thật sự biến mất. */
    note_client_alive();
    app_heartbeat();

    if (strncmp(line, "CFG", 3) == 0 && (line[3] == ' ' || line[3] == '\0')) {
        bool restart = false;
        if (ctrl_apply_cfg(line, &restart)) {
            ctrl_send_str(sock, "OK\n");
            ESP_LOGI(TAG, "CFG accepted and queued for the capture task");
            if (restart) {
                ESP_LOGW(TAG, "Restart requested by client");
                vTaskDelay(pdMS_TO_TICKS(200));
                esp_restart();
            }
        } else {
            ctrl_send_str(sock, "ERR invalid\n");
        }
    } else if (strncmp(line, "PING", 4) == 0) {
        ctrl_send_str(sock, "PONG\n");
    } else if (strncmp(line, "STAT", 4) == 0) {
        ctrl_send_stats(sock);
    } else if (strncmp(line, "RESTART", 7) == 0) {
        ctrl_send_str(sock, "OK restart\n");
        ESP_LOGW(TAG, "Restart requested by client");
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    } else if (line[0] != '\0') {
        ctrl_send_str(sock, "ERR unknown\n");
    }
}

/* Tách 1 dòng '\n' khỏi buffer nhận. Trả về 1 nếu có dòng hoàn chỉnh. */
static int ctrl_extract_line(char *out, size_t out_max)
{
    char *nl = memchr(_ctrl_rx, '\n', _ctrl_rx_len);
    if (nl == NULL)
        return 0;

    size_t len = (size_t)(nl - _ctrl_rx);
    size_t cp = (len < out_max - 1) ? len : out_max - 1;
    memcpy(out, _ctrl_rx, cp);
    out[cp] = '\0';

    memmove(_ctrl_rx, nl + 1, (size_t)_ctrl_rx_len - len - 1);
    _ctrl_rx_len -= (int)(len + 1);

    if (cp > 0 && out[cp - 1] == '\r')
        out[cp - 1] = '\0';

    return 1;
}

/* Đọc & xử lý toàn bộ dòng đang có sẵn (không block).
 * Trả về -1 khi kết nối đã đóng/lỗi.
 *
 * Giới hạn số byte xử lý mỗi lần gọi: nếu client (hoặc một bản UI thứ hai bị
 * kẹt) bắn dữ liệu liên tục thì vòng while(1) sẽ không bao giờ trả về, chiếm
 * trọn core 1 và có thể làm task IDLE đói -> TWDT reset. Xử lý tối đa 2 KB
 * rồi nhường CPU, phần còn lại để vòng stream sau. */
static int ctrl_poll(int sock)
{
    static char line[CTRL_RX_MAX];   // static để không tốn stack của task mạng
    int budget = 2048;

    /* Một dòng hoàn chỉnh: xử lý, trừ khi nó là phần đuôi của dòng quá dài. */
#define CTRL_HANDLE_ONE()                        \
    do {                                         \
        if (_ctrl_skip_line) {                  \
            _ctrl_skip_line = false;            \
        } else {                                 \
            ctrl_handle_line(sock, line);        \
        }                                        \
    } while (0)

    while (budget > 0 && ctrl_extract_line(line, sizeof(line)))
        CTRL_HANDLE_ONE();

    while (budget > 0) {
        if (_ctrl_rx_len >= (int)sizeof(_ctrl_rx) - 1) {
            _ctrl_rx_len = 0;        // dòng quá dài -> bỏ tới '\n' kế tiếp
            _ctrl_skip_line = true;
        }

        int r = recv(sock, _ctrl_rx + _ctrl_rx_len,
                     sizeof(_ctrl_rx) - 1 - _ctrl_rx_len, MSG_DONTWAIT);
        if (r > 0) {
            budget -= r;
            _ctrl_rx_len += r;
            while (ctrl_extract_line(line, sizeof(line)))
                CTRL_HANDLE_ONE();
            continue;
        }
        if (r == 0)
            return -1;                                  // server đóng kết nối
        if (errno == EAGAIN || errno == EWOULDBLOCK)
            return 0;                                   // chưa có dữ liệu
        return -1;
    }
#undef CTRL_HANDLE_ONE
    return 0;      // hết hạn mức -> để vòng sau xử lý tiếp
}

/* Mở kết nối tới kênh điều khiển trên PC (cùng IP, khác port) */
static int ctrl_socket_open(const struct sockaddr_in *video_addr)
{
    struct sockaddr_in addr = *video_addr;
    addr.sin_port = htons(CONTROL_PORT_ACCESS);

    int sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Control: cannot create socket");
        return -1;
    }

    struct timeval tv = { .tv_sec = 5, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    // Tăng buffer gửi để giảm EAGAIN khi frame lớn
    int sndbuf = 65536;  // 64KB
    setsockopt(sock, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

    /* connect() blocking của lwIP chờ hết chuỗi SYN retry (~15-20 s) khi
     * port 1558 bị lọc -> làm trễ cả vòng stream sau AUTH_OK. Chuyển
     * non-blocking + select timeout 3 s: fail nhanh, vòng ngoài retry. */
    int flags = fcntl(sock, F_GETFL, 0);
    fcntl(sock, F_SETFL, flags | O_NONBLOCK);

    int rc = connect(sock, (struct sockaddr *)&addr, sizeof(addr));
    if (rc < 0 && errno == EINPROGRESS) {
        fd_set wfds;
        FD_ZERO(&wfds);
        FD_SET(sock, &wfds);
        struct timeval ctv = { .tv_sec = 1, .tv_usec = 0 };
        if (select(sock + 1, NULL, &wfds, NULL, &ctv) > 0) {
            int so_err = 0;
            socklen_t sl = sizeof(so_err);
            getsockopt(sock, SOL_SOCKET, SO_ERROR, &so_err, &sl);
            rc = (so_err == 0) ? 0 : -1;
        } else {
            rc = -1;
        }
    }

    fcntl(sock, F_SETFL, flags);   // trả socket về blocking cho send/recv

    if (rc != 0) {
        ESP_LOGW(TAG, "Control: connect to port %d failed (UI sẽ không chỉnh được thông số)",
                 CONTROL_PORT_ACCESS);
        close(sock);
        return -1;
    }

    _ctrl_rx_len = 0;
    _ctrl_skip_line = false;
    _ctrl_last_open_us = esp_timer_get_time();
    ctrl_send_str(sock, "CTRL_HELLO\n");
    ESP_LOGI(TAG, "Control channel connected on port %d", CONTROL_PORT_ACCESS);
    return sock;
}

void video_stream_task(void *pvParameters)
{
    (void)pvParameters;

    struct sockaddr_in dest_addr;
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(SERVER_PORT_ACCESS);
    while (1)
    {
        /* Restart 1 lần sau 5 phút không có client — chỉ khi đã từng kết nối.
         * Kiểm tra ở đây để phủ mọi trạng thái chờ: đang discovery, connect
         * fail, hay vừa mất client. Khi client đang stream thì timestamp được
         * cập nhật liên tục nên không bao giờ chạm ngưỡng. */
        if (client_restart_due()) {
            ESP_LOGW(TAG, "Khong co client > %u phut sau khi da tung ket noi "
                          "-> khoi dong lai 1 lan", CLIENT_LOST_RESTART_MS / 60000);
            vTaskDelay(pdMS_TO_TICKS(1000));
            esp_restart();
        }

        /* WiFi chưa có IP: sendto/connect sẽ fail ngay. Chờ link trở lại thay
         * vì thử discovery/connect mỗi 1 s (spam "Failed to send discovery
         * request"/"Connection failed" + đốt CPU). Event handler tự connect
         * lại sau mỗi disconnect; supervisor chỉ can thiệp nếu driver kẹt. */
        if (!_wifi_link_up) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        // Khi vừa mất kết nối: thử lại IP PC đã biết trước (nhanh), chỉ discovery
        // khi thử thất bại nhiều lần hoặc chưa từng biết.
        // Nếu cycle thử trên IP cũ hết hạn mà chưa kết nối được -> discovery mới
        // (không lặp vô hạn trên IP cũ khi PC restart/đổi IP).
        if (_force_discovery || !_have_last_server_ip) {
            ESP_LOGI(TAG, "Starting server IP discovery...");
            ip4_addr_t target_ip;
            if (!discover_server_ip(&target_ip)) {
                _discover_fail_count++;
                uint32_t delay = 1000;
                if (_discover_fail_count > 1) delay = 2000;
                if (_discover_fail_count > 3) delay = 5000;
                ESP_LOGE(TAG, "Khong tim thay PC sau %u s (lan %u) - thu lai sau %u ms",
                         4, (unsigned)_discover_fail_count, (unsigned)delay);
                vTaskDelay(pdMS_TO_TICKS(delay));
                continue;
            }
            _discover_fail_count = 0;
            _force_discovery = false;
            dest_addr.sin_addr.s_addr = target_ip.addr;
            _last_server_ip = target_ip;
            _have_last_server_ip = true;
        } else {
            dest_addr.sin_addr.s_addr = _last_server_ip.addr;
            ESP_LOGI(TAG, "Reconnect via last known server IP: " IPSTR, IP2STR(&_last_server_ip));
        }

        /* Đếm lỗi kết nối liên tiếp: PC đổi IP / khởi động lại thì IP vừa
         * discover được có thể đã cũ. Sau MAX_CONNECT_FAILS lần thất bại phải
         * quay ra ngoài discovery lại — trước đây vòng trong lặp vô hạn trên
         * IP cũ nên "cùng mạng vẫn không thấy nhau". */
        int connect_fails = 0;
        const int MAX_CONNECT_FAILS = 4;   // ~4 s thử trên 1 IP rồi discovery lại

        // Timeout 3 s cho bắt tay/đăng nhập để không treo vĩnh viễn.
        // Sau khi xác thực, socket video được nâng lên 10 s (video_socket_tune)
        // vì frame lớn gửi qua WiFi yếu có thể cần nhiều thời gian hơn.
        struct timeval timeout;
        timeout.tv_sec = 3;
        timeout.tv_usec = 0;
        while (1)
        {
            app_heartbeat();
            if (!_wifi_link_up) {
                vTaskDelay(pdMS_TO_TICKS(500));
                break;   // quay ra vòng ngoài: chờ WiFi có IP lại
            }
            if (client_restart_due()) {
                ESP_LOGW(TAG, "Khong co client > %u phut -> khoi dong lai 1 lan",
                         CLIENT_LOST_RESTART_MS / 60000);
                vTaskDelay(pdMS_TO_TICKS(200));
                esp_restart();
            }
            if (connect_fails >= MAX_CONNECT_FAILS) {
                ESP_LOGW(TAG, "Connect that bai %d lan lien tiep -> discovery lai IP moi",
                         connect_fails);
                _force_discovery = true;
                break;   // quay ra vòng ngoài: UDP discovery IP mới
            }

            int sock = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
            if (sock < 0) {
                ESP_LOGE(TAG, "Failed to create socket. Retrying in 1 second...");
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }

            setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
            setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));

            if (connect(sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr)) != 0) {
                ESP_LOGE(TAG, "Connection failed to " IPSTR ":%d errno=%d. Retrying in 1s...",
                         IP2STR((ip4_addr_t *)&dest_addr.sin_addr), SERVER_PORT_ACCESS, errno);
                close(sock);
                connect_fails++;
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }

            ESP_LOGI(TAG, "TCP CONNECTED. Sending credentials for authentication...");

            int ctrl_sock = -1;
            int last_cam_health = -2;   // -2 = chưa báo lần nào -> luôn gửi trạng thái hiện tại 1 lần

            // Set timeout recv để không chờ vô hạn nếu PC không gửi password
            struct timeval tv;
            tv.tv_sec = 5;    // 5 giây
            tv.tv_usec = 0;
            setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, (const char*)&tv, sizeof(tv));

            char rx_buffer[128];
            memset(rx_buffer, 0, sizeof(rx_buffer));
            int len = recv(sock, rx_buffer, sizeof(rx_buffer) - 1, 0);

            if (len <= 0) {
                ESP_LOGE(TAG, "Authentication TIMEOUT or server not responding.");
                close(sock);
                connect_fails++;
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }

            if (strstr(rx_buffer, AUTH_PASSWORD) == NULL)
            {
                ESP_LOGE(TAG, "Authentication DENIED by host server. Server response: %s", rx_buffer);
                close(sock);
                connect_fails++;
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }
            else
            {
                // Mật khẩu đúng -> Phản hồi tín hiệu xanh cho Python chuyển trạng thái
                send_all(sock, "AUTH_OK\n", 8);
                video_socket_tune(sock);   // buffer/timeout phù hợp link yếu
                ESP_LOGI(TAG, "Authentication SUCCESSFUL!");
                connect_fails = 0;
                note_client_alive();   // đã có client -> bật cơ chế restart 5 phút
            }

            ESP_LOGI(TAG, "Authentication SUCCESSFUL! Waiting for camera init...");

            /* Đợi camera init xong MỚI bật stream full FPS: nếu bật sớm thì
             * capture chạy 10 fps trên camera chưa sẵn sàng, frame rỗng/đen
             * vẫn bị gửi xuống PC. Quá 60 s không xong (cap chưa cắm, SCCB
             * lỗi, DMA/PLL treo không tự hồi) -> restart cho sạch. */
            TickType_t cam_wait_t0 = xTaskGetTickCount();
            while (!camera_is_ready()) {
                if (pdTICKS_TO_MS(xTaskGetTickCount() - cam_wait_t0) >= 60000) {
                    ESP_LOGE(TAG, "Camera khong san sang sau 60s -> khoi dong lai");
                    vTaskDelay(pdMS_TO_TICKS(200));
                    esp_restart();
                }
                app_heartbeat();
                vTaskDelay(pdMS_TO_TICKS(200));
            }

            // Kênh điều khiển mở SAU khi camera sẵn sàng, để không chậm khung đầu.
                // connect non-blocking 1 s; fail thì vẫn stream video, có thể mở lại.
                ctrl_sock = ctrl_socket_open(&dest_addr);
                _ctrl_last_open_us = esp_timer_get_time();

                ESP_LOGI(TAG, "Camera active. Starting video stream loop...");
            // Camera đã sẵn sàng + có client -> capture chạy đúng FPS trên UI
            camera_set_stream_active(true);

            // --- STEP 2: VIDEO STREAM LOOP FROM SHARED MEMORY BUFFER ---
            int cnt = 0;
            int err = 0;
            uint32_t idle_ms = 5;   // nghỉ khi không có frame mới (tăng dần)

            while (1)
            {
                // 0. Kênh điều khiển: xử lý NON-BLOCKING (không block stream).
                //    Giữ kênh mở suốt phiên video. PC gửi PING định kỳ; nếu
                //    firmware tự đóng sau 5 s thì timer đó đua với PING của PC
                //    và sinh ra CTRL_HELLO/reconnect liên tục. Chỉ đóng khi
                //    host đóng hoặc socket lỗi, rồi thử mở lại sau 10 s.
                if (ctrl_sock >= 0) {
                    if (ctrl_poll(ctrl_sock) < 0) {
                        ESP_LOGW(TAG, "Control channel closed by host");
                        close(ctrl_sock);
                        ctrl_sock = -1;
                        _ctrl_rx_len = 0;
                        _ctrl_skip_line = false;
                    }
                } else if ((esp_timer_get_time() - _ctrl_last_open_us) > 10000000ULL) {
                    ctrl_sock = ctrl_socket_open(&dest_addr);
                    _ctrl_last_open_us = esp_timer_get_time();
                }

                /* 0b. Báo trạng thái camera cho PC khi ĐỔI (ok <-> fail).
                 * Hệ thống vẫn chạy bình thường khi camera lỗi — task capture
                 * tự retry mỗi 5 s; dòng EVT này giúp PC hiển thị ngay mà
                 * không cần bấm "Read status". */
                {
                    int ch = camera_health();
                    if (ch != last_cam_health) {
                        last_cam_health = ch;
                        if (ctrl_sock >= 0)
                            ctrl_send_str(ctrl_sock,
                                          ch > 0 ? "EVT cam=ok\n" : "EVT cam=fail\n");
                    }
                }

                // 1. Lấy frame mới nhất (zero-copy): capture đã ghi sẵn
                //    [uint32 len][JPEG] trong slot PSRAM; task mạng chỉ giữ
                //    con trỏ rồi send() thẳng — không memcpy lần thứ hai.
                cam_frame_ref_t fref = {0};
                if (!camera_frame_acquire(&fref, _last_seq))
                {
                    // Chưa có frame mới -> nhường CPU, tăng dần thời gian nghỉ
                    // 5 -> 50 ms (không đốt CPU, vẫn trả lời PING/CFG kịp).
                    vTaskDelay(pdMS_TO_TICKS(idle_ms));
                    if (idle_ms < 50)
                        idle_ms += 5;
                    continue;
                }
                idle_ms = 5;

                uint32_t image_len = (uint32_t)(fref.total - 4);
                TickType_t send_t0 = xTaskGetTickCount();
                err = send_all(sock, fref.data, fref.total);
                _last_send_ms = pdTICKS_TO_MS(xTaskGetTickCount() - send_t0);

                /* Trả slot ngay sau khi gửi xong (kể cả lỗi) để capture dùng
                 * lại; frame mới sẽ thay frame vừa gửi. */
                camera_frame_release(&fref);

                // Lỗi truyền -> thoát vòng stream để kết nối lại
                if (err < 0)
                {
                    ESP_LOGE(TAG, "Stream send failed (len=%u, errno=%d). Reconnecting...",
                             (unsigned)image_len, errno);
                    break;
                }
                _last_seq = fref.seq;
                // Slot ring tu bo frame cu khi link cham -> luon gui frame moi nhat.
                note_client_alive();   // frame đi được = client còn sống
                app_heartbeat();

                cnt++;
                if ((cnt % 200) == 0)
                    ESP_LOGI(TAG, "Sent frame %u bytes in %u ms (rssi check via STAT)",
                             (unsigned)image_len, (unsigned)_last_send_ms);
            }
            ESP_LOGE(TAG, "Connection lost! Closing socket, discovery lai IP trong 3 seconds...");

            // Không còn client -> capture về chế độ chờ 1 fps
            camera_set_stream_active(false);

            if (ctrl_sock >= 0) {
                close(ctrl_sock);
                ctrl_sock = -1;
                _ctrl_rx_len = 0;
                _ctrl_skip_line = false;
            }
            close(sock);
            vTaskDelay(pdMS_TO_TICKS(1000));
            break;   // thoát vòng connect -> vòng ngoài thử IP gần nhất, hết lần thì discovery
        }
    }
}