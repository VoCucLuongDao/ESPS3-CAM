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
#include "esp_rom_sys.h"
#include <lwip/inet.h>
#include "nvs.h"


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

uint64_t app_heartbeat_age_us(void)
{
    if (_last_heartbeat_us == 0)
        return (uint64_t)-1;
    return esp_timer_get_time() - _last_heartbeat_us;
}

static void app_boot_mark(void)
{
    _boot_us = esp_timer_get_time();
    _last_heartbeat_us = _boot_us;
}

/* Đóng socket an toàn: shutdown(SHUT_RDWR) trước để gỡ mọi send()/recv() khác
 * (nếu có), rồi close(); không gọi shutdown/close hai lần trên cùng fd (đã
 * close thì fd có thể bị tái dùng cho socket khác). Trả fd đã đóng về -1 cho
 * tiện: sock = safe_close(sock). */
static inline int safe_close(int sock)
{
    if (sock >= 0) {
        shutdown(sock, SHUT_RDWR);
        close(sock);
    }
    return -1;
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
/* Đang có phiên video/control hiện tại (set khi auth xong, clear khi đứt).
 * Dùng để KHÔNG scan WiFi / restart trong lúc đang stream (scan làm stall
 * TCP nhiều giây, restart giữa lúc gửi frame làm mất dữ liệu MP4). */
static volatile bool _client_session_active = false;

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
static volatile bool _reconnect_suppress   = false;  /* chặn tự reconnect khi chuyển mảng */
/* Tick của sự kiện WiFi gần nhất (disconnect / got IP / STA_START). Dùng để
 * supervisor chỉ gọi esp_wifi_connect() khi thật sự không còn sự kiện nào
 * (driver kẹt) — tránh gọi chồng lúc driver đang connect ("sta is connecting"). */
static volatile TickType_t _wifi_last_event_tick = 0;
static ip4_addr_t _last_server_ip;
static bool       _have_last_server_ip   = false;
static bool       _force_discovery       = false;
static void invalidate_stale_server_ip(void);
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

static int8_t wifi_actual_tx_power_qdbm(void)
{
    int8_t actual = 0;
    if (esp_wifi_get_max_tx_power(&actual) != ESP_OK)
        return 0;
    return actual;
}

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

    if (!WIFI_TX_POWER_IS_MAX(actual)) {
        ESP_LOGW(TAG, "TX power bi gioi han: %d < %d -> thu lai mot lan",
                 (int)actual, WIFI_MAX_TX_POWER_QDBM);
        if (esp_wifi_set_max_tx_power(WIFI_MAX_TX_POWER_QDBM) == ESP_OK)
            esp_wifi_get_max_tx_power(&actual);
    }

    if (WIFI_TX_POWER_IS_MAX(actual)) {
        ESP_LOGI(TAG, "TX power toi da: %d (0.25 dBm/don vi) = %d dBm",
                 (int)actual, (int)actual / 4);
    } else {
        ESP_LOGW(TAG, "TX power van bi gioi han: %d < %d -> kiem tra nguon 5V/2A, antenna, CONFIG_ESP_PHY_*",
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

        // Ngắt đột ngột: thử lại nhanh. KHÔNG tự connect khi đang chuyển mảng
        // (wifi_switch_ap tự disconnect + set_config + connect), nếu không driver
        // sẽ báo "sta is connecting, cannot set config" và bỏ qua mạng mới.
        // Đây là context của event loop, không vTaskDelay tại đây.
        // IDF tự rate-limit; s_retry_num chỉ để log.
        if (!_reconnect_suppress)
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
 * gọi mỗi 5 s -> driver in "sta is connecting, return error" liên tục).
 */
/* Ép driver WiFi ngắt rồi nối lại (rate-limit 15 s). Dùng khi link "up" nhưng
 * AP biến mất im lặng (không có sự kiện disconnect) hoặc discovery/connect
 * thất bại nhiều lần — trường hợp 2 thiết bị cùng mạng nhưng không thấy nhau
 * do driver/AP kẹt trạng thái. */
static volatile TickType_t _wifi_force_reconnect_tick = 0;
static void wifi_force_reconnect(const char *why)
{
    TickType_t now = xTaskGetTickCount();
    if (_wifi_force_reconnect_tick != 0 &&
        (now - _wifi_force_reconnect_tick) < pdMS_TO_TICKS(15000))
        return;
    _wifi_force_reconnect_tick = now;
    ESP_LOGW(TAG, "WiFi force reconnect (%s)", why ? why : "");
    _wifi_last_event_tick = now;
    _reconnect_suppress = false;
    esp_wifi_disconnect();
    vTaskDelay(pdMS_TO_TICKS(300));
    if (!_wifi_link_up)
        esp_wifi_connect();
}

static void wifi_recover_task(void *arg)
{
    (void)arg;
    TickType_t down_since = 0;
    TickType_t last_ap_check = 0;
    int ap_info_fail = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        TickType_t now = xTaskGetTickCount();
        if (_wifi_link_up) {
            down_since = 0;
            /* AP có thể mất im lặng mà không phát STA_DISCONNECTED (router
             * tắt nguồn / đổi kênh). Kiểm tra thông tin AP mỗi 10 s; 3 lần
             * liên tiếp lỗi -> ép disconnect để driver tự nối lại. */
            if ((now - last_ap_check) >= pdMS_TO_TICKS(10000)) {
                last_ap_check = now;
                wifi_ap_record_t ap;
                if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK)
                    ap_info_fail = 0;
                else if (++ap_info_fail >= 3) {
                    ap_info_fail = 0;
                    wifi_force_reconnect("mat thong tin AP");
                }
            }
            continue;
        }
        ap_info_fail = 0;
        if (down_since == 0) down_since = now;
        if ((now - _wifi_last_event_tick) < pdMS_TO_TICKS(15000))
            continue;
        _wifi_last_event_tick = now;
        ESP_LOGW(TAG, "Supervisor WiFi: khong co su kien WiFi > 15 s -> thu connect lai");
        esp_wifi_connect();
        /* Mất WiFi > 60 s: disconnect + connect để làm sạch trạng thái driver
         * (không reboot liên tục khi router chưa có). */
        if ((now - down_since) >= pdMS_TO_TICKS(60000)) {
            wifi_force_reconnect("mat WiFi > 60 s");
            down_since = now;
        }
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
        if (sendto(sock, msg, n, 0, (struct sockaddr *)&dst, sizeof(dst)) < 0) {
            /* Socket/quảng bá lỗi (đổi mạng...): đóng và tạo lại vòng sau. */
            safe_close(sock);
            sock = -1;
        }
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

    /* Task rieng quan ly loat mang (LT29 truoc, P 804 fallback) va LA start WiFi
     * (set_mode/set_config/start) o trong task nay; wifi_init_sta dong bo bang
     * vong cho IP ben duoi (task se start WiFi -> ket noi -> cap IP). */
    if (xTaskCreate(wifi_net_select_task, "wifi_net_sel", 4096, NULL, 2, NULL) != pdPASS)
        ESP_LOGE(TAG, "Khong tao duoc task wifi_net_select_task");

    /* Watchdog treo ung dung: tao som (grace 30s) de bao ve duoc khi chua co IP. */
    app_boot_mark();
    if (xTaskCreate(system_hang_watchdog_task, "hang_wd", 3072, NULL, 2, NULL) != pdPASS)
        ESP_LOGE(TAG, "Khong tao duoc task watchdog treo");

    esp_netif_ip_info_t ip_info;
    bool is_assigned_ip = false;
    uint32_t wait_rounds = 0;

    /* DONG BO voi wifi_net_select_task: cho task nay start WiFi va connect
     * thanh cong (LT29 hoac fallback P 804) va co IP hop le TRUOC khi tiep tuc
     * tao wifi_recover_task/ip_announce_task. */
    while (!is_assigned_ip) {
        /* Cho tinh hieu tu event handler. Co timeout thay vi portMAX_DELAY de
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

    /* WiFi connected xong (da dong bo o vong wait duoi) -> tao recover/announce */
    wifi_start_aux_tasks();

    // WiFi da up va co IP -> cau hinh PHY/PS
    esp_wifi_set_ps(WIFI_PS_NONE);
    wifi_apply_max_tx_power();
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);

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
        safe_close(sock);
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
        safe_close(sock);
        return true;
    }

    ESP_LOGE(TAG, "Khong tim thay PC sau 4 s broadcast - thu lai sau");
    safe_close(sock);
    return false;
}

/* ================= NHỚ IP SERVER (PC) TRONG NVS =================
 * Khi AP isolation chặn broadcast, UDP discovery có thể không bao giờ thấy PC
 * (trong khi unicast TCP vẫn thông). Nhớ IP PC đã xác thực thành công trong NVS
 * để sau reboot/mất WiFi ESP32 thử thẳng IP đó trước, chỉ khi thất bại mới
 * quay ra discovery. */
#define NET_NVS_NS   "camnet"
#define NET_NVS_KEY  "srv_ip"

static void server_ip_save(const ip4_addr_t *ip)
{
    if (ip == NULL || ip->addr == 0)
        return;
    nvs_handle_t h;
    if (nvs_open(NET_NVS_NS, NVS_READWRITE, &h) != ESP_OK)
        return;
    esp_err_t err = nvs_set_u32(h, NET_NVS_KEY, (uint32_t)ip->addr);
    if (err == ESP_OK)
        nvs_commit(h);
    nvs_close(h);
}

static bool server_ip_load(ip4_addr_t *out)
{
    if (out == NULL)
        return false;
    nvs_handle_t h;
    if (nvs_open(NET_NVS_NS, NVS_READONLY, &h) != ESP_OK)
        return false;
    uint32_t v = 0;
    esp_err_t err = nvs_get_u32(h, NET_NVS_KEY, &v);
    nvs_close(h);
    if (err != ESP_OK || v == 0)
        return false;
    out->addr = v;
    return true;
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

/* Gửi 1 frame video thành từng khối nhỏ + nghỉ ngắn giữa các khối. Trên link
 * WiFi 2.4 GHz yếu, đẩy cả frame vào hàng đợi một lúc dễ gây dồn burst -> mất
 * gói/retransmit/stall TCP; chunk 8 KB + nghỉ 500 us (chỉ ~5 ms cho frame
 * 90 KB) giữ FPS gửi cao và ổn định hơn hẳn gửi cả frame (đo live HD q10:
 * ~3.3-3.7 fps so với ~2.5-2.8 fps khi link yếu, ~8-10 fps khi link tốt). */
#define VIDEO_TX_CHUNK_BYTES  8192
#define VIDEO_TX_PAUSE_US     500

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
    {"awb",         0,    1, offsetof(cam_config_t, awb)},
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
    {"pclk_div",    0,   63, offsetof(cam_config_t, pclk_div)},
    {"xclk_mhz",    8,   20, offsetof(cam_config_t, xclk_mhz)},
    {"clk2x",       0,    1, offsetof(cam_config_t, clk2x)},
    {"fps",         1,   30, offsetof(cam_config_t, fps)},
    /* Crop tuyệt đối trên khung RAW (áp trên cửa sổ DSP OV2640 ở ESP32):
     * Firmware kẹp theo kích thước resolution, đặt cửa sổ DSP + output JPEG
     * (output thực bội 16x8, tối thiểu 96x96); mọi giá trị số nguyên đều nhận
     * rồi clamp thay vì từ chối lệnh. PC chỉ xoay + contain-scale frame nhận
     * được. */
    {"crop_left",   0, 1600, offsetof(cam_config_t, crop_left)},
    {"crop_right",  0, 1600, offsetof(cam_config_t, crop_right)},
    {"crop_top",    0, 1200, offsetof(cam_config_t, crop_top)},
    {"crop_bottom", 0, 1200, offsetof(cam_config_t, crop_bottom)},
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
                /* Crop: người dùng có thể nhập giá trị lớn hơn cạnh khung
                 * (vd Right=2000 cho 1280x720). Yêu cầu là KẸP về giới hạn
                 * chứ không từ chối cả lệnh; cam_config_sanitize() sẽ kẹp
                 * tiếp theo đúng width-1 / height-1 của resolution. */
                bool is_crop = (s_cfg_fields[i].offset == offsetof(cam_config_t, crop_left) ||
                                s_cfg_fields[i].offset == offsetof(cam_config_t, crop_right) ||
                                s_cfg_fields[i].offset == offsetof(cam_config_t, crop_bottom) ||
                                s_cfg_fields[i].offset == offsetof(cam_config_t, crop_top));
                if (is_crop) {
                    int raw = v;
                    v = (v < s_cfg_fields[i].min) ? s_cfg_fields[i].min : s_cfg_fields[i].max;
                    ESP_LOGW(TAG, "CFG %s=%d clamped to %d", key, raw, v);
                } else {
                    ESP_LOGW(TAG, "CFG value out of range: %s=%d", key, v);
                    return false;
                }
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

/* ctrl_poll() định nghĩa phía dưới; gọi xen giữa các chunk video để kênh
 * điều khiển (STAT/CFG/PING) vẫn được phục vụ khi link chậm (send() 80-90 KB
 * có thể block hàng giây, trước đây làm STAT/PING timeout). */
static int ctrl_poll(int sock);

/* Gửi 1 frame video, chia khối nhỏ + nghỉ ngắn giữa các khối để tránh dồn
 * burst vào hàng đợi WiFi/AP. Frame nhỏ hơn 1 khối thì gửi thẳng. Giữa các
 * khối poll kênh control (nếu đang mở) -> UI không bị đứng khi link yếu. */
static int send_frame_paced(int sock, const void *buf, size_t len, int ctrl_sock)
{
    const uint8_t *p = (const uint8_t *)buf;
    size_t done = 0;
    while (done < len) {
        size_t n = len - done;
        if (n > (size_t)VIDEO_TX_CHUNK_BYTES)
            n = (size_t)VIDEO_TX_CHUNK_BYTES;
        if (send_all(sock, p + done, n) < 0)
            return -1;
        done += n;
        if (done < len) {
            if (ctrl_sock >= 0 && ctrl_poll(ctrl_sock) < 0) {
                /* control đứt -> để vòng gọi lại hoặc bỏ qua; không chặn video */
            }
            esp_rom_delay_us(VIDEO_TX_PAUSE_US);
        }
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
    /* SO_SNDBUF KHONG duoc lwIP ESP-IDF ho tro (tra ENOPROTOOPT) — buffer gui
     * that su la CONFIG_LWIP_TCP_SND_BUF_DEFAULT luc build. */
}

static void ctrl_send_str(int sock, const char *msg)
{
    if (sock >= 0) send_all(sock, msg, strlen(msg));
}

/* Control replies are tiny (50-160 B): keep them off the video path's 10 s
 * blocking socket timeout so a weak link cannot stall video while a STAT/CFG
 * reply is being queued. */
static void ctrl_send_best_effort(int sock, const char *msg)
{
    if (sock < 0) return;
    int flags = fcntl(sock, F_GETFL, 0);
    if (flags >= 0) {
        (void)fcntl(sock, F_SETFL, flags | O_NONBLOCK);
        ssize_t n = send(sock, msg, strlen(msg), 0);
        (void)n;
        (void)fcntl(sock, F_SETFL, flags & ~O_NONBLOCK);
    } else {
        ctrl_send_str(sock, msg);
    }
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
    int8_t txp = wifi_actual_tx_power_qdbm();

    char buf[512];
    snprintf(buf, sizeof(buf),
             "STAT fps=%u.%u frames=%u bad=%u len=%u exp=%d maxexp=%d gain=%d ae=%d send=%ums "
             "fs=%d q=%d gc=%d res=%dx%d cam=%d rssi=%d txp=%d heap=%u min=%u iheap=%u psram=%u stream=%d "
             "crop=%d,%d,%d,%d aec=%d agc=%d bpc=%d wpc=%d lenc=%d raw_gma=%d awb=%d sh=%d hm=%d vf=%d pclk=%d xclk=%d clk2x=%d\n",
             (unsigned)(st.fps_x10 / 10), (unsigned)(st.fps_x10 % 10),
             (unsigned)st.frames, (unsigned)st.invalid, (unsigned)st.last_len,
             st.exposure, st.aec_max, st.gain, st.ae_manual,
             (unsigned)_last_send_ms, cfg.framesize, cfg.quality, cfg.gainceiling,
             st.out_w, st.out_h, camera_is_ready() ? 1 : 0,
             rssi, (int)txp, (unsigned)st.heap_free, (unsigned)st.heap_min,
             (unsigned)st.int_heap_free,
             (unsigned)st.psram_free, camera_stream_active() ? 1 : 0,
             cfg.crop_left, cfg.crop_right, cfg.crop_top, cfg.crop_bottom,
             st.aec, st.agc, st.bpc, st.wpc, st.lenc, st.raw_gma,
             st.awb_simple, st.sharp, st.hmirror, st.vflip, st.pclk_div,
             st.xclk_mhz, st.clk2x);
    ctrl_send_best_effort(sock, buf);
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
            ctrl_send_best_effort(sock, "OK\n");
            ESP_LOGI(TAG, "CFG accepted and queued for the capture task");
            if (restart) {
                ESP_LOGW(TAG, "Restart requested by client");
                vTaskDelay(pdMS_TO_TICKS(200));
                esp_restart();
            }
        } else {
            ctrl_send_best_effort(sock, "ERR invalid\n");
        }
    } else if (strncmp(line, "PING", 4) == 0) {
        ctrl_send_best_effort(sock, "PONG\n");
    } else if (strncmp(line, "STAT", 4) == 0) {
        ctrl_send_stats(sock);
    } else if (strncmp(line, "RESTART", 7) == 0) {
        ctrl_send_best_effort(sock, "OK restart\n");
        ESP_LOGW(TAG, "Restart requested by client");
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    } else if (line[0] != '\0') {
        ctrl_send_best_effort(sock, "ERR unknown\n");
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

    /* SO_SNDBUF không được lwIP ESP-IDF hỗ trợ (xem video_socket_tune). */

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
        safe_close(sock);
        return -1;
    }

    _ctrl_rx_len = 0;
    _ctrl_skip_line = false;
    _ctrl_last_open_us = esp_timer_get_time();
    ctrl_send_best_effort(sock, "CTRL_HELLO\n");
    ESP_LOGI(TAG, "Control channel connected on port %d", CONTROL_PORT_ACCESS);
    return sock;
}

/* ================= CHON MANG WI-FI (thread rieng wifi_net_select_task) =================
 * - Uu tien LT29/pass vcld1876317, fallback P 804 (open).
 * - P 804: scan 1 lan / 30s; thay LT29 -> esp_restart() de ket noi lai LT29.
 * - LT29: sau khi vao, tam thoi khong scan 30s (cooldown); khong client gui frame
 *   >30s thi scan 30s (chi log, khong restart vi da dung LT29).
 * - LT29 mat ket noi >15s -> fallback P 804; P 804 mat >30s -> thu lai LT29.
 * Chi em xem "client active" tai _last_client_tick/_ever_client (cap nhat bang
 * note_client_alive() moi lan frame/ctrl di qua). */
static bool wifi_ap_ssid_is(const wifi_ap_record_t *ap, const char *ssid)
{
    if (ap == NULL || ssid == NULL) return false;
    /* wifi_ap_record_t::ssid la char[32] null-terminated (khong co ssid_len). */
    return strcmp((const char *)ap->ssid, ssid) == 0;
}

static bool wifi_scan_finds_primary(void)
{
    wifi_scan_config_t sc = {
        .ssid = NULL, .bssid = NULL, .channel = 0,
        .show_hidden = true, .scan_type = WIFI_SCAN_TYPE_ACTIVE,
    };
    if (esp_wifi_scan_start(&sc, true) != ESP_OK) return false;

    uint16_t n = 0;
    if (esp_wifi_scan_get_ap_num(&n) != ESP_OK || n == 0) return false;
    wifi_ap_record_t *recs = malloc(sizeof(wifi_ap_record_t) * n);
    if (recs == NULL) return false;

    bool found = false;
    uint16_t got = n;
    if (esp_wifi_scan_get_ap_records(&got, recs) == ESP_OK) {
        for (uint16_t i = 0; i < got; i++) {
            if (wifi_ap_ssid_is(&recs[i], WIFI_SSID_PRIMARY)) { found = true; break; }
        }
    }
    free(recs);
    esp_wifi_scan_stop();
    return found;
}

static bool wifi_current_is_primary(void)
{
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) != ESP_OK) return false;
    return wifi_ap_ssid_is(&ap, WIFI_SSID_PRIMARY);
}

/* Chuyển mảng STA an toàn (LT29 <-> P 804).
 * Vấn đề: khi STA đang "connecting" (driver tự retry mảng cũ), esp_wifi_set_config
 * bị từ chối "sta is connecting, cannot set config". Nên tạm chặn reconnect tự
 * động của event handler, disconnect, rồi set_config + connect lại (thử lại nếu
 * driver chưa sạch). Cuối cùng bật lại reconnect tự động cho mảng đang dùng. */
static void wifi_switch_ap(const char *ssid, const char *pass, wifi_auth_mode_t auth)
{
    wifi_config_t cfg = {0};
    strlcpy((char *)cfg.sta.ssid, ssid, sizeof(cfg.sta.ssid));
    strlcpy((char *)cfg.sta.password, pass, sizeof(cfg.sta.password));
    cfg.sta.threshold.authmode = auth;

    bool switched = false;
    _reconnect_suppress = true;
    esp_wifi_disconnect();

    for (int i = 0; i < 24 && !switched; i++) {   /* tối đa ~6s */
        vTaskDelay(pdMS_TO_TICKS(250));
        if (esp_wifi_set_config(WIFI_IF_STA, &cfg) == ESP_OK) {
            esp_wifi_connect();
            switched = true;
            break;
        }
        if (i % 4 == 3)
            esp_wifi_disconnect();   /* driver còn kẹt connecting -> ngắt lại */
    }

    _reconnect_suppress = false;

    if (switched)
        ESP_LOGI(TAG, "Da chuyen sang mang %s", ssid);
    else {
        ESP_LOGW(TAG, "Khong chuyen sang mang %s duoc, giu mang hien tai", ssid);
        esp_wifi_connect();   /* thử lại mảng hiện tại (LT29) */
    }
}

static bool client_recently_active(void)
{
    if (_client_session_active) return true;
    if (!_ever_client) return false;
    TickType_t dt = xTaskGetTickCount() - _last_client_tick;
    return dt < pdMS_TO_TICKS(WIFI_CLIENT_INACTIVE_MS);
}

/* Tao cac task phu mot lan. Goi khi WiFi da co IP (hoac sau khi link up). */
static volatile bool _aux_tasks_started = false;
void wifi_start_aux_tasks(void)
{
    if (_aux_tasks_started) return;
    _aux_tasks_started = true;
    if (xTaskCreate(wifi_recover_task, "wifi_recover", 3072, NULL, 3, NULL) != pdPASS)
        ESP_LOGE(TAG, "Khong tao duoc task supervisor WiFi");
    if (xTaskCreate(ip_announce_task, "ip_announce", 3072, NULL, 1, NULL) != pdPASS)
        ESP_LOGE(TAG, "Khong tao duoc task quang ba IP");
}

void wifi_net_select_task(void *arg)
{
    (void)arg;

    /* Start WiFi voi LT29 (chuyen sang P 804 neu timeout) - task nay la thread
     * khoi tao WiFi; wifi_init_sta dong bo bang vong cho IP ben duoi. */
    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID_PRIMARY,
            .password = WIFI_PASS_PRIMARY,
            .threshold = { .authmode = WIFI_AUTH_PRIMARY },
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    bool on_primary = true;   // wifi_init_sta cau hinh LT29 dau tien; cap nhat khi link up
    bool was_primary = false;
    uint32_t down_since = 0;
    uint32_t last_scan_ms = 0;
    uint32_t lt29_cooldown_until = 0;
    TickType_t last_tx_enforce = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        TickType_t now = xTaskGetTickCount();

        /* Dam bao RF luon o muc cao nhat: mot so ban IDF/driver tu ha cong
         * suat phat theo dieu kien kenh sau khi connect, va khi dang reconnect
         * thi cong suat co the chua duoc ap lai. Moi 10 s doc lai TX power;
         * chi set + log khi gia tri thuc tut duoi 20 dBm. Chay ca khi link
         * down de qua trinh bat tay lai cung o cong suat max.
         *
         * KHONG goi esp_wifi_set_ps() dinh ky o day: goi lai giua luc dang
         * stream lam driver tam dung/nhac lai TX queue -> send() bi stall hang
         * giay (do live: ~7 s/frame khi lien tuc goi moi 10 s). Power-save
         * da duoc tat 1 lan trong wifi_init_sta() va sau moi lan GOT_IP. */
        if ((now - last_tx_enforce) >= pdMS_TO_TICKS(10000)) {
            last_tx_enforce = now;
            int target = WIFI_MAX_TX_POWER_QDBM;
            int8_t txp = 0;
            if (esp_wifi_get_max_tx_power(&txp) == ESP_OK && txp < target) {
                ESP_LOGW(TAG, "TX power tut xuong %d (<%d) -> dat lai", (int)txp, target);
                esp_wifi_set_max_tx_power((int8_t)target);
            }
        }

        /* Da co IP hop le -> bat cac task phu (supervisor WiFi, quang ba IP). */
        if (_wifi_link_up) wifi_start_aux_tasks();

        if (!_wifi_link_up) {
            if (down_since == 0) down_since = now;
            uint32_t down_ms = pdTICKS_TO_MS(now - down_since);
            if (on_primary && down_ms >= WIFI_PRIMARY_TIMEOUT_MS) {
                /* LT29 het time -> chuyen sang P 804 va GIU P 804 de tiep tuc
                 * (khong tu dong quay ve LT29, tranh oscillation). */
                ESP_LOGW(TAG, "LT29 khong ket noi sau %u s -> P 804 (tiep tuc)",
                         WIFI_PRIMARY_TIMEOUT_MS / 1000);
                wifi_switch_ap(WIFI_SSID_FALLBACK, WIFI_PASS_FALLBACK, WIFI_AUTH_FALLBACK);
                on_primary = false;
                down_since = 0;
                last_scan_ms = now;   // bat dau dem scan P 804 sau 30s
            }
            if (on_primary)
                continue;   // dang thu LT29, cho het time
            /* else: dang P 804 va link down -> nhuong qua vao phan scan duoi
             * de kiem tra LT29 (restart ve LT29) thay vì flip cau hinh. */
        } else {
            down_since = 0;
            on_primary = wifi_current_is_primary();
            /* Dang co IP: neu vua doi mang/subnet thi IP PC cu khong con
             * dung -> ep discovery ngay (xem invalidate_stale_server_ip). */
            invalidate_stale_server_ip();

            if (on_primary && !was_primary) {
                /* Vao LT29 moi lan: cooldown 30s (tam thoi khong scan) + reset scan timer */
                lt29_cooldown_until = now + pdMS_TO_TICKS(WIFI_LT29_COOLDOWN_MS);
                last_scan_ms = now;
                ESP_LOGI(TAG, "Da ket noi mang LT29 (cooldown %u s scan)",
                         WIFI_LT29_COOLDOWN_MS / 1000);
            }
            was_primary = on_primary;
        }

        bool do_scan = false;
        if (on_primary) {
            /* LT29: chi scan khi khong client gui frame va da qua cooldown (khong restart). */
            if (!client_recently_active() && (int32_t)(now - lt29_cooldown_until) >= 0)
                do_scan = true;
        } else {
            /* P 804: scan 1 lan / 30s KE CA KHI dang stream. Scan blocking
             * ~1-3 s (roi vai frame dinh ky) nhung can thiet de phat hien
             * LT29 vua bat -> uu tien mang manh de FPS cao. Truoc day gate
             * client_recently_active() khien ESP32 ket sat P 804 yeu mai mai
             * khi PC dang xem. Neu LT29 thay roi tat thi
             * WIFI_PRIMARY_TIMEOUT_MS tu fallback ve P 804. */
            if ((int32_t)(now - last_scan_ms) >= pdMS_TO_TICKS(WIFI_SCAN_INTERVAL_MS))
                do_scan = true;
        }

        if (do_scan) {
            last_scan_ms = now;
            if (wifi_scan_finds_primary()) {
                if (on_primary) {
                    ESP_LOGW(TAG, "LT29 da dung; khong restart (tranh loop)");
                } else {
                    /* Chuyen mang truc tiep, KHONG esp_restart(): reboot mat
                     * ~5 s boot + ~4.5 s camera init lai. wifi_switch_ap dung
                     * lai duong fallback da chung minh on dinh; neu LT29 vua
                     * quet thay da tat thi WIFI_PRIMARY_TIMEOUT_MS se tu quay
                     * ve P 804 ma khong can reboot. */
                    ESP_LOGW(TAG, "Quet thay LT29 (dang P 804) -> chuyen mang ve LT29");
                    wifi_switch_ap(WIFI_SSID_PRIMARY, WIFI_PASS_PRIMARY,
                                   WIFI_AUTH_PRIMARY);
                    down_since = 0;
                    last_scan_ms = now;   // khong scan lai trong 30 s
                }
            }
        }
    }
}

/* IP PC da luu trong NVS/_last_server_ip thuoc ve subnet cua mang Cu. Khi
 * ESP32 doi sang AP khac (vd LT291 192.168.137.x -> P 804 192.168.1.x) thi
 * IP do khong con toi duoc: connect() chi fail sau hang chuc giay SYN retry.
 * Phat hien ngay khi co IP: STA va server IP khac subnet (theo netmask) ->
 * huy IP cu va bat _force_discovery de vong video di thang ra UDP discovery. */
static void invalidate_stale_server_ip(void)
{
    if (!_have_last_server_ip || _last_server_ip.addr == 0)
        return;
    esp_netif_ip_info_t ip;
    if (esp_netif_get_ip_info(sta_netif_global, &ip) != ESP_OK || ip.ip.addr == 0)
        return;
    uint32_t mask = ip.netmask.addr ? ip.netmask.addr : 0xFFFFFF00u;
    if (((ip.ip.addr ^ _last_server_ip.addr) & mask) != 0) {
        ESP_LOGW(TAG, "STA %s khac mang voi server IP da luu " IPSTR
                 " -> huy IP cu, discovery lai",
                 ip4addr_ntoa((const ip4_addr_t *)&ip.ip), IP2STR(&_last_server_ip));
        _last_server_ip.addr = 0;
        _have_last_server_ip = false;
        _force_discovery = true;
    }
}

void video_stream_task(void *pvParameters)
{
    (void)pvParameters;

    struct sockaddr_in dest_addr;
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(SERVER_PORT_ACCESS);

    /* Thử IP PC đã lưu trong NVS trước (nhanh, không phụ thuộc broadcast). */
    if (!_have_last_server_ip) {
        ip4_addr_t saved;
        if (server_ip_load(&saved)) {
            _last_server_ip = saved;
            _have_last_server_ip = true;
            ESP_LOGI(TAG, "Server IP luu trong NVS: " IPSTR, IP2STR(&_last_server_ip));
        }
    }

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
                /* Nhiều lần không thấy PC dù link WiFi "up" -> nghi driver/AP
                 * kẹt (cùng mạng nhưng không thông) -> ép WiFi nối lại. */
                if (_discover_fail_count >= 5)
                    wifi_force_reconnect("discovery that bai nhieu lan");
                vTaskDelay(pdMS_TO_TICKS(delay));
                continue;
            }
            _discover_fail_count = 0;
            _force_discovery = false;
            dest_addr.sin_addr.s_addr = target_ip.addr;
            _last_server_ip = target_ip;
            _have_last_server_ip = true;
            server_ip_save(&target_ip);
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
            if (connect_fails >= MAX_CONNECT_FAILS || _force_discovery) {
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

            /* connect() blocking cua lwIP cho het chuoi SYN retry (~15-30 s)
             * khi IP chet (PC doi mang/IP/subnet) -> connect_fails tang qua
             * cham, khong bao gio toi nguong discovery lai. Non-blocking +
             * select 4 s (cung pattern control channel): fail nhanh, sau
             * MAX_CONNECT_FAILS vong ngoai quay ra UDP discovery. */
            int cflags = fcntl(sock, F_GETFL, 0);
            fcntl(sock, F_SETFL, cflags | O_NONBLOCK);
            int crc = connect(sock, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
            if (crc < 0 && errno == EINPROGRESS) {
                fd_set wfds;
                FD_ZERO(&wfds);
                FD_SET(sock, &wfds);
                struct timeval ctv = { .tv_sec = 4, .tv_usec = 0 };
                if (select(sock + 1, NULL, &wfds, NULL, &ctv) > 0) {
                    int so_err = 0;
                    socklen_t sl = sizeof(so_err);
                    getsockopt(sock, SOL_SOCKET, SO_ERROR, &so_err, &sl);
                    crc = (so_err == 0) ? 0 : -1;
                    if (crc != 0) errno = so_err ? so_err : ECONNREFUSED;
                } else {
                    crc = -1;
                    errno = ETIMEDOUT;
                }
            }
            fcntl(sock, F_SETFL, cflags);   // trả socket về blocking cho auth/stream
            if (crc != 0) {
                ESP_LOGE(TAG, "Connection failed to " IPSTR ":%d errno=%d. Retrying in 1s...",
                         IP2STR((ip4_addr_t *)&dest_addr.sin_addr), SERVER_PORT_ACCESS, errno);
                safe_close(sock);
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
                safe_close(sock);
                connect_fails++;
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }

            if (strstr(rx_buffer, AUTH_PASSWORD) == NULL)
            {
                ESP_LOGE(TAG, "Authentication DENIED by host server. Server response: %s", rx_buffer);
                safe_close(sock);
                connect_fails++;
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }
            else
            {
                // Mật khẩu đúng -> Phản hồi tín hiệu xanh cho Python chuyển trạng thái
                send_all(sock, "AUTH_OK\n", 8);
                video_socket_tune(sock);   // TCP_NODELAY/timeout cho link yếu
                ESP_LOGI(TAG, "Authentication SUCCESSFUL!");
                connect_fails = 0;
                note_client_alive();   // đã có client -> bật cơ chế restart 5 phút
                _client_session_active = true;
                /* Lưu IP PC vừa xác thực để lần sau không cần discovery. */
                if (!_have_last_server_ip ||
                    _last_server_ip.addr != dest_addr.sin_addr.s_addr) {
                    _last_server_ip.addr = dest_addr.sin_addr.s_addr;
                    _have_last_server_ip = true;
                    server_ip_save(&_last_server_ip);
                }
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
                        ctrl_sock = safe_close(ctrl_sock);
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
                            ctrl_send_best_effort(ctrl_sock,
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

                /* total = 4(len) + 4(seq) + len(JPEG); trong đó len = 4+JPEG */
                uint32_t image_len = (uint32_t)(fref.total - FRAME_HDR_BYTES);
                TickType_t send_t0 = xTaskGetTickCount();
                err = send_frame_paced(sock, fref.data, fref.total, ctrl_sock);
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
            _client_session_active = false;
            camera_set_stream_active(false);

            if (ctrl_sock >= 0) {
                ctrl_sock = safe_close(ctrl_sock);
                _ctrl_rx_len = 0;
                _ctrl_skip_line = false;
            }
            safe_close(sock);
            vTaskDelay(pdMS_TO_TICKS(1000));
            break;   // thoát vòng connect -> vòng ngoài thử IP gần nhất, hết lần thì discovery
        }
    }
}