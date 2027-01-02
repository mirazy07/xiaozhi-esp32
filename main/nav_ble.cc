#include "nav_ble.h"

#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_attr.h"
#include "nvs_flash.h"
#include "esp_bt.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_hs_mbuf.h"
#include "host/ble_hs_adv.h"
#include "host/ble_att.h"
#include "host/ble_uuid.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "esp_wifi.h"
#include "esp_mac.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "nvs.h"
#include "mqtt_client.h"
#include "cJSON.h"

extern "C" {
int g_nav_ble_init_rc = -999;
int g_nav_ble_adv_rc = -999;
int g_nav_ble_sync_cnt = 0;
int g_nav_ble_int_free = 0;
int g_nav_ble_int_blk = 0;
}

static const char* TAG = "nav_ble";

#define BLE_DEV_NAME     "Nav35B"
#define MAX_MSG_LEN      45056
#define REASM_TIMEOUT_MS 3000

// UUID 字节序为小端（BLE 线上格式），与字符串 7e57b000-b50c-4b6a-9c57-40a54e8e1000 对应
static const ble_uuid128_t s_svc_uuid = BLE_UUID128_INIT(
    0x00, 0x10, 0x8e, 0x4e, 0xa5, 0x40, 0x57, 0x9c, 0x6a, 0x4b, 0x0c, 0xb5, 0x00, 0xb0, 0x57, 0x7e);
static const ble_uuid128_t s_rx_uuid = BLE_UUID128_INIT(
    0x01, 0x10, 0x8e, 0x4e, 0xa5, 0x40, 0x57, 0x9c, 0x6a, 0x4b, 0x0c, 0xb5, 0x01, 0xb0, 0x57, 0x7e);
static const ble_uuid128_t s_tx_uuid = BLE_UUID128_INIT(
    0x02, 0x10, 0x8e, 0x4e, 0xa5, 0x40, 0x57, 0x9c, 0x6a, 0x4b, 0x0c, 0xb5, 0x02, 0xb0, 0x57, 0x7e);

static volatile uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static volatile uint16_t s_mtu = 23;
static volatile bool s_tx_subscribed = false;
static volatile uint16_t s_session_id = 0;
static uint16_t s_tx_val_handle = 0;
static uint16_t s_tx_seq = 1;

static uint8_t* s_rx_msg = nullptr;      // PSRAM 45KB 重组缓冲（兼容 128x128 RGB565 封面）
static NavBleRoad* s_ble_roads = nullptr; // PSRAM 64 条道路临时解码缓冲
static int16_t s_route_xy[240];          // 120 点 x (dx,dy)，仅 BLE host task 写

static bool s_rx_active = false;
static uint8_t s_rx_type = 0;
static uint16_t s_rx_seq = 0;
static uint16_t s_rx_len = 0;
static uint16_t s_rx_used = 0;
static uint32_t s_rx_last_ms = 0;

static volatile uint32_t s_last_evt_tx_ms = 0; // v41.65 非心跳主动发包时间戳（决定心跳 1s 还是 4s）
static volatile bool s_app_active = true;  // v41.65 手机 APP 是否前台/活跃（BLE 0x28 通知，默认活跃保持兼容）
static volatile uint32_t s_crc_err = 0;
static volatile uint32_t s_msg_ok = 0;
static volatile uint32_t s_last_rx_ms = 0;

static uint32_t now_ms_ble() {
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static uint16_t rd_u16(const uint8_t* p) {
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}
static void wr_u16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
}

static uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000) crc = (uint16_t)((crc << 1) ^ 0x1021);
            else crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void reset_reasm() {
    s_rx_active = false;
    s_rx_used = 0;
    s_rx_len = 0;
    s_rx_seq = 0;
}

// 串行化本模块多任务对 NimBLE mbuf/notify 的并发调用（FreeRTOS 静态递归锁）
static StaticSemaphore_t s_ble_tx_mtx_buf;
static SemaphoreHandle_t s_ble_tx_mtx = nullptr;

// 单帧 Notify 发送（仅用于握手回执/心跳等小载荷）
static void ble_send_small(uint8_t type, const uint8_t* payload, uint16_t plen) {
    if (s_ble_tx_mtx == nullptr) s_ble_tx_mtx = xSemaphoreCreateRecursiveMutexStatic(&s_ble_tx_mtx_buf);
    xSemaphoreTakeRecursive(s_ble_tx_mtx, portMAX_DELAY);
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || !s_tx_subscribed || plen > 64) {
        xSemaphoreGiveRecursive(s_ble_tx_mtx);
        return;
    }
    if (type != 0x02) s_last_evt_tx_ms = now_ms_ble();
    uint8_t frame[12 + 64 + 2];
    int max_frame = (int)s_mtu - 3;
    if (max_frame > 512) max_frame = 512;
    if (max_frame < 20 || plen + 12 > (uint16_t)max_frame) {
        xSemaphoreGiveRecursive(s_ble_tx_mtx);
        return;
    }

    uint16_t seq = s_tx_seq++;
    if (s_tx_seq == 0) s_tx_seq = 1;
    frame[0] = 0xB7;
    frame[1] = 1;
    frame[2] = type;
    frame[3] = 0x03; // START | END
    wr_u16(frame + 4, seq);
    wr_u16(frame + 6, 0);
    wr_u16(frame + 8, plen);
    if (plen) memcpy(frame + 10, payload, plen);
    uint16_t crc = crc16_ccitt(frame, 10 + plen);
    wr_u16(frame + 10 + plen, crc);

    struct os_mbuf* om = ble_hs_mbuf_from_flat(frame, (uint16_t)(12 + plen));
    if (!om) {
        xSemaphoreGiveRecursive(s_ble_tx_mtx);
        return;
    }
    int rc = ble_gatts_notify_custom(s_conn_handle, s_tx_val_handle, om);
    xSemaphoreGiveRecursive(s_ble_tx_mtx);
    if (rc != 0) ESP_LOGD(TAG, "notify rc=%d", rc);
}

extern "C" void nav_panel_ble_diag_query(void);
extern "C" void nav_panel_ble_mem_query(void);
extern "C" void nav_panel_ble_trace_query(void);
extern "C" void nav_panel_ble_radio_cmd(const uint8_t* p, int len);
extern "C" void nav_panel_ble_ai_query(void);
static void dispatch_msg(uint8_t type, const uint8_t* p, uint16_t len) {
    s_msg_ok = s_msg_ok + 1;
    s_last_rx_ms = now_ms_ble();

    if (type == 0x01) {
        // 握手：手机发来 [rev, state, sess_lo, sess_hi]
        uint16_t sess = (len >= 4) ? rd_u16(p + 2) : 0x1234;
        s_session_id = sess;
        uint8_t ack[4] = {1, 2, (uint8_t)(sess & 0xff), (uint8_t)((sess >> 8) & 0xff)};
        ESP_LOGI(TAG, "BLE handshake session=0x%04x mtu=%d", sess, (int)s_mtu);
        ble_send_small(0x01, ack, 4);
        return;
    }
    if (type == 0x02) return; // 心跳帧已刷新 last_rx
    if (type == 0x1D) { nav_panel_ble_diag_query(); return; }
    if (type == 0x1E) { nav_panel_ble_mem_query(); return; }
    if (type == 0x1F) { nav_panel_ble_trace_query(); return; }
    if (type == 0x26) { nav_panel_ble_radio_cmd(p, (int)len); return; } // v41.63 收音机 BLE 控制
    if (type == 0x28) { // v41.65 手机 APP 活跃状态：[active]，空闲时板端心跳降到 4 秒省电
        if (len >= 1) s_app_active = (p[0] != 0);
        return;
    }

    if (type == 0x10) {
        // Snapshot: 固定 16B 头 + road_len 字节 UTF-8
        if (len < 16) return;
        uint8_t turn_code = p[1];
        uint8_t flags = p[2];
        const char* turn = "straight";
        if (turn_code == 1) turn = "left";
        else if (turn_code == 2) turn = "right";
        else if (turn_code == 3) turn = "uturn";
        else if (turn_code == 4) turn = "arrive";
        else if (turn_code == 5) turn = "slight_left";
        else if (turn_code == 6) turn = "slight_right";
        else if (turn_code == 7) turn = "hard_left";
        else if (turn_code == 8) turn = "hard_right";
        else if (turn_code == 9) turn = "uturn_right";
        else if (turn_code == 10) turn = "roundabout";
        else if (turn_code == 11) turn = "merge_left";
        else if (turn_code == 12) turn = "merge_right";
        else if (turn_code == 13) turn = "waypoint";
        else if (turn_code == 14) turn = "tollgate";
        else if (turn_code == 15) turn = "sapa";
        else if (turn_code == 16) turn = "tunnel";

        int dist = rd_u16(p + 3);
        int speed = rd_u16(p + 5);
        int alt = (int)(int16_t)rd_u16(p + 7);
        int temp = (int)(int16_t)rd_u16(p + 9);
        bool has_temp = (flags & 0x01) != 0;
        bool stop = (flags & 0x02) != 0;
        float hdg = (float)rd_u16(p + 11) / 100.0f;
        float mpp = (float)rd_u16(p + 13) / 100.0f;

        uint8_t rlen = p[15];
        uint32_t rem_m = 0, rem_s = 0;
        uint8_t progress = 0, eta_h = 255, eta_m = 0;
        int hdr = 16;
        if (p[0] >= 2 && len >= 27) {
            rem_m = (uint32_t)p[16] | ((uint32_t)p[17] << 8) |
                    ((uint32_t)p[18] << 16) | ((uint32_t)p[19] << 24);
            rem_s = (uint32_t)p[20] | ((uint32_t)p[21] << 8) |
                    ((uint32_t)p[22] << 16) | ((uint32_t)p[23] << 24);
            progress = p[24]; eta_h = p[25]; eta_m = p[26];
            hdr = 27;
        }
        if (rlen > 63) rlen = 63;
        if ((uint16_t)(hdr + rlen) > len) rlen = (uint8_t)(len > hdr ? len - hdr : 0);
        char road[64];
        if (rlen) memcpy(road, p + hdr, rlen);
        road[rlen] = '\0';

        if (stop) nav_music_close_auto();
        nav_panel_ble_snapshot_ex(turn, dist, speed, alt, temp, has_temp, hdg, mpp, road, stop,
                                  rem_m, rem_s, progress, eta_h, eta_m);
        return;
    }

    if (type == 0x11) {
        // RouteGeometry: [rev, count, mpp_x100 u16, hdg_cdeg u16] + count 组 (i16 dx, i16 dy)
        if (len < 6) return;
        int count = p[1];
        if (count > 120) count = 120;
        if (6 + count * 4 > len) {
            ESP_LOGW(TAG, "route len mismatch len=%d count=%d", len, count);
            return;
        }
        for (int i = 0; i < count; i++) {
            s_route_xy[i * 2] = (int16_t)rd_u16(p + 6 + i * 4);
            s_route_xy[i * 2 + 1] = (int16_t)rd_u16(p + 8 + i * 4);
        }
        float mpp = (float)rd_u16(p + 2) / 100.0f;
        float hdg = (float)rd_u16(p + 4) / 100.0f;
        nav_panel_ble_route(s_route_xy, count, hdg, mpp);
        return;
    }

    if (type == 0x14) {
        // MapScene: [rev, road_cnt] + 每条 [cls u8, n u8, n 组 (i16 dx, i16 dy)]
        if (len < 2 || !s_ble_roads) return;
        int rcnt = p[1];
        if (rcnt > 64) rcnt = 64;
        int pos = 2;
        int valid = 0;
        for (int r = 0; r < rcnt; r++) {
            if (pos + 2 > len) { valid = -1; break; }
            uint8_t cls = p[pos];
            uint8_t n = p[pos + 1];
            pos += 2;
            if (cls < 1 || cls > 4 || n < 2 || n > 56 || pos + n * 4 > len) {
                valid = -1; break;
            }
            s_ble_roads[valid].cls = cls;
            s_ble_roads[valid].n = n;
            for (int j = 0; j < n; j++) {
                s_ble_roads[valid].dx[j] = (int16_t)rd_u16(p + pos + j * 4);
                s_ble_roads[valid].dy[j] = (int16_t)rd_u16(p + pos + j * 4 + 2);
            }
            pos += n * 4;
            valid++;
        }
        if (valid < 0) {
            ESP_LOGW(TAG, "MapScene malformed dropped");
            return;
        }
        // 使用当前缓存航向/mpp（由 nav_panel 内部读取 g_map 现有值），这里传 0 表示沿用
        nav_panel_ble_roads(s_ble_roads, valid, 0.0f, 0.0f);
        return;
    }

    if (type == 0x15) {
        nav_ble_handle_music_payload(p, len);
        return;
    }
    if (type == 0x16) {
        // 设置面板远程开关：[cmd] 0=关闭 1=打开 2=切换
        if (len < 1) return;
        if (p[0] == 1) nav_settings_set(true);
        else if (p[0] == 0) nav_settings_set(false);
        else nav_settings_toggle();
        return;
    }
    if (type == 0x17) {
        // 水系/绿地/建筑/街区多边形场景（由 nav_panel 内部加锁写入 PSRAM MapScene）
        if (len >= 1) nav_panel_ble_areas(p, (int)len);
        return;
    }
    if (type == 0x18) {
        // 完整天气固定 322B 帧
        if (len >= 322) nav_panel_ble_weather(p, (int)len);
        return;
    }
    if (type == 0x19) {
        // UI 远程指令：0关天气 1开天气 2切天气子页 4开仪表圆环页 5关仪表页
        // v41.67：6=手机显式唤醒导航页（第一优先级，无条件解除回桌面锁存；回桌面后不自主弹回）
        if (len >= 1) nav_panel_ble_ui_cmd(p[0]);
        return;
    }
    if (type == 0x1A) {
        // 媒体进度与手机音量：[pos_ms u32, dur_ms u32, vol_pct u8]
        if (len >= 9) {
            uint32_t pos = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
            uint32_t dur = (uint32_t)p[4] | ((uint32_t)p[5] << 8) | ((uint32_t)p[6] << 16) | ((uint32_t)p[7] << 24);
            nav_panel_ble_media_state(pos, dur, (int)p[8]);
        }
        return;
    }
    if (type == 0x1B) {
        // 副屏显示配置：[theme, bri, flags(bit0北朝上 bit1清爽), trail(0变灰1擦除), area_mask]
        if (len >= 5) nav_panel_ble_cfg(p);
        return;
    }
    if (type == 0x21) {
        // 选路线候选包：[ver,count,sel,mode] + count * 18B（最多 3 条）
        nav_panel_ble_route_opts(p, (int)len);
        return;
    }
    if (type == 0x22) {
        // 来电横幅（空串清除）
        nav_panel_set_call_banner((const char*)p, (int)len);
        return;
    }
    if (type == 0x23) {
        // 选路线具体目的地候选列表
        nav_panel_ble_poi_list(p, (int)len);
        return;
    }
    if (type == 0x24) {
        // 选路线页状态文本（BLE 直达回执）
        nav_panel_ble_rp_status(p, (int)len);
        return;
    }
    if (type == 0x25) {
        // 车道级引导（count + lane codes，0 count 清空）
        nav_panel_ble_lanes(p, (int)len);
        return;
    }
}

// 副屏 → 手机 分片 Notify（支持任意 MTU，保持同一 seq 与递增 off）
static void ble_send_chunked(uint8_t type, const uint8_t* payload, uint16_t plen) {
    if (!payload || plen == 0) return;
    if (s_ble_tx_mtx == nullptr) s_ble_tx_mtx = xSemaphoreCreateRecursiveMutexStatic(&s_ble_tx_mtx_buf);
    xSemaphoreTakeRecursive(s_ble_tx_mtx, portMAX_DELAY);
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || !s_tx_subscribed) {
        xSemaphoreGiveRecursive(s_ble_tx_mtx);
        return;
    }
    s_last_evt_tx_ms = now_ms_ble();
    int max_frame = (int)s_mtu - 3;
    if (max_frame > 512) max_frame = 512;
    if (max_frame < 20) max_frame = 20;
    int chunk = max_frame - 12;
    uint16_t seq = s_tx_seq++;
    if (s_tx_seq == 0) s_tx_seq = 1;
    uint16_t off = 0;
    while (off < plen) {
        uint16_t n = (uint16_t)((plen - off) > (uint16_t)chunk ? (uint16_t)chunk : (plen - off));
        uint8_t frame[12 + 512];
        uint16_t flen = (uint16_t)(12 + n);
        frame[0] = 0xB7; frame[1] = 1; frame[2] = type;
        frame[3] = (uint8_t)(((off == 0) ? 1 : 0) | ((off + n == plen) ? 2 : 0));
        wr_u16(frame + 4, seq);
        wr_u16(frame + 6, off);
        wr_u16(frame + 8, plen);
        memcpy(frame + 10, payload + off, n);
        wr_u16(frame + 10 + n, crc16_ccitt(frame, 10 + n));
        struct os_mbuf* om = ble_hs_mbuf_from_flat(frame, flen);
        if (om) {
            int rc = ble_gatts_notify_custom(s_conn_handle, s_tx_val_handle, om);
            if (rc != 0) ESP_LOGD(TAG, "notify chunk rc=%d", rc);
        }
        off = (uint16_t)(off + n);
        if (off < plen) {
            xSemaphoreGiveRecursive(s_ble_tx_mtx);
            vTaskDelay(pdMS_TO_TICKS(12));
            xSemaphoreTakeRecursive(s_ble_tx_mtx, portMAX_DELAY);
            if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || !s_tx_subscribed) break;
        }
    }
    xSemaphoreGiveRecursive(s_ble_tx_mtx);
}

void nav_ble_send_panel_req(const char* utf8) {
    if (!utf8) return;
    size_t n = strlen(utf8);
    if (n > 180) n = 180;
    ble_send_chunked(0x20, (const uint8_t*)utf8, (uint16_t)n);
}

void nav_ble_send_music_cmd(uint8_t cmd) {
    ble_send_small(0x15, &cmd, 1);
}

void nav_ble_send_diag_payload(const uint8_t* p, uint16_t len) {
    ble_send_small(0x1D, p, len);
}

void nav_ble_send_mem_payload(const uint8_t* p, uint16_t len) {
    ble_send_small(0x1E, p, len);
}

void nav_ble_send_trace_payload(const uint8_t* p, uint16_t len) {
    ble_send_small(0x1F, p, len);
}

// v41.65 省电事件通道：AI 待确认/完成时主动 Notify 手机（0x27），手机收到才去拉 /aistate，替代 2 秒常驻轮询
void nav_ble_send_ai_alert(uint8_t state, uint32_t seq, uint8_t pct) {
    uint8_t b[6];
    b[0] = state;
    b[1] = pct;
    b[2] = (uint8_t)(seq & 0xff);
    b[3] = (uint8_t)((seq >> 8) & 0xff);
    b[4] = (uint8_t)((seq >> 16) & 0xff);
    b[5] = (uint8_t)((seq >> 24) & 0xff);
    ble_send_small(0x27, b, 6);
}

void nav_ble_handle_music_payload(const uint8_t* p, int len) {
    // 音乐信息：[ver, flags, title_len u16, artist_len u16, lyric_len u16] + 文本 + 可选 144x144 RGB565 封面
    // BLE 0x15 与 WiFi POST /music 共用同一解析入口
    if (!p || len < 8) return;
    uint8_t flags = p[1];
    int tl = rd_u16(p + 2), al = rd_u16(p + 4), ll = rd_u16(p + 6);
    if (tl > 120 || al > 60 || ll > 120) return;
    int pos = 8;
    if (pos + tl + al + ll > len) return;
    char title[121], artist[61], lyric[121];
    memcpy(title, p + pos, tl); title[tl] = '\0'; pos += tl;
    memcpy(artist, p + pos, al); artist[al] = '\0'; pos += al;
    memcpy(lyric, p + pos, ll); lyric[ll] = '\0'; pos += ll;
    static EXT_RAM_BSS_ATTR uint16_t cover[144 * 144];
    const uint16_t* cov = nullptr;
    if ((flags & 0x02) && pos + 144 * 144 * 2 <= len) {
        for (int i = 0; i < 144 * 144; i++) cover[i] = rd_u16(p + pos + i * 2);
        cov = cover;
    }
    nav_panel_ble_music(title, artist, lyric, (flags & 0x01) != 0, cov);
}

void nav_ble_send_music_cmd_arg(uint8_t cmd, uint8_t arg) {
    uint8_t b[2] = {cmd, arg};
    ble_send_small(0x15, b, 2);
}

static void feed_frame(const uint8_t* data, size_t len) {
    if (len < 12 || data[0] != 0xB7 || data[1] != 1) return;
    uint16_t crc_rx = rd_u16(data + len - 2);
    if (crc16_ccitt(data, len - 2) != crc_rx) {
        s_crc_err = s_crc_err + 1;
        ESP_LOGW(TAG, "CRC mismatch dropped len=%d total_crc_err=%u", (int)len, (unsigned)s_crc_err);
        return;
    }
    uint8_t type = data[2], flags = data[3];
    uint16_t seq = rd_u16(data + 4), off = rd_u16(data + 6), total = rd_u16(data + 8);
    size_t n = len - 12;
    uint32_t now = now_ms_ble();
    s_last_rx_ms = now;

    if (s_rx_active && (now - s_rx_last_ms) > REASM_TIMEOUT_MS) reset_reasm();
    s_rx_last_ms = now;

    if (flags & 0x01) {
        reset_reasm();
        if (total > MAX_MSG_LEN || total < n) return;
        s_rx_len = total;
        s_rx_type = type;
        s_rx_seq = seq;
        s_rx_used = 0;
        s_rx_active = true;
    }
    if (!s_rx_active || !s_rx_msg) return;
    if (type != s_rx_type || seq != s_rx_seq || off != s_rx_used || (int)(off + n) > (int)s_rx_len) {
        reset_reasm();
        return;
    }
    memcpy(s_rx_msg + off, data + 10, n);
    s_rx_used = (uint16_t)(s_rx_used + n);
    if (((flags & 0x02) && s_rx_used == s_rx_len) || s_rx_used == s_rx_len) {
        uint16_t msg_len = s_rx_len;
        uint8_t msg_type = s_rx_type;
        uint8_t* msg_buf = s_rx_msg;
        // 先清理重组状态再分发（分发内部不调用 feed，安全）
        s_rx_active = false;
        s_rx_used = 0;
        s_rx_len = 0;
        dispatch_msg(msg_type, msg_buf, msg_len);
    }
}

static int gatt_rx_cb(uint16_t conn_handle, uint16_t attr_handle,
                      struct ble_gatt_access_ctxt* ctxt, void* arg) {
    (void)conn_handle; (void)attr_handle; (void)arg;
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return 0;
    uint8_t data[520];
    uint16_t out_len = 0;
    int rc = ble_hs_mbuf_to_flat(ctxt->om, data, sizeof(data), &out_len);
    if (rc != 0) return 0;
    feed_frame(data, out_len);
    return 0;
}

static int gatt_tx_cb(uint16_t conn_handle, uint16_t attr_handle,
                      struct ble_gatt_access_ctxt* ctxt, void* arg) {
    (void)conn_handle; (void)attr_handle; (void)arg; (void)ctxt;
    return 0;
}

static const struct ble_gatt_chr_def s_chr_defs[] = {
    {
        .uuid = &s_rx_uuid.u,
        .access_cb = gatt_rx_cb,
        .arg = nullptr,
        .descriptors = nullptr,
        .flags = (ble_gatt_chr_flags)(BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP),
        .min_key_size = 0,
        .val_handle = nullptr,
    },
    {
        .uuid = &s_tx_uuid.u,
        .access_cb = gatt_tx_cb,
        .arg = nullptr,
        .descriptors = nullptr,
        .flags = (ble_gatt_chr_flags)BLE_GATT_CHR_F_NOTIFY,
        .min_key_size = 0,
        .val_handle = &s_tx_val_handle,
    },
    {}
};

static struct ble_gatt_svc_def s_gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_svc_uuid.u,
        .includes = nullptr,
        .characteristics = s_chr_defs,
    },
    {}
};

static int start_advertising(void);

static int gap_event_cb(struct ble_gap_event* event, void* arg) {
    (void)arg;
    switch (event->type) {
        case BLE_GAP_EVENT_CONNECT:
            if (event->connect.status == 0) {
                s_conn_handle = event->connect.conn_handle;
                ESP_LOGI(TAG, "BLE connected handle=%d", (int)s_conn_handle);
                // 主动更新连接参数，保证导航小包低延迟
                struct ble_gap_upd_params params;
                memset(&params, 0, sizeof(params));
                params.itvl_min = 12; // 15ms
                params.itvl_max = 24; // 30ms
                params.latency = 0;
                params.supervision_timeout = 400; // 4s
                ble_gap_update_params(s_conn_handle, &params);
            } else {
                start_advertising();
            }
            break;
        case BLE_GAP_EVENT_DISCONNECT:
            ESP_LOGI(TAG, "BLE disconnected reason=%d", event->disconnect.reason);
            s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
            s_tx_subscribed = false;
            s_session_id = 0;
            reset_reasm();
            nav_music_close_auto();
            start_advertising();
            break;
        case BLE_GAP_EVENT_ADV_COMPLETE:
            start_advertising();
            break;
        case BLE_GAP_EVENT_MTU:
            s_mtu = event->mtu.value;
            ESP_LOGI(TAG, "BLE MTU updated = %d", (int)s_mtu);
            break;
        case BLE_GAP_EVENT_SUBSCRIBE:
            if (event->subscribe.attr_handle == s_tx_val_handle) {
                s_tx_subscribed = event->subscribe.cur_notify != 0;
                ESP_LOGI(TAG, "TX notify subscribed=%d", (int)s_tx_subscribed);
                if (s_tx_subscribed) {
                    uint8_t hb[3] = {1, (uint8_t)(s_conn_handle != BLE_HS_CONN_HANDLE_NONE), 2};
                    ble_send_small(0x02, hb, 3);
                    nav_panel_ble_ai_query(); // v41.65 订阅/重连时补发未处理的 AI 待确认/完成事件，防断线漏推
                    nav_ble_send_mqtt_cfg(); // v41.71 订阅/重连时下发 MQTT 话题配置（远程对话通道）
                }
            }
            break;
        default:
            break;
    }
    return 0;
}

static int start_advertising(void) {
    if (s_conn_handle != BLE_HS_CONN_HANDLE_NONE) return 0;
    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof(fields));
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = (ble_uuid128_t*)&s_svc_uuid;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;
    fields.name = (uint8_t*)BLE_DEV_NAME;
    fields.name_len = strlen(BLE_DEV_NAME);
    fields.name_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    g_nav_ble_adv_rc = rc;
    if (rc != 0) {
        // 兜底：广播包只放服务 UUID，设备名放到扫描应答包，确保 31 字节限制内总能广播
        struct ble_hs_adv_fields af;
        memset(&af, 0, sizeof(af));
        af.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
        af.uuids128 = (ble_uuid128_t*)&s_svc_uuid;
        af.num_uuids128 = 1;
        af.uuids128_is_complete = 1;
        int rc2 = ble_gap_adv_set_fields(&af);
        struct ble_hs_adv_fields rf;
        memset(&rf, 0, sizeof(rf));
        rf.name = (uint8_t*)BLE_DEV_NAME;
        rf.name_len = strlen(BLE_DEV_NAME);
        rf.name_is_complete = 1;
        int rc3 = ble_gap_adv_rsp_set_fields(&rf);
        g_nav_ble_adv_rc = (rc2 << 16) | (rc3 & 0xFFFF);
        if (rc2 != 0) return rc2;
    }
    struct ble_gap_adv_params adv_params;
    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    adv_params.itvl_min = BLE_GAP_ADV_ITVL_MS(200);
    adv_params.itvl_max = BLE_GAP_ADV_ITVL_MS(300);

    rc = ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, nullptr, BLE_HS_FOREVER, &adv_params,
                          gap_event_cb, nullptr);
    g_nav_ble_adv_rc = rc;
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "adv_start failed rc=%d", rc);
        return rc;
    }
    ESP_LOGI(TAG, "advertising as %s", BLE_DEV_NAME);
    return 0;
}

static void on_reset(int reason) {
    
    ESP_LOGW(TAG, "BLE host reset reason=%d", reason);
}

static void on_sync(void) {
    g_nav_ble_sync_cnt++;
    ble_svc_gap_device_name_set(BLE_DEV_NAME);
    ble_att_set_preferred_mtu(247);
    start_advertising();
}

// 静态内部 SRAM 栈：避免 WiFi/音频/BT 控制器启动后堆碎片化导致 host 任务栈分配失败
#define NAV_BLE_HOST_STACK_SZ 6144
static DRAM_ATTR uint8_t s_ble_host_stack[NAV_BLE_HOST_STACK_SZ] __attribute__((aligned(16)));
static StaticTask_t s_ble_host_tcb;
static DRAM_ATTR uint8_t s_ble_hb_stack[4096] __attribute__((aligned(16)));
static StaticTask_t s_ble_hb_tcb;

static void nimble_host_task(void* param) {
    (void)param;
    nimble_port_run();
    vTaskDelete(NULL);
}

static void heartbeat_task(void* arg) {
    (void)arg;
    for (;;) {
        // v41.65 省电：手机 APP 活跃/近期有收发时 1 秒心跳；APP 退后台且空闲时降到 4 秒，减少手机 CPU 唤醒
        uint32_t hnow = now_ms_ble();
        bool active = s_app_active
                   || (s_last_evt_tx_ms != 0 && (hnow - s_last_evt_tx_ms) < 3000u)
                   || (s_last_rx_ms != 0 && (hnow - s_last_rx_ms) < 3000u);
        vTaskDelay(pdMS_TO_TICKS(active ? 1000 : 4000));
        if (s_conn_handle != BLE_HS_CONN_HANDLE_NONE && s_tx_subscribed) {
            // 心跳载荷：[rev, conn_ok, 是否正在竖屏] 由 nav_panel 提供轻量查询（这里简单填 1）
            uint8_t hb[3] = {1, 1, 2};
            ble_send_small(0x02, hb, 3);
        }
    }
}

void nav_ble_init(void) {
    if (!s_rx_msg) s_rx_msg = (uint8_t*)heap_caps_malloc(MAX_MSG_LEN, MALLOC_CAP_SPIRAM);
    if (!s_ble_roads) s_ble_roads = (NavBleRoad*)heap_caps_malloc(sizeof(NavBleRoad) * 64, MALLOC_CAP_SPIRAM);

    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err != ESP_OK && nvs_err != ESP_ERR_NVS_NO_FREE_PAGES && nvs_err != ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGE(TAG, "nvs_flash_init err=0x%x", nvs_err);
    }

    esp_err_t rel_rc = esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
    g_nav_ble_adv_rc = (int)rel_rc;
    int rc = nimble_port_init();
    g_nav_ble_init_rc = rc;
    g_nav_ble_int_free = (int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    g_nav_ble_int_blk = (int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    if (rc != 0) {
        ESP_LOGE(TAG, "nimble_port_init failed rc=%d", rc);
        return;
    }
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;

    ble_svc_gap_init();
    ble_svc_gatt_init();

    rc = ble_gatts_count_cfg(s_gatt_svcs);
    if (rc != 0) { ESP_LOGE(TAG, "count_cfg rc=%d", rc); return; }
    rc = ble_gatts_add_svcs(s_gatt_svcs);
    if (rc != 0) { ESP_LOGE(TAG, "add_svcs rc=%d", rc); return; }
    // 注意：不要在手动调用 ble_gatts_start()！NimBLE host 启动时会调用一次；
    // 提前手动调用会导致 host 二次调用返回 EBUSY 并释放已注册的 ATT 属性表（GATT 表变空）。

    TaskHandle_t h_host = xTaskCreateStatic(nimble_host_task, "nimble_host",
                                            NAV_BLE_HOST_STACK_SZ, nullptr,
                                            (configMAX_PRIORITIES - 4),
                                            s_ble_host_stack, &s_ble_host_tcb);
    g_nav_ble_int_free = (int)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    g_nav_ble_int_blk = (int)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    if (!h_host) {
        ESP_LOGE(TAG, "xTaskCreateStatic nimble_host failed");
        g_nav_ble_adv_rc = -888;
        return;
    }
    xTaskCreateStatic(heartbeat_task, "nav_ble_hb", sizeof(s_ble_hb_stack), nullptr, 3, s_ble_hb_stack, &s_ble_hb_tcb);
    ESP_LOGI(TAG, "BLE GATT server initialized (service " NAV_BLE_SERVICE_UUID_STR ")");
}

bool nav_ble_is_connected(void) {
    return s_conn_handle != BLE_HS_CONN_HANDLE_NONE;
}

void nav_ble_get_info(int* connected, int* mtu, uint32_t* crc_err, uint32_t* msg_ok, uint32_t* last_rx_age_ms) {
    if (connected) *connected = s_conn_handle != BLE_HS_CONN_HANDLE_NONE ? 1 : 0;
    if (mtu) *mtu = (int)s_mtu;
    if (crc_err) *crc_err = s_crc_err;
    if (msg_ok) *msg_ok = s_msg_ok;
    if (last_rx_age_ms) {
        *last_rx_age_ms = s_last_rx_ms ? (now_ms_ble() - s_last_rx_ms) : 0;
    }
}

// ===================== v41.71 AI 对话/状态镜像：BLE 0x29/0x2A/0x2B + 公共 MQTT 远程通道 =====================
// 目标：手机不在副屏旁（跨网段/远程）也能看到 AI 对话、任务选项并远程点选确认。
// 近场走 BLE（0x29 对话分片 / 0x2A 表情 / 0x2B 话题配置）；远程走公共 MQTT broker（broker.emqx.io）。
static char s_mq_topic_base[48];           // "navai/<mac12>/<tok8>"
static esp_mqtt_client_handle_t s_mq_cli = nullptr;
static bool s_mq_started = false;
static uint8_t s_chat_msg_seq = 0;

extern "C" void nav_panel_ai_pick_apply(int idx, const char* sig);
extern "C" void nav_panel_ai_state_apply(int state, int pct, const char* name, const char* model,
                                         const char* detail, const char* opts, const char* sig, const char* pmsg);

static void mq_ensure_topic(void) {
    if (s_mq_topic_base[0]) return;
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    uint32_t tok = 0;
    nvs_handle_t h;
    if (nvs_open("navai", NVS_READWRITE, &h) == ESP_OK) {
        if (nvs_get_u32(h, "tok", &tok) != ESP_OK || tok == 0) {
            tok = esp_random();
            if (tok == 0) tok = 1;
            nvs_set_u32(h, "tok", tok);
            nvs_commit(h);
        }
        nvs_close(h);
    }
    snprintf(s_mq_topic_base, sizeof(s_mq_topic_base), "navai/%02x%02x%02x%02x%02x%02x/%08x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], (unsigned)tok);
}

const char* nav_mirror_topic(void) {
    mq_ensure_topic();
    return s_mq_topic_base;
}

static void mq_down_handle(const char* data, int len) {
    cJSON* root = (len > 0) ? cJSON_ParseWithLength(data, (size_t)len) : nullptr;
    if (!root) return;
    cJSON* tt = cJSON_GetObjectItem(root, "t");
    cJSON* ix = cJSON_GetObjectItem(root, "idx");
    if (tt && cJSON_IsString(tt) && strcmp(tt->valuestring, "pick") == 0 && ix && cJSON_IsNumber(ix)) {
        cJSON* sg = cJSON_GetObjectItem(root, "sig");
        nav_panel_ai_pick_apply((int)ix->valueint, (sg && cJSON_IsString(sg)) ? sg->valuestring : "");
        ESP_LOGI("NAV_MQ", "down pick idx=%d", (int)ix->valueint);
    } else if (tt && cJSON_IsString(tt) && strcmp(tt->valuestring, "aistate") == 0) {
        // v41.71：电脑端（或任何发起方）远程推 AI 任务事件——副屏与电脑无需同网段
        cJSON* st = cJSON_GetObjectItem(root, "state");
        if (st && cJSON_IsNumber(st)) {
            cJSON* pc = cJSON_GetObjectItem(root, "pct");
            cJSON* nm = cJSON_GetObjectItem(root, "name");
            cJSON* md = cJSON_GetObjectItem(root, "model");
            cJSON* dt = cJSON_GetObjectItem(root, "detail");
            cJSON* op = cJSON_GetObjectItem(root, "opts");
            cJSON* sg = cJSON_GetObjectItem(root, "optsig");
            cJSON* pm = cJSON_GetObjectItem(root, "pmsg");
            nav_panel_ai_state_apply(
                (int)st->valueint,
                (pc && cJSON_IsNumber(pc)) ? (int)pc->valueint : -1,
                (nm && cJSON_IsString(nm)) ? nm->valuestring : "",
                (md && cJSON_IsString(md)) ? md->valuestring : "",
                (dt && cJSON_IsString(dt)) ? dt->valuestring : "",
                (op && cJSON_IsString(op)) ? op->valuestring : "",
                (sg && cJSON_IsString(sg)) ? sg->valuestring : "",
                (pm && cJSON_IsString(pm)) ? pm->valuestring : "");
            cJSON* sc = cJSON_GetObjectItem(root, "src");
            ESP_LOGI("NAV_MQ", "down aistate state=%d src=%s", (int)st->valueint,
                     (sc && cJSON_IsString(sc)) ? sc->valuestring : "?");
        }
    }
    cJSON_Delete(root);
}

static void mq_event(void* handler_args, esp_event_base_t base, int32_t event_id, void* event_data) {
    esp_mqtt_event_handle_t e = (esp_mqtt_event_handle_t)event_data;
    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED: {
            char t[64];
            snprintf(t, sizeof(t), "%s/down", s_mq_topic_base);
            esp_mqtt_client_subscribe(s_mq_cli, t, 1);
            ESP_LOGI("NAV_MQ", "mqtt connected, sub %s", t);
            break;
        }
        case MQTT_EVENT_DISCONNECTED:
            ESP_LOGW("NAV_MQ", "mqtt disconnected");
            break;
        case MQTT_EVENT_DATA:
            mq_down_handle(e->data, e->data_len);
            break;
        default:
            break;
    }
}

void nav_mirror_ensure_started(void) {
    if (s_mq_started) return;
    mq_ensure_topic();
    if (!s_mq_topic_base[0]) return;
    s_mq_started = true;
    esp_mqtt_client_config_t cfg = {};
    cfg.broker.address.uri = "mqtt://broker.emqx.io:1883";
    cfg.credentials.client_id = s_mq_topic_base;
    cfg.credentials.username = "navai";
    cfg.session.keepalive = 30;
    cfg.buffer.size = 2048;
    cfg.buffer.out_size = 2048;
    s_mq_cli = esp_mqtt_client_init(&cfg);
    if (s_mq_cli) {
        esp_mqtt_client_register_event(s_mq_cli, MQTT_EVENT_ANY, mq_event, nullptr);
        esp_mqtt_client_start(s_mq_cli);
        ESP_LOGI("NAV_MQ", "mirror mqtt starting, topic=%s", s_mq_topic_base);
    }
}

static void mq_publish_json(const char* json) {
    if (!json || !json[0]) return;
    nav_mirror_ensure_started();
    if (s_mq_cli) {
        char t[64];
        snprintf(t, sizeof(t), "%s/up", s_mq_topic_base);
        int rc = esp_mqtt_client_publish(s_mq_cli, t, json, 0, 1, 0);
        if (rc < 0) ESP_LOGD("NAV_MQ", "publish pending/failed rc=%d", rc);
    }
}

void nav_mirror_publish_raw(const char* json) { mq_publish_json(json); }

// 对话文本：MQTT 上行一条 JSON + BLE 分片（每包 [msg_seq,part,total,role] + ≤56B UTF-8，不拆多字节字符）
void nav_mirror_chat(const char* role, const char* text) {
    if (!role || !role[0] || !text || !text[0]) return;
    {
        cJSON* o = cJSON_CreateObject();
        if (o) {
            cJSON_AddStringToObject(o, "t", "chat");
            cJSON_AddStringToObject(o, "r", role);
            cJSON_AddStringToObject(o, "x", text);
            char* s = cJSON_PrintUnformatted(o);
            if (s) { mq_publish_json(s); cJSON_free(s); }
            cJSON_Delete(o);
        }
    }
    uint16_t tl = strlen(text);
    if (tl > 1200) tl = 1200;
    const int chunk = 56;
    int total = (int)((tl + chunk - 1) / chunk);
    if (total < 1) total = 1;
    if (total > 255) total = 255;
    uint8_t ms = ++s_chat_msg_seq;
    int pos = 0;
    for (int p = 0; p < total && pos < (int)tl; p++) {
        int remain = (int)tl - pos;
        int take = remain < chunk ? remain : chunk;
        while (take > 1 && ((uint8_t)text[pos + take - 1] & 0xC0) == 0x80) take--;
        uint8_t buf[4 + 56];
        buf[0] = ms;
        buf[1] = (uint8_t)(p + 1);
        buf[2] = (uint8_t)total;
        buf[3] = (uint8_t)role[0];
        memcpy(buf + 4, text + pos, (size_t)take);
        ble_send_small(0x29, buf, (uint16_t)(4 + take));
        pos += take;
    }
}

// 表情：MQTT + BLE 0x2A [len, utf8]
void nav_mirror_emotion(const char* emotion) {
    if (!emotion || !emotion[0]) return;
    {
        cJSON* o = cJSON_CreateObject();
        if (o) {
            cJSON_AddStringToObject(o, "t", "emo");
            cJSON_AddStringToObject(o, "e", emotion);
            char* s = cJSON_PrintUnformatted(o);
            if (s) { mq_publish_json(s); cJSON_free(s); }
            cJSON_Delete(o);
        }
    }
    uint16_t l = strlen(emotion);
    if (l > 32) l = 32;
    uint8_t b[33];
    b[0] = (uint8_t)l;
    memcpy(b + 1, emotion, l);
    ble_send_small(0x2A, b, (uint16_t)(l + 1));
}

// BLE 0x2B：下发 MQTT 话题基串（JSON {"q":"navai/..."}），订阅/重连时调用
void nav_ble_send_mqtt_cfg(void) {
    mq_ensure_topic();
    if (!s_mq_topic_base[0]) return;
    char j[80];
    snprintf(j, sizeof(j), "{\"q\":\"%s\"}", s_mq_topic_base);
    uint16_t l = (uint16_t)strlen(j);
    if (l > 64) return;
    ble_send_small(0x2B, (const uint8_t*)j, l);
}
