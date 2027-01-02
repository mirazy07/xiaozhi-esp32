#pragma once
#include <stdint.h>
#include <stddef.h>

// 副屏 BLE 导航桥（moto-gps 架构精简版）：
// 手机负责定位/算路/偏航/地图窗口裁剪，通过 BLE GATT 下发紧凑二进制显示投影。
// 外设名：Nav35B，自定义 128-bit GATT Service（RX 手机写，TX 板子 Notify）。

#define NAV_BLE_SERVICE_UUID_STR "7e57b000-b50c-4b6a-9c57-40a54e8e1000"
#define NAV_BLE_RX_UUID_STR      "7e57b001-b50c-4b6a-9c57-40a54e8e1000"
#define NAV_BLE_TX_UUID_STR      "7e57b002-b50c-4b6a-9c57-40a54e8e1000"

// 单条周边道路（dx 东正 / dy 北正，单位米，相对骑手当前位置）
struct NavBleRoad {
    uint8_t cls;
    uint8_t n;
    int16_t dx[56];
    int16_t dy[56];
};

// 由 nav_panel.cc 实现的桥接接口（BLE 解码完成后原子写入现有导航/地图状态）
void nav_panel_ble_snapshot(const char* turn, int dist, int speed, int alt, int temp,
                            bool has_temp, float hdg, float mpp, const char* road, bool stop);
void nav_panel_ble_snapshot_ex(const char* turn, int dist, int speed, int alt, int temp,
                               bool has_temp, float hdg, float mpp, const char* road, bool stop,
                               uint32_t rem_m, uint32_t rem_s,
                               uint8_t progress, uint8_t eta_h, uint8_t eta_m);
void nav_panel_ble_route(const int16_t* xy_pairs, int n_pts, float hdg, float mpp);
void nav_panel_ble_roads(const NavBleRoad* roads, int road_cnt, float hdg, float mpp);
void nav_music_close_auto(void);
void nav_panel_ble_music(const char* title, const char* artist, const char* lyric,
                         bool playing, const uint16_t* cover565);
void nav_ble_send_music_cmd(uint8_t cmd);
void nav_ble_send_music_cmd_arg(uint8_t cmd, uint8_t arg);
void nav_ble_handle_music_payload(const uint8_t* p, int len);
void nav_ble_send_diag_payload(const uint8_t* p, uint16_t len);
void nav_ble_send_mem_payload(const uint8_t* p, uint16_t len);
void nav_ble_send_trace_payload(const uint8_t* p, uint16_t len);
void nav_panel_ble_media_state(uint32_t pos_ms, uint32_t dur_ms, int vol_pct);
void nav_panel_ble_cfg(const uint8_t* b);
void nav_settings_set(bool open);
void nav_settings_toggle(void);
void nav_panel_ble_areas(const uint8_t* b, int len);
void nav_panel_ble_weather(const uint8_t* b, int len);
void nav_panel_ble_ui_cmd(uint8_t cmd);
// 副屏主动上行短指令给手机（BLE type=0x20，UTF-8 字符串，如 "POI|加油站" / "SEL|0" / "START|0|0"）
void nav_ble_send_panel_req(const char* utf8);
// 手机下发选路线候选压缩包（BLE type=0x21，58 字节 + 可选目的地名尾段），由 nav_panel.cc 实现
void nav_panel_ble_route_opts(const uint8_t* p, int len);
// 手机下发选路线「具体目的地候选列表」（BLE type=0x23，最多 4 项），由 nav_panel.cc 实现
void nav_panel_ble_poi_list(const uint8_t* p, int len);
// 手机下发选路线页底部状态文本（BLE type=0x24，UTF-8 字符串），由 nav_panel.cc 实现
void nav_panel_ble_rp_status(const uint8_t* p, int len);
// v41.65 省电事件通道：AI 进入待确认(1)/完成(3) 时板端主动 Notify 手机（BLE type=0x27，payload=[state,pct,seq u32]）
void nav_ble_send_ai_alert(uint8_t state, uint32_t seq, uint8_t pct);
// 手机下发车道级引导（BLE type=0x25：[count, laneCode...]，bit7 为推荐车道标志），由 nav_panel.cc 实现
void nav_panel_ble_lanes(const uint8_t* p, int len);
// 手机下发来电横幅（BLE type=0x22，UTF-8 字符串；空字符串清除横幅）
void nav_panel_set_call_banner(const char* txt, int len);

// ===== v41.71 AI 对话/状态镜像：BLE 0x29 对话分片、0x2A 表情、0x2B MQTT 话题配置 + 公共 MQTT 远程通道 =====
// 布局：up = navai/<mac12>/<tok>/up（板→手机 JSON），down = navai/<mac12>/<tok>/down（手机→板 点选确认）
// tok 为首次开机随机生成的 8 位 hex（存 NVS），仅经 BLE 0x2B / 同网段 HTTP /aistate 下发给已配对手机
void nav_mirror_chat(const char* role, const char* text);   // 对话文本 → BLE 分片 + MQTT 上行
void nav_mirror_emotion(const char* emotion);               // 表情 → BLE + MQTT 上行
void nav_mirror_publish_raw(const char* json);              // 板内组装好的状态 JSON → MQTT 上行
const char* nav_mirror_topic(void);                         // 返回话题基串（无则空串），供 /aistate 附带
void nav_ble_send_mqtt_cfg(void);                           // BLE 0x2B 下发 MQTT 话题（订阅/重连时）

// BLE 生命周期与诊断
void nav_ble_init(void);
bool nav_ble_is_connected(void);
void nav_ble_get_info(int* connected, int* mtu, uint32_t* crc_err, uint32_t* msg_ok, uint32_t* last_rx_age_ms);
