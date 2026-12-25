// ============================================================================
// 导航副屏覆盖层 · 小智 v2.6.0 + 微雪 ESP32-S3-Touch-LCD-3.5B (AXS15231B QSPI)
// ----------------------------------------------------------------------------
// 1) 主页：横屏 480x320 照片壁纸（不变）；导航时 LVGL 切到 320x480 竖屏并旋正输出。
// 2) 全中文高清界面：预渲染微软雅黑位图 + 4bpp 汉字点阵渲染路名（无需字体组件支持中文）。
// 3) 真地图路线：手机 POST JSON 携带裁剪后的道路线段与规划路线（相对骑手位置的米制偏移），
//    副屏用 C 光栅器直接在 LVGL canvas 像素缓冲画矢量线，双指缩放/拖动本地即时重绘。
// 4) 手机推送零阻塞：WiFi 常插电关闭省电（WIFI_PS_NONE）；HTTP 非阻塞轮询、队列 8、超时回收，
//    支持 32KB 地图包、CORS 与 Chrome Private Network Access 预检。
// 5) 语音：唤醒词「探路先锋」→ 说“开始导航”打开导航并语音提示打开手机导航；“结束导航”退出。
// ============================================================================

#include "nav_panel.h"
#include "nav_ui_assets.h"
#include "nav_web_html.h"
#include "nav_ble.h"
extern "C" {
extern int g_nav_ble_init_rc;
extern int g_nav_ble_adv_rc;
extern int g_nav_ble_sync_cnt;
extern int g_nav_ble_int_free;
extern int g_nav_ble_int_blk;
}
#include "nav_tf.h"
extern "C" void nav_diag_mark(int step, uint32_t arg);
#include <atomic>
#include <time.h>
void custom_lcd_apply_stopwatch_home(void);
#include "settings.h"

#include <lvgl.h>
#include "src/font/fmt_txt/lv_font_fmt_txt.h"
#include <esp_lvgl_port.h>
#include "esp_log.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include <stdlib.h>
#include "esp_netif.h"
#include <ssid_manager.h>
#include "board.h"
#include "audio_codec.h"
#include "backlight.h"
#include "mcp_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "lwip/sockets.h"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <string>

extern "C" {
extern const lv_img_dsc_t g_nav_wallpaper_dsc;   // nav_wallpaper.c
}
// custom_lcd_display.cc 提供
void custom_lcd_set_nav_portrait(bool on);
// waveshare-s3-touch-lcd-3.5b.cc 提供
int waveshare_3_5b_touch_points(int16_t* xs, int16_t* ys, int max_pts);
void waveshare_3_5b_set_lvgl_touch_enabled(bool en);

LV_FONT_DECLARE(font_noto_sans_basic_16_4);
LV_FONT_DECLARE(font_noto_sans_basic_20_4);
LV_FONT_DECLARE(font_noto_sans_basic_30_4);
LV_FONT_DECLARE(nav_font_cjk_16);
LV_FONT_DECLARE(nav_font_cjk_20);

#define TAG "nav_panel"

static bool g_ui_light = true;   // 浅色/深色背景开关（设置页可一键切换，NVS 记忆，默认浅色）

// 浅色模式采用高对比文字色（全部满足 WCAG AA 小字号对比度要求）：
// MC_WHITE 近黑主文字(白底>17:1)，MC_SOFT 深灰次文字(~12:1)，MC_QUIET 深灰蓝辅助字(~6.8:1)，
// MC_ICE 深橙强调字(白底~4.7:1)，橙色实底按钮文字用 MC_ON_ICE 纯白(~4.5:1)。
#define MC_BG     (g_ui_light ? 0xF2F4F7u : 0x000000u)
#define MC_CARD   (g_ui_light ? 0xFFFFFFu : 0x12151Cu)
#define MC_PANEL  (g_ui_light ? 0xE6EAF2u : 0x1C2029u)
#define MC_GRAF   (g_ui_light ? 0xB8C2D2u : 0x262C38u)
#define MC_WHITE  (g_ui_light ? 0x11141Bu : 0xFFFFFFu)
#define MC_ICE    (g_ui_light ? 0xD84300u : 0xFF5500u)
#define MC_SOFT   (g_ui_light ? 0x2B3442u : 0xD0D4DCu)
#define MC_QUIET  (g_ui_light ? 0x4D586Cu : 0x707888u)
#define MC_AMBER  (g_ui_light ? 0x9A5B00u : 0xFFB300u)
#define MC_GREEN  (g_ui_light ? 0x007A36u : 0x00E676u)
#define MC_ON_ICE (g_ui_light ? 0xFFFFFFu : 0x000000u)   // 橙色按钮上的文字/图标色
#define MC_MAP_BG (g_ui_light ? 0xEDF1F6u : 0x06080Cu)  // 地图底色

#define NAV_PORT         8080
#define NAV_TIMEOUT_MS   25000      // 手机数据 25 秒未刷新自动收起
#define NAV_W            320        // 导航竖屏画布宽
#define NAV_H            480        // 导航竖屏画布高
#define HOME_W           480        // 主页横屏画布宽
#define HOME_H           320        // 主页横屏画布高

#define MAP_W            296
#define MAP_H            132
#define MAP_MAX_ROADS    64
#define MAP_MAX_PTS      56
#define MAP_MAX_ROUTE    256

static uint16_t rgb565(int r, int g, int b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
static uint16_t g_col_bg;

static void init_colors() {
    g_col_bg = g_ui_light ? rgb565(0xF2, 0xF4, 0xF7) : rgb565(0, 0, 0);
}

bool nav_ui_is_light(void) { return g_ui_light; }

static void ensure_theme_loaded(void) {
    static bool s_loaded = false;
    if (s_loaded) return;
    s_loaded = true;
    Settings st("nav_ui", false);
    g_ui_light = (st.GetInt("light", 1) != 0);
    init_colors();
}

// ---------------------------------------------------------------------------
// 全局数据
// ---------------------------------------------------------------------------
struct NavData {
    char turn[24];
    char road[96];
    char eta[16];
    int  dist;
    int  alt;
    int  speed;
    int  temp;
    bool has_temp;
    bool stop;
    uint32_t stamp_ms;
    bool fresh;
    bool manual;
    bool phone_data;    // 是否收到过手机推送数据（用于隐藏“请打开手机导航”提示卡）
    uint32_t rem_m;     // 剩余里程（米）
    uint32_t rem_s;     // 剩余时间（秒）
    uint8_t progress;   // 行程进度 0..100
    uint8_t eta_h;      // 预计到达时（255=无）
    uint8_t eta_m;      // 预计到达分
};

struct RoadLine {
    uint8_t cls;
    uint8_t n;
    int16_t dx[MAP_MAX_PTS];   // 相对骑手位置的东西向米数（东正）
    int16_t dy[MAP_MAX_PTS];   // 南北向米数（北正）
};

struct MapScene {
    uint32_t rev;
    bool has_data;
    float hdg;                 // 航向角（正北 0° 顺时针），用于车头朝上
    float mpp;                 // 基准米/像素
    uint8_t road_cnt;
    RoadLine roads[MAP_MAX_ROADS];
    int16_t route_n;
    int16_t rx[MAP_MAX_ROUTE];
    int16_t ry[MAP_MAX_ROUTE];
};

static NavData      g_nav;
static SemaphoreHandle_t g_nav_mux = nullptr;
static SemaphoreHandle_t g_map_mux = nullptr;
static MapScene*    g_map = nullptr;   // PSRAM 分配

// 覆盖层控件
static lv_obj_t* g_layer       = nullptr;
static lv_obj_t* g_arrow       = nullptr;
static lv_obj_t* g_road_canvas = nullptr;
static uint8_t*  g_road_buf    = nullptr;
static lv_draw_buf_t* g_road_db __attribute__((unused)) = nullptr;
static int       g_road_stride_px = 296;
static int       g_road_w __attribute__((unused)) = 186;
static lv_obj_t* g_dist_label  = nullptr;
static lv_obj_t* g_telem_label = nullptr;
static lv_obj_t* g_telem_canvas = nullptr;
static uint8_t*  g_telem_buf = nullptr;
static int       g_telem_stride = 216;
static lv_obj_t* g_dist_prefix = nullptr;
static uint8_t*  g_dist_prefix_buf = nullptr;
static lv_obj_t* g_map_card    = nullptr;
static lv_obj_t* g_map_obj     = nullptr;
static lv_obj_t* g_tip_pill    = nullptr;
static lv_obj_t* g_dot         = nullptr;
static lv_obj_t* g_overview_btn = nullptr;
static lv_obj_t* g_overview_lab = nullptr;
static bool      g_overview     = false;

static bool      g_ready       = false;
static bool      g_portrait_on = false;
static int       g_last_arrow  = -1;
static lv_obj_t* g_turn_icon   = nullptr;
static bool       g_north_up   = true;   // 默认北朝上，点罗盘/胶囊一键切车头朝上
static float      g_hdg_for_compass = 0.0f;
static lv_obj_t*  g_orient_btn = nullptr;
static lv_obj_t*  g_orient_pill = nullptr;
static lv_obj_t*  g_orient_lab = nullptr;
static uint8_t*   g_orient_buf = nullptr;
static int        g_orient_stride = 88;
static bool       g_orient_dirty = true;
static lv_obj_t*  g_speed_dial = nullptr;
static int        g_speed_val  = 0;
static lv_obj_t*  g_speed_num_c = nullptr;
static uint8_t*   g_speed_num_buf = nullptr;
static int        g_speed_num_stride = 52;
static lv_obj_t*  g_dist_big_c = nullptr;
static uint8_t*   g_dist_big_buf = nullptr;
static int        g_dist_big_stride = 206;
static lv_obj_t*  g_eta_c      = nullptr;
static uint8_t*   g_eta_buf    = nullptr;
static int        g_eta_stride = 178;
static lv_obj_t*  g_prog_fill  = nullptr;
static lv_obj_t* g_turn_prog_fill = nullptr;
static lv_obj_t*  g_scale_line = nullptr;
static lv_obj_t*  g_scale_tick2 = nullptr;
static lv_obj_t*  g_scale_lab  = nullptr;
static uint8_t*   g_scale_buf = nullptr; static int g_scale_stride = 0;
static int        g_scale_m    = 50;
static float      g_cur_ppm    = 1.0f;
static uint32_t   g_music_rx_cnt = 0;
static bool      g_overview_dirty = true;
static uint8_t*  g_ov_buf      = nullptr;
static int       g_ov_stride   = 66;
static int       g_last_dot_state = -1;

// 地图缩放/平移状态
static float     g_zoom        = 1.0f;    // 在 mpp 基础上的额外缩放倍率 0.4..5.0
static float     g_pan_x       = 0.0f;
static float     g_pan_y       = 0.0f;
static bool      g_map_dirty   = true;

// 音乐页（BOOT 短按在导航/音乐页间切换；长按仍为设置面板）
static lv_obj_t* g_music_layer = nullptr;
static lv_obj_t* g_music_cover = nullptr;
static lv_obj_t* g_music_title_c = nullptr;
static lv_obj_t* g_music_artist_c = nullptr;
static lv_obj_t* g_music_lyric_c = nullptr;
static lv_obj_t* g_music_state_c = nullptr;
static uint8_t*  g_music_cover_buf = nullptr;
static uint8_t*  g_music_title_buf = nullptr;
static uint8_t*  g_music_artist_buf = nullptr;
static uint8_t*  g_music_lyric_buf = nullptr;
static uint8_t*  g_music_state_buf = nullptr;
static int       g_music_cover_stride = 160;
static int       g_music_title_stride = 300;
static int       g_music_artist_stride = 300;
static int       g_music_lyric_stride = 300;
static int       g_music_state_stride = 110;
static bool      g_music_open    = false;
static bool      g_music_playing = false;
static lv_obj_t* g_music_src_lbl = nullptr;
static uint8_t*  g_music_src_buf = nullptr; static int g_music_src_stride = 0;
static lv_obj_t* g_music_prog_bg = nullptr;
static lv_obj_t* g_music_prog_fill = nullptr;
static lv_obj_t* g_music_time_lbl = nullptr;
static uint8_t*  g_music_time_buf = nullptr; static int g_music_time_stride = 0;
static lv_obj_t* g_nav_home_btn = nullptr;
static lv_obj_t* g_lch_layer = nullptr;
static lv_obj_t* g_lch_tiles[8] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* g_lch_clk = nullptr;
static uint8_t*  g_lch_clk_buf = nullptr; static int g_lch_clk_stride = 0;
static uint8_t*  g_lch_stat_buf = nullptr;
static int       g_lch_stat_stride = 0;
static lv_obj_t* g_lch_stat_c = nullptr;
static lv_obj_t* g_xz_back_btn = nullptr;
static lv_obj_t* g_info_layer = nullptr;
static uint8_t*  g_info_line_buf[3] = {nullptr, nullptr, nullptr};
static int       g_info_line_stride[3] = {0, 0, 0};
static lv_obj_t* g_info_line_c[3] = {nullptr, nullptr, nullptr};
static uint8_t*  g_info_title_buf = nullptr;
static int       g_info_title_stride = 0;
static lv_obj_t* g_info_title_c = nullptr;
static lv_obj_t* g_info_btn1 = nullptr;
static lv_obj_t* g_info_btn2 = nullptr;
static uint8_t*  g_info_btn1_buf = nullptr;
static int       g_info_btn1_stride = 0;
static uint8_t*  g_info_btn2_buf = nullptr;
static int       g_info_btn2_stride = 0;
static int       g_info_mode = 0; // 0=传图传歌引导 1=设备信息
static bool      g_home_lch_mode = true;
static std::atomic<int> g_req_lch_cmd{0};   // 1=回桌面 2=去小智对话页
static std::atomic<int> g_req_lch_app{-1};  // 请求启动桌面第 N 个应用
static std::atomic<bool> g_req_chat_ev{false};
static bool      g_music_has_cover = false;
static bool      g_music_dirty = false;
static bool      g_music_manual = false;
static lv_obj_t* s_set_btns[8] = {nullptr};
static int       s_set_btn_cnt = 0;
static lv_obj_t* s_music_btns[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* s_zoom_in_btn = nullptr;
static lv_obj_t* s_zoom_out_btn = nullptr;
static lv_obj_t* g_set_layer = nullptr;
static bool      g_set_open = false;
static bool      g_set_built = false;
static volatile bool     g_music_auto = false;
static volatile uint32_t g_music_last_ms = 0;
static char      g_music_title[81] = "";
static char      g_music_artist[61] = "";
static char      g_music_lyric[121] = "";
static uint16_t  g_music_cover565[64 * 64];

// ---- MOTO 开源矢量 UI（kBlack/kWhite/kIce/kGraphite）专用控件句柄与前置声明 ----
static lv_obj_t* g_set_close_btn = nullptr;
static lv_obj_t* g_set_theme_btn = nullptr;
static bool      s_theme_dirty   = false;
static lv_obj_t* g_set_vol_minus = nullptr;
static lv_obj_t* g_set_vol_plus  = nullptr;
static lv_obj_t* g_set_bri_minus = nullptr;
static lv_obj_t* g_set_bri_plus  = nullptr;
static lv_obj_t* g_vol_track_bg  = nullptr;
static lv_obj_t* g_bri_track_bg  = nullptr;
static lv_obj_t* g_set_vol_knob  = nullptr;
static lv_obj_t* g_set_bri_knob  = nullptr;
static lv_obj_t* g_set_wifi_c    = nullptr;
static lv_obj_t* g_set_ip_c      = nullptr;
static uint8_t*  g_set_wifi_buf  = nullptr;
static uint8_t*  g_set_ip_buf    = nullptr;
static int       g_set_wifi_stride = 220;
static int       g_set_ip_stride   = 220;

static lv_obj_t* g_set_scan_btn = nullptr;
static uint8_t*  g_set_scan_buf = nullptr; static int g_set_scan_stride = 0;
static lv_obj_t* g_wifi_list_layer = nullptr;
static lv_obj_t* g_wifi_list_back = nullptr;
static lv_obj_t* g_wifi_title_c = nullptr;
static uint8_t*  g_wifi_title_buf = nullptr; static int g_wifi_title_stride = 0;
static lv_obj_t* g_wifi_rows[8] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
static uint8_t*  g_wifi_row_buf[8] = {nullptr};
static int       g_wifi_row_stride[8] = {0};
static lv_obj_t* g_wifi_hint_c = nullptr;
static uint8_t*  g_wifi_hint_buf = nullptr; static int g_wifi_hint_stride = 0;
static bool      g_wifi_list_open = false;
static int       s_wifi_scan_cnt = 0;
static int       s_wifi_scroll_px = 0;   // WiFi 列表像素滚动偏移
static int       s_wifi_vis_rows = 0;    // 当前屏幕可见行数
static char      s_wifi_hint[120] = "";
static void wifi_list_hide(void);
static void wifi_list_refresh(int W, int H);
static void wifi_begin_scan(int W, int H);
static void wifi_row_tap(int i, int W, int H);

// 板载 WiFi 密码输入页（在屏幕键盘直接输密码连加密网络）
static lv_obj_t* g_pass_layer = nullptr;
static lv_obj_t* g_pass_back = nullptr;
static lv_obj_t* g_pass_input_card = nullptr;
static lv_obj_t* g_pass_input_c = nullptr;
static uint8_t*  g_pass_input_buf = nullptr; static int g_pass_input_stride = 0;
static lv_obj_t* g_pass_ssid_c = nullptr;
static uint8_t*  g_pass_ssid_buf = nullptr; static int g_pass_ssid_stride = 0;
static lv_obj_t* g_pass_del = nullptr;
static lv_obj_t* g_pass_keys[32];
static lv_obj_t* g_pass_key_cv[32];
static uint8_t*  g_pass_key_buf[32];
static int       g_pass_key_stride[32];
static lv_obj_t* g_pass_fkeys[6];
static lv_obj_t* g_pass_fkey_cv[6];
static uint8_t*  g_pass_fkey_buf[6];
static int       g_pass_fkey_stride[6];
static int       s_pass_kw = 50, s_pass_kh = 30;
static int       s_pass_fw = 68, s_pass_fh = 32;
static bool      g_pass_open = false;
static int       s_pass_layout = 0;      // 0=abc 1=ABC 2=123
static char      s_pass_ssid[33] = "";
static char      s_pass_txt[64] = "";
static int       s_pass_len = 0;
static void pass_hide(void);
static void pass_begin(const char* ssid, int W, int H);
static void pass_tap_at(int x, int y, int W, int H);

static lv_obj_t* g_music_cover_ring  = nullptr;
static lv_obj_t* g_music_note_ph     = nullptr;
static lv_obj_t* g_music_dot         = nullptr;
static lv_obj_t* g_music_play_icon   = nullptr;
static lv_obj_t* g_music_pause_icon  = nullptr;
static lv_obj_t* g_music_close_btn   = nullptr;

static void music_exec_cmd(int cmd);
void waveshare_3_5b_touch_stats(uint32_t* ok, uint32_t* err, uint32_t* frames, int* lx, int* ly);
static volatile int g_slider_drag_act = 0;
static int g_vol_target_ui = -1;
static int g_bri_target_ui = -1;
static uint32_t g_bri_change_ms = 0;
static void settings_commit_hold(void);
static void settings_preview_vol_ui(int pct);
static void settings_apply_vol_delta(int dir);
static void settings_apply_bri_delta(int dir);
static void settings_set_vol_pct(int pct);
static void settings_set_bri_pct(int pct);


// ---------------------------------------------------------------------------
// 极简 JSON 取字段（扁平字段，零堆分配）
// ---------------------------------------------------------------------------
static void json_get_str(const char* json, const char* key, char* out, size_t cap) {
    out[0] = '\0';
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(json, pat);
    if (!p) return;
    p = strchr(p, ':');
    if (!p) return;
    ++p;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
    if (*p != '"') return;
    ++p;
    size_t i = 0;
    while (*p && *p != '"' && i + 1 < cap) out[i++] = *p++;
    out[i] = '\0';
}

static const char* find_val(const char* json, const char* key) {
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(json, pat);
    if (!p) return nullptr;
    p = strchr(p, ':');
    if (!p) return nullptr;
    ++p;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
    return p;
}

static int json_get_int(const char* json, const char* key, int def) {
    const char* p = find_val(json, key);
    return p ? atoi(p) : def;
}

static bool json_has_key(const char* json, const char* key) {
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    return strstr(json, pat) != nullptr;
}

static bool json_get_bool(const char* json, const char* key) {
    const char* p = find_val(json, key);
    if (!p) return false;
    return strncmp(p, "true", 4) == 0 || *p == '1';
}

static float json_get_float(const char* json, const char* key, float def) {
    const char* p = find_val(json, key);
    return p ? (float)atof(p) : def;
}

// turn 映射：0 右、1 左、2 直行、3 掉头、4 到达
static int turn_index(const char* t) {
    if (!t || !t[0]) return 2;
    if (strstr(t, "uturn") || strstr(t, "掉头") || strstr(t, "调头")) return 3;
    if (strstr(t, "arrive") || strstr(t, "到达")) return 4;
    if (strstr(t, "right") || strstr(t, "右")) return 0;
    if (strstr(t, "left") || strstr(t, "左")) return 1;
    return 2;
}

static uint32_t now_ms() {
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static void nav_set(const NavData& d) {
    if (g_nav_mux) {
        xSemaphoreTake(g_nav_mux, portMAX_DELAY);
        g_nav = d;
        xSemaphoreGive(g_nav_mux);
    } else {
        g_nav = d;
    }
}

// ---------------------------------------------------------------------------
// 4bpp 汉字点阵渲染：直接写 RGB565 像素到画布缓冲
// ---------------------------------------------------------------------------
static const NavGlyph* find_glyph(uint16_t cp) {
    int lo = 0, hi = NAV_GLYPH_COUNT - 1;
    while (lo <= hi) {
        int mid = (lo + hi) >> 1;
        uint16_t c = NAV_GLYPHS[mid].cp;
        if (c == cp) return &NAV_GLYPHS[mid];
        if (c < cp) lo = mid + 1; else hi = mid - 1;
    }
    return nullptr;
}

static uint32_t utf8_next(const char** s) {
    const uint8_t* p = (const uint8_t*)*s;
    uint32_t c = 0;
    if (*p < 0x80) { c = *p; *s += (*p ? 1 : 0); }
    else if ((*p & 0xE0) == 0xC0 && p[1]) { c = ((p[0] & 0x1F) << 6) | (p[1] & 0x3F); *s += 2; }
    else if ((*p & 0xF0) == 0xE0 && p[1] && p[2]) { c = ((p[0] & 0x0F) << 12) | ((p[1] & 0x3F) << 6) | (p[2] & 0x3F); *s += 3; }
    else { c = '?'; *s += 1; }
    return c;
}

static void blend_px(uint16_t* row_px, int col, uint16_t fg, int a15) {
    uint16_t bg = row_px[col];
    int br = (bg >> 11) & 0x1F, bg6 = (bg >> 5) & 0x3F, bb = bg & 0x1F;
    int fr = (fg >> 11) & 0x1F, fg6 = (fg >> 5) & 0x3F, fb = fg & 0x1F;
    int r = br + (fr - br) * a15 / 15;
    int g = bg6 + (fg6 - bg6) * a15 / 15;
    int b = bb + (fb - bb) * a15 / 15;
    row_px[col] = (uint16_t)((r << 11) | (g << 5) | b);
}

// 统一中英文等高字形度量：行盒内基线固定在 16*scale 处。
// CJK 原基线 y=20；ASCII 原基线 y=17，整体按 4/3 缩放后与 CJK 同占 0..16*scale 字面高度。
struct GlyphLayout { int b0, b1, w, h, adv; float k; };
static void glyph_layout(const NavGlyph* g, float scale, GlyphLayout& L) {
    float base_orig = (g->cp < 128) ? 17.0f : 20.0f;
    float k = (g->cp < 128) ? (scale * 4.0f / 3.0f) : scale;
    L.k = k;
    L.h = g->h > 0 ? (int)(g->h * k + 0.5f) : 0;
    L.w = g->w > 0 ? (int)(g->w * k + 0.5f) : 0;
    if (L.w > 0 && L.w < 1) L.w = 1;
    if (L.h > 0 && L.h < 1) L.h = 1;
    L.b0 = (int)(16.0f * scale + (g->oy - base_orig) * k + 0.5f);
    L.b1 = L.b0 + L.h;
    L.adv = (int)(g->adv * k + 0.5f);
    if (L.adv < L.w + 1) L.adv = L.w + 1;
}

static inline int glyph_nibble(const uint8_t* src, int bpr, int gw, int gh, int x, int y) {
    if (x < 0 || y < 0 || x >= gw || y >= gh) return 0;
    uint8_t byte = src[y * bpr + (x >> 1)];
    return (x & 1) ? (byte & 0x0F) : (byte >> 4);
}

// 4bpp 抗锯齿点阵的双线性采样（缩放时保持边缘平滑）
static int glyph_alpha_bilinear(const uint8_t* src, int bpr, int gw, int gh, int dx, int dy, int dw, int dh) {
    float sx = ((dx + 0.5f) * (float)gw / (float)dw) - 0.5f;
    float sy = ((dy + 0.5f) * (float)gh / (float)dh) - 0.5f;
    if (sx < -0.5f || sy < -0.5f || sx > gw - 0.5f || sy > gh - 0.5f) return 0;
    int x0 = (int)floorf(sx), y0 = (int)floorf(sy);
    float tx = sx - x0, ty = sy - y0;
    int a00 = glyph_nibble(src, bpr, gw, gh, x0, y0);
    int a10 = glyph_nibble(src, bpr, gw, gh, x0 + 1, y0);
    int a01 = glyph_nibble(src, bpr, gw, gh, x0, y0 + 1);
    int a11 = glyph_nibble(src, bpr, gw, gh, x0 + 1, y0 + 1);
    float a = (a00 * (1.0f - tx) + a10 * tx) * (1.0f - ty) + (a01 * (1.0f - tx) + a11 * tx) * ty;
    int r = (int)(a + 0.5f);
    return r > 15 ? 15 : (r < 0 ? 0 : r);
}

static int draw_cjk_text(uint16_t* base, int stride_px, int max_x, int canvas_h,
                         int x, int y, const char* utf8, uint16_t color, bool do_draw,
                         float scale = 1.0f) {
    const char* p = utf8;
    int pen_x = x;
    while (*p) {
        uint32_t cp = utf8_next(&p);
        if (cp < 32) continue;
        if (pen_x >= max_x - 6) break;
        const NavGlyph* g = find_glyph((uint16_t)cp);
        if (!g) { pen_x += (int)(10.0f * scale + 0.5f); continue; }
        GlyphLayout L;
        glyph_layout(g, scale, L);
        if (do_draw && g->w > 0 && g->h > 0 && L.w > 0 && L.h > 0) {
            int bpr = (g->w + 1) >> 1;
            const uint8_t* base_src = NAV_GLYPH_DATA + g->off;
            for (int gy = 0; gy < L.h; gy++) {
                int py = y + L.b0 + gy;
                if (py < 0 || py >= canvas_h) continue;
                uint16_t* row = base + py * stride_px;
                for (int gx = 0; gx < L.w; gx++) {
                    int px = pen_x + gx;
                    if (px < 0 || px >= max_x) continue;
                    int a;
                    if (L.k == 1.0f) a = glyph_nibble(base_src, bpr, g->w, g->h, gx, gy);
                    else a = glyph_alpha_bilinear(base_src, bpr, g->w, g->h, gx, gy, L.w, L.h);
                    if (a > 0) blend_px(row, px, color, a);
                }
            }
        }
        pen_x += L.adv;
    }
    return pen_x - x;
}

// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// 地图绘制：参考 moto-gps-waveshare（shared/nav_ui/src/moto_nav_ui.cpp）
// 使用 LVGL 原生 lv_draw_line / lv_draw_triangle 矢量接口（自带抗锯齿、圆角端头、自动裁剪），
// 不再自写像素缓冲，彻底避免 stride / 图像缓存 / 锯齿鼓包问题。
// 适配方形 3.5 寸背光 TFT LCD（非圆屏 AMOLED）：支路亮度较 AMOLED 略提一档。
// ---------------------------------------------------------------------------
static void clear_map_scene() {
    if (!g_map || !g_map_mux) return;
    if (xSemaphoreTake(g_map_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
        g_map->road_cnt = 0;
        g_map->route_n = 0;
        g_map->has_data = false;
        g_map->rev++;
        xSemaphoreGive(g_map_mux);
    }
    g_map_dirty = true;
}

static void draw_poly_native(lv_layer_t* layer, const int16_t* xs, const int16_t* ys, int n,
                             float ox, float oy, float ch, float sh, float ppm,
                             int32_t ax, int32_t ay, float lw, float lh,
                             lv_color_t color, int32_t width)
{
    if (!xs || !ys || n < 2) return;
    lv_draw_line_dsc_t line;
    lv_draw_line_dsc_init(&line);
    line.color = color;
    line.width = width;
    line.opa = LV_OPA_COVER;
    line.dash_width = 0;
    line.dash_gap = 0;

    float prev_x = 0.0f;
    float prev_y = 0.0f;
    bool have_prev = false;
    bool first_seg = true;
    for (int j = 0; j < n; j++) {
        float east = (float)xs[j];
        float north = (float)ys[j];
        // moto-gps heading-up 投影公式：right = east*ch - north*sh, fwd = east*sh + north*ch
        float lx = ox + (east * ch - north * sh) * ppm;
        float ly = oy - (east * sh + north * ch) * ppm;
        if (!have_prev) {
            prev_x = lx;
            prev_y = ly;
            have_prev = true;
            continue;
        }
        float ddx = lx - prev_x;
        float ddy = ly - prev_y;
        float dist2 = ddx * ddx + ddy * ddy;
        bool last_pt = (j == n - 1);
        bool both_far = (lx < -60 && prev_x < -60) || (lx > lw + 60 && prev_x > lw + 60) ||
                        (ly < -60 && prev_y < -60) || (ly > lh + 60 && prev_y > lh + 60);
        if (!both_far && (dist2 >= 16.0f || last_pt)) {
            line.p1.x = (lv_value_precise_t)((float)ax + prev_x);
            line.p1.y = (lv_value_precise_t)((float)ay + prev_y);
            line.p2.x = (lv_value_precise_t)((float)ax + lx);
            line.p2.y = (lv_value_precise_t)((float)ay + ly);
            // 同 moto-gps：首段保留圆头起点，后续段关闭 round_start 避免接缝处叠出深色圆斑
            line.round_start = first_seg ? 1 : 0;
            line.round_end = 1;
            lv_draw_line(layer, &line);
            first_seg = false;
            prev_x = lx;
            prev_y = ly;
        }
    }
}

static void draw_rot_tri(lv_layer_t* layer, float cx, float cy, float vx0, float vy0,
                         float vx1, float vy1, float vx2, float vy2, float ca, float sa, lv_color_t col) {
    lv_draw_triangle_dsc_t tri;
    lv_draw_triangle_dsc_init(&tri);
    tri.opa = LV_OPA_COVER;
    tri.color = col;
    tri.p[0].x = (lv_value_precise_t)(cx + vx0 * ca - vy0 * sa);
    tri.p[0].y = (lv_value_precise_t)(cy + vx0 * sa + vy0 * ca);
    tri.p[1].x = (lv_value_precise_t)(cx + vx1 * ca - vy1 * sa);
    tri.p[1].y = (lv_value_precise_t)(cy + vx1 * sa + vy1 * ca);
    tri.p[2].x = (lv_value_precise_t)(cx + vx2 * ca - vy2 * sa);
    tri.p[2].y = (lv_value_precise_t)(cy + vx2 * sa + vy2 * ca);
    lv_draw_triangle(layer, &tri);
}

static void on_map_draw(lv_event_t* e) {
    if (lv_event_get_code(e) != LV_EVENT_DRAW_MAIN) return;
    if (!g_map || !g_map_mux) return;
    lv_obj_t* obj = lv_event_get_target_obj(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    if (!obj || !layer) return;

    lv_area_t area;
    lv_obj_get_coords(obj, &area);
    if (xSemaphoreTake(g_map_mux, pdMS_TO_TICKS(30)) != pdTRUE) return;

    float mpp = g_map->mpp;
    if (mpp < 0.3f || mpp > 50.0f) mpp = 2.2f;
    float rad = g_map->hdg * 0.0174532925f;
    // 北朝上：ch=1, sh=0；车头朝上：随航向旋转
    float ch = g_north_up ? 1.0f : cosf(rad);
    float sh = g_north_up ? 0.0f : sinf(rad);
    float ppm = (1.0f / mpp) * g_zoom;
    if (ppm <= 0.001f) ppm = 0.45f;
    g_cur_ppm = ppm;
    g_hdg_for_compass = g_map->hdg;

    float lw = (float)lv_area_get_width(&area);
    float lh = (float)lv_area_get_height(&area);
    float ox = lw * 0.5f + g_pan_x;
    float oy = 274.0f + g_pan_y; // 视觉中心落在中间大地图窗口 (166..378) 的中心

    if (g_overview && g_map->route_n >= 2) {
        float minx = 1e9f, maxx = -1e9f, miny = 1e9f, maxy = -1e9f;
        for (int i = 0; i < g_map->route_n && i < MAP_MAX_ROUTE; i++) {
            float e = (float)g_map->rx[i], n = (float)g_map->ry[i];
            float x = e * ch - n * sh;
            float y = -(e * sh + n * ch);
            if (x < minx) minx = x;
            if (x > maxx) maxx = x;
            if (y < miny) miny = y;
            if (y > maxy) maxy = y;
        }
        const float sx0 = 20.0f, sx1 = lw - 20.0f;
        const float sy0 = 170.0f, sy1 = lh - 112.0f;
        float bw = maxx - minx, bh = maxy - miny;
        if (bw > 1.0f || bh > 1.0f) {
            float fit = fminf((sx1 - sx0) / (bw > 1.0f ? bw : 1.0f),
                              (sy1 - sy0) / (bh > 1.0f ? bh : 1.0f));
            if (fit < ppm) ppm = fit;
            g_cur_ppm = ppm;
            ox = (sx0 + sx1) * 0.5f - ((minx + maxx) * 0.5f) * ppm;
            oy = (sy0 + sy1) * 0.5f - ((miny + maxy) * 0.5f) * ppm;
        }
    }

    // 0) 地图底 + 参考网格（深色纯黑 / 浅色浅灰蓝，随主题切换）
    {
        lv_draw_rect_dsc_t bgd;
        lv_draw_rect_dsc_init(&bgd);
        bgd.bg_color = lv_color_hex(MC_MAP_BG);
        bgd.bg_opa = LV_OPA_COVER;
        bgd.border_opa = LV_OPA_TRANSP;
        bgd.radius = 0;
        lv_draw_rect(layer, &bgd, &area);

        float step_px = 48.0f;
        lv_draw_line_dsc_t gl;
        lv_draw_line_dsc_init(&gl);
        gl.width = 1;
        gl.opa = LV_OPA_COVER;
        gl.color = lv_color_hex(g_ui_light ? 0xDEE5F0u : 0x10141Bu);
        float gx = fmodf(ox, step_px); if (gx < 0) gx += step_px;
        for (float x = gx; x < lw; x += step_px) {
            gl.p1.x = (lv_value_precise_t)(area.x1 + x); gl.p1.y = (lv_value_precise_t)area.y1;
            gl.p2.x = (lv_value_precise_t)(area.x1 + x); gl.p2.y = (lv_value_precise_t)area.y2;
            lv_draw_line(layer, &gl);
        }
        float gy = fmodf(oy, step_px); if (gy < 0) gy += step_px;
        for (float y = gy; y < lh; y += step_px) {
            gl.p1.x = (lv_value_precise_t)area.x1; gl.p1.y = (lv_value_precise_t)(area.y1 + y);
            gl.p2.x = (lv_value_precise_t)area.x2; gl.p2.y = (lv_value_precise_t)(area.y1 + y);
            lv_draw_line(layer, &gl);
        }
    }

    // 1a) 道路路肩（深底外圈）：先统一画路肩再画路芯，交叉路口更干净立体
    for (int pass_cls = 1; pass_cls <= 4; pass_cls++) {
        int32_t wsh = 7;
        if (pass_cls == 2) wsh = 8;
        else if (pass_cls == 3) wsh = 10;
        else if (pass_cls == 4) wsh = 12;
        for (int i = 0; i < g_map->road_cnt && i < MAP_MAX_ROADS; i++) {
            const RoadLine& r = g_map->roads[i];
            if (r.n < 2) continue;
            int c = r.cls;
            if (c < 1) c = 1;
            if (c > 4) c = 4;
            if (c != pass_cls) continue;
            draw_poly_native(layer, r.dx, r.dy, r.n, ox, oy, ch, sh, ppm,
                             area.x1, area.y1, lw, lh,
                             lv_color_hex(g_ui_light ? 0xAEB9CBu : 0x0C1017u), wsh);
        }
    }
    // 1b) 道路路芯：深色模式为 4 级石墨分级；浅色模式为白芯 + 灰边（Google/Apple 地图风），大路压小路
    for (int pass_cls = 1; pass_cls <= 4; pass_cls++) {
        lv_color_t col = lv_color_hex(g_ui_light ? 0xFFFFFFu : 0x272E3Au);
        int32_t wpx = 3;
        if (pass_cls == 2)      { col = lv_color_hex(g_ui_light ? 0xFFFFFFu : 0x3A4453u); wpx = 4; }
        else if (pass_cls == 3) { col = lv_color_hex(g_ui_light ? 0xFFFFFFu : 0x566377u); wpx = 5; }
        else if (pass_cls == 4) { col = lv_color_hex(g_ui_light ? 0xFFE4C4u : 0x7A889Bu); wpx = 6; }
        for (int i = 0; i < g_map->road_cnt && i < MAP_MAX_ROADS; i++) {
            const RoadLine& r = g_map->roads[i];
            if (r.n < 2) continue;
            int c = r.cls;
            if (c < 1) c = 1;
            if (c > 4) c = 4;
            if (c != pass_cls) continue;
            draw_poly_native(layer, r.dx, r.dy, r.n, ox, oy, ch, sh, ppm,
                             area.x1, area.y1, lw, lh, col, wpx);
        }
    }

    // 2) 规划路线：StopWatch 活力橙 #FF5500 主路线 + 深色外圈 + 浅橙高光芯
    if (g_map->route_n >= 2) {
        draw_poly_native(layer, g_map->rx, g_map->ry, g_map->route_n, ox, oy, ch, sh, ppm,
                         area.x1, area.y1, lw, lh,
                         lv_color_hex(g_ui_light ? 0xFFFFFFu : 0x0D0F14u), 14);
        draw_poly_native(layer, g_map->rx, g_map->ry, g_map->route_n, ox, oy, ch, sh, ppm,
                         area.x1, area.y1, lw, lh, lv_color_hex(0xFF5500), 9);
        draw_poly_native(layer, g_map->rx, g_map->ry, g_map->route_n, ox, oy, ch, sh, ppm,
                         area.x1, area.y1, lw, lh, lv_color_hex(0xFF9E6A), 2);

        // 终点菱形（黑底外框 + 红色芯）
        float east = (float)g_map->rx[g_map->route_n - 1];
        float north = (float)g_map->ry[g_map->route_n - 1];
        float ex = (float)area.x1 + ox + (east * ch - north * sh) * ppm;
        float ey = (float)area.y1 + oy - (east * sh + north * ch) * ppm;
        if (ex > (float)area.x1 - 8 && ex < (float)area.x2 + 8 &&
            ey > (float)area.y1 - 8 && ey < (float)area.y2 + 8) {
            draw_rot_tri(layer, ex, ey, 0, -11, -8, 0, 0, 11, 1, 0, lv_color_hex(0x050607));
            draw_rot_tri(layer, ex, ey, 0, -11, 8, 0, 0, 11, 1, 0, lv_color_hex(0x050607));
            draw_rot_tri(layer, ex, ey, 0, -7, -6, 0, 0, 7, 1, 0, lv_color_hex(0xFF4B43));
            draw_rot_tri(layer, ex, ey, 0, -7, 6, 0, 0, 7, 1, 0, lv_color_hex(0xFF4B43));
        }
    }

    // 3) 骑手车头标记：橙色底环 + 按航向旋转的外黑内白双三角（北朝上时指向真实行进方向）
    {
        float cx = (float)area.x1 + ox;
        float cy = (float)area.y1 + oy;
        lv_draw_rect_dsc_t rd;
        lv_draw_rect_dsc_init(&rd);
        rd.radius = LV_RADIUS_CIRCLE;
        rd.border_opa = LV_OPA_TRANSP;
        rd.bg_opa = LV_OPA_COVER;
        rd.bg_color = lv_color_hex(g_ui_light ? 0xFFD3B8u : 0x4A2108u);
        lv_area_t ra = {(int32_t)(cx - 21), (int32_t)(cy - 21), (int32_t)(cx + 21), (int32_t)(cy + 21)};
        lv_draw_rect(layer, &rd, &ra);
        rd.bg_color = lv_color_hex(MC_CARD);
        lv_area_t ra2 = {(int32_t)(cx - 18), (int32_t)(cy - 18), (int32_t)(cx + 18), (int32_t)(cy + 18)};
        lv_draw_rect(layer, &rd, &ra2);

        float ang = g_north_up ? rad : 0.0f;
        float ca = cosf(ang), sa = sinf(ang);
        draw_rot_tri(layer, cx, cy, 0, -16, -13, 12, 13, 12, ca, sa, lv_color_hex(0x050607));
        draw_rot_tri(layer, cx, cy, 0, -11, -8, 8, 8, 8, ca, sa, lv_color_hex(0xFFFFFF));
    }

    xSemaphoreGive(g_map_mux);
}

static void set_overview(bool on) {
    g_overview = on;
    if (!on) {
        g_zoom = 1.0f;
        g_pan_x = 0.0f;
        g_pan_y = 0.0f;
    }
    g_overview_dirty = true;
    g_map_dirty = true;
}

static void on_overview_btn(lv_event_t* /*e*/) {
    set_overview(!g_overview);
}

static void on_map_double_click(lv_event_t* /*e*/) {
    set_overview(false);
}

// ---------------------------------------------------------------------------
// 主页壁纸
// ---------------------------------------------------------------------------
static void build_launcher_layer(lv_obj_t* scr);
static void launcher_refresh_status(void);
static void ensure_xz_back_btn(lv_obj_t* scr);
static void lch_poll_body(void);
static void go_launcher_home(void);
static void launch_app_by_index(int id);

static void apply_home_wallpaper(lv_obj_t* scr) {
    if (!scr) return;
    static int s_applied_lch = -1;
    int want = g_home_lch_mode ? 1 : 0;
    bool need_switch = (s_applied_lch != want);
    if (need_switch) nav_diag_mark(32, (uint32_t)want);
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_image_src(scr, nullptr, 0);
    ensure_xz_back_btn(scr);
    if (g_home_lch_mode) {
        if (g_xz_back_btn) lv_obj_add_flag(g_xz_back_btn, LV_OBJ_FLAG_HIDDEN);
        if (need_switch || !g_lch_layer) build_launcher_layer(scr);
        if (g_lch_layer) {
            if (lv_obj_get_parent(g_lch_layer) != scr) lv_obj_set_parent(g_lch_layer, scr);
            if (lv_obj_has_flag(g_lch_layer, LV_OBJ_FLAG_HIDDEN)) {
                lv_obj_set_pos(g_lch_layer, 0, 0);
                lv_obj_set_size(g_lch_layer, 480, 320);
                lv_obj_remove_flag(g_lch_layer, LV_OBJ_FLAG_HIDDEN);
                if (!g_set_open) lv_obj_move_to_index(g_lch_layer, -1);
            }
            launcher_refresh_status();
        }
    } else {
        if (g_lch_layer && !lv_obj_has_flag(g_lch_layer, LV_OBJ_FLAG_HIDDEN))
            lv_obj_add_flag(g_lch_layer, LV_OBJ_FLAG_HIDDEN);
        if (need_switch || s_applied_lch == -1) custom_lcd_apply_stopwatch_home();
        if (g_xz_back_btn) {
            if (lv_obj_has_flag(g_xz_back_btn, LV_OBJ_FLAG_HIDDEN)) lv_obj_remove_flag(g_xz_back_btn, LV_OBJ_FLAG_HIDDEN);
            if (!g_set_open) lv_obj_move_to_index(g_xz_back_btn, -1);
        }
    }
    s_applied_lch = want;
}

// ---------------------------------------------------------------------------
// 控件构建（320x480 竖屏逻辑坐标，flush 旋正到物理玻璃）
// ---------------------------------------------------------------------------
static lv_obj_t* __attribute__((unused)) make_img(lv_obj_t* parent, const NavBmp& b, int x, int y) {
    lv_obj_t* im = lv_image_create(parent);
    lv_image_set_src(im, b.dsc);
    lv_obj_set_size(im, b.w, b.h);
    lv_obj_set_pos(im, x, y);
    return im;
}

static lv_obj_t* make_rect(lv_obj_t* parent, int x, int y, int w, int h, uint32_t hex, int radius) {
    lv_obj_t* o = lv_obj_create(parent);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_bg_color(o, lv_color_hex(hex), 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(o, 0, 0);
    lv_obj_set_style_pad_all(o, 0, 0);
    lv_obj_set_style_radius(o, radius, 0);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    return o;
}

static lv_obj_t* make_rect_simple(lv_obj_t* p, int x, int y, int w, int h, uint32_t bg, int rad) {
    lv_obj_t* o = make_rect(p, x, y, w, h, bg, rad);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    return o;
}

static void adjust_zoom(float new_zoom) {
    if (new_zoom < 0.4f) new_zoom = 0.4f;
    if (new_zoom > 5.0f) new_zoom = 5.0f;
    if (fabsf(new_zoom - g_zoom) > 0.001f) {
        g_zoom = new_zoom;
        g_map_dirty = true;
    }
}

static void on_zoom_btn(lv_event_t* e) {
    intptr_t dir = (intptr_t)lv_event_get_user_data(e);
    adjust_zoom(g_zoom * (dir > 0 ? 1.25f : 0.8f));
}

static void moto_style_obj(lv_obj_t* o, uint32_t bg, uint32_t border, int bw, int radius);
static lv_obj_t* make_zoom_btn(lv_obj_t* parent, int x, int y, const char* txt, int dir) {
    (void)txt;
    lv_obj_t* b = make_rect(parent, x, y, 36, 34, MC_PANEL, 17);
    moto_style_obj(b, MC_PANEL, MC_GRAF, 1, 17);
    lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(b, on_zoom_btn, LV_EVENT_CLICKED, (void*)(intptr_t)dir);
    if (dir > 0) s_zoom_in_btn = b; else s_zoom_out_btn = b;
    lv_obj_t* hb = make_rect(b, 10, 15, 16, 4, MC_WHITE, 2);
    lv_obj_remove_flag(hb, LV_OBJ_FLAG_CLICKABLE);
    if (dir > 0) {
        lv_obj_t* vb = make_rect(b, 16, 9, 4, 16, MC_WHITE, 2);
        lv_obj_remove_flag(vb, LV_OBJ_FLAG_CLICKABLE);
    }
    return b;
}

// ---------------------------------------------------------------------------
// 音乐页（手机 MediaSession -> 歌名/歌手/歌词/64x64 封面 + 触摸播放控制）
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// MOTO 开源矢量 UI 设计体系（取自 moto-gps shared/nav_ui/src/moto_nav_ui.cpp）
// 深黑底 #050607 / 暖白 #F3F4EF / 冰青主色 #B8EDF5 / 石墨描边 #303539 / 琥珀黄 #E6C84F
// ---------------------------------------------------------------------------

static uint16_t mc565(uint32_t hex) {
    return rgb565((int)((hex >> 16) & 0xFF), (int)((hex >> 8) & 0xFF), (int)(hex & 0xFF));
}

static void moto_style_obj(lv_obj_t* o, uint32_t bg, uint32_t border, int bw, int radius) {
    lv_obj_set_style_bg_color(o, lv_color_hex(bg), 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(o, bw, 0);
    lv_obj_set_style_border_color(o, lv_color_hex(border), 0);
    lv_obj_set_style_border_opa(o, bw > 0 ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
    lv_obj_set_style_pad_all(o, 0, 0);
    lv_obj_set_style_radius(o, radius, 0);
    lv_obj_set_style_shadow_width(o, 0, 0);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
    // MOTO 同款处理：锁定按下态样式，杜绝 LVGL 默认主题 recolor 在 PPA/TFT 上涂出色块
    lv_obj_set_style_bg_color(o, lv_color_hex(bg), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, LV_STATE_PRESSED);
    lv_obj_set_style_border_width(o, bw, LV_STATE_PRESSED);
    lv_obj_set_style_border_color(o, lv_color_hex(border), LV_STATE_PRESSED);
    lv_obj_set_style_radius(o, radius, LV_STATE_PRESSED);
    lv_obj_set_style_shadow_width(o, 0, LV_STATE_PRESSED);
    lv_obj_set_style_recolor_opa(o, LV_OPA_TRANSP, LV_STATE_PRESSED);
    lv_obj_set_style_transform_width(o, 0, LV_STATE_PRESSED);
    lv_obj_set_style_transform_height(o, 0, LV_STATE_PRESSED);
}

// LVGL canvas 析构不释放外部像素缓冲；主题重建/横竖屏重建删除画布时在这里回收 PSRAM，防止泄漏。
static void on_moto_canvas_delete(lv_event_t* e) {
    lv_obj_t* cv = lv_event_get_target_obj(e);
    if (!cv) return;
    lv_draw_buf_t* db = lv_canvas_get_draw_buf(cv);
    if (db && db->data) {
        void* p = db->data;
        db->data = nullptr;
        db->unaligned_data = nullptr;
        heap_caps_free(p);
    }
}

static lv_obj_t* moto_make_canvas(lv_obj_t* parent, uint8_t** buf, int* stride,
                                  int x, int y, int w, int h) {
    lv_obj_t* cv = lv_canvas_create(parent);
    if (!cv) return nullptr;
    *buf = (uint8_t*)heap_caps_aligned_alloc(64, (size_t)w * 2 * h + 4096, MALLOC_CAP_SPIRAM);
    if (!*buf) return cv;
    memset(*buf, 0, (size_t)w * 2 * h + 4096);
    lv_canvas_set_buffer(cv, *buf, w, h, LV_COLOR_FORMAT_RGB565);
    lv_draw_buf_t* db = lv_canvas_get_draw_buf(cv);
    if (db && db->header.stride) *stride = (int)(db->header.stride / 2);
    if (db) *buf = (uint8_t*)db->data;
    lv_obj_add_event_cb(cv, on_moto_canvas_delete, LV_EVENT_DELETE, nullptr);
    lv_obj_set_pos(cv, x, y);
    lv_obj_set_size(cv, w, h);
    lv_obj_remove_flag(cv, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(cv, LV_OBJ_FLAG_SCROLLABLE);
    return cv;
}

static void __attribute__((unused)) moto_fill_buf(uint8_t* buf, int stride, int w, int h, uint16_t col) {
    if (!buf) return;
    uint16_t* dst = (uint16_t*)buf;
    for (int y = 0; y < h; y++) {
        uint16_t* row = dst + (size_t)y * stride;
        for (int x = 0; x < w; x++) row[x] = col;
    }
}

static void moto_cjk_center(uint16_t* dst, int stride, int w, int h,
                            const char* txt, uint16_t fg, bool center, bool bold,
                            float scale = 1.0f) {
    if (!dst || !txt || !txt[0]) return;
    const char* p = txt;
    int pen = 0, ink_l = 0, ink_r = 0, min_oy = 0, max_bot = 0;
    bool first_glyph = true;
    while (*p) {
        uint32_t cp = utf8_next(&p);
        if (cp < 32) continue;
        const NavGlyph* g = find_glyph((uint16_t)cp);
        if (!g) { pen += (int)(10.0f * scale + 0.5f); continue; }
        GlyphLayout L;
        glyph_layout(g, scale, L);
        if (L.h > 0) {
            int l = pen, r = pen + L.w;
            int b0 = L.b0, b1 = L.b1;
            if (first_glyph) { ink_l = l; ink_r = r; min_oy = b0; max_bot = b1; first_glyph = false; }
            else {
                if (l < ink_l) ink_l = l;
                if (r > ink_r) ink_r = r;
                if (b0 < min_oy) min_oy = b0;
                if (b1 > max_bot) max_bot = b1;
            }
        }
        pen += L.adv;
    }
    if (first_glyph) return;
    int tw = ink_r - ink_l;
    if (tw <= 0) return;
    int x0 = center ? (w - tw - (bold ? 1 : 0)) / 2 - ink_l : 0;
    if (x0 < 0) x0 = 0;
    int span = max_bot - min_oy;
    int y0 = span > 4 ? (h - span) / 2 - min_oy : 0;
    draw_cjk_text(dst, stride, w, h, x0, y0, txt, fg, true, scale);
    if (bold) draw_cjk_text(dst, stride, w, h, x0 + 1, y0, txt, fg, true, scale);
}

static void moto_canvas_text(lv_obj_t* cv, uint8_t* buf, int stride, int w, int h,
                             uint32_t bg, const char* txt, uint32_t fg,
                             bool center, bool bold, float scale = 1.0f) {
    (void)buf; (void)stride; (void)w; (void)h; (void)bg; (void)center; (void)bold; (void)scale;
    if (!cv || !txt) return;
    lv_label_set_text(cv, txt);
    lv_obj_set_style_text_color(cv, lv_color_hex(fg), 0);
}

static lv_obj_t* moto_make_cjk(lv_obj_t* parent, int x, int y, int w, int h,
                               const char* txt, uint32_t fg, uint32_t bg,
                               bool center, bool bold,
                               uint8_t** buf_out, int* stride_out) {
    (void)bg; (void)bold;
    lv_obj_t* l = lv_label_create(parent);
    const lv_font_t* f = &nav_font_cjk_16;
    int lh = ((int)(f)->line_height);
    int hh = h >= lh ? h : lh;
    lv_obj_set_pos(l, x, y);
    lv_obj_set_size(l, w, hh);
    lv_label_set_long_mode(l, center ? LV_LABEL_LONG_CLIP : LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_align(l, center ? LV_TEXT_ALIGN_CENTER : LV_TEXT_ALIGN_LEFT, 0);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(fg), 0);
    lv_obj_set_style_pad_all(l, 0, 0);
    lv_obj_set_style_pad_top(l, h > lh ? (h - lh) / 2 : 0, 0);
    lv_obj_set_style_bg_opa(l, LV_OPA_TRANSP, 0);
    lv_obj_remove_flag(l, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
    lv_label_set_text(l, txt ? txt : "");
    if (buf_out) *buf_out = (uint8_t*)l;
    if (stride_out) *stride_out = w;
    return l;
}

static void cjk_label_font20(lv_obj_t* l, int h) {
    if (!l) return;
    const lv_font_t* f = &nav_font_cjk_20;
    int lh = ((int)(f)->line_height);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_height(l, h >= lh ? h : lh);
    lv_obj_set_style_pad_top(l, h > lh ? (h - lh) / 2 : 0, 0);
}

void* nav_ui_make_cjk_text(void* parent, int x, int y, int w, int h,
                           const char* txt, uint32_t fg, uint32_t bg,
                           bool center, bool bold,
                           uint8_t** buf_out, int* stride_out) {
    return (void*)moto_make_cjk((lv_obj_t*)parent, x, y, w, h, txt, fg, bg,
                                center, bold, buf_out, stride_out);
}

void nav_ui_set_cjk_text(void* cv, uint8_t* buf, int stride, int w, int h,
                         uint32_t bg, const char* txt, uint32_t fg,
                         bool center, bool bold) {
    moto_canvas_text((lv_obj_t*)cv, buf, stride, w, h, bg, txt, fg, center, bold);
}

static void __attribute__((unused)) moto_draw_lyric(uint16_t* dst, int stride, int w, int h, const char* txt) {
    if (!txt || !txt[0]) return;
    uint16_t fg = mc565(MC_SOFT);
    int tw = draw_cjk_text(dst, stride, 4096, h, 0, 0, txt, fg, false);
    if (tw <= w - 10) {
        moto_cjk_center(dst, stride, w, h, txt, fg, true, false);
        return;
    }
    // 超宽拆两行，行内各自居中
    const char* p = txt;
    const char* split_at = txt;
    int acc = 0;
    while (*p) {
        const char* before = p;
        uint32_t cp = utf8_next(&p);
        if (cp < 32) continue;
        const NavGlyph* g = find_glyph((uint16_t)cp);
        int adv = g ? g->adv : 10;
        if (acc + adv > w - 12) break;
        acc += adv;
        split_at = p;
        (void)before;
    }
    char l1[128] = {0};
    int n = (int)(split_at - txt);
    if (n > 120) n = 120;
    if (n > 0) memcpy(l1, txt, n);
    int sub_h = h / 2;
    moto_cjk_center(dst, stride, w, sub_h, l1, fg, true, false);
    if (*split_at) {
        moto_cjk_center(dst + (size_t)sub_h * stride, stride, w, h - sub_h, split_at, fg, true, false);
    }
}

// ---- 纯矢量图标（LV_EVENT_DRAW_MAIN 原生 lv_draw_*，带抗锯齿与圆角线帽） ----
struct VecIconCfg { int id; uint32_t hex; uint32_t bg_hex; };
static VecIconCfg s_vec_cfg[512];
static int s_vec_cfg_cnt = 0;

static void vline_seg(lv_layer_t* layer, lv_color_t col, int width,
                      float x1, float y1, float x2, float y2) {
    lv_draw_line_dsc_t l;
    lv_draw_line_dsc_init(&l);
    l.color = col;
    l.width = width < 1 ? 1 : width;
    l.opa = LV_OPA_COVER;
    l.round_start = 1;
    l.round_end = 1;
    l.p1.x = (lv_value_precise_t)x1; l.p1.y = (lv_value_precise_t)y1;
    l.p2.x = (lv_value_precise_t)x2; l.p2.y = (lv_value_precise_t)y2;
    lv_draw_line(layer, &l);
}

static void vdisc(lv_layer_t* layer, lv_color_t col, float cx, float cy, float dia) {
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.radius = LV_RADIUS_CIRCLE;
    d.bg_color = col;
    d.bg_opa = LV_OPA_COVER;
    d.border_opa = LV_OPA_TRANSP;
    int icx = (int)(cx + 0.5f), icy = (int)(cy + 0.5f);
    int r = (int)(dia * 0.5f + 0.5f);
    if (r < 0) r = 0;
    // 奇数边长 2r+1，几何中心严格落在 (icx, icy)，消除奇偶取整导致的 0.5px 偏心
    lv_area_t a = {icx - r, icy - r, icx + r, icy + r};
    lv_draw_rect(layer, &d, &a);
}

// 圆环用同心圆盘挖空绘制，外/内盘共用同一整数中心与整数半径，四边厚度完全一致
static void vring(lv_layer_t* layer, lv_color_t col, uint32_t bg_hex,
                  float cx, float cy, float dia, float thick) {
    int icx = (int)(cx + 0.5f), icy = (int)(cy + 0.5f);
    int ro = (int)(dia * 0.5f + 0.5f);
    int ri = ro - (int)(thick + 0.5f);
    vdisc(layer, col, (float)icx, (float)icy, (float)(2 * ro));
    if (ri > 0) vdisc(layer, lv_color_hex(bg_hex), (float)icx, (float)icy, (float)(2 * ri));
}

static void vtri(lv_layer_t* layer, lv_color_t col,
                 float x0, float y0, float x1, float y1, float x2, float y2) {
    lv_draw_triangle_dsc_t t;
    lv_draw_triangle_dsc_init(&t);
    t.opa = LV_OPA_COVER;
    t.color = col;
    t.p[0].x = (lv_value_precise_t)x0; t.p[0].y = (lv_value_precise_t)y0;
    t.p[1].x = (lv_value_precise_t)x1; t.p[1].y = (lv_value_precise_t)y1;
    t.p[2].x = (lv_value_precise_t)x2; t.p[2].y = (lv_value_precise_t)y2;
    lv_draw_triangle(layer, &t);
}

static void on_vec_icon_draw(lv_event_t* e) {
    if (lv_event_get_code(e) != LV_EVENT_DRAW_MAIN) return;
    VecIconCfg* cfg = (VecIconCfg*)lv_event_get_user_data(e);
    if (!cfg) return;
    lv_obj_t* obj = lv_event_get_target_obj(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    if (!obj || !layer) return;
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    float lw = (float)lv_area_get_width(&a), lh = (float)lv_area_get_height(&a);
    // 严格用区域实际几何中心 (x1+x2)/2，避免 +1 像素尺寸导致的 0.5px 偏心
    float cx = (float)(a.x1 + a.x2) * 0.5f, cy = (float)(a.y1 + a.y2) * 0.5f;
    float s = (lw < lh ? lw : lh) / 32.0f;
    lv_color_t col = lv_color_hex(cfg->hex);
    switch (cfg->id) {
    case 1: { // WiFi：圆心下移但严格收在 ±14s 内，三道弧 + 底部圆点全部可见且不裁切
        float acy = cy + 6.0f * s;
        int aicx = (int)(cx + 0.5f), aicy = (int)(acy + 0.5f);
        for (int k = 0; k < 3; k++) {
            lv_draw_arc_dsc_t ad;
            lv_draw_arc_dsc_init(&ad);
            ad.color = col;
            ad.width = (int32_t)(2.6f * s + 0.5f);
            ad.rounded = 1;
            ad.center.x = aicx;
            ad.center.y = aicy;
            ad.radius = (uint16_t)((5.5f + k * 4.2f) * s);
            ad.start_angle = 225;
            ad.end_angle = 315;
            ad.opa = LV_OPA_COVER;
            lv_draw_arc(layer, &ad);
        }
        vdisc(layer, col, cx, acy, 5.2f * s);
        break;
    }
    case 2: { // 喇叭 + 两道声波（包围盒居中）
        lv_draw_rect_dsc_t rd;
        lv_draw_rect_dsc_init(&rd);
        rd.radius = 2;
        rd.bg_color = col;
        rd.bg_opa = LV_OPA_COVER;
        rd.border_opa = LV_OPA_TRANSP;
        lv_area_t body = {(int32_t)(cx - 10 * s), (int32_t)(cy - 4.5f * s),
                          (int32_t)(cx - 4 * s), (int32_t)(cy + 4.5f * s)};
        lv_draw_rect(layer, &rd, &body);
        vtri(layer, col, cx - 5 * s, cy - 5 * s, cx + 3 * s, cy - 11 * s, cx + 3 * s, cy + 11 * s);
        int lw2 = (int)(2.4f * s + 0.5f);
        vline_seg(layer, col, lw2, cx + 7 * s, cy - 5 * s, cx + 10 * s, cy);
        vline_seg(layer, col, lw2, cx + 10 * s, cy, cx + 7 * s, cy + 5 * s);
        vline_seg(layer, col, lw2, cx + 11 * s, cy - 9 * s, cx + 15 * s, cy);
        vline_seg(layer, col, lw2, cx + 15 * s, cy, cx + 11 * s, cy + 9 * s);
        break;
    }
    case 3: { // 太阳亮度：圆盘 + 8 光芒（光芒与圆盘保持均匀 2.5s 间距）
        vdisc(layer, col, cx, cy, 14.0f * s);
        for (int k = 0; k < 8; k++) {
            float ang = (float)(k * 45) * 0.01745329f;
            float c = cosf(ang), sn = sinf(ang);
            vline_seg(layer, col, (int)(2.4f * s + 0.5f),
                      cx + c * 9.5f * s, cy + sn * 9.5f * s,
                      cx + c * 13.5f * s, cy + sn * 13.5f * s);
        }
        break;
    }
    case 4: // 上一曲 |<
        vline_seg(layer, col, (int)(3.0f * s + 0.5f), cx - 11 * s, cy - 9 * s, cx - 11 * s, cy + 9 * s);
        vtri(layer, col, cx - 8 * s, cy, cx + 10 * s, cy - 10 * s, cx + 10 * s, cy + 10 * s);
        break;
    case 5: // 下一曲 >|
        vline_seg(layer, col, (int)(3.0f * s + 0.5f), cx + 11 * s, cy - 9 * s, cx + 11 * s, cy + 9 * s);
        vtri(layer, col, cx + 8 * s, cy, cx - 10 * s, cy - 10 * s, cx - 10 * s, cy + 10 * s);
        break;
    case 6: // 播放三角（视觉重心居中）
        vtri(layer, col, cx - 7.5f * s, cy - 11 * s, cx + 10.5f * s, cy, cx - 7.5f * s, cy + 11 * s);
        break;
    case 7: // 暂停双竖条（圆头）
        vline_seg(layer, col, (int)(5.5f * s + 0.5f), cx - 6.5f * s, cy - 10 * s, cx - 6.5f * s, cy + 10 * s);
        vline_seg(layer, col, (int)(5.5f * s + 0.5f), cx + 6.5f * s, cy - 10 * s, cx + 6.5f * s, cy + 10 * s);
        break;
    case 8: // 关闭 X
        vline_seg(layer, col, (int)(2.8f * s + 0.5f), cx - 7 * s, cy - 7 * s, cx + 7 * s, cy + 7 * s);
        vline_seg(layer, col, (int)(2.8f * s + 0.5f), cx + 7 * s, cy - 7 * s, cx - 7 * s, cy + 7 * s);
        break;
    case 9: // 音符占位
        vline_seg(layer, col, (int)(3.2f * s + 0.5f), cx + 3 * s, cy - 11 * s, cx + 3 * s, cy + 5 * s);
        vline_seg(layer, col, (int)(3.0f * s + 0.5f), cx + 3 * s, cy - 11 * s, cx + 12 * s, cy - 6 * s);
        vdisc(layer, col, cx - 1 * s, cy + 6 * s, 11 * s);
        break;
    case 10: { // 小智 AI：同心正圆环 + 双眼对称
        vring(layer, col, cfg->bg_hex, cx, cy, 27.0f * s, 2.8f * s);
        vdisc(layer, col, cx - 4.5f * s, cy - 0.5f * s, 3.0f * s);
        vdisc(layer, col, cx + 4.5f * s, cy - 0.5f * s, 3.0f * s);
        break;
    }
    case 11: { // 音乐双音符（整体墨迹包围盒中心严格为 cx, cy）
        int lw = (int)(2.6f * s + 0.5f);
        vline_seg(layer, col, lw, cx - 6 * s, cy + 7 * s, cx - 6 * s, cy - 8 * s);
        vline_seg(layer, col, lw, cx - 6 * s, cy - 8 * s, cx + 10 * s, cy - 11 * s);
        vline_seg(layer, col, lw, cx + 10 * s, cy - 11 * s, cx + 10 * s, cy + 4 * s);
        vdisc(layer, col, cx - 9 * s, cy + 7.5f * s, 7.2f * s);
        vdisc(layer, col, cx + 7 * s, cy + 4.5f * s, 7.2f * s);
        break;
    }
    case 12: { // 相册：相框 + 山 + 太阳（居中对称）
        int lw = (int)(2.4f * s + 0.5f);
        vline_seg(layer, col, lw, cx - 12 * s, cy - 9 * s, cx + 12 * s, cy - 9 * s);
        vline_seg(layer, col, lw, cx + 12 * s, cy - 9 * s, cx + 12 * s, cy + 9 * s);
        vline_seg(layer, col, lw, cx + 12 * s, cy + 9 * s, cx - 12 * s, cy + 9 * s);
        vline_seg(layer, col, lw, cx - 12 * s, cy + 9 * s, cx - 12 * s, cy - 9 * s);
        vline_seg(layer, col, lw, cx - 9.5f * s, cy + 5 * s, cx - 3 * s, cy - 1.5f * s);
        vline_seg(layer, col, lw, cx - 3 * s, cy - 1.5f * s, cx + 2 * s, cy + 3.5f * s);
        vline_seg(layer, col, lw, cx + 2 * s, cy + 3.5f * s, cx + 5.5f * s, cy + 0.5f * s);
        vline_seg(layer, col, lw, cx + 5.5f * s, cy + 0.5f * s, cx + 9.5f * s, cy + 4 * s);
        vdisc(layer, col, cx + 5.5f * s, cy - 4.5f * s, 4.4f * s);
        break;
    }
    case 13: { // 导航指针（左右严格对称的双三角导航箭头，朝上）
        vtri(layer, col, cx, cy - 13 * s, cx + 10 * s, cy + 10 * s, cx, cy + 4.5f * s);
        vtri(layer, col, cx, cy - 13 * s, cx, cy + 4.5f * s, cx - 10 * s, cy + 10 * s);
        break;
    }
    case 14: { // 设置齿轮：外圈半径 9s，8 齿从 6s 起（压住外圈）画到 13s，绝不脱开
        int lw = (int)(3.0f * s + 0.5f);
        for (int k = 0; k < 8; k++) {
            float a = (float)(k * 45) * 0.01745329f;
            vline_seg(layer, col, lw,
                      cx + cosf(a) * 6.0f * s, cy + sinf(a) * 6.0f * s,
                      cx + cosf(a) * 13.0f * s, cy + sinf(a) * 13.0f * s);
        }
        // 圆盘填补齿根与外圈交叠区，再挖同心内孔形成标准齿轮
        vdisc(layer, col, cx, cy, 18.0f * s);
        vdisc(layer, lv_color_hex(cfg->bg_hex), cx, cy, 10.0f * s);
        break;
    }
    case 15: { // 传图传歌上传箭头 + 托盘（上下居中）
        int lw = (int)(2.6f * s + 0.5f);
        vline_seg(layer, col, lw, cx, cy + 2 * s, cx, cy - 11 * s);
        vline_seg(layer, col, lw, cx, cy - 11 * s, cx - 6.5f * s, cy - 4.5f * s);
        vline_seg(layer, col, lw, cx, cy - 11 * s, cx + 6.5f * s, cy - 4.5f * s);
        vline_seg(layer, col, lw, cx - 11 * s, cy + 1 * s, cx - 11 * s, cy + 10 * s);
        vline_seg(layer, col, lw, cx - 11 * s, cy + 10 * s, cx + 11 * s, cy + 10 * s);
        vline_seg(layer, col, lw, cx + 11 * s, cy + 10 * s, cx + 11 * s, cy + 1 * s);
        break;
    }
    case 16: { // 重扫 TF：双圆弧与箭头同一半径 r=10s，切向箭头严格落在弧端
        float r = 10.0f * s;
        int aicx = (int)(cx + 0.5f), aicy = (int)(cy + 0.5f);
        for (int k = 0; k < 2; k++) {
            float st = k == 0 ? 30.0f : 210.0f;
            float en = k == 0 ? 150.0f : 330.0f;
            lv_draw_arc_dsc_t ad;
            lv_draw_arc_dsc_init(&ad);
            ad.color = col; ad.width = (int32_t)(2.8f * s + 0.5f); ad.rounded = 1;
            ad.center.x = aicx; ad.center.y = aicy;
            ad.radius = (uint16_t)(r + 0.5f);
            ad.start_angle = (int)st; ad.end_angle = (int)en - 8; ad.opa = LV_OPA_COVER;
            lv_draw_arc(layer, &ad);
            // 端点切向三角箭头（与圆弧完全相切衔接）
            float a = en * 0.01745329f;
            float ca = cosf(a), sa = sinf(a);
            float tipx = cx + ca * r - sa * 7.0f * s, tipy = cy + sa * r + ca * 7.0f * s;
            float b1x = cx + ca * (r - 4.8f * s), b1y = cy + sa * (r - 4.8f * s);
            float b2x = cx + ca * (r + 4.8f * s), b2y = cy + sa * (r + 4.8f * s);
            vtri(layer, col, tipx, tipy, b1x, b1y, b2x, b2y);
        }
        break;
    }
    case 17: { // 设备信息：同心正圆环 + 居中 i（点与竖线同轴）
        vring(layer, col, cfg->bg_hex, cx, cy, 26.0f * s, 2.6f * s);
        vdisc(layer, col, cx, cy - 6 * s, 3.6f * s);
        vline_seg(layer, col, (int)(3.2f * s + 0.5f), cx, cy - 1 * s, cx, cy + 7.5f * s);
        break;
    }
    default:
        break;
    }
}

static lv_obj_t* make_vec_icon(lv_obj_t* parent, int x, int y, int w, int h,
                               int icon_id, uint32_t color_hex) {
    if (s_vec_cfg_cnt >= 512) s_vec_cfg_cnt = 6; // 512 槽位绰绰有余，溢出保护时跳过音乐前 6 个常驻图标
    VecIconCfg* cfg = &s_vec_cfg[s_vec_cfg_cnt++];
    cfg->id = icon_id;
    cfg->hex = color_hex;
    cfg->bg_hex = MC_CARD;
    lv_obj_t* o = make_rect(parent, x, y, w, h, MC_BG, 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_TRANSP, LV_STATE_PRESSED);
    lv_obj_add_event_cb(o, on_vec_icon_draw, LV_EVENT_DRAW_MAIN, cfg);
    return o;
}

static inline int dsc_adv(const lv_font_glyph_dsc_t& gd) { return (int)gd.adv_w; }
static int s_turn_icon_ti = 2;
static bool s_turn_near = false;
static void on_turn_icon_draw(lv_event_t* e) {
    if (lv_event_get_code(e) != LV_EVENT_DRAW_MAIN) return;
    lv_obj_t* obj = lv_event_get_target_obj(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    if (!obj || !layer) return;
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    float cx = (float)a.x1 + (float)lv_area_get_width(&a) * 0.5f;
    float cy = (float)a.y1 + (float)lv_area_get_height(&a) * 0.5f + 2.0f;
    float s = (float)lv_area_get_width(&a) / 66.0f;
    lv_color_t col = lv_color_hex(s_turn_near ? MC_ICE : MC_WHITE); // 近场橙色高亮，远场主题主字色（浅底深字）
    int w = (int)(8.5f * s + 0.5f);
    int ti = s_turn_icon_ti;
    if (ti == 0) { // 右转
        vline_seg(layer, col, w, cx - 15 * s, cy + 19 * s, cx - 15 * s, cy - 6 * s);
        vline_seg(layer, col, w, cx - 15 * s, cy - 6 * s, cx + 8 * s, cy - 6 * s);
        vtri(layer, col, cx + 5 * s, cy - 19 * s, cx + 23 * s, cy - 6 * s, cx + 5 * s, cy + 7 * s);
    } else if (ti == 1) { // 左转
        vline_seg(layer, col, w, cx + 15 * s, cy + 19 * s, cx + 15 * s, cy - 6 * s);
        vline_seg(layer, col, w, cx + 15 * s, cy - 6 * s, cx - 8 * s, cy - 6 * s);
        vtri(layer, col, cx - 5 * s, cy - 19 * s, cx - 23 * s, cy - 6 * s, cx - 5 * s, cy + 7 * s);
    } else if (ti == 3) { // 掉头 U 型
        vline_seg(layer, col, w, cx + 12 * s, cy + 19 * s, cx + 12 * s, cy - 4 * s);
        vline_seg(layer, col, w, cx + 12 * s, cy - 4 * s, cx + 8 * s, cy - 15 * s);
        vline_seg(layer, col, w, cx + 8 * s, cy - 15 * s, cx, cy - 18 * s);
        vline_seg(layer, col, w, cx, cy - 18 * s, cx - 8 * s, cy - 15 * s);
        vline_seg(layer, col, w, cx - 8 * s, cy - 15 * s, cx - 12 * s, cy - 4 * s);
        vline_seg(layer, col, w, cx - 12 * s, cy - 4 * s, cx - 12 * s, cy + 2 * s);
        vtri(layer, col, cx - 22 * s, cy - 1 * s, cx - 2 * s, cy - 1 * s, cx - 12 * s, cy + 13 * s);
    } else if (ti == 4) { // 到达旗
        vline_seg(layer, col, (int)(5.0f * s + 0.5f), cx - 11 * s, cy - 20 * s, cx - 11 * s, cy + 19 * s);
        vtri(layer, col, cx - 5 * s, cy - 18 * s, cx + 19 * s, cy - 8 * s, cx - 5 * s, cy + 2 * s);
    } else { // 直行
        vline_seg(layer, col, w, cx, cy + 19 * s, cx, cy - 6 * s);
        vtri(layer, col, cx - 13 * s, cy - 5 * s, cx, cy - 22 * s, cx + 13 * s, cy - 5 * s);
    }
}

static lv_obj_t* make_turn_icon(lv_obj_t* parent, int x, int y, int w, int h) {
    lv_obj_t* o = make_rect(parent, x, y, w, h, MC_CARD, 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_TRANSP, LV_STATE_PRESSED);
    lv_obj_add_event_cb(o, on_turn_icon_draw, LV_EVENT_DRAW_MAIN, nullptr);
    return o;
}

// 罗盘圆钮绘制：外细环 + 红北极针/灰南极针，北向与当前地图投影同步
static void on_orient_compass_draw(lv_event_t* e) {
    if (lv_event_get_code(e) != LV_EVENT_DRAW_MAIN) return;
    lv_obj_t* obj = lv_event_get_target_obj(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    if (!obj || !layer) return;
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    float cx = ((float)a.x1 + (float)a.x2) * 0.5f;
    float cy = ((float)a.y1 + (float)a.y2) * 0.5f;
    float nx, ny;
    if (g_north_up) { nx = 0.0f; ny = -1.0f; }
    else {
        float rad = g_hdg_for_compass * 0.0174532925f;
        nx = -sinf(rad); ny = -cosf(rad);
    }
    lv_draw_line_dsc_t ln;
    lv_draw_line_dsc_init(&ln);
    ln.width = 3; ln.opa = LV_OPA_COVER; ln.round_start = 1; ln.round_end = 1;
    ln.color = lv_color_hex(MC_QUIET);
    ln.p1.x = (lv_value_precise_t)cx; ln.p1.y = (lv_value_precise_t)cy;
    ln.p2.x = (lv_value_precise_t)(cx - nx * 9.0f); ln.p2.y = (lv_value_precise_t)(cy - ny * 9.0f);
    lv_draw_line(layer, &ln);
    ln.color = lv_color_hex(0xFF4B43);
    ln.p2.x = (lv_value_precise_t)(cx + nx * 11.0f); ln.p2.y = (lv_value_precise_t)(cy + ny * 11.0f);
    lv_draw_line(layer, &ln);
    vdisc(layer, lv_color_hex(MC_QUIET), cx, cy, 3);
}

// 速度 270 度弧表盘（StopWatch createArcGauge 风格，底部开口）
static void on_speed_dial_draw(lv_event_t* e) {
    if (lv_event_get_code(e) != LV_EVENT_DRAW_MAIN) return;
    lv_obj_t* obj = lv_event_get_target_obj(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    if (!obj || !layer) return;
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    lv_draw_arc_dsc_t arc;
    lv_draw_arc_dsc_init(&arc);
    float dlw = (float)lv_area_get_width(&a), dlh = (float)lv_area_get_height(&a);
    arc.center.x = (lv_value_precise_t)(a.x1 + (int)(dlw * 0.5f + 0.5f));
    arc.center.y = (lv_value_precise_t)(a.y1 + (int)(dlh * 0.5f + 0.5f));
    arc.radius = (uint16_t)((dlw < dlh ? dlw : dlh) * 0.5f - 8.0f + 0.5f);
    arc.width = 7;
    arc.rounded = 1;
    arc.opa = LV_OPA_COVER;
    arc.color = lv_color_hex(MC_PANEL);
    arc.start_angle = 135; arc.end_angle = 360;
    lv_draw_arc(layer, &arc);
    arc.start_angle = 0; arc.end_angle = 45;
    lv_draw_arc(layer, &arc);

    float p = (float)g_speed_val / 120.0f;
    if (p > 1.0f) p = 1.0f;
    if (p < 0.0f) p = 0.0f;
    float span = 270.0f * p;
    if (span >= 2.0f) {
        arc.color = lv_color_hex(MC_ICE);
        if (135.0f + span <= 360.0f) {
            arc.start_angle = 135; arc.end_angle = (lv_value_precise_t)(135.0f + span);
            lv_draw_arc(layer, &arc);
        } else {
            arc.start_angle = 135; arc.end_angle = 360;
            lv_draw_arc(layer, &arc);
            arc.start_angle = 0; arc.end_angle = (lv_value_precise_t)(span - 225.0f);
            lv_draw_arc(layer, &arc);
        }
    }
}

static void blend_px565(uint16_t* dst, uint16_t fg, uint16_t bg, uint8_t a8) {
    if (a8 == 0) return;
    uint32_t r0 = (bg >> 11) & 0x1F, g0 = (bg >> 5) & 0x3F, b0 = bg & 0x1F;
    uint32_t r1 = (fg >> 11) & 0x1F, g1 = (fg >> 5) & 0x3F, b1 = fg & 0x1F;
    uint32_t a = a8, ia = 255 - a;
    uint32_t r = (r0 * ia + r1 * a) / 255, g = (g0 * ia + g1 * a) / 255, b = (b0 * ia + b1 * a) / 255;
    *dst = (uint16_t)((r << 11) | (g << 5) | b);
}

// StopWatch espMoto 字模放大抗锯齿法：16px 4bpp 字模双线性放大 + smoothstep 锐化
static void __attribute__((unused)) draw_sw_big_num(uint8_t* buf, int stride_px, int w, int h, const char* txt,
                            float scale, uint32_t fg_hex, uint32_t bg_hex) {
    uint16_t bg565 = mc565(bg_hex), fg565 = mc565(fg_hex);
    uint16_t* base = (uint16_t*)buf;
    int usable_w = stride_px > w ? w : stride_px; (void)usable_w;
    for (int y = 0; y < h; y++) {
        uint16_t* row = base + (size_t)y * stride_px;
        for (int x = 0; x < w; x++) row[x] = bg565;
    }
    if (!txt || !txt[0]) return;

    const lv_font_t* font = &font_noto_sans_basic_16_4;
    const lv_font_fmt_txt_dsc_t* fdsc = (const lv_font_fmt_txt_dsc_t*)font->dsc;
    if (!font->get_glyph_dsc || !fdsc || fdsc->bpp != 4 ||
        fdsc->bitmap_format != LV_FONT_FMT_TXT_PLAIN || !fdsc->glyph_bitmap) {
        return;
    }

    float total_adv = 0.0f;
    float min_top = 1e9f, max_bot = -1e9f;
    const char* p = txt;
    int nch = 0;
    while (*p && nch < 24) {
        uint32_t cp = (uint8_t)(*p++);
        lv_font_glyph_dsc_t gd;
        if (!font->get_glyph_dsc(font, &gd, cp, 0) || gd.box_w == 0 || gd.box_h == 0) {
            total_adv += 9.0f * scale; nch++; continue;
        }
        float t = (float)gd.ofs_y * scale;
        float b = (float)(gd.ofs_y + gd.box_h) * scale;
        if (t < min_top) min_top = t;
        if (b > max_bot) max_bot = b;
        total_adv += (float)dsc_adv(gd) * scale + 1.5f * scale;
        nch++;
    }
    if (nch == 0) return;
    if (min_top > max_bot) { min_top = 0; max_bot = 32 * scale; }
    float pen_x = ((float)w - total_adv) * 0.5f;
    if (pen_x < 0) pen_x = 0;
    float y0 = ((float)h - (max_bot - min_top)) * 0.5f - min_top;

    p = txt;
    int guard = 0;
    while (*p && guard++ < 24) {
        uint32_t cp = (uint8_t)(*p++);
        lv_font_glyph_dsc_t gd;
        if (!font->get_glyph_dsc(font, &gd, cp, 0) || gd.box_w == 0 || gd.box_h == 0) {
            pen_x += 9.0f * scale; continue;
        }
        const lv_font_fmt_txt_glyph_dsc_t* fgd = &fdsc->glyph_dsc[gd.gid.index];
        int bw = gd.box_w, bh = gd.box_h;
        if (bw > 40 || bh > 40 || bw <= 0 || bh <= 0) { pen_x += (float)dsc_adv(gd) * scale + 2; continue; }

        static uint8_t s_alpha[1600];
        memset(s_alpha, 0, sizeof(s_alpha));
        const uint8_t* src = fdsc->glyph_bitmap + fgd->bitmap_index;
        int rb_bytes = (gd.stride > 0) ? gd.stride : ((fdsc->stride > 0) ? fdsc->stride : ((bw + 1) / 2));
        if (rb_bytes * bh > 1200) { pen_x += (float)dsc_adv(gd) * scale + 2; continue; }
        for (int yy = 0; yy < bh; yy++) {
            const uint8_t* srow = src + yy * rb_bytes;
            for (int xx = 0; xx < bw; xx++) {
                uint8_t byte_v = srow[xx >> 1];
                uint8_t v = ((xx & 1) == 0) ? ((byte_v >> 4) & 0x0F) : (byte_v & 0x0F);
                s_alpha[yy * bw + xx] = (uint8_t)(v * 17);
            }
        }
        int dst_x0 = (int)(pen_x + (float)gd.ofs_x * scale);
        int dst_y0 = (int)(y0 + (float)gd.ofs_y * scale);
        int dst_x1 = dst_x0 + (int)ceilf((float)bw * scale);
        int dst_y1 = dst_y0 + (int)ceilf((float)bh * scale);
        for (int py = dst_y0; py < dst_y1; py++) {
            if (py < 0 || py >= h) continue;
            uint16_t* row = base + (size_t)py * stride_px;
            float sy = ((float)(py - dst_y0) + 0.5f) / scale - 0.5f;
            if (sy < 0) sy = 0;
            if (sy > bh - 1) sy = (float)(bh - 1);
            int ylo = (int)sy, yhi = ylo + 1 < bh ? ylo + 1 : ylo;
            float fy = sy - ylo;
            for (int px = dst_x0; px < dst_x1; px++) {
                if (px < 0 || px >= w) continue;
                float sx = ((float)(px - dst_x0) + 0.5f) / scale - 0.5f;
                if (sx < 0) sx = 0;
                if (sx > bw - 1) sx = (float)(bw - 1);
                int xlo = (int)sx, xhi = xlo + 1 < bw ? xlo + 1 : xlo;
                float fx = sx - xlo;
                float v0 = s_alpha[ylo * bw + xlo] + (s_alpha[ylo * bw + xhi] - s_alpha[ylo * bw + xlo]) * fx;
                float v1 = s_alpha[yhi * bw + xlo] + (s_alpha[yhi * bw + xhi] - s_alpha[yhi * bw + xlo]) * fx;
                float a = v0 + (v1 - v0) * fy;
                float t = (a - 70.0f) / (190.0f - 70.0f);
                if (t < 0.0f) t = 0.0f;
                if (t > 1.0f) t = 1.0f;
                float sm = t * t * (3.0f - 2.0f * t);
                blend_px565(&row[px], fg565, bg565, (uint8_t)(sm * 255.0f + 0.5f));
            }
        }
        pen_x += (float)dsc_adv(gd) * scale + 1.5f * scale;
    }
}

static lv_obj_t* moto_round_btn(lv_obj_t* parent, int x, int y, int d,
                                uint32_t bg, uint32_t border, int bw) {
    lv_obj_t* b = make_rect(parent, x, y, d, d, bg, LV_RADIUS_CIRCLE);
    moto_style_obj(b, bg, border, bw, LV_RADIUS_CIRCLE);
    lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
    return b;
}

// ---- 音乐页（MOTO 矢量风格：冰青圆环封面框 + 石墨圆钮 + 白色主播放钮 + 矢量图标） ----
static void music_exec_cmd(int cmd) {
    if (nav_tf_is_source()) {
        nav_tf_music_cmd(cmd);
        g_music_dirty = true;
        return;
    }
    if (g_music_title[0] == '\0' && nav_tf_has_songs()) {
        nav_tf_start_from_ui(cmd);
        g_music_dirty = true;
        return;
    }
    if (cmd >= 1 && cmd <= 3) nav_ble_send_music_cmd((uint8_t)cmd);
}

static void on_music_cmd(lv_event_t* e) {
    music_exec_cmd((int)(intptr_t)lv_event_get_user_data(e));
}

#define MUSIC_CW 140
#define MUSIC_CH 140

static void music_draw_tf_cover(void) {
    if (g_music_cover && g_music_cover_buf) {
        nav_tf_draw_viz((uint16_t*)g_music_cover_buf, MUSIC_CW, MUSIC_CH);
        lv_obj_invalidate(g_music_cover);
    }
    if (g_music_note_ph) lv_obj_add_flag(g_music_note_ph, LV_OBJ_FLAG_HIDDEN);
}

static void music_update_tf_live(void) {
    if (!g_music_prog_bg || !nav_tf_is_source()) return;
    uint32_t pos = nav_tf_pos_ms(), dur = nav_tf_dur_ms();
    int w = (dur > 0) ? (int)((uint64_t)pos * 280ULL / (uint64_t)dur) : 0;
    if (w < 0) w = 0;
    if (w > 280) w = 280;
    if (lv_obj_get_width(g_music_prog_fill) != w) lv_obj_set_width(g_music_prog_fill, w);
    uint32_t ps = pos / 1000, ds = dur / 1000;
    char tb[40];
    snprintf(tb, sizeof(tb), "%02lu:%02lu / %02lu:%02lu", (unsigned long)(ps / 60), (unsigned long)(ps % 60),
             (unsigned long)(ds / 60), (unsigned long)(ds % 60));
    static char s_last_mtime[40] = "";
    if (strcmp(s_last_mtime, tb) != 0) {
        snprintf(s_last_mtime, sizeof(s_last_mtime), "%s", tb);
        moto_canvas_text(g_music_time_lbl, g_music_time_buf, g_music_time_stride, 280, 16,
                         MC_BG, tb, MC_QUIET, true, false);
    }
    static uint32_t last_viz_ms = 0;
    uint32_t nowm = now_ms();
    if (nowm - last_viz_ms > 600) { last_viz_ms = nowm; music_draw_tf_cover(); }
}

static void music_redraw(void) {
    bool tf_src = nav_tf_is_source();
    bool disp_playing = tf_src ? nav_tf_is_playing() : g_music_playing;
    if (tf_src) {
        music_draw_tf_cover();
    } else if (g_music_cover && g_music_cover_buf) {
        uint16_t* dst = (uint16_t*)g_music_cover_buf;
        for (int y = 0; y < MUSIC_CH; y++) {
            int sy = y * 64 / MUSIC_CH;
            uint16_t* row = dst + (size_t)y * g_music_cover_stride;
            for (int x = 0; x < MUSIC_CW; x++) {
                int sx = x * 64 / MUSIC_CW;
                row[x] = g_music_has_cover ? g_music_cover565[sy * 64 + sx] : mc565(MC_CARD);
            }
        }
        lv_obj_invalidate(g_music_cover);
        if (g_music_note_ph) {
            if (g_music_has_cover) lv_obj_add_flag(g_music_note_ph, LV_OBJ_FLAG_HIDDEN);
            else lv_obj_remove_flag(g_music_note_ph, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (g_music_cover_ring) {
        lv_obj_set_style_border_color(g_music_cover_ring,
                                      lv_color_hex(disp_playing ? MC_ICE : MC_GRAF), 0);
    }
    if (g_music_dot) {
        lv_obj_set_style_bg_color(g_music_dot,
                                  lv_color_hex(disp_playing ? MC_GREEN : MC_QUIET), 0);
    }
    if (g_music_play_icon && g_music_pause_icon) {
        if (disp_playing) {
            lv_obj_add_flag(g_music_play_icon, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(g_music_pause_icon, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_remove_flag(g_music_play_icon, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(g_music_pause_icon, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (g_music_src_lbl) {
        moto_canvas_text(g_music_src_lbl, g_music_src_buf, g_music_src_stride, 132, 22,
                         MC_BG, tf_src ? "TF LOCAL" : "PHONE MUSIC", tf_src ? MC_ICE : MC_QUIET, false, false);
    }
    moto_canvas_text(g_music_title_c, g_music_title_buf, g_music_title_stride, 300, 26,
                     MC_BG, tf_src ? nav_tf_title() : (g_music_title[0] ? g_music_title : "未播放音乐"), MC_WHITE, true, true);
    moto_canvas_text(g_music_artist_c, g_music_artist_buf, g_music_artist_stride, 300, 22,
                     MC_BG, tf_src ? nav_tf_subtitle() : (g_music_artist[0] ? g_music_artist : "手机蓝牙音乐"), MC_QUIET, true, false);
    moto_canvas_text(g_music_lyric_c, g_music_lyric_buf, g_music_lyric_stride, 300, 40, MC_BG,
                     tf_src ? nav_tf_lyric() : g_music_lyric, MC_ICE, true, false);
    if (g_music_prog_bg && g_music_prog_fill && g_music_time_lbl) {
        if (tf_src) {
            lv_obj_remove_flag(g_music_prog_bg, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(g_music_prog_fill, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(g_music_time_lbl, LV_OBJ_FLAG_HIDDEN);
            music_update_tf_live();
        } else {
            lv_obj_add_flag(g_music_prog_bg, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(g_music_prog_fill, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(g_music_time_lbl, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static void build_music_layer(lv_obj_t* scr) {
    if (g_music_layer || !scr) return;
    g_music_layer = make_rect(scr, 0, 0, NAV_W, NAV_H, MC_BG, 0);
    moto_style_obj(g_music_layer, MC_BG, MC_BG, 0, 0);
    lv_obj_move_to_index(g_music_layer, -1);
    lv_obj_add_flag(g_music_layer, LV_OBJ_FLAG_HIDDEN);

    // 顶部：状态圆点 + 字距拉开的英文源标签 + 石墨圆形关闭钮
    g_music_dot = make_rect(g_music_layer, 24, 24, 8, 8, MC_GREEN, LV_RADIUS_CIRCLE);
    moto_style_obj(g_music_dot, MC_GREEN, MC_GREEN, 0, LV_RADIUS_CIRCLE);
    g_music_src_lbl = moto_make_cjk(g_music_layer, 40, 15, 132, 22, "PHONE MUSIC",
                                    MC_QUIET, MC_BG, false, false, &g_music_src_buf, &g_music_src_stride);

    g_music_close_btn = moto_round_btn(g_music_layer, 274, 10, 32, MC_PANEL, MC_GRAF, 1);
    make_vec_icon(g_music_close_btn, 8, 8, 16, 16, 8, MC_WHITE);

    // 封面外框（播放中冰青边，暂停石墨边）+ 140x140 封面 + 无封面音符占位图标
    g_music_cover_ring = make_rect(g_music_layer, 78, 48, 164, 164, MC_CARD, 22);
    moto_style_obj(g_music_cover_ring, MC_CARD, MC_GRAF, 4, 22);
    g_music_cover = moto_make_canvas(g_music_layer, &g_music_cover_buf, &g_music_cover_stride,
                                     90, 60, MUSIC_CW, MUSIC_CH);
    g_music_note_ph = make_vec_icon(g_music_layer, 125, 95, 70, 70, 9, MC_ICE);

    g_music_title_c = moto_make_cjk(g_music_layer, 10, 224, 300, 26, "", MC_WHITE, MC_BG,
                                    true, true, &g_music_title_buf, &g_music_title_stride);
    cjk_label_font20(g_music_title_c, 26);
    g_music_artist_c = moto_make_cjk(g_music_layer, 10, 254, 300, 22, "", MC_QUIET, MC_BG,
                                     true, false, &g_music_artist_buf, &g_music_artist_stride);
    g_music_lyric_c = moto_make_cjk(g_music_layer, 10, 280, 300, 40, "", MC_ICE, MC_BG,
                                    true, false, &g_music_lyric_buf, &g_music_lyric_stride);
    lv_label_set_long_mode(g_music_lyric_c, LV_LABEL_LONG_WRAP);
    lv_obj_set_height(g_music_lyric_c, LV_SIZE_CONTENT);
    lv_obj_set_style_pad_top(g_music_lyric_c, 0, 0);

    // MOTO 布局：两侧石墨圆钮，中间大号暖白圆形播放键（纯矢量图标，不用文字符号）
    s_music_btns[0] = moto_round_btn(g_music_layer, 26, 342, 58, MC_PANEL, MC_GRAF, 1);
    lv_obj_add_event_cb(s_music_btns[0], on_music_cmd, LV_EVENT_CLICKED, (void*)(intptr_t)1);
    make_vec_icon(s_music_btns[0], 16, 16, 26, 26, 4, MC_WHITE);

    s_music_btns[1] = moto_round_btn(g_music_layer, 123, 334, 74, MC_ICE, MC_ICE, 0);
    lv_obj_add_event_cb(s_music_btns[1], on_music_cmd, LV_EVENT_CLICKED, (void*)(intptr_t)2);
    g_music_play_icon  = make_vec_icon(s_music_btns[1], 22, 22, 30, 30, 6, MC_ON_ICE);
    g_music_pause_icon = make_vec_icon(s_music_btns[1], 22, 22, 30, 30, 7, MC_ON_ICE);

    s_music_btns[2] = moto_round_btn(g_music_layer, 236, 342, 58, MC_PANEL, MC_GRAF, 1);
    lv_obj_add_event_cb(s_music_btns[2], on_music_cmd, LV_EVENT_CLICKED, (void*)(intptr_t)3);
    make_vec_icon(s_music_btns[2], 16, 16, 26, 26, 5, MC_WHITE);

    g_music_prog_bg = make_rect(g_music_layer, 20, 410, 280, 4, MC_GRAF, 2);
    lv_obj_remove_flag(g_music_prog_bg, LV_OBJ_FLAG_CLICKABLE);
    g_music_prog_fill = make_rect(g_music_layer, 20, 410, 0, 4, MC_ICE, 2);
    lv_obj_remove_flag(g_music_prog_fill, LV_OBJ_FLAG_CLICKABLE);
    g_music_time_lbl = moto_make_cjk(g_music_layer, 20, 414, 280, 20, "00:00 / 00:00",
                                     MC_QUIET, MC_BG, true, false, &g_music_time_buf, &g_music_time_stride);
    lv_obj_add_flag(g_music_prog_bg, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(g_music_prog_fill, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(g_music_time_lbl, LV_OBJ_FLAG_HIDDEN);

    moto_make_cjk(g_music_layer, 8, 434, 304, 22, "点左上切源 · 右上返回 · 封面滑切歌", MC_QUIET, MC_BG,
                  true, false, nullptr, nullptr);
    music_redraw();
}

// 方形 320x480 竖屏不重叠网格布局（已按真实位图尺寸逐行核算 y 区间）：
// 顶栏 10..36 | 箭头 42..142 | 大数字 146..208 | 字幕 212..236 | 地图 240..372 | 提示 376..404 | 卡片 410..456 | 底栏 460..477
static void build_layer(lv_timer_t* /*timer*/) {
    if (g_layer) return;
    nav_diag_mark(30, 0);
    ensure_theme_loaded();
    init_colors();

    lv_obj_t* scr = lv_screen_active();
    apply_home_wallpaper(scr);

    g_layer = lv_obj_create(scr);
    lv_obj_set_size(g_layer, NAV_W, NAV_H);
    lv_obj_set_pos(g_layer, 0, 0);
    lv_obj_set_style_bg_color(g_layer, lv_color_hex(MC_MAP_BG), 0);
    lv_obj_set_style_bg_opa(g_layer, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_layer, 0, 0);
    lv_obj_set_style_pad_all(g_layer, 0, 0);
    lv_obj_set_style_radius(g_layer, 0, 0);
    lv_obj_remove_flag(g_layer, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(g_layer, LV_OBJ_FLAG_CLICKABLE);

    g_map_card = make_rect(g_layer, 0, 0, NAV_W, NAV_H, MC_MAP_BG, 0);
    lv_obj_set_style_border_width(g_map_card, 0, 0);
    lv_obj_remove_flag(g_map_card, LV_OBJ_FLAG_CLICKABLE);

    g_map_obj = lv_obj_create(g_map_card);
    lv_obj_remove_style_all(g_map_obj);
    lv_obj_remove_flag(g_map_obj, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(g_map_obj, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_pos(g_map_obj, 0, 0);
    lv_obj_set_size(g_map_obj, lv_pct(100), lv_pct(100));
    lv_obj_add_event_cb(g_map_obj, on_map_draw, LV_EVENT_DRAW_MAIN, nullptr);
    lv_obj_add_event_cb(g_map_obj, on_map_double_click, LV_EVENT_DOUBLE_CLICKED, nullptr);

    // 1) 顶部 StopWatch 转向主卡：通栏 300x104，深面板 #12151C + 1px #262C38
    lv_obj_t* badge = make_rect(g_layer, 10, 10, 300, 104, MC_CARD, 20);
    moto_style_obj(badge, MC_CARD, MC_GRAF, 2, 20);

    s_turn_icon_ti = 2;
    g_turn_icon = make_turn_icon(badge, 10, 14, 66, 72);

    // 大号 30px Noto Sans 原生抗锯齿距离数字（与路名左对齐 x=88，跟 MOTO 大数字层级一致）
    g_dist_big_c = moto_make_cjk(badge, 88, 8, 204, 48, "--", MC_WHITE, MC_CARD, false, false,
                                 &g_dist_big_buf, &g_dist_big_stride);
    lv_obj_set_style_text_font(g_dist_big_c, &font_noto_sans_basic_30_4, 0);
    {
        int nlh = ((int)(&font_noto_sans_basic_30_4)->line_height);
        lv_obj_set_height(g_dist_big_c, 48 >= nlh ? 48 : nlh);
        lv_obj_set_style_pad_top(g_dist_big_c, 48 > nlh ? (48 - nlh) / 2 : 0, 0);
    }
    g_dist_label = nullptr;
    g_dist_prefix = nullptr;

    // 细分割线
    make_rect(badge, 88, 61, 204, 2, MC_GRAF, 1);
    // 过弯接近进度条（借鉴 MotoNav 转弯倒计时环的方形表达：1000m->0m 填满）
    make_rect(badge, 12, 96, 276, 4, MC_PANEL, 2);
    g_turn_prog_fill = make_rect(badge, 12, 96, 0, 4, MC_ICE, 2);

    // 路名行：橙色转向词 + 暖白中文路名（面板同色底）
    g_road_buf = nullptr;
    g_road_canvas = moto_make_cjk(badge, 88, 68, 204, 28, "请推送",
                                  MC_WHITE, MC_CARD, false, true, &g_road_buf, &g_road_stride_px);

    // 2) 控制行 y=120：左侧罗盘圆钮 + 北朝上/车头朝上胶囊（均可一键切换），右侧全览与缩放
    g_orient_btn = make_rect(g_layer, 10, 120, 38, 38, MC_CARD, LV_RADIUS_CIRCLE);
    moto_style_obj(g_orient_btn, MC_CARD, MC_GRAF, 2, LV_RADIUS_CIRCLE);
    lv_obj_add_event_cb(g_orient_btn, on_orient_compass_draw, LV_EVENT_DRAW_MAIN, nullptr);

    g_orient_pill = make_rect(g_layer, 54, 120, 100, 38, MC_CARD, 19);
    moto_style_obj(g_orient_pill, MC_CARD, MC_GRAF, 1, 19);
    g_orient_lab = moto_make_cjk(g_orient_pill, 6, 5, 88, 28, "北朝上",
                                 MC_ICE, MC_CARD, true, true, &g_orient_buf, &g_orient_stride);
    g_orient_dirty = true;

    g_overview_btn = make_rect(g_layer, 166, 122, 62, 34, MC_PANEL, 17);
    moto_style_obj(g_overview_btn, MC_PANEL, MC_GRAF, 1, 17);
    lv_obj_add_flag(g_overview_btn, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(g_overview_btn, on_overview_btn, LV_EVENT_CLICKED, nullptr);
    g_overview_lab = moto_make_cjk(g_overview_btn, 4, 4, 54, 26, "全览",
                                   MC_WHITE, MC_PANEL, true, true, &g_ov_buf, &g_ov_stride);
    g_overview_dirty = true;

    make_zoom_btn(g_layer, 234, 122, "+", 1);
    make_zoom_btn(g_layer, 274, 122, "-", -1);

    // 3) 比例尺（地图左下角，随缩放实时换算）
    g_scale_lab = moto_make_cjk(g_layer, 14, 342, 70, 22, "50m",
                                MC_SOFT, MC_BG, false, false, &g_scale_buf, &g_scale_stride);
    lv_obj_remove_flag(g_scale_lab, LV_OBJ_FLAG_CLICKABLE);
    make_rect(g_layer, 14, 368, 2, 9, MC_SOFT, 1);
    g_scale_line = make_rect(g_layer, 14, 375, 46, 2, MC_SOFT, 1);
    g_scale_tick2 = make_rect(g_layer, 58, 368, 2, 9, MC_SOFT, 1);

    // 4) 底部 StopWatch 速度弧表盘 + 行程仪表卡（300x88）
    lv_obj_t* sp = make_rect(g_layer, 10, 382, 300, 88, MC_CARD, 22);
    moto_style_obj(sp, MC_CARD, MC_GRAF, 1, 22);

    g_speed_dial = make_rect(sp, 2, 2, 80, 80, MC_CARD, 0);
    lv_obj_set_style_bg_opa(g_speed_dial, LV_OPA_TRANSP, 0);
    lv_obj_add_event_cb(g_speed_dial, on_speed_dial_draw, LV_EVENT_DRAW_MAIN, nullptr);
    g_speed_num_c = moto_make_cjk(sp, 2, 18, 80, 38, "0", MC_WHITE, MC_CARD, true, false,
                                  &g_speed_num_buf, &g_speed_num_stride);
    lv_obj_set_style_text_font(g_speed_num_c, &font_noto_sans_basic_30_4, 0);
    {
        int slh = ((int)(&font_noto_sans_basic_30_4)->line_height);
        lv_obj_set_height(g_speed_num_c, 38 >= slh ? 38 : slh);
        lv_obj_set_style_pad_top(g_speed_num_c, 38 > slh ? (38 - slh) / 2 : 0, 0);
    }
    moto_make_cjk(sp, 2, 58, 80, 20, "km/h", MC_QUIET, MC_CARD, true, false, nullptr, nullptr);

    g_dot = make_rect(sp, 280, 13, 8, 8, MC_AMBER, LV_RADIUS_CIRCLE);
    lv_obj_remove_flag(g_dot, LV_OBJ_FLAG_CLICKABLE);

    g_eta_buf = nullptr;
    g_eta_c = moto_make_cjk(sp, 90, 10, 178, 24, "等待手机连接",
                            MC_WHITE, MC_CARD, false, true, &g_eta_buf, &g_eta_stride);

    make_rect(sp, 90, 44, 186, 8, MC_PANEL, 4);
    g_prog_fill = make_rect(sp, 90, 44, 0, 8, MC_ICE, 4);

    g_telem_buf = nullptr;
    g_telem_canvas = moto_make_cjk(sp, 90, 60, 186, 22, "未连接手机",
                                   MC_QUIET, MC_CARD, false, false, &g_telem_buf, &g_telem_stride);
    g_telem_label = nullptr;

    // 5) 未收到手机数据提示胶囊（统一主题卡片底 + 高对比强调字）
    g_tip_pill = make_rect(g_layer, 34, 302, 252, 30, MC_CARD, 15);
    moto_style_obj(g_tip_pill, MC_CARD, MC_ICE, 1, 15);
    moto_make_cjk(g_tip_pill, 4, 2, 244, 26, "请用手机网页开始推送", MC_ICE, MC_CARD, true, false, nullptr, nullptr);
    lv_obj_add_flag(g_tip_pill, LV_OBJ_FLAG_HIDDEN);

    g_nav_home_btn = make_rect(g_layer, 256, 338, 54, 32, MC_PANEL, 16);
    moto_style_obj(g_nav_home_btn, MC_PANEL, MC_GRAF, 1, 16);
    moto_make_cjk(g_nav_home_btn, 4, 2, 46, 28, "桌面", MC_ICE, MC_PANEL, true, true, nullptr, nullptr);

    build_music_layer(scr);
    lv_obj_add_flag(g_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_layer, -1);
    g_ready = true;
    ESP_LOGI(TAG, "nav layer built (StopWatch square HUD, north_up=%d, orange route, AA big digits)", (int)g_north_up);
}

// ---------------------------------------------------------------------------
// 刷新仪表盘控件（仅在数值/内容变化时更新，减少重绘）
// ---------------------------------------------------------------------------
static void set_label_if_changed(lv_obj_t* lab, const char* s) {
    if (lab && strcmp(lv_label_get_text(lab), s) != 0) lv_label_set_text(lab, s);
}

static void update_nav_widgets(const NavData& d) {
    int ti = turn_index(d.turn);
    bool near_turn = (d.phone_data && ti != 2 && ti != 4 && d.dist <= 300);
    if (ti != g_last_arrow || near_turn != s_turn_near) {
        g_last_arrow = ti;
        s_turn_icon_ti = ti;
        s_turn_near = near_turn;
        if (g_turn_icon) lv_obj_invalidate(g_turn_icon);
    }
    static int last_tpw = -1;
    int tpw = (d.phone_data && ti != 2 && ti != 4) ? (int)(276.0f * (1.0f - (float)(d.dist > 1000 ? 1000 : (d.dist < 0 ? 0 : d.dist)) / 1000.0f)) : 0;
    if (tpw < 0) { tpw = 0; }
    if (tpw > 276) { tpw = 276; }
    if (tpw != last_tpw && g_turn_prog_fill) {
        last_tpw = tpw;
        lv_obj_set_width(g_turn_prog_fill, tpw);
    }

    if (g_overview_dirty) {
        g_overview_dirty = false;
        moto_canvas_text(g_overview_lab, g_ov_buf, g_ov_stride, 54, 26, MC_PANEL,
                         g_overview ? "跟随" : "全览", g_overview ? MC_ICE : MC_WHITE, true, true);
        if (g_overview_btn) {
            lv_obj_set_style_border_color(g_overview_btn,
                lv_color_hex(g_overview ? MC_ICE : MC_GRAF), 0);
        }
    }

    if (g_orient_dirty) {
        g_orient_dirty = false;
        moto_canvas_text(g_orient_lab, g_orient_buf, g_orient_stride, 88, 28, MC_CARD,
                         g_north_up ? "北朝上" : "车头朝上", MC_ICE, true, true);
        if (g_orient_btn) lv_obj_invalidate(g_orient_btn);
    }

    // 大号抗锯齿距离读数（StopWatch hero numeric）
    static char last_ds[24] = "";
    char ds[24];
    if (!d.phone_data) {
        strcpy(ds, "--");
    } else {
        int v = d.dist < 0 ? 0 : d.dist;
        if (v >= 10000) snprintf(ds, sizeof(ds), "%dkm", v / 1000);
        else if (v >= 1000) snprintf(ds, sizeof(ds), "%.1fkm", v / 1000.0);
        else snprintf(ds, sizeof(ds), "%dm", v);
    }
    (void)last_ds;
    set_label_if_changed(g_dist_big_c, ds);

    // 转向副行：橙色转向词 + 暖白中文路名
    static char last_tc[16] = "";
    static char last_road[96] = "";
    static const char* const kTurnCn[5] = {"右转", "左转", "直行", "掉头", "到达"};
    const char* tc = d.phone_data ? kTurnCn[(ti >= 0 && ti < 5) ? ti : 2] : "";
    const char* road = (d.phone_data && d.road[0]) ? d.road : (d.phone_data ? "" : "请推送");
    (void)last_tc; (void)last_road;
    if (g_road_canvas) {
        char rb[160];
        snprintf(rb, sizeof(rb), "%s%s%s", tc, (tc[0] && road[0]) ? " " : "", road);
        set_label_if_changed(g_road_canvas, rb);
        lv_obj_set_style_text_color(g_road_canvas, lv_color_hex(MC_WHITE), 0);
    }

    // 速度弧与数字（原生 30px 标签居中于速度弧内）
    int spd = (d.phone_data && d.speed > 0) ? d.speed : 0;
    if (spd > 199) spd = 199;
    if (spd != g_speed_val) {
        g_speed_val = spd;
        if (g_speed_dial) lv_obj_invalidate(g_speed_dial);
    }
    char sb_cur[12];
    snprintf(sb_cur, sizeof(sb_cur), "%d", spd);
    set_label_if_changed(g_speed_num_c, sb_cur);

    // 剩余里程 / ETA 行
    static char last_eta[64] = "";
    char eb[64];
    if (d.phone_data && d.rem_m > 0) {
        int km10 = (int)((d.rem_m + 50) / 100);
        int mins = (int)((d.rem_s + 30) / 60);
        snprintf(eb, sizeof(eb), "余%d.%dkm 约%d分", km10 / 10, km10 % 10, mins);
    } else if (d.phone_data) {
        strcpy(eb, "已接近目的地");
    } else {
        strcpy(eb, "等待手机连接");
    }
    if (strcmp(eb, last_eta) != 0 && g_eta_c && g_eta_buf) {
        strncpy(last_eta, eb, sizeof(last_eta) - 1);
        moto_canvas_text(g_eta_c, g_eta_buf, g_eta_stride, 178, 24,
                         MC_CARD, eb, d.phone_data ? MC_WHITE : MC_QUIET, false, true);
    }

    // 行程进度条
    static int last_prog_w = -1;
    int pw = d.phone_data ? (int)((186 * (int)d.progress) / 100) : 0;
    if (d.phone_data && pw < 4 && d.progress > 0) pw = 4;
    if (pw != last_prog_w && g_prog_fill) {
        last_prog_w = pw;
        lv_obj_set_width(g_prog_fill, pw);
    }

    // 状态点
    int dot_state = d.phone_data ? 1 : 0;
    if (dot_state != g_last_dot_state && g_dot) {
        g_last_dot_state = dot_state;
        lv_obj_set_style_bg_color(g_dot, lv_color_hex(dot_state ? MC_GREEN : MC_AMBER), 0);
    }

    // 未连接提示胶囊
    if (g_tip_pill) {
        if (!d.phone_data) lv_obj_remove_flag(g_tip_pill, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(g_tip_pill, LV_OBJ_FLAG_HIDDEN);
    }

    // 海拔/温度副行（左下角比例尺上方不溢出）
    static char last_telem[96] = "";
    char tb[96];
    if (d.phone_data) {
        char ts[12];
        if (d.has_temp) snprintf(ts, sizeof(ts), "%dC", d.temp);
        else strcpy(ts, "--");
        snprintf(tb, sizeof(tb), "海拔%dm 温度%s", d.alt, ts);
    } else {
        strcpy(tb, "蓝牙待连手机");
    }
    if (strcmp(tb, last_telem) != 0 && g_telem_canvas && g_telem_buf) {
        strncpy(last_telem, tb, sizeof(last_telem) - 1);
        last_telem[sizeof(last_telem) - 1] = '\0';
        moto_canvas_text(g_telem_canvas, g_telem_buf, g_telem_stride, 186, 22,
                         MC_CARD, tb, MC_QUIET, false, false);
    }

    // 比例尺随缩放更新（50m/100m/200m/500m/1km 自适应约 36..80px 宽）
    static int last_bar_px = -1;
    int bar_px = (int)(g_scale_m * g_cur_ppm + 0.5f);
    if (bar_px < 12) bar_px = 12;
    if (bar_px > 90) bar_px = 90;
    const int kScaleM[] = {10, 20, 50, 100, 200, 500, 1000};
    for (int k = 0; k < 7; k++) {
        int cand = (int)(kScaleM[k] * g_cur_ppm + 0.5f);
        if (cand >= 34 && cand <= 80) { bar_px = cand; g_scale_m = kScaleM[k]; break; }
    }
    if (bar_px != last_bar_px) {
        last_bar_px = bar_px;
        if (g_scale_line) lv_obj_set_width(g_scale_line, bar_px);
        if (g_scale_tick2) lv_obj_set_x(g_scale_tick2, 14 + bar_px - 2);
        if (g_scale_lab) {
            char sl[16];
            if (g_scale_m >= 1000) snprintf(sl, sizeof(sl), "%dkm", g_scale_m / 1000);
            else snprintf(sl, sizeof(sl), "%dm", g_scale_m);
            moto_canvas_text(g_scale_lab, g_scale_buf, g_scale_stride, 70, 22, MC_BG, sl, MC_SOFT, false, false);
        }
    }
}

// ---------------------------------------------------------------------------
// 竖屏切换：在 LVGL 定时器线程内执行
// ---------------------------------------------------------------------------
static void enter_portrait() {
    lv_display_t* disp = lv_display_get_default();
    custom_lcd_set_nav_portrait(true);
    lv_display_set_resolution(disp, NAV_W, NAV_H);
    lv_obj_t* scr = lv_screen_active();
    // 主页容器（带 480x320 壁纸）必须隐藏，否则切竖屏后壁纸会透出到右侧
    lv_obj_t* home = lv_obj_get_child(scr, 0);
    if (home && home != g_layer) lv_obj_add_flag(home, LV_OBJ_FLAG_HIDDEN);
    if (lv_obj_get_parent(g_layer) != scr) lv_obj_set_parent(g_layer, scr);
    lv_obj_set_pos(g_layer, 0, 0);
    lv_obj_set_size(g_layer, NAV_W, NAV_H);
    lv_obj_remove_flag(g_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_layer, -1);
    if (g_lch_layer) lv_obj_add_flag(g_lch_layer, LV_OBJ_FLAG_HIDDEN);
    if (g_xz_back_btn) lv_obj_add_flag(g_xz_back_btn, LV_OBJ_FLAG_HIDDEN);
    if (g_info_layer) lv_obj_add_flag(g_info_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_invalidate(scr);
    g_portrait_on = true;
    g_map_dirty = true;
    ESP_LOGI(TAG, "entered portrait nav (LVGL %ldx%ld)",
             (long)lv_display_get_horizontal_resolution(disp),
             (long)lv_display_get_vertical_resolution(disp));
}

static void leave_portrait() {
    lv_display_t* disp = lv_display_get_default();
    if (g_music_layer) lv_obj_add_flag(g_music_layer, LV_OBJ_FLAG_HIDDEN);
    g_music_open = false;
    g_music_manual = false;
    if (g_layer) lv_obj_add_flag(g_layer, LV_OBJ_FLAG_HIDDEN);
    custom_lcd_set_nav_portrait(false);
    lv_display_set_resolution(disp, HOME_W, HOME_H);
    lv_obj_t* scr = lv_screen_active();
    lv_obj_t* home = lv_obj_get_child(scr, 0);
    if (home && home != g_layer) lv_obj_remove_flag(home, LV_OBJ_FLAG_HIDDEN);
    g_home_lch_mode = true;
    apply_home_wallpaper(scr);
    lv_obj_invalidate(scr);
    g_portrait_on = false;
    ESP_LOGI(TAG, "left portrait nav -> home landscape");
}

// ---------------------------------------------------------------------------
// 双指缩放 / 单指平移触摸定时器（50ms）
// ---------------------------------------------------------------------------
static bool obj_hit(lv_obj_t* o, int lx, int ly, int pad) {
    if (!o || lv_obj_has_flag(o, LV_OBJ_FLAG_HIDDEN)) return false;
    lv_area_t a;
    lv_obj_get_coords(o, &a);
    return (lx >= a.x1 - pad && lx <= a.x2 + pad && ly >= a.y1 - pad && ly <= a.y2 + pad);
}

static bool slider_hit(lv_obj_t* track, int lx, int ly) {
    if (!track) return false;
    lv_area_t a;
    lv_obj_get_coords(track, &a);
    return (lx >= a.x1 - 8 && lx <= a.x2 + 8 && ly >= a.y1 - 24 && ly <= a.y2 + 24);
}

static int slider_pct_from_x(lv_obj_t* track, int lx) {
    if (!track) return 0;
    lv_area_t a;
    lv_obj_get_coords(track, &a);
    int w = a.x2 - a.x1 + 1;
    int v = (lx - a.x1) * 100 / (w > 1 ? w : 1);
    if (v < 0) v = 0;
    if (v > 100) v = 100;
    return v;
}

static void close_settings_now() {
    g_set_open = false;
    if (g_set_layer) lv_obj_add_flag(g_set_layer, LV_OBJ_FLAG_HIDDEN);
}

static void close_music_now() {
    g_music_manual = false;
    g_music_auto = false;
    g_music_open = false;
    nav_tf_dismiss_ui();
    if (g_music_layer) lv_obj_add_flag(g_music_layer, LV_OBJ_FLAG_HIDDEN);
}

static void leave_nav_to_launcher(void) {
    NavData z;
    memset(&z, 0, sizeof(z));
    clear_map_scene();
    nav_set(z);
    g_home_lch_mode = true;
    if (g_portrait_on) leave_portrait();
    else apply_home_wallpaper(lv_screen_active());
}

static void touch_poll(lv_timer_t* /*timer*/) {
    bool gal_open = nav_tf_gallery_open();
    bool lch_vis = (g_home_lch_mode && !g_portrait_on && !g_set_open && !g_music_open && !g_music_manual && !gal_open);
    bool info_vis = (g_info_layer != nullptr && !lv_obj_has_flag(g_info_layer, LV_OBJ_FLAG_HIDDEN) && !g_portrait_on);
    bool overlay_ui = (g_portrait_on || g_set_open || g_music_open || g_music_manual || gal_open || lch_vis || info_vis);
    static bool last_lvgl_en = true;
    bool want_lvgl_en = !overlay_ui;
    if (want_lvgl_en != last_lvgl_en) {
        waveshare_3_5b_set_lvgl_touch_enabled(want_lvgl_en);
        last_lvgl_en = want_lvgl_en;
    }

    int16_t tx[5] = {0}, ty[5] = {0};
    int n = waveshare_3_5b_touch_points(tx, ty, 5);
    static float pinch_prev = 0.0f;
    static float last_mx = 0.0f, last_my = 0.0f;
    static bool drag_active = false;
    static int last_count = 0;
    static int last_px = 0, last_py = 0;

    static bool s_down = false;
    static bool s_moved = false;
    static int s_sx = 0, s_sy = 0, s_lx = 0, s_ly = 0;
    static int s_act = 0; // 1=音量滑条 2=亮度滑条 3..6=-/+长按 7=顶部下滑
    static bool s_gal_touch = false;
    static int s_up_cnt = 0;
    static uint32_t s_hold_ms = 0, s_rep_ms = 0;
    static int s_last_bri_target = 100;
    static uint32_t last_map_tap_ms = 0;

    float px[5], py[5];
    for (int i = 0; i < n && i < 5; i++) {
        if (g_portrait_on) {
            px[i] = (float)tx[i];
            py[i] = (float)ty[i];
        } else {
            px[i] = (float)ty[i];
            py[i] = (float)(319 - tx[i]);
        }
    }

    if (n >= 1) {
        int ix = (int)px[0], iy = (int)py[0];
        s_up_cnt = 0;
        if (!s_down) {
            s_down = true; s_moved = false; s_act = 0;
            s_sx = ix; s_sy = iy; s_lx = ix; s_ly = iy;
            ESP_LOGI(TAG, "touch down raw=(%d,%d) lv=(%d,%d) set=%d music=%d",
                     tx[0], ty[0], ix, iy, (int)g_set_open, (int)g_music_open);
            if (g_pass_open) {
                s_act = 0; // 密码键盘在 up 且未滑动时判定
            } else if (g_wifi_list_open) {
                // 点击在 up 时判定，避免上下滑动误触网络行
                s_act = 0;
            } else if (g_set_open) {
                if (obj_hit(g_set_scan_btn, ix, iy, 8)) {
                    int W = (int)lv_display_get_horizontal_resolution(lv_display_get_default());
                    int H = (int)lv_display_get_vertical_resolution(lv_display_get_default());
                    wifi_begin_scan(W, H);
                } else if (slider_hit(g_vol_track_bg, ix, iy)) {
                    s_act = 1; g_slider_drag_act = 1;
                    int pv = slider_pct_from_x(g_vol_track_bg, ix);
                    settings_preview_vol_ui(pv);
                    ESP_LOGI(TAG, "slider vol start pct=%d", pv);
                } else if (slider_hit(g_bri_track_bg, ix, iy)) {
                    s_act = 2; g_slider_drag_act = 2;
                    s_last_bri_target = slider_pct_from_x(g_bri_track_bg, ix);
                    settings_set_bri_pct(s_last_bri_target);
                    ESP_LOGI(TAG, "slider bri start pct=%d", s_last_bri_target);
                } else if (obj_hit(g_set_theme_btn, ix, iy, 8)) {
                    g_ui_light = !g_ui_light;
                    Settings st("nav_ui", true);
                    st.SetInt("light", g_ui_light ? 1 : 0);
                    init_colors();
                    s_theme_dirty = true;   // 交由 settings_poll（LVGL 定时器上下文）安全重建各层
                    ESP_LOGI(TAG, "ui theme toggle -> light=%d", (int)g_ui_light);
                } else if (obj_hit(g_set_close_btn, ix, iy, 8)) {
                    close_settings_now();
                } else if (obj_hit(g_set_vol_minus, ix, iy, 5)) {
                    settings_apply_vol_delta(-1); s_act = 3; g_slider_drag_act = 3; s_hold_ms = s_rep_ms = now_ms();
                } else if (obj_hit(g_set_vol_plus, ix, iy, 5)) {
                    settings_apply_vol_delta(1); s_act = 4; g_slider_drag_act = 4; s_hold_ms = s_rep_ms = now_ms();
                } else if (obj_hit(g_set_bri_minus, ix, iy, 5)) {
                    settings_apply_bri_delta(-1); s_act = 5; g_slider_drag_act = 5; s_hold_ms = s_rep_ms = now_ms();
                } else if (obj_hit(g_set_bri_plus, ix, iy, 5)) {
                    settings_apply_bri_delta(1); s_act = 6; g_slider_drag_act = 6; s_hold_ms = s_rep_ms = now_ms();
                } else if (iy < 46) {
                    s_act = 7;
                }
            } else if (gal_open) {
                s_gal_touch = true;
                nav_tf_gallery_touch_down(ix, iy);
            } else if (g_music_open) {
                if (obj_hit(g_music_close_btn, ix, iy, 8) ||
                    (iy >= 6 && iy <= 44 && ix >= 176 && ix <= 272)) {
                    close_music_now();
                } else if (ix >= 12 && ix < 176 && iy >= 6 && iy <= 46) {
                    nav_tf_toggle_source();
                    g_music_dirty = true;
                } else {
                    for (int i = 0; i < 3; i++) {
                        if (obj_hit(s_music_btns[i], ix, iy, 8)) {
                            music_exec_cmd(i + 1);
                            break;
                        }
                    }
                }
            }
        } else {
            s_lx = ix; s_ly = iy;
            int adx = ix - s_sx; if (adx < 0) adx = -adx;
            int ady = iy - s_sy; if (ady < 0) ady = -ady;
            if (adx > 32 || ady > 32) s_moved = true;
            if (g_pass_open) {
                if (adx > 24 || ady > 24) s_moved = true;
            } else if (g_wifi_list_open) {
                int old_row0 = s_wifi_scroll_px / 32;
                int dy = iy - s_ly;
                s_wifi_scroll_px -= dy;
                s_ly = iy;
                int max_scroll = (s_wifi_scan_cnt - s_wifi_vis_rows) * 32;
                if (max_scroll < 0) max_scroll = 0;
                if (s_wifi_scroll_px < 0) s_wifi_scroll_px = 0;
                if (s_wifi_scroll_px > max_scroll) s_wifi_scroll_px = max_scroll;
                if (adx > 12 || ady > 12) s_moved = true;
                if ((s_wifi_scroll_px / 32) != old_row0) {
                    int W = (int)lv_display_get_horizontal_resolution(lv_display_get_default());
                    int H = (int)lv_display_get_vertical_resolution(lv_display_get_default());
                    wifi_list_refresh(W, H);
                }
            } else if (g_set_open) {
                if (s_act == 1) {
                    settings_preview_vol_ui(slider_pct_from_x(g_vol_track_bg, ix));
                } else if (s_act == 2) {
                    s_last_bri_target = slider_pct_from_x(g_bri_track_bg, ix);
                    settings_set_bri_pct(s_last_bri_target);
                } else if (s_act >= 3 && s_act <= 6) {
                    uint32_t t = now_ms();
                    if (t - s_hold_ms > 420 && t - s_rep_ms > 130) {
                        s_rep_ms = t;
                        if (s_act == 3) settings_apply_vol_delta(-1);
                        else if (s_act == 4) settings_apply_vol_delta(1);
                        else if (s_act == 5) settings_apply_bri_delta(-1);
                        else if (s_act == 6) settings_apply_bri_delta(1);
                    }
                }
            } else if (s_gal_touch && gal_open) {
                nav_tf_gallery_touch_move(ix, iy);
            }
        }
    } else {
        if (s_down && s_up_cnt < 1) {
            s_up_cnt++;
        } else if (s_down) {
            if (s_act >= 1 && s_act <= 6) {
                settings_commit_hold();
                ESP_LOGI(TAG, "slider commit act=%d", s_act);
            }
            g_slider_drag_act = 0;
            if (g_pass_open) {
                if (!s_moved) {
                    int W = (int)lv_display_get_horizontal_resolution(lv_display_get_default());
                    int H = (int)lv_display_get_vertical_resolution(lv_display_get_default());
                    pass_tap_at(s_sx, s_sy, W, H);
                }
            } else if (g_wifi_list_open) {
                if (!s_moved) {
                    int W = (int)lv_display_get_horizontal_resolution(lv_display_get_default());
                    int H = (int)lv_display_get_vertical_resolution(lv_display_get_default());
                    if (obj_hit(g_wifi_list_back, s_sx, s_sy, 8)) {
                        wifi_list_hide();
                    } else {
                        int row0 = s_wifi_scroll_px / 32;
                        for (int slot = 0; slot < s_wifi_vis_rows; slot++) {
                            if (g_wifi_row_buf[slot] && obj_hit(g_wifi_rows[slot], s_sx, s_sy, 6)) {
                                wifi_row_tap(row0 + slot, W, H);
                                break;
                            }
                        }
                    }
                }
            } else if (s_gal_touch) {
                nav_tf_gallery_touch_up(s_lx, s_ly);
                s_gal_touch = false;
            } else if (g_set_open) {
                if (s_act == 7 && (s_ly - s_sy) > 38) {
                    close_settings_now();
                }
            } else if (g_music_open) {
                int adx = s_lx - s_sx; if (adx < 0) adx = -adx;
                if (s_moved && adx > 70 && s_sy >= 48 && s_sy <= 222) {
                    music_exec_cmd(s_lx < s_sx ? 3 : 1);
                }
            } else if (info_vis) {
                if (!s_moved) {
                    if (obj_hit(g_info_btn1, s_sx, s_sy, 6)) {
                        if (g_info_mode == 0) {
                            nav_tf_rescan_now();
                        }
                        go_launcher_home();
                    } else if (obj_hit(g_info_btn2, s_sx, s_sy, 6)) {
                        go_launcher_home();
                    }
                }
            } else if (lch_vis) {
                if (!s_moved) {
                    for (int i = 0; i < 8; i++) {
                        if (obj_hit(g_lch_tiles[i], s_sx, s_sy, 4)) {
                            launch_app_by_index(i);
                            break;
                        }
                    }
                }
            } else if (!g_portrait_on) {
                if (!s_moved && obj_hit(g_xz_back_btn, s_sx, s_sy, 8)) {
                    go_launcher_home();
                }
            } else if (g_portrait_on && g_layer &&
                       !lv_obj_has_flag(g_layer, LV_OBJ_FLAG_HIDDEN)) {
                if (!g_music_open && s_moved && s_sy < 58 && (s_ly - s_sy) > 42) {
                    leave_nav_to_launcher();
                    s_down = false; s_act = 0; s_moved = false; s_up_cnt = 0;
                    return;
                }
                if (!s_moved) {
                    if (obj_hit(g_nav_home_btn, s_sx, s_sy, 4)) {
                        leave_nav_to_launcher();
                    } else if (obj_hit(g_orient_btn, s_sx, s_sy, 4) || obj_hit(g_orient_pill, s_sx, s_sy, 4)) {
                        g_north_up = !g_north_up;
                        g_orient_dirty = true;
                        g_map_dirty = true;
                        g_pan_x = 0.0f; g_pan_y = 0.0f;
                        ESP_LOGI(TAG, "map orientation -> %s", g_north_up ? "NORTH_UP" : "HEADING_UP");
                    } else if (obj_hit(g_overview_btn, s_sx, s_sy, 4)) {
                        set_overview(!g_overview);
                    } else if (obj_hit(s_zoom_in_btn, s_sx, s_sy, 4)) {
                        adjust_zoom(g_zoom * 1.25f);
                    } else if (obj_hit(s_zoom_out_btn, s_sx, s_sy, 4)) {
                        adjust_zoom(g_zoom * 0.8f);
                    } else if (s_sy > 166 && s_sy < 378) {
                        uint32_t nowt = now_ms();
                        if (nowt - last_map_tap_ms < 380) {
                            set_overview(false);
                            last_map_tap_ms = 0;
                        } else {
                            last_map_tap_ms = nowt;
                        }
                    }
                }
            }
            s_down = false; s_act = 0; s_moved = false; s_up_cnt = 0;
        }
    }

    if (g_set_open || g_music_open || gal_open || lch_vis || info_vis || !g_portrait_on || !g_layer) {
        drag_active = false; last_count = 0; pinch_prev = 0.0f;
        return;
    }

    if (n >= 2) {
        float dx = px[0] - px[1], dy = py[0] - py[1];
        float d = sqrtf(dx * dx + dy * dy);
        float mx = (px[0] + px[1]) * 0.5f, my = (py[0] + py[1]) * 0.5f;
        if (last_count < 2) {
            pinch_prev = d; last_mx = mx; last_my = my;
        } else {
            if (pinch_prev > 8.0f && d > 8.0f) adjust_zoom(g_zoom * (d / pinch_prev));
            g_pan_x += (mx - last_mx); g_pan_y += (my - last_my);
            if (mx - last_mx != 0 || my - last_my != 0) g_map_dirty = true;
            pinch_prev = d; last_mx = mx; last_my = my;
        }
        drag_active = false;
    } else if (n == 1) {
        bool on_btn = (py[0] < 164 || py[0] > 378);
        if (!on_btn) {
            if (last_count == 1 && drag_active) {
                float dxm = px[0] - last_px, dym = py[0] - last_py;
                if (dxm != 0 || dym != 0) { g_pan_x += dxm; g_pan_y += dym; g_map_dirty = true; }
            }
            drag_active = true; last_px = (int)px[0]; last_py = (int)py[0];
        } else drag_active = false;
        pinch_prev = 0.0f;
    } else {
        pinch_prev = 0.0f; drag_active = false;
    }
    last_count = n;

    if (g_pan_x > 220) g_pan_x = 220;
    if (g_pan_x < -220) g_pan_x = -220;
    if (g_pan_y > 130) g_pan_y = 130;
    if (g_pan_y < -130) g_pan_y = -130;
}

// ---------------------------------------------------------------------------
// LVGL 主轮询（150ms）
// ---------------------------------------------------------------------------
static void nav_poll(lv_timer_t* /*timer*/) {
    static int tick_cnt = 0;
    tick_cnt++;

    // 常插电使用：保持 WiFi 关闭省电，手机推送毫秒级响应（约每 3 秒重申一次）
    if (tick_cnt % 20 == 1) {
        esp_wifi_set_ps(WIFI_PS_NONE);
    }

    if (!g_ready || !g_layer) return;
    lch_poll_body();

    NavData d;
    if (xSemaphoreTake(g_nav_mux, 0) == pdTRUE) {
        d = g_nav;
        xSemaphoreGive(g_nav_mux);
    } else {
        return;
    }

    uint32_t now = now_ms();
    uint32_t limit_ms = d.phone_data ? NAV_TIMEOUT_MS : 60000;
    bool timeout = (now - d.stamp_ms) > limit_ms;
    bool show = d.fresh && !timeout && !d.stop;

    bool music_auto_live = g_music_auto && g_music_title[0] != '\0';
    bool music_live = music_auto_live || g_music_manual || nav_tf_wants_open();

    if (!show && !music_live) {
        if (g_music_auto) { g_music_auto = false; g_music_open = false; }
        if (g_music_open && !g_music_manual) g_music_open = false;
        if (g_portrait_on) leave_portrait();
        else apply_home_wallpaper(lv_screen_active());
        return;
    }

    if (!g_portrait_on) enter_portrait();
    if (music_live) g_music_open = true;
    if (!music_live && !g_music_manual && g_music_open && !show) g_music_open = false;

    // 设置面板打开时，禁止导航/音乐层抢置顶，并始终保证设置层在最上面
    if (g_set_open && g_set_layer) {
        lv_obj_move_to_index(g_set_layer, -1);
    }

    // 音乐页显隐与内容重绘（全部在 LVGL 定时器线程内执行，且置于导航层之上、设置层之下）
    if (g_music_layer) {
        if (g_music_open) {
            lv_obj_remove_flag(g_music_layer, LV_OBJ_FLAG_HIDDEN);
            if (!g_set_open) lv_obj_move_to_index(g_music_layer, -1);
            static bool s_last_tf_src = false;
            static bool s_last_tf_play = false;
            static char s_last_tf_title[96] = {0};
            const char* tnow = nav_tf_is_source() ? nav_tf_title() : "";
            bool sig_chg = (nav_tf_is_source() != s_last_tf_src) || (nav_tf_is_playing() != s_last_tf_play) ||
                           (strncmp(s_last_tf_title, tnow, sizeof(s_last_tf_title) - 1) != 0);
            if (sig_chg) {
                s_last_tf_src = nav_tf_is_source();
                s_last_tf_play = nav_tf_is_playing();
                strncpy(s_last_tf_title, tnow, sizeof(s_last_tf_title) - 1);
                g_music_dirty = true;
            }
            if (g_music_dirty) { g_music_dirty = false; music_redraw(); }
            if (nav_tf_is_source()) music_update_tf_live();
        } else {
            lv_obj_add_flag(g_music_layer, LV_OBJ_FLAG_HIDDEN);
            g_music_dirty = false;
        }
    }

    if (show) {
        // 小智若切了屏幕，把覆盖层带回当前屏
        lv_obj_t* scr = lv_screen_active();
        if (lv_obj_get_parent(g_layer) != scr) lv_obj_set_parent(g_layer, scr);
        lv_obj_remove_flag(g_layer, LV_OBJ_FLAG_HIDDEN);
        if (!g_set_open) {
            lv_obj_move_to_index(g_layer, -1);
            if (g_music_open && g_music_layer) lv_obj_move_to_index(g_music_layer, -1);
        }
        if (g_set_open && g_set_layer) lv_obj_move_to_index(g_set_layer, -1);

        update_nav_widgets(d);
    }

// 地图重绘（原生 LVGL 矢量绘制，由 LVGL 自己完成抗锯齿光栅化；限频避免手势拖动时任务堆积）
    if (g_map_obj && g_map_mux) {
        static uint32_t last_rev = 0;
        static uint32_t last_draw_ms = 0;
        if (xSemaphoreTake(g_map_mux, 0) == pdTRUE) {
            bool need = g_map_dirty || (g_map->rev != last_rev);
            uint32_t rev_now = g_map->rev;
            xSemaphoreGive(g_map_mux);
            if (need && (now - last_draw_ms >= 120 || g_map_dirty)) {
                last_rev = rev_now;
                last_draw_ms = now;
                g_map_dirty = false;
                lv_obj_invalidate(g_map_obj);
            }
        }
    }
}

// ---------------------------------------------------------------------------
// HTTP 解析与处理
// ---------------------------------------------------------------------------
// 从 "key":[x1,y1,x2,y2,...] 解析整数对到米制偏移
// 支持 "key":[x1,y1,x2,y2,...] 扁平数组与 "key":[[x1,y1],[x2,y2],...] 嵌套数组
static int parse_pairs(const char* obj_start, const char* key,
                       int16_t* xs, int16_t* ys, int max_pts, const char* hard_end) {
    char pat[24];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(obj_start, pat);
    if (!p || (hard_end && p > hard_end)) return 0;
    p = strchr(p, '[');
    if (!p || (hard_end && p > hard_end)) return 0;
    ++p;
    int depth = 1; // 外层 [ 深度为 1，内层点括号的 [ ] 使深度在 1..2 间变化
    int cnt = 0, phase = 0;
    long cur_x = 0, cur_y = 0;
    while (*p && (!hard_end || p < hard_end) && cnt < max_pts) {
        char c = *p;
        if (c == '[') { depth++; ++p; continue; }
        if (c == ']') {
            depth--;
            ++p;
            if (depth <= 0) break; // 外层 ] 结束
            continue;
        }
        if (c == '-' || (c >= '0' && c <= '9')) {
            char* endp = nullptr;
            long v = strtol(p, &endp, 10);
            if (endp == p) { ++p; continue; }
            if (hard_end && endp > hard_end) break;
            p = endp;
            if (phase == 0) { cur_x = v; phase = 1; }
            else {
                cur_y = v;
                if (cur_x < -32000) cur_x = -32000;
                if (cur_x > 32000) cur_x = 32000;
                if (cur_y < -32000) cur_y = -32000;
                if (cur_y > 32000) cur_y = 32000;
                xs[cnt] = (int16_t)cur_x;
                ys[cnt] = (int16_t)cur_y;
                cnt++;
                phase = 0;
            }
            continue;
        }
        ++p;
    }
    return cnt;
}

static void parse_map_json(const char* body) {
    if (!g_map || !g_map_mux) return;
    xSemaphoreTake(g_map_mux, portMAX_DELAY);

    g_map->hdg = json_get_float(body, "hdg", g_map->hdg);
    float mpp = json_get_float(body, "mpp", g_map->mpp);
    if (mpp > 0.2f && mpp < 100.0f) g_map->mpp = mpp;

    int rcount = parse_pairs(body, "route", g_map->rx, g_map->ry, MAP_MAX_ROUTE, nullptr);
    g_map->route_n = (int16_t)rcount;

    const char* rp = find_val(body, "roads");
    int road_cnt = 0;
    if (rp) {
        const char* p = strchr(rp, '[');
        if (p) {
            ++p;
            while (road_cnt < MAP_MAX_ROADS) {
                const char* obj = strchr(p, '{');
                if (!obj) break;
                const char* close = strchr(obj, '}');
                if (!close) break;
                int cls = 1;
                const char* cp = strstr(obj, "\"c\"");
                                if (cp && cp < close) { cp = strchr(cp, ':');
                if (cp && cp < close) cls = atoi(cp + 1); }
                if (cls < 1 || cls > 4) cls = 1;
                int n = parse_pairs(obj, "p", g_map->roads[road_cnt].dx, g_map->roads[road_cnt].dy,
                                    MAP_MAX_PTS, close);
                if (n >= 2) {
                    g_map->roads[road_cnt].cls = (uint8_t)cls;
                    g_map->roads[road_cnt].n = (uint8_t)n;
                    road_cnt++;
                }
                p = close + 1;
            }
        }
    }
    g_map->road_cnt = (uint8_t)road_cnt;
    g_map->has_data = (road_cnt > 0 || rcount >= 2);
    g_map->rev++;
    xSemaphoreGive(g_map_mux);
}

static void handle_nav_json(const char* body) {
    // 有 roads 或 type=map 字段时同步解析地图数据
    if (json_has_key(body, "roads") || json_has_key(body, "route")) {
        parse_map_json(body);
    }
    // 纯地图包（不带 turn/dist 等导航字段）则不重置仪表显示，但标 phone_data=true
    bool has_nav_fields = json_has_key(body, "turn") || json_has_key(body, "dist") ||
                          json_has_key(body, "speed") || json_get_bool(body, "stop");
    if (has_nav_fields || !json_has_key(body, "roads")) {
        NavData d;
        memset(&d, 0, sizeof(d));
        json_get_str(body, "turn", d.turn, sizeof(d.turn));
        json_get_str(body, "road", d.road, sizeof(d.road));
        json_get_str(body, "eta",  d.eta,  sizeof(d.eta));
        d.dist     = json_get_int(body, "dist", 0);
        d.alt      = json_get_int(body, "alt", 0);
        d.speed    = json_get_int(body, "speed", 0);
        d.temp     = json_get_int(body, "temp", 0);
        d.has_temp = json_has_key(body, "temp");
        d.stop     = json_get_bool(body, "stop");
        d.manual   = json_get_bool(body, "manual");
        d.fresh    = !d.stop;
        d.phone_data = !d.stop;
        d.stamp_ms = now_ms();
        nav_set(d);
        if (d.stop) clear_map_scene();
        ESP_LOGI(TAG, "nav: push turn=%s dist=%d alt=%d spd=%d temp=%d road=%s",
                 d.turn, d.dist, d.alt, d.speed, d.temp, d.road);
    } else {
        // 纯地图包：打开/保持导航界面并刷新超时戳、标记手机已连接，保留原仪表数值
        xSemaphoreTake(g_nav_mux, portMAX_DELAY);
        g_nav.stamp_ms = now_ms();
        g_nav.phone_data = true;
        g_nav.fresh = true;
        g_nav.stop = false;
        xSemaphoreGive(g_nav_mux);
    }
}

// query 参数提取（URL decode 简单的 %XX）
static bool query_param(const char* req, const char* key, char* out, size_t out_sz) {
    const char* q = strchr(req, '?');
    if (!q) return false;
    ++q;
    size_t klen = strlen(key);
    while (*q && *q != ' ') {
        const char* amp = strchr(q, '&');
        const char* sp  = strchr(q, ' ');
        const char* end = amp ? amp : sp;
        size_t seg = end ? (size_t)(end - q) : strlen(q);
        if (seg > klen + 1 && strncmp(q, key, klen) == 0 && q[klen] == '=') {
            size_t o = 0;
            const char* v = q + klen + 1;
            size_t vlen = seg - klen - 1;
            for (size_t i = 0; i < vlen && o + 1 < out_sz; i++) {
                if (v[i] == '%' && i + 2 < vlen) {
                    auto hexv = [](char c) -> int {
                        if (c >= '0' && c <= '9') return c - '0';
                        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
                        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
                        return -1;
                    };
                    int h1 = hexv(v[i+1]), h2 = hexv(v[i+2]);
                    if (h1 >= 0 && h2 >= 0) { out[o++] = (char)((h1 << 4) | h2); i += 2; continue; }
                }
                if (v[i] == '+') out[o++] = ' '; else out[o++] = v[i];
            }
            out[o] = '\0';
            return true;
        }
        if (!end || *end != '&') break;
        q = end + 1;
    }
    return false;
}

static int query_int(const char* req, const char* key, int def) {
    char v[16];
    if (!query_param(req, key, v, sizeof(v))) return def;
    return atoi(v);
}

static void serve_web_page_impl(int fd);

// 判断非阻塞缓冲里是否已收完整条 HTTP 请求
static bool req_complete(const char* buf, int len) {
    if (len <= 0) return false;
    // 保证 NUL 结尾安全
    const char* hdr_end = strstr(buf, "\r\n\r\n");
    if (!hdr_end) return len >= 198000;   // 头太大按现有内容处理
    if (strncmp(buf, "OPTIONS", 7) == 0 || strncmp(buf, "GET", 3) == 0) return true;
    // POST：优先按 Content-Length
    const char* clp = strstr(buf, "Content-Length:");
    if (!clp) clp = strstr(buf, "content-length:");
    long cl = clp ? atol(clp + 15) : 0;
    long body_len = len - (long)(hdr_end + 4 - buf);
    if (clp) return body_len >= (cl > 0 ? cl : 0);
    // 无 Content-Length：有完整 JSON 括号即可
    const char* b = hdr_end + 4;
    const char* ob = strchr(b, '{');
    const char* cb = strrchr(b, '}');
    if (ob && cb && cb > ob) return true;
    return body_len > 0 && len >= 198000;
}

static void send_all_blocking(int fd, const char* data, int len) {
    int nb = 0;
    lwip_ioctl(fd, FIONBIO, &nb);
    struct timeval tv = {1, 0};
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    int sent = 0;
    while (sent < len) {
        int n = send(fd, data + sent, len - sent, 0);
        if (n <= 0) break;
        sent += n;
    }
}

static const char CORS_HDR[] =
    "Access-Control-Allow-Origin: *\r\n"
    "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n"
    "Access-Control-Allow-Headers: *\r\n"
    "Access-Control-Allow-Private-Network: true\r\n";


static void serve_web_page_impl(int fd) {
    char hdr[512];
    int hn = snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
        "Content-Length: %lu\r\nCache-Control: no-store\r\n"
        "%sConnection: close\r\n\r\n", (unsigned long)NAV_WEB_HTML_LEN, CORS_HDR);
    if (hn < 0 || hn > (int)sizeof(hdr)) hn = (int)sizeof(hdr);
    send_all_blocking(fd, hdr, hn);
    uint32_t off = 0;
    while (off < NAV_WEB_HTML_LEN) {
        int chunk = (NAV_WEB_HTML_LEN - off > 8192) ? 8192 : (int)(NAV_WEB_HTML_LEN - off);
        send_all_blocking(fd, (const char*)NAV_WEB_HTML + off, chunk);
        off += chunk;
    }
}

// ---------------------------------------------------------------------------
// WiFi 扫描与连接（设置面板 + 网页配网共用）
// ---------------------------------------------------------------------------
static volatile int s_wifi_scan_state = 0; // 0=idle 1=scanning 2=done
static volatile int s_wifi_ev_num = 0;
static wifi_ap_record_t s_wifi_scan_aps[12];
static char s_wifi_last_err[64] = "";

// 由 esp-wifi-connect/wifi_station.cc 的 HandleScanResult() 在消费扫描结果时调用。
// WifiStation 的 WIFI_EVENT_SCAN_DONE 处理器注册早于本模块，会先取走驱动中的 AP 记录并释放，
// 因此直接在这里接管结果，避免本模块二次读取拿到空列表。
extern "C" void nav_wifi_scan_cache_records(const void* records, int count);

static void on_wifi_scan_done(void* arg, esp_event_base_t base, int32_t id, void* data) {
    (void)arg; (void)base; (void)id;
    if (data) {
        const wifi_event_sta_scan_done_t* ev = (const wifi_event_sta_scan_done_t*)data;
        s_wifi_ev_num = (int)ev->number;
    }
    s_wifi_scan_state = 2;
}

extern "C" void nav_wifi_scan_cache_records(const void* records, int count) {
    if (!records || count <= 0) return;
    const wifi_ap_record_t* src = (const wifi_ap_record_t*)records;
    int n = 0;
    for (int i = 0; i < count && n < 12; i++) {
        if (src[i].ssid[0] == '\0') continue; // 跳过隐藏 SSID，避免空白行
        s_wifi_scan_aps[n++] = src[i];
    }
    for (int i = 0; i < n; i++) {
        int j = i;
        while (j > 0 && s_wifi_scan_aps[j - 1].rssi < s_wifi_scan_aps[j].rssi) {
            wifi_ap_record_t t = s_wifi_scan_aps[j - 1];
            s_wifi_scan_aps[j - 1] = s_wifi_scan_aps[j];
            s_wifi_scan_aps[j] = t;
            j--;
        }
    }
    s_wifi_scan_cnt = n;
    s_wifi_scan_state = 2;
    s_wifi_last_err[0] = '\0';
}

static bool wifi_start_scan(void) {
    if (s_wifi_scan_state == 1) return true;
    s_wifi_last_err[0] = '\0';
    s_wifi_scan_cnt = 0;
    wifi_scan_config_t sc = {};
    sc.scan_type = WIFI_SCAN_TYPE_ACTIVE;
    sc.show_hidden = true;
    esp_err_t e = esp_wifi_scan_start(&sc, false);
    if (e != ESP_OK) {
        snprintf(s_wifi_last_err, sizeof(s_wifi_last_err), "scan_start err=%d", (int)e);
        return false;
    }
    s_wifi_scan_state = 1;
    return true;
}

static int wifi_refresh_scan_results(void) {
    if (s_wifi_scan_state != 2) return s_wifi_scan_cnt;
    s_wifi_scan_state = 0;
    return s_wifi_scan_cnt;
}

static bool wifi_has_saved_pwd(const char* ssid, char* out, size_t cap) {
    if (!ssid) return false;
    auto& sm = SsidManager::GetInstance();
    for (const auto& it : sm.GetSsidList()) {
        if (it.ssid == ssid) {
            if (out && cap) snprintf(out, cap, "%s", it.password.c_str());
            return true;
        }
    }
    return false;
}

static bool wifi_connect_ap(const char* ssid, const char* pass, int authmode) {
    if (!ssid || !ssid[0]) return false;
    char pw[64] = "";
    if (pass && pass[0]) snprintf(pw, sizeof(pw), "%s", pass);
    else wifi_has_saved_pwd(ssid, pw, sizeof(pw));
    if (!pw[0] && authmode > 0) return false; // 加密网络但未给密码
    auto& sm = SsidManager::GetInstance();
    sm.AddSsid(ssid, pw);
    wifi_config_t cfg = {};
    snprintf((char*)cfg.sta.ssid, sizeof(cfg.sta.ssid), "%s", ssid);
    memcpy((char*)cfg.sta.password, pw, sizeof(cfg.sta.password));
    cfg.sta.threshold.authmode = (pw[0] == '\0') ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
    esp_err_t e = esp_wifi_set_config(WIFI_IF_STA, &cfg);
    if (e != ESP_OK) {
        snprintf(s_wifi_last_err, sizeof(s_wifi_last_err), "set_config err=%d", (int)e);
        return false;
    }
    esp_wifi_disconnect();
    e = esp_wifi_connect();
    if (e != ESP_OK && e != ESP_ERR_WIFI_CONN) {
        snprintf(s_wifi_last_err, sizeof(s_wifi_last_err), "connect err=%d", (int)e);
        return false;
    }
    return true;
}

static int url_decode(const char* src, char* dst, int cap) {
    int n = 0;
    while (*src && n < cap - 1) {
        if (*src == '%' && src[1] && src[2]) {
            char h[3] = {src[1], src[2], 0};
            dst[n++] = (char)strtol(h, nullptr, 16);
            src += 3;
        } else if (*src == '+') {
            dst[n++] = ' ';
            src++;
        } else {
            dst[n++] = *src++;
        }
    }
    dst[n] = 0;
    return n;
}

static const char WIFI_CFG_HTML[] = R"html(<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>副屏 WiFi 配网</title><style>body{background:#000;color:#f3f4ef;font:15px system-ui;margin:16px}.c{background:#12151c;border:1px solid #262c38;border-radius:12px;padding:14px;margin-bottom:12px}h1{font-size:18px;color:#ff5500;margin:0 0 10px}button{background:#ff5500;color:#000;border:0;border-radius:8px;padding:9px 16px;font-weight:700}input{background:#05070a;color:#fff;border:1px solid #262c38;border-radius:8px;padding:9px;width:calc(100% - 20px);margin:6px 0}.row{padding:9px 10px;border-bottom:1px solid #262c38;cursor:pointer}.row:hover{background:#1c2230}.m{color:#8b95a5;font-size:12px}</style></head><body><div class="c"><h1>副屏 WiFi 配网</h1><button onclick="scan()">扫描附近网络</button><div id="st" class="m">点扫描后等待结果</div><div id="list"></div></div><div class="c"><div>连接指定网络</div><input id="ssid" placeholder="WiFi 名称 (SSID)"><input id="pass" type="password" placeholder="密码（开放网络留空）"><button onclick="connect()">连接</button><div id="msg" class="m"></div></div><script>let aps=[];{let q=new URLSearchParams(location.search).get('ssid');if(q)document.getElementById('ssid').value=q;}async function scan(){document.getElementById('st').textContent='扫描中...';let r=await fetch('/api/wifi/scan').then(x=>x.json());if(r.scanning){setTimeout(scan,1800);return}aps=r.aps||[];document.getElementById('st').textContent='找到 '+aps.length+' 个网络';document.getElementById('list').innerHTML=aps.map((a,i)=>'<div class="row" onclick="pick('+i+')"><b>'+a.ssid+'</b> <span class="m">'+a.rssi+'dBm '+(a.saved?'[已保存]':(a.auth===0?'[开放]':'[加密]'))+'</span></div>').join('')}function pick(i){document.getElementById('ssid').value=aps[i].ssid;document.getElementById('pass').value='';document.getElementById('msg').textContent=aps[i].auth===0?'开放网络，点连接':(aps[i].saved?'已保存密码，点连接':'请输入密码后点连接')}async function connect(){let s=encodeURIComponent(document.getElementById('ssid').value),p=encodeURIComponent(document.getElementById('pass').value);let r=await fetch('/api/wifi/connect?ssid='+s+'&pass='+p).then(x=>x.json());document.getElementById('msg').textContent=r.ok?'已下发连接，请稍候':('连接失败: '+(r.err||'未知'))}</script></body></html>)html";

static void __attribute__((noinline)) handle_wifi_api(int fd, const char* req) {
    static char body[2048];
    static char r[2400];
    if (strncmp(req, "GET /api/wifi/scan", 18) == 0) {
        snprintf(body, sizeof(body), "{\"ok\":true,\"scanning\":true,\"aps\":[]}");
        if (s_wifi_scan_state == 2) {
            int n = wifi_refresh_scan_results();
            int len = snprintf(body, sizeof(body), "{\"ok\":true,\"scanning\":false,\"err\":\"%s\",\"aps\":[", s_wifi_last_err);
            for (int i = 0; i < n && len < (int)sizeof(body) - 120; i++) {
                const wifi_ap_record_t& a = s_wifi_scan_aps[i];
                char saved_pw[64] = "";
                bool saved = wifi_has_saved_pwd((const char*)a.ssid, saved_pw, sizeof(saved_pw));
                int w = snprintf(body + len, sizeof(body) - len, "%s{\"ssid\":\"%s\",\"rssi\":%d,\"auth\":%u,\"saved\":%s}",
                                 i ? "," : "", (const char*)a.ssid, (int)a.rssi, (unsigned)a.authmode,
                                 saved ? "true" : "false");
                if (w > 0) len += w;
            }
            snprintf(body + len, sizeof(body) - len, "]}");
        } else if (s_wifi_scan_state == 0) {
            if (!wifi_start_scan()) {
                snprintf(body, sizeof(body), "{\"ok\":false,\"err\":\"%s\"}", s_wifi_last_err);
            }
        }
        int n = snprintf(r, sizeof(r),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sContent-Length: %d\r\nConnection: close\r\n\r\n%s",
            CORS_HDR, (int)strlen(body), body);
        if (n > 0 && n <= (int)sizeof(r)) send_all_blocking(fd, r, n);
        return;
    }
    if (strncmp(req, "GET /api/wifi/connect", 21) == 0) {
        char ssid[64] = "", pass[64] = "";
        const char* q = strchr(req, '?');
        if (q) {
            const char* ps = strstr(q, "ssid=");
            if (ps) {
                ps += 5;
                const char* end = ps;
                while (*end && *end != '&' && *end != ' ') end++;
                char tmp[128] = "";
                int l = (int)(end - ps);
                if (l > 120) l = 120;
                memcpy(tmp, ps, l);
                url_decode(tmp, ssid, sizeof(ssid));
            }
            const char* pp = strstr(q, "pass=");
            if (pp) {
                pp += 5;
                const char* end = pp;
                while (*end && *end != '&' && *end != ' ') end++;
                char tmp[128] = "";
                int l = (int)(end - pp);
                if (l > 120) l = 120;
                memcpy(tmp, pp, l);
                url_decode(tmp, pass, sizeof(pass));
            }
        }
        bool ok = wifi_connect_ap(ssid, pass, -1);
        snprintf(body, sizeof(body), "{\"ok\":%s,\"err\":\"%s\"}", ok ? "true" : "false", ok ? "" : s_wifi_last_err);
        int n = snprintf(r, sizeof(r),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sContent-Length: %d\r\nConnection: close\r\n\r\n%s",
            CORS_HDR, (int)strlen(body), body);
        if (n > 0 && n <= (int)sizeof(r)) send_all_blocking(fd, r, n);
        return;
    }
    if (strncmp(req, "GET /wifi", 9) == 0) {
        int n = snprintf(r, sizeof(r),
            "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n%sContent-Length: %d\r\nConnection: close\r\n\r\n",
            CORS_HDR, (int)sizeof(WIFI_CFG_HTML) - 1);
        if (n > 0 && n <= (int)sizeof(r)) send_all_blocking(fd, r, n);
        send_all_blocking(fd, WIFI_CFG_HTML, (int)sizeof(WIFI_CFG_HTML) - 1);
        return;
    }
}

static void process_request(int fd, const char* req, int req_len) {
    if (strncmp(req, "OPTIONS", 7) == 0) {
        char r[512];
        int n = snprintf(r, sizeof(r), "HTTP/1.1 204 No Content\r\n%sConnection: close\r\n\r\n", CORS_HDR);
        if (n < 0 || n > (int)sizeof(r)) n = (int)sizeof(r);
        send_all_blocking(fd, r, n);
        return;
    }

    if (strncmp(req, "GET /api/wifi/", 14) == 0 || strncmp(req, "GET /wifi ", 10) == 0 || strncmp(req, "GET /wifi?", 10) == 0) {
        handle_wifi_api(fd, req);
        return;
    }
    if (nav_tf_handle_http(fd, req, req_len)) return;

    if (strncmp(req, "GET /ping", 9) == 0) {
        char r[512];
        int n = snprintf(r, sizeof(r),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n"
            "{\"ok\":true,\"nav_portrait\":%d}", CORS_HDR, (int)g_portrait_on);
        if (n < 0 || n > (int)sizeof(r)) n = (int)sizeof(r);
        send_all_blocking(fd, r, n);
        return;
    }
    if (strncmp(req, "GET /settings", 13) == 0) {
        if (strstr(req, "open=1")) nav_settings_set(true);
        else if (strstr(req, "open=0")) nav_settings_set(false);
        else nav_settings_toggle();
        const char* ok = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n{\"ok\":true}";
        send_all_blocking(fd, ok, (int)strlen(ok));
        return;
    }

    if (strncmp(req, "GET /status", 11) == 0) {
        int roads_n = -1, route_pts = -1;
        if (g_map && g_map_mux && xSemaphoreTake(g_map_mux, pdMS_TO_TICKS(30)) == pdTRUE) {
            roads_n = g_map->road_cnt;
            route_pts = g_map->route_n;
            xSemaphoreGive(g_map_mux);
        }
        int ble_conn = 0, ble_mtu = 23;
        uint32_t ble_crc_err = 0, ble_msg_ok = 0, ble_rx_age = 0;
        nav_ble_get_info(&ble_conn, &ble_mtu, &ble_crc_err, &ble_msg_ok, &ble_rx_age);
        uint32_t t_ok = 0, t_err = 0, t_fr = 0;
        int t_lx = 0, t_ly = 0;
        waveshare_3_5b_touch_stats(&t_ok, &t_err, &t_fr, &t_lx, &t_ly);
        if (g_vol_target_ui < 0) {
            AudioCodec* sc = Board::GetInstance().GetAudioCodec();
            g_vol_target_ui = sc ? sc->output_volume() : -1;
        }
        if (g_bri_target_ui < 0) {
            Backlight* sb = Board::GetInstance().GetBacklight();
            g_bri_target_ui = sb ? (int)sb->brightness() : -1;
        }
        char r[1280];
        char tf_f[160];
        nav_tf_status_fields(tf_f, sizeof(tf_f));
        int n = snprintf(r, sizeof(r),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n"
            "{\"ok\":true,\"nav_portrait\":%d,\"roads\":%d,\"route_n\":%d,"
            "\"ble_conn\":%d,\"ble_mtu\":%d,\"ble_crc_err\":%lu,\"ble_msg_ok\":%lu,\"ble_rx_age_ms\":%lu,"
            "\"settings_open\":%d,\"vol\":%d,\"bri\":%d,\"t_ok\":%lu,\"t_err\":%lu,\"t_frames\":%lu,\"t_lx\":%d,\"t_ly\":%d,\"drag\":%d,\"music_open\":%d,\"music_manual\":%d,\"north_up\":%d,\"m_rx\":%lu,\"m_len\":%d,"
            "\"lch_mode\":%d,\"ble_init_rc\":%d,\"ble_adv_rc\":%d,\"ble_sync\":%d,\"ble_mem\":%d,\"ble_blk\":%d%s}",
            CORS_HDR, (int)g_portrait_on, roads_n, route_pts,
            ble_conn, ble_mtu, (unsigned long)ble_crc_err, (unsigned long)ble_msg_ok, (unsigned long)ble_rx_age,
            (int)g_set_open, g_vol_target_ui, g_bri_target_ui,
            (unsigned long)t_ok, (unsigned long)t_err, (unsigned long)t_fr, t_lx, t_ly, (int)g_slider_drag_act, (int)g_music_open, (int)g_music_manual, (int)g_north_up, (unsigned long)g_music_rx_cnt, (int)strlen(g_music_title), (int)g_home_lch_mode, g_nav_ble_init_rc, g_nav_ble_adv_rc, g_nav_ble_sync_cnt, g_nav_ble_int_free, g_nav_ble_int_blk, tf_f);
        if (n < 0 || n > (int)sizeof(r)) n = (int)sizeof(r);
        send_all_blocking(fd, r, n);
        return;
    }

    if (strncmp(req, "GET /home", 9) == 0) {
        g_req_lch_cmd.store(1);
        char r[384];
        int n = snprintf(r, sizeof(r), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true}", CORS_HDR);
        send_all_blocking(fd, r, n);
        return;
    }
    if (strncmp(req, "GET /applaunch", 14) == 0) {
        int app_id = query_int(req, "id", 0);
        g_req_lch_app.store(app_id);
        char r[384];
        int n = snprintf(r, sizeof(r), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"id\":%d}", CORS_HDR, app_id);
        send_all_blocking(fd, r, n);
        return;
    }

    if (strncmp(req, "GET /start", 10) == 0) {
        NavData d;
        memset(&d, 0, sizeof(d));
        char v[24];
        if (query_param(req, "turn", v, sizeof(v))) strncpy(d.turn, v, sizeof(d.turn) - 1);
        else strcpy(d.turn, "right");
        char rd[80];
        if (query_param(req, "road", rd, sizeof(rd))) strncpy(d.road, rd, sizeof(d.road) - 1);
        d.dist   = query_int(req, "dist", 300);
        d.alt    = query_int(req, "alt", 0);
        d.speed  = query_int(req, "speed", 0);
        d.temp   = query_int(req, "temp", 0);
        d.has_temp = query_param(req, "temp", v, sizeof(v));
        d.manual = true;
        d.fresh  = true;
        d.stamp_ms = now_ms();
        nav_set(d);
        if (d.stop) clear_map_scene();
        ESP_LOGI(TAG, "http GET /start turn=%s dist=%d", d.turn, d.dist);
    } else if (strncmp(req, "GET /stop", 9) == 0) {
        NavData d;
        memset(&d, 0, sizeof(d));
        clear_map_scene();
        nav_set(d);
        ESP_LOGI(TAG, "http GET /stop");
    } else if (strncmp(req, "GET / ", 6) == 0 || strncmp(req, "GET /?", 7) == 0 || strncmp(req, "GET /app", 8) == 0 || strncmp(req, "GET /index.html", 15) == 0) {
        serve_web_page_impl(fd);
        return;
    } else if (strncmp(req, "POST ", 5) == 0) {
        const char* b = strstr(req, "\r\n\r\n");
        const char* body = b ? b + 4 : strchr(req, '{');
        while (body && (*body == ' ' || *body == '\r' || *body == '\n' || *body == '\t')) ++body;
        if (body && *body == '{') handle_nav_json(body);
    }

    char r[256];
    int n = snprintf(r, sizeof(r),
        "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true}",
        CORS_HDR);
    if (n < 0 || n > (int)sizeof(r)) n = (int)sizeof(r);
    send_all_blocking(fd, r, n);
}

// 非阻塞轮询服务器：任何预连接/半开连接都不会卡死主循环
static void nav_tcp_task(void* /*arg*/) {
    const int MAX_CONN = 3;
    const int BUF_CAP  = 204800;
    int sfd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (sfd < 0) { ESP_LOGE(TAG, "socket failed"); vTaskDelete(nullptr); return; }

    int opt = 1;
    setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(NAV_PORT);
    if (bind(sfd, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "bind failed"); close(sfd); vTaskDelete(nullptr); return;
    }
    listen(sfd, 8);

    int nb_mode = 1;
    lwip_ioctl(sfd, FIONBIO, &nb_mode);
    ESP_LOGI(TAG, "nav non-blocking HTTP server listening on %d", NAV_PORT);

    struct Slot { int fd; uint32_t last_ms; int len; char* buf; };
    Slot slots[MAX_CONN];
    for (int i = 0; i < MAX_CONN; i++) {
        slots[i].fd = -1; slots[i].buf = nullptr; slots[i].len = 0; slots[i].last_ms = 0;
    }
    for (int i = 0; i < MAX_CONN; i++) {
        slots[i].buf = (char*)heap_caps_malloc(BUF_CAP, MALLOC_CAP_SPIRAM);
        if (!slots[i].buf) ESP_LOGE(TAG, "alloc http buf %d failed", i);
    }

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(10));
        uint32_t now = now_ms();

        // 1) 接受所有待处理新连接
        while (true) {
            int fd = accept(sfd, nullptr, nullptr);
            if (fd < 0) break;
            int m = 1;
            lwip_ioctl(fd, FIONBIO, &m);
            int slot = -1;
            for (int i = 0; i < MAX_CONN; i++) if (slots[i].fd < 0 && slots[i].buf) { slot = i; break; }
            if (slot < 0) { close(fd); continue; }
            slots[slot].fd = fd; slots[slot].len = 0; slots[slot].last_ms = now;
        }

        // 2) 读取并处理各连接
        for (int i = 0; i < MAX_CONN; i++) {
            if (slots[i].fd < 0 || !slots[i].buf) continue;
            int fd = slots[i].fd;
            bool closed_peer = false;
            for (int k = 0; k < 16; k++) {
                if (slots[i].len >= BUF_CAP - 1) break;
                int r = recv(fd, slots[i].buf + slots[i].len, BUF_CAP - 1 - slots[i].len, 0);
                if (r > 0) { slots[i].len += r; slots[i].buf[slots[i].len] = '\0'; slots[i].last_ms = now; }
                else if (r == 0) { closed_peer = true; break; }
                else break;   // EAGAIN 等下次
            }
            if (slots[i].len > 0 && (req_complete(slots[i].buf, slots[i].len) || closed_peer)) {
                slots[i].buf[slots[i].len] = '\0';
                process_request(fd, slots[i].buf, slots[i].len);
                close(fd);
                slots[i].fd = -1; slots[i].len = 0;
            } else if (closed_peer || (now - slots[i].last_ms > 9000)) {
                close(fd);
                slots[i].fd = -1; slots[i].len = 0;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// BLE 显示投影入口（由 nav_ble.cc 解码重组后调用，与 HTTP 共用同一套状态机）
// ---------------------------------------------------------------------------
void nav_panel_ble_snapshot_ex(const char* turn, int dist, int speed, int alt, int temp,
                               bool has_temp, float hdg, float mpp, const char* road, bool stop,
                               uint32_t rem_m, uint32_t rem_s, uint8_t progress,
                               uint8_t eta_h, uint8_t eta_m) {
    if (g_map && g_map_mux && xSemaphoreTake(g_map_mux, pdMS_TO_TICKS(30)) == pdTRUE) {
        if (hdg >= 0.0f && hdg < 360.0f) g_map->hdg = hdg;
        if (mpp >= 0.3f && mpp <= 50.0f) g_map->mpp = mpp;
        xSemaphoreGive(g_map_mux);
    }
    NavData d;
    memset(&d, 0, sizeof(d));
    strncpy(d.turn, turn ? turn : "straight", sizeof(d.turn) - 1);
    strncpy(d.road, road ? road : "", sizeof(d.road) - 1);
    d.dist = dist;
    d.speed = speed < 0 ? 0 : speed;
    d.alt = alt;
    d.temp = temp;
    d.has_temp = has_temp;
    d.manual = false;
    d.fresh = !stop;
    d.stop = stop;
    d.phone_data = !stop;
    d.rem_m = rem_m;
    d.rem_s = rem_s;
    d.progress = progress;
    d.eta_h = eta_h;
    d.eta_m = eta_m;
    d.stamp_ms = now_ms();
    if (stop) clear_map_scene();
    nav_set(d);
}

void nav_panel_ble_snapshot(const char* turn, int dist, int speed, int alt, int temp,
                            bool has_temp, float hdg, float mpp, const char* road, bool stop) {
    nav_panel_ble_snapshot_ex(turn, dist, speed, alt, temp, has_temp, hdg, mpp, road, stop,
                              0, 0, 0, 255, 0);
}

void nav_panel_ble_music(const char* title, const char* artist, const char* lyric,
                         bool playing, const uint16_t* cover565) {
    g_music_rx_cnt++;
    if (nav_tf_is_playing()) {
        // 本地 TF 正在播放时，手机后台推送只计数不抢占本地播放页
        return;
    }
    if (playing && title && title[0] != '\0') nav_tf_yield_to_phone();
    bool same_title = (g_music_title[0] != '\0' && title && strncmp(g_music_title, title, sizeof(g_music_title) - 1) == 0);
    bool keep_old_cover = (cover565 == nullptr && same_title && g_music_has_cover);
    strncpy(g_music_title, title ? title : "", sizeof(g_music_title) - 1);
    g_music_title[sizeof(g_music_title) - 1] = '\0';
    strncpy(g_music_artist, artist ? artist : "", sizeof(g_music_artist) - 1);
    g_music_artist[sizeof(g_music_artist) - 1] = '\0';
    strncpy(g_music_lyric, lyric ? lyric : "", sizeof(g_music_lyric) - 1);
    g_music_lyric[sizeof(g_music_lyric) - 1] = '\0';
    g_music_playing = playing;
    if (cover565) {
        memcpy(g_music_cover565, cover565, sizeof(g_music_cover565));
        g_music_has_cover = true;
    } else if (!keep_old_cover) {
        g_music_has_cover = false;
    }
    g_music_dirty = true;
    g_music_last_ms = now_ms();
    // 暂停时保留音乐页（g_music_auto 由歌名是否为空决定），只有歌单清空/断开蓝牙才自动退出
    g_music_auto = (g_music_title[0] != '\0');
    ESP_LOGI(TAG, "music: %s - %s playing=%d cover=%d",
             g_music_title, g_music_artist, (int)g_music_playing, (int)g_music_has_cover);
}

bool nav_music_toggle(void) {
    if (!g_ready || !g_music_layer) return false;
    g_music_manual = !g_music_manual;
    if (g_music_manual) {
        g_music_open = true;
        g_music_dirty = true;
        nav_tf_on_manual_open();
        if (g_music_title[0] == '\0' && nav_tf_has_songs()) {
            nav_tf_start_from_ui(2);
        }
    } else {
        g_music_auto = false;
        g_music_open = false;
        nav_tf_dismiss_ui();
    }
    return true;
}

void nav_music_close_auto(void) {
    g_music_auto = false;
    g_music_open = false;
    g_music_dirty = true;
}

bool nav_music_is_open(void) {
    return g_music_open;
}

void nav_panel_ble_route(const int16_t* xy_pairs, int n_pts, float hdg, float mpp) {
    if (!g_map || !g_map_mux || !xy_pairs) return;
    if (n_pts > MAP_MAX_ROUTE) n_pts = MAP_MAX_ROUTE;
    if (n_pts < 0) n_pts = 0;
    if (xSemaphoreTake(g_map_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
        for (int i = 0; i < n_pts; i++) {
            g_map->rx[i] = xy_pairs[i * 2];
            g_map->ry[i] = xy_pairs[i * 2 + 1];
        }
        g_map->route_n = (int16_t)n_pts;
        if (hdg > 0.0f && hdg < 360.0f) g_map->hdg = hdg;
        if (mpp >= 0.3f && mpp <= 50.0f) g_map->mpp = mpp;
        g_map->has_data = (g_map->route_n >= 2 || g_map->road_cnt > 0);
        g_map->rev++;
        xSemaphoreGive(g_map_mux);
        g_map_dirty = true;
    }
}

void nav_panel_ble_roads(const NavBleRoad* roads, int road_cnt, float hdg, float mpp) {
    if (!g_map || !g_map_mux || !roads) return;
    if (road_cnt > MAP_MAX_ROADS) road_cnt = MAP_MAX_ROADS;
    if (road_cnt < 0) road_cnt = 0;
    if (xSemaphoreTake(g_map_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
        int cnt = 0;
        for (int r = 0; r < road_cnt && cnt < MAP_MAX_ROADS; r++) {
            int n = roads[r].n;
            if (n < 2 || n > MAP_MAX_PTS) continue;
            g_map->roads[cnt].cls = roads[r].cls;
            g_map->roads[cnt].n = (uint8_t)n;
            for (int j = 0; j < n; j++) {
                g_map->roads[cnt].dx[j] = roads[r].dx[j];
                g_map->roads[cnt].dy[j] = roads[r].dy[j];
            }
            cnt++;
        }
        g_map->road_cnt = (uint8_t)cnt;
        if (hdg > 0.0f && hdg < 360.0f) g_map->hdg = hdg;
        if (mpp >= 0.3f && mpp <= 50.0f) g_map->mpp = mpp;
        g_map->has_data = (cnt > 0 || g_map->route_n >= 2);
        g_map->rev++;
        xSemaphoreGive(g_map_mux);
        g_map_dirty = true;
    }
}

// 对外入口
// ---------------------------------------------------------------------------

// ===========================================================================
// BOOT 长按 1 秒呼出：可视化设置面板（WiFi / 音量 / 亮度）
// 纯黑底 + 纯白字，自适应横竖屏，独立覆盖层，不改动导航页布局
// ===========================================================================
#include "board.h"
#include "audio_codec.h"

LV_FONT_DECLARE(BUILTIN_TEXT_FONT);

static lv_obj_t* g_set_vol_val = nullptr;
static lv_obj_t* g_set_bri_val = nullptr;
static uint8_t*  g_set_vol_buf = nullptr; static int g_set_vol_stride = 0;
static uint8_t*  g_set_bri_buf = nullptr; static int g_set_bri_stride = 0;
static lv_obj_t* g_set_vol_fill = nullptr;
static lv_obj_t* g_set_bri_fill = nullptr;
static lv_obj_t* g_set_sig[4] = {nullptr, nullptr, nullptr, nullptr};
static int g_set_vol_bar_w = 100;


static int g_set_bri_bar_w = 100;

bool nav_settings_is_open(void) { return g_set_open; }
void nav_settings_toggle(void) { g_set_open = !g_set_open; ESP_LOGI(TAG, "nav settings toggle -> %d", (int)g_set_open); }
void nav_settings_set(bool open) { if (!open) { pass_hide(); wifi_list_hide(); } g_set_open = open; ESP_LOGI(TAG, "nav settings set -> %d", (int)g_set_open); }

static void refresh_vol_ui(int v) {
    if (v < 0) v = 0;
    if (v > 100) v = 100;
    char b[16];
    snprintf(b, sizeof(b), "%d%%", v);
    if (g_set_vol_val) moto_canvas_text(g_set_vol_val, g_set_vol_buf, g_set_vol_stride, 82, 26, MC_CARD, b, MC_ICE, true, false);
    if (g_vol_track_bg) {
        int tw = lv_obj_get_width(g_vol_track_bg);
        int fw = tw * v / 100;
        if (g_set_vol_fill) lv_obj_set_width(g_set_vol_fill, fw);
        if (g_set_vol_knob) lv_obj_set_x(g_set_vol_knob, lv_obj_get_x(g_vol_track_bg) + fw - 12);
    }
}

static void refresh_bri_ui(int v) {
    if (v < 0) v = 0;
    if (v > 100) v = 100;
    char b[16];
    snprintf(b, sizeof(b), "%d%%", v);
    if (g_set_bri_val) moto_canvas_text(g_set_bri_val, g_set_bri_buf, g_set_bri_stride, 82, 26, MC_CARD, b, MC_ICE, true, false);
    if (g_bri_track_bg) {
        int tw = lv_obj_get_width(g_bri_track_bg);
        int fw = tw * v / 100;
        if (g_set_bri_fill) lv_obj_set_width(g_bri_track_bg == nullptr ? 0 : g_set_bri_fill, fw);
        if (g_set_bri_knob) lv_obj_set_x(g_set_bri_knob, lv_obj_get_x(g_bri_track_bg) + fw - 12);
    }
}

static void settings_apply_vol_delta(int dir) {
    AudioCodec* codec = Board::GetInstance().GetAudioCodec();
    if (g_vol_target_ui < 0) g_vol_target_ui = codec ? codec->output_volume() : 50;
    int v = g_vol_target_ui + dir * 5;
    if (v < 0) v = 0;
    if (v > 100) v = 100;
    g_vol_target_ui = v;
    refresh_vol_ui(v); // 仅刷新 UI，松手一次性写音频芯片与 NVS
}

static void settings_apply_bri_delta(int dir) {
    Backlight* bl = Board::GetInstance().GetBacklight();
    if (g_bri_target_ui < 0) g_bri_target_ui = bl ? (int)bl->brightness() : 100;
    int v = g_bri_target_ui + dir * 5;
    if (v < 0) v = 0;
    if (v > 100) v = 100;
    settings_set_bri_pct(v);
}

static void settings_preview_vol_ui(int pct) {
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    g_vol_target_ui = pct;
    refresh_vol_ui(pct); // 纯内存刷新，拖动过程零 I2C / 零 NVS 写
}

static void settings_commit_hold(void) {
    if (g_vol_target_ui >= 0) {
        AudioCodec* codec = Board::GetInstance().GetAudioCodec();
        if (codec && codec->output_volume() != g_vol_target_ui) {
            codec->SetOutputVolume(g_vol_target_ui);
        }
    }
    if (g_bri_target_ui >= 0) {
        Backlight* bl = Board::GetInstance().GetBacklight();
        if (bl) bl->SetBrightness((uint8_t)g_bri_target_ui, false);
        // Backlight::SetBrightness(v,true) 在亮度已到位时会提前 return 导致漏存 NVS，这里显式保存一次
        Settings ds("display", true);
        ds.SetInt("brightness", g_bri_target_ui);
    }
}

static void settings_set_vol_pct(int pct) {
    settings_preview_vol_ui(pct);
    AudioCodec* codec = Board::GetInstance().GetAudioCodec();
    if (codec && codec->output_volume() != g_vol_target_ui) codec->SetOutputVolume(g_vol_target_ui);
}

static void settings_set_bri_pct(int pct) {
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    g_bri_target_ui = pct;
    g_bri_change_ms = now_ms();
    Backlight* bl = Board::GetInstance().GetBacklight();
    if (bl) bl->SetBrightness((uint8_t)pct, false);
    refresh_bri_ui(pct);
}

static void settings_close_cb(lv_event_t* /*e*/) { g_set_open = false; }

static void settings_update(void) {
    if (!g_set_open || !g_set_built) return;
    char buf[96];
    wifi_ap_record_t ap;
    memset(&ap, 0, sizeof(ap));
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        snprintf(buf, sizeof(buf), "%s", (const char*)ap.ssid);
        moto_canvas_text(g_set_wifi_c, g_set_wifi_buf, g_set_wifi_stride, 220, 24,
                         MC_CARD, buf, MC_WHITE, false, true);
        int bars = ap.rssi > -55 ? 4 : (ap.rssi > -68 ? 3 : (ap.rssi > -80 ? 2 : 1));
        char ipb[80];
        esp_netif_t* netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        esp_netif_ip_info_t ipinfo;
        memset(&ipinfo, 0, sizeof(ipinfo));
        if (netif && esp_netif_get_ip_info(netif, &ipinfo) == ESP_OK) {
            uint32_t a = (uint32_t)ipinfo.ip.addr;
            snprintf(ipb, sizeof(ipb), "IP %u.%u.%u.%u  %ddBm",
                     (unsigned)(a & 0xFF), (unsigned)((a >> 8) & 0xFF),
                     (unsigned)((a >> 16) & 0xFF), (unsigned)((a >> 24) & 0xFF), ap.rssi);
        } else {
            snprintf(ipb, sizeof(ipb), "信号 %d/4  (%ddBm)", bars, ap.rssi);
        }
        moto_canvas_text(g_set_ip_c, g_set_ip_buf, g_set_ip_stride, 240, 22,
                         MC_CARD, ipb, MC_QUIET, false, false);
        for (int i = 0; i < 4; i++) {
            if (g_set_sig[i]) lv_obj_set_style_bg_color(g_set_sig[i],
                lv_color_hex(i < bars ? MC_ICE : MC_GRAF), 0);
        }
    } else {
        moto_canvas_text(g_set_wifi_c, g_set_wifi_buf, g_set_wifi_stride, 220, 24,
                         MC_CARD, "WiFi 未连接", MC_WHITE, false, true);
        moto_canvas_text(g_set_ip_c, g_set_ip_buf, g_set_ip_stride, 240, 22,
                         MC_CARD, "蓝牙通道不受影响", MC_QUIET, false, false);
        for (int i = 0; i < 4; i++) {
            if (g_set_sig[i]) lv_obj_set_style_bg_color(g_set_sig[i], lv_color_hex(MC_GRAF), 0);
        }
    }
    if (g_slider_drag_act == 0) {
        AudioCodec* codec = Board::GetInstance().GetAudioCodec();
        int vol = codec ? codec->output_volume() : 0;
        g_vol_target_ui = vol;
        refresh_vol_ui(vol);
        Backlight* bl = Board::GetInstance().GetBacklight();
        if (now_ms() - g_bri_change_ms > 900) {
            int bv = bl ? (int)bl->brightness() : 100;
            g_bri_target_ui = bv;
            refresh_bri_ui(bv);
        }
    }
}

// 构建滑条卡片内部：图标 + 中文标题 + 数值 + 圆钮(-/+) + 宽触控轨道 + 圆钮滑块
static lv_obj_t* build_slider_card(lv_obj_t* parent, int x, int y, int cw, int ch,
                                   const char* title, int icon_id, uint32_t accent,
                                   bool is_vol) {
    lv_obj_t* card = make_rect(parent, x, y, cw, ch, MC_CARD, 16);
    moto_style_obj(card, MC_CARD, MC_GRAF, 2, 16);
    make_vec_icon(card, 14, 12, 30, 30, icon_id, icon_id == 3 ? MC_AMBER : accent);
    moto_make_cjk(card, 50, 12, 80, 28, title, MC_WHITE, MC_CARD, false, true, nullptr, nullptr);

    lv_obj_t* val = moto_make_cjk(card, cw - 96, 13, 82, 26, "0%", accent, MC_CARD,
                                  true, false, is_vol ? &g_set_vol_buf : &g_set_bri_buf,
                                  is_vol ? &g_set_vol_stride : &g_set_bri_stride);

    int btn_d = 36;
    int btn_y = 66;
    lv_obj_t* minus_b = moto_round_btn(card, 14, btn_y, btn_d, MC_PANEL, MC_GRAF, 1);
    lv_obj_t* plus_b  = moto_round_btn(card, cw - 50, btn_y, btn_d, MC_PANEL, MC_GRAF, 1);
    // 矢量 +/- 条（子级圆角矩形，居中）
    make_rect(minus_b, 10, 16, 16, 4, MC_WHITE, 2);
    make_rect(plus_b, 10, 16, 16, 4, MC_WHITE, 2);
    make_rect(plus_b, 16, 10, 4, 16, MC_WHITE, 2);

    int tx0 = 58, tw = cw - 116, ty = 79;
    lv_obj_t* track = make_rect(card, tx0, ty, tw, 10, MC_GRAF, 5);
    moto_style_obj(track, MC_GRAF, MC_GRAF, 0, 5);
    lv_obj_t* fill = make_rect(card, tx0, ty, tw / 2, 10, accent, 5);
    moto_style_obj(fill, accent, accent, 0, 5);
    uint32_t knob_bg = g_ui_light ? 0xFFFFFFu : 0xFFFFFFu;
    uint32_t knob_bd = g_ui_light ? 0x7A8699u : MC_BG;
    lv_obj_t* knob = make_rect(card, tx0 - 12, ty - 7, 24, 24, knob_bg, LV_RADIUS_CIRCLE);
    moto_style_obj(knob, knob_bg, knob_bd, 2, LV_RADIUS_CIRCLE);

    if (is_vol) {
        g_set_vol_val = val;
        g_set_vol_fill = fill;
        g_set_vol_bar_w = tw;
        g_set_vol_knob = knob;
        g_vol_track_bg = track;
        g_set_vol_minus = minus_b;
        g_set_vol_plus = plus_b;
    } else {
        g_set_bri_val = val;
        g_set_bri_fill = fill;
        g_set_bri_bar_w = tw;
        g_set_bri_knob = knob;
        g_bri_track_bg = track;
        g_set_bri_minus = minus_b;
        g_set_bri_plus = plus_b;
    }
    return card;
}


static void wifi_list_hide(void) {
    g_wifi_list_open = false;
    if (g_wifi_list_layer) lv_obj_add_flag(g_wifi_list_layer, LV_OBJ_FLAG_HIDDEN);
}

static void wifi_list_build(int W, int H) {
    if (g_wifi_list_layer && lv_obj_get_width(g_wifi_list_layer) == W &&
        lv_obj_get_height(g_wifi_list_layer) == H) return;
    if (g_wifi_list_layer) {
        lv_obj_delete(g_wifi_list_layer);
        g_wifi_list_layer = nullptr;
        for (int i = 0; i < 8; i++) { g_wifi_rows[i] = nullptr; g_wifi_row_buf[i] = nullptr; }
    }
    g_wifi_list_layer = make_rect_simple(lv_screen_active(), 0, 0, W, H, MC_BG, 0);
    moto_style_obj(g_wifi_list_layer, MC_BG, MC_GRAF, 0, 0);
    lv_obj_add_flag(g_wifi_list_layer, LV_OBJ_FLAG_CLICKABLE);
    make_rect_simple(g_wifi_list_layer, 12, 14, 5, 22, MC_ICE, 3);
    g_wifi_title_c = moto_make_cjk(g_wifi_list_layer, 24, 10, W - 124, 30, "WiFi 网络 · 扫描中",
                                   MC_WHITE, MC_BG, false, true, &g_wifi_title_buf, &g_wifi_title_stride);
    cjk_label_font20(g_wifi_title_c, 30);
    g_wifi_list_back = make_rect_simple(g_wifi_list_layer, W - 88, 11, 74, 32, MC_PANEL, 16);
    moto_style_obj(g_wifi_list_back, MC_PANEL, MC_GRAF, 1, 16);
    moto_make_cjk(g_wifi_list_back, 0, 0, 74, 32, "返回", MC_WHITE, MC_PANEL, true, true, nullptr, nullptr);
    int row_h = 30;
    int row_step = row_h + 2;
    s_wifi_vis_rows = (H - 50 - 30) / row_step;
    if (s_wifi_vis_rows > 8) s_wifi_vis_rows = 8;
    if (s_wifi_vis_rows < 1) s_wifi_vis_rows = 1;
    s_wifi_scroll_px = 0;
    for (int i = 0; i < 8; i++) {
        if (i >= s_wifi_vis_rows) {
            g_wifi_rows[i] = nullptr;
            g_wifi_row_buf[i] = nullptr;
            continue;
        }
        int y = 50 + i * row_step;
        lv_obj_t* row_bg = make_rect_simple(g_wifi_list_layer, 12, y, W - 24, row_h, MC_CARD, 10);
        moto_style_obj(row_bg, MC_CARD, MC_GRAF, 1, 10);
        g_wifi_rows[i] = moto_make_cjk(g_wifi_list_layer, 22, y + 2, W - 44, row_h - 4, "",
                                       MC_WHITE, MC_CARD, false, false, &g_wifi_row_buf[i], &g_wifi_row_stride[i]);
    }
    g_wifi_hint_c = moto_make_cjk(g_wifi_list_layer, 8, H - 28, W - 16, 24, "", MC_ICE, MC_BG,
                                  true, false, &g_wifi_hint_buf, &g_wifi_hint_stride);
    lv_obj_add_flag(g_wifi_list_layer, LV_OBJ_FLAG_HIDDEN);
}

static void wifi_list_refresh(int W, int H) {
    if (!g_wifi_list_layer) return;
    if (s_wifi_scan_state == 2) wifi_refresh_scan_results();
    const int row_step = 32;
    int max_scroll = (s_wifi_scan_cnt - s_wifi_vis_rows) * row_step;
    if (max_scroll < 0) max_scroll = 0;
    if (s_wifi_scroll_px < 0) s_wifi_scroll_px = 0;
    if (s_wifi_scroll_px > max_scroll) s_wifi_scroll_px = max_scroll;
    int row0 = s_wifi_scroll_px / row_step;

    const char* title = (s_wifi_scan_state == 1) ? "WiFi 网络 · 扫描中" : "WiFi 网络";
    moto_canvas_text(g_wifi_title_c, g_wifi_title_buf, g_wifi_title_stride, W - 124, 30,
                     MC_BG, title, MC_WHITE, false, true, 1.25f);
    for (int slot = 0; slot < s_wifi_vis_rows; slot++) {
        if (!g_wifi_rows[slot] || !g_wifi_row_buf[slot]) continue;
        int idx = row0 + slot;
        char line[96] = "";
        if (s_wifi_scan_state == 1) {
            if (slot == 0) snprintf(line, sizeof(line), "正在扫描附近网络...");
        } else if (idx < s_wifi_scan_cnt) {
            const wifi_ap_record_t& ap = s_wifi_scan_aps[idx];
            char saved_pw[64] = "";
            bool saved = wifi_has_saved_pwd((const char*)ap.ssid, saved_pw, sizeof(saved_pw));
            const char* tag = saved ? "[已存]" : (ap.authmode == WIFI_AUTH_OPEN ? "[开放]" : "[加密]");
            snprintf(line, sizeof(line), "%s  %s  %ddBm", (const char*)ap.ssid, tag, (int)ap.rssi);
        }
        moto_canvas_text(g_wifi_rows[slot], g_wifi_row_buf[slot], g_wifi_row_stride[slot], W - 44, 26,
                         MC_CARD, line, MC_WHITE, false, false);
    }
    char hint[120] = "";
    if (s_wifi_hint[0]) snprintf(hint, sizeof(hint), "%s", s_wifi_hint);
    else if (s_wifi_scan_cnt > s_wifi_vis_rows)
        snprintf(hint, sizeof(hint), "%d-%d / %d · 上下滑 · 点已存/开放直连",
                 row0 + 1, row0 + s_wifi_vis_rows, s_wifi_scan_cnt);
    else snprintf(hint, sizeof(hint), "点已存/开放直连 · 加密网络用网页配网");
    moto_canvas_text(g_wifi_hint_c, g_wifi_hint_buf, g_wifi_hint_stride, W - 16, 24,
                     MC_BG, hint, MC_SOFT, true, false);
}

static void wifi_row_tap(int i, int W, int H) {
    if (i < 0 || i >= s_wifi_scan_cnt) return;
    const wifi_ap_record_t& ap = s_wifi_scan_aps[i];
    char saved_pw[64] = "";
    bool saved = wifi_has_saved_pwd((const char*)ap.ssid, saved_pw, sizeof(saved_pw));
    if (ap.authmode == WIFI_AUTH_OPEN || saved) {
        if (wifi_connect_ap((const char*)ap.ssid, saved_pw, ap.authmode)) {
            snprintf(s_wifi_hint, sizeof(s_wifi_hint), "正在连接 %s", (const char*)ap.ssid);
        } else {
            snprintf(s_wifi_hint, sizeof(s_wifi_hint), "连接失败: %s", s_wifi_last_err);
        }
        wifi_list_refresh(W, H);
        wifi_list_hide();
    } else {
        // 未保存的加密网络：直接在板子屏幕弹出密码键盘页
        pass_begin((const char*)ap.ssid, W, H);
    }
}

// ---- 板载 WiFi 密码键盘页 ----
static const char* const PASS_KEYS[3][32] = {
    { "q","w","e","r","t","y","u","i",
      "o","p","a","s","d","f","g","h",
      "j","k","l","z","x","c","v","b",
      "n","m","-","_",".","@","#","!" },
    { "Q","W","E","R","T","Y","U","I",
      "O","P","A","S","D","F","G","H",
      "J","K","L","Z","X","C","V","B",
      "N","M","-","_",".","@","#","!" },
    { "1","2","3","4","5","6","7","8",
      "9","0","-","_","=","+","(",")",
      "[","]","{","}","/",":",";","'",
      "\\","|","~","*","&","%","$","?" }
};
static const char* const PASS_FKEY_LABEL[6] = { "abc", "ABC", "123", "空格", "清除", "连接" };

static void pass_redraw_input_box(int W) {
    if (!g_pass_input_c || !g_pass_input_buf) return;
    int cw = W - 24 - 72 - 12;
    const char* txt = s_pass_len > 0 ? s_pass_txt : "请输入密码 (WPA/WPA2 8位以上)";
    uint32_t fg = s_pass_len > 0 ? MC_WHITE : MC_QUIET;
    moto_canvas_text(g_pass_input_c, g_pass_input_buf, g_pass_input_stride, cw, 30,
                     MC_CARD, txt, fg, false, false);
}

static void pass_refresh_keys_labels(void) {
    for (int i = 0; i < 32; i++) {
        if (!g_pass_key_cv[i] || !g_pass_key_buf[i]) continue;
        moto_canvas_text(g_pass_key_cv[i], g_pass_key_buf[i], g_pass_key_stride[i],
                         s_pass_kw - 4, s_pass_kh - 4,
                         MC_PANEL, PASS_KEYS[s_pass_layout][i], MC_WHITE, true, true);
    }
    for (int k = 0; k < 6; k++) {
        if (!g_pass_fkey_cv[k] || !g_pass_fkey_buf[k]) continue;
        bool active_tab = (k < 3 && k == s_pass_layout);
        bool is_conn = (k == 5);
        uint32_t bg = is_conn ? MC_ICE : MC_PANEL;
        uint32_t fg = is_conn ? MC_ON_ICE : (active_tab ? MC_ICE : MC_WHITE);
        uint32_t border = (is_conn || active_tab) ? MC_ICE : MC_GRAF;
        moto_style_obj(g_pass_fkeys[k], bg, border, 1, 8);
        moto_canvas_text(g_pass_fkey_cv[k], g_pass_fkey_buf[k], g_pass_fkey_stride[k],
                         s_pass_fw - 4, s_pass_fh - 4,
                         bg, PASS_FKEY_LABEL[k], fg, true, true);
    }
}

static void pass_build(int W, int H) {
    if (g_pass_layer) {
        lv_obj_delete(g_pass_layer);
        g_pass_layer = nullptr;
    }
    for (int i = 0; i < 32; i++) { g_pass_keys[i] = nullptr; g_pass_key_cv[i] = nullptr; g_pass_key_buf[i] = nullptr; g_pass_key_stride[i] = 0; }
    for (int i = 0; i < 6; i++) { g_pass_fkeys[i] = nullptr; g_pass_fkey_cv[i] = nullptr; g_pass_fkey_buf[i] = nullptr; g_pass_fkey_stride[i] = 0; }

    g_pass_layer = make_rect_simple(lv_screen_active(), 0, 0, W, H, MC_BG, 0);
    moto_style_obj(g_pass_layer, MC_BG, MC_GRAF, 0, 0);
    lv_obj_add_flag(g_pass_layer, LV_OBJ_FLAG_CLICKABLE);

    make_rect_simple(g_pass_layer, 12, 14, 5, 22, MC_ICE, 3);
    cjk_label_font20(moto_make_cjk(g_pass_layer, 24, 10, W - 124, 30, "输入 WiFi 密码", MC_WHITE, MC_BG, false, true, nullptr, nullptr), 30);
    g_pass_back = make_rect_simple(g_pass_layer, W - 88, 11, 74, 32, MC_PANEL, 16);
    moto_style_obj(g_pass_back, MC_PANEL, MC_GRAF, 1, 16);
    moto_make_cjk(g_pass_back, 0, 0, 74, 32, "返回", MC_WHITE, MC_PANEL, true, true, nullptr, nullptr);

    g_pass_ssid_c = moto_make_cjk(g_pass_layer, 14, 46, W - 28, 24, "", MC_ICE, MC_BG, false, true,
                                  &g_pass_ssid_buf, &g_pass_ssid_stride);

    int del_w = 72;
    g_pass_input_card = make_rect_simple(g_pass_layer, 12, 76, W - 24 - del_w - 6, 34, MC_CARD, 10);
    moto_style_obj(g_pass_input_card, MC_CARD, MC_GRAF, 1, 10);
    g_pass_input_c = moto_make_cjk(g_pass_input_card, 6, 1, W - 24 - del_w - 12, 30, "", MC_WHITE, MC_CARD,
                                   false, false, &g_pass_input_buf, &g_pass_input_stride);
    g_pass_del = make_rect_simple(g_pass_layer, W - 12 - del_w, 76, del_w, 34, MC_PANEL, 10);
    moto_style_obj(g_pass_del, MC_PANEL, MC_GRAF, 1, 10);
    moto_make_cjk(g_pass_del, 0, 0, del_w, 34, "退格", MC_WHITE, MC_PANEL, true, true, nullptr, nullptr);

    int gap = 4;
    s_pass_kw = (W - 32 - 7 * gap) / 8;
    s_pass_kh = (H - 120 - 52 - 12) / 4;
    if (s_pass_kh > 34) s_pass_kh = 34;
    if (s_pass_kh < 22) s_pass_kh = 22;
    int row_step = s_pass_kh + gap;
    int ky0 = (H < 380) ? 116 : 168;
    for (int r = 0; r < 4; r++) {
        for (int c = 0; c < 8; c++) {
            int idx = r * 8 + c;
            int x = 16 + c * (s_pass_kw + gap);
            int y = ky0 + r * row_step;
            g_pass_keys[idx] = make_rect_simple(g_pass_layer, x, y, s_pass_kw, s_pass_kh, MC_PANEL, 8);
            moto_style_obj(g_pass_keys[idx], MC_PANEL, MC_GRAF, 1, 8);
            g_pass_key_cv[idx] = moto_make_cjk(g_pass_keys[idx], 2, 2, s_pass_kw - 4, s_pass_kh - 4, PASS_KEYS[0][idx],
                                              MC_WHITE, MC_PANEL, true, true,
                                              &g_pass_key_buf[idx], &g_pass_key_stride[idx]);
        }
    }

    int fstep_gap = 6;
    s_pass_fw = (W - 32 - 5 * fstep_gap) / 6;
    s_pass_fh = 32;
    int fy = ky0 + 4 * row_step;
    for (int k = 0; k < 6; k++) {
        int x = 16 + k * (s_pass_fw + fstep_gap);
        g_pass_fkeys[k] = make_rect_simple(g_pass_layer, x, fy, s_pass_fw, s_pass_fh, MC_PANEL, 8);
        g_pass_fkey_cv[k] = moto_make_cjk(g_pass_fkeys[k], 2, 2, s_pass_fw - 4, s_pass_fh - 4, PASS_FKEY_LABEL[k],
                                         MC_WHITE, MC_PANEL, true, true,
                                         &g_pass_fkey_buf[k], &g_pass_fkey_stride[k]);
    }
    pass_refresh_keys_labels();
    lv_obj_add_flag(g_pass_layer, LV_OBJ_FLAG_HIDDEN);
}

static void pass_hide(void) {
    g_pass_open = false;
    if (g_pass_layer) lv_obj_add_flag(g_pass_layer, LV_OBJ_FLAG_HIDDEN);
}

static void pass_begin(const char* ssid, int W, int H) {
    pass_build(W, H);
    if (!g_pass_layer) return;
    snprintf(s_pass_ssid, sizeof(s_pass_ssid), "%s", ssid ? ssid : "");
    s_pass_txt[0] = '\0';
    s_pass_len = 0;
    // 若已有保存密码则预填，方便直接修改
    char saved_pw[64] = "";
    if (wifi_has_saved_pwd(s_pass_ssid, saved_pw, sizeof(saved_pw)) && saved_pw[0]) {
        snprintf(s_pass_txt, sizeof(s_pass_txt), "%s", saved_pw);
        s_pass_len = (int)strlen(s_pass_txt);
    }
    s_pass_layout = 0;
    char line[80] = "";
    snprintf(line, sizeof(line), "网络: %s", s_pass_ssid);
    moto_canvas_text(g_pass_ssid_c, g_pass_ssid_buf, g_pass_ssid_stride, W - 28, 24,
                     MC_BG, line, MC_ICE, false, true);
    pass_redraw_input_box(W);
    pass_refresh_keys_labels();
    g_pass_open = true;
    lv_obj_remove_flag(g_pass_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_pass_layer, -1);
}

static void pass_tap_at(int x, int y, int W, int H) {
    (void)H;
    if (obj_hit(g_pass_back, x, y, 8)) {
        pass_hide();
        return;
    }
    if (obj_hit(g_pass_del, x, y, 8)) {
        if (s_pass_len > 0) { s_pass_len--; s_pass_txt[s_pass_len] = '\0'; pass_redraw_input_box(W); }
        return;
    }
    for (int i = 0; i < 32; i++) {
        if (g_pass_keys[i] && obj_hit(g_pass_keys[i], x, y, 4)) {
            if (s_pass_len < 62) {
                char ch[2] = { PASS_KEYS[s_pass_layout][i][0], '\0' };
                s_pass_txt[s_pass_len++] = ch[0];
                s_pass_txt[s_pass_len] = '\0';
                pass_redraw_input_box(W);
            }
            return;
        }
    }
    for (int k = 0; k < 6; k++) {
        if (!g_pass_fkeys[k] || !obj_hit(g_pass_fkeys[k], x, y, 4)) continue;
        if (k < 3) {
            s_pass_layout = k;
            pass_refresh_keys_labels();
        } else if (k == 3) {
            if (s_pass_len < 62) { s_pass_txt[s_pass_len++] = ' '; s_pass_txt[s_pass_len] = '\0'; pass_redraw_input_box(W); }
        } else if (k == 4) {
            s_pass_txt[0] = '\0'; s_pass_len = 0; pass_redraw_input_box(W);
        } else if (k == 5) {
            if (s_pass_len > 0 && s_pass_len < 8) {
                moto_canvas_text(g_pass_input_c, g_pass_input_buf, g_pass_input_stride, W - 108, 30,
                                 MC_CARD, "密码太短: WPA/WPA2 至少 8 位", MC_AMBER, false, false);
            } else if (wifi_connect_ap(s_pass_ssid, s_pass_txt, WIFI_AUTH_WPA2_PSK)) {
                snprintf(s_wifi_hint, sizeof(s_wifi_hint), "正在连接 %s", s_pass_ssid);
                pass_hide();
                wifi_list_hide();
            } else {
                moto_canvas_text(g_pass_input_c, g_pass_input_buf, g_pass_input_stride, W - 108, 30,
                                 MC_CARD, "连接启动失败，请重试", MC_AMBER, false, false);
            }
        }
        return;
    }
}

static void wifi_begin_scan(int W, int H) {
    wifi_list_build(W, H);
    s_wifi_scroll_px = 0;
    s_wifi_hint[0] = '\0';
    g_wifi_list_open = true;
    lv_obj_remove_flag(g_wifi_list_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_wifi_list_layer, -1);
    wifi_list_refresh(W, H);
    if (!wifi_start_scan()) {
        snprintf(s_wifi_hint, sizeof(s_wifi_hint), "扫描启动失败: %s", s_wifi_last_err);
        wifi_list_refresh(W, H);
    }
}

static void build_settings_layer(int W, int H) {
    ensure_theme_loaded();
    lv_obj_t* scr = lv_screen_active();
    g_set_layer = lv_obj_create(scr);
    lv_obj_set_pos(g_set_layer, 0, 0);
    lv_obj_set_size(g_set_layer, W, H);
    moto_style_obj(g_set_layer, MC_BG, MC_BG, 0, 0);
    lv_obj_add_flag(g_set_layer, LV_OBJ_FLAG_CLICKABLE);
    s_set_btn_cnt = 0;

    // 顶部标题栏：冰青竖条 + 「设置」+ 石墨胶囊关闭钮
    make_rect(g_set_layer, 16, 16, 5, 22, MC_ICE, 3);
    cjk_label_font20(moto_make_cjk(g_set_layer, 28, 12, 90, 30, "设置", MC_WHITE, MC_BG, false, true, nullptr, nullptr), 30);
    g_set_close_btn = make_rect(g_set_layer, W - 88, 11, 74, 32, MC_PANEL, 16);
    moto_style_obj(g_set_close_btn, MC_PANEL, MC_GRAF, 1, 16);
    moto_make_cjk(g_set_close_btn, 0, 0, 74, 32, "关闭", MC_WHITE, MC_PANEL, true, true, nullptr, nullptr);

    // 顶栏背景主题切换钮：显示当前模式「浅色」/「深色」，点击立即全局换肤并写入 NVS
    g_set_theme_btn = make_rect(g_set_layer, W - 178, 11, 84, 32, MC_PANEL, 16);
    moto_style_obj(g_set_theme_btn, MC_PANEL, MC_ICE, 1, 16);
    moto_make_cjk(g_set_theme_btn, 0, 0, 84, 32,
                  g_ui_light ? "浅色" : "深色",
                  MC_WHITE, MC_PANEL, true, true, nullptr, nullptr);

    bool landscape = (W >= H);
    if (landscape) {
        // 横屏 480x320：上方通栏 WiFi 状态卡，下方左右并列音量/亮度滑条卡
        lv_obj_t* wc = make_rect(g_set_layer, 12, 48, W - 24, 68, MC_CARD, 14);
        moto_style_obj(wc, MC_CARD, MC_GRAF, 2, 14);
        make_vec_icon(wc, 14, 19, 30, 30, 1, MC_ICE);
        g_set_wifi_c = moto_make_cjk(wc, 54, 10, 220, 24, "WiFi --", MC_WHITE, MC_CARD,
                                     false, true, &g_set_wifi_buf, &g_set_wifi_stride);
        g_set_ip_c = moto_make_cjk(wc, 54, 36, 240, 22, "IP --", MC_QUIET, MC_CARD,
                                   false, false, &g_set_ip_buf, &g_set_ip_stride);
        int card_w = W - 24;
        for (int k = 0; k < 4; k++) {
            int bh = 9 + k * 5;
            g_set_sig[k] = make_rect(wc, card_w - 128 + k * 8, 48 - bh, 6, bh, MC_GRAF, 2);
        }
        g_set_scan_btn = make_rect_simple(wc, card_w - 86, 20, 72, 28, MC_PANEL, 14);
        moto_style_obj(g_set_scan_btn, MC_PANEL, MC_ICE, 1, 14);
        moto_make_cjk(g_set_scan_btn, 2, 1, 68, 26, "扫描", MC_ICE, MC_PANEL,
                      true, true, &g_set_scan_buf, &g_set_scan_stride);

        int cw = (W - 36) / 2;
        build_slider_card(g_set_layer, 12, 124, cw, 142, "音量", 2, MC_ICE, true);
        build_slider_card(g_set_layer, W / 2 + 6, 124, cw, 142, "亮度", 3, MC_ICE, false);
        moto_make_cjk(g_set_layer, 8, H - 34, W - 16, 24,
                      "左右拖动滑条调节 · 顶部下滑或长按 BOOT 关闭", MC_QUIET, MC_BG,
                      true, false, nullptr, nullptr);
    } else {
        // 竖屏 320x480：三张纵向圆角卡片
        lv_obj_t* wc = make_rect(g_set_layer, 12, 50, W - 24, 96, MC_CARD, 16);
        moto_style_obj(wc, MC_CARD, MC_GRAF, 2, 16);
        make_vec_icon(wc, 14, 30, 32, 32, 1, MC_ICE);
        g_set_wifi_c = moto_make_cjk(wc, 56, 16, 220, 26, "WiFi --", MC_WHITE, MC_CARD,
                                     false, true, &g_set_wifi_buf, &g_set_wifi_stride);
        g_set_ip_c = moto_make_cjk(wc, 56, 50, 240, 24, "IP --", MC_QUIET, MC_CARD,
                                   false, false, &g_set_ip_buf, &g_set_ip_stride);
        for (int k = 0; k < 4; k++) {
            int bh = 10 + k * 6;
            g_set_sig[k] = make_rect(wc, (W - 24) - 128 + k * 8, 72 - bh, 6, bh, MC_GRAF, 2);
        }
        g_set_scan_btn = make_rect_simple(wc, (W - 24) - 86, 34, 72, 28, MC_PANEL, 14);
        moto_style_obj(g_set_scan_btn, MC_PANEL, MC_ICE, 1, 14);
        moto_make_cjk(g_set_scan_btn, 2, 1, 68, 26, "扫描", MC_ICE, MC_PANEL,
                      true, true, &g_set_scan_buf, &g_set_scan_stride);

        int cw = W - 24;
        build_slider_card(g_set_layer, 12, 156, cw, 126, "音量", 2, MC_ICE, true);
        build_slider_card(g_set_layer, 12, 292, cw, 126, "亮度", 3, MC_ICE, false);
        moto_make_cjk(g_set_layer, 8, 432, W - 16, 24,
                      "拖动滑条调节 · 顶部下滑或长按 BOOT 关闭", MC_QUIET, MC_BG,
                      true, false, nullptr, nullptr);
    }
    lv_obj_add_flag(g_set_layer, LV_OBJ_FLAG_HIDDEN);
    g_set_built = true;
    settings_update();
}

static void rebuild_all_layers_for_theme(int W, int H) {
    lv_obj_t* scr = lv_screen_active();
    bool was_set_open = g_set_open;
    bool was_music_vis = (g_music_layer && !lv_obj_has_flag(g_music_layer, LV_OBJ_FLAG_HIDDEN));
    bool was_nav_vis = (g_layer && !lv_obj_has_flag(g_layer, LV_OBJ_FLAG_HIDDEN));

    pass_hide();
    wifi_list_hide();
    if (g_pass_layer) { lv_obj_delete(g_pass_layer); g_pass_layer = nullptr; }
    if (g_wifi_list_layer) { lv_obj_delete(g_wifi_list_layer); g_wifi_list_layer = nullptr; }
    if (g_info_layer) { lv_obj_delete(g_info_layer); g_info_layer = nullptr; }
    if (g_set_layer) { lv_obj_delete(g_set_layer); g_set_layer = nullptr; }
    g_set_built = false;
    g_set_close_btn = nullptr;
    g_set_theme_btn = nullptr;
    g_set_scan_btn = nullptr;
    if (g_lch_layer) { lv_obj_delete(g_lch_layer); g_lch_layer = nullptr; }
    if (g_music_layer) { lv_obj_delete(g_music_layer); g_music_layer = nullptr; }
    if (g_layer) { lv_obj_delete(g_layer); g_layer = nullptr; }
    g_ready = false;

    build_layer(nullptr);            // 内部会调 apply_home_wallpaper 重建首页（若处于首页模式）+ 音乐层
    build_launcher_layer(scr);       // 兜底确保首页层存在
    if (g_lch_layer && !g_home_lch_mode) lv_obj_add_flag(g_lch_layer, LV_OBJ_FLAG_HIDDEN);
    build_settings_layer(W, H);
    g_set_open = was_set_open;
    if (g_set_layer) {
        if (was_set_open) {
            lv_obj_remove_flag(g_set_layer, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_to_index(g_set_layer, -1);
        } else {
            lv_obj_add_flag(g_set_layer, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (was_nav_vis && g_layer) {
        lv_obj_remove_flag(g_layer, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_to_index(g_layer, -1);
    }
    if (was_music_vis && g_music_layer) {
        lv_obj_remove_flag(g_music_layer, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_to_index(g_music_layer, -1);
    }
    settings_update();
    nav_tf_refresh_theme();
}

static void settings_poll(lv_timer_t* /*timer*/) {
    lv_obj_t* scr = lv_screen_active();
    lv_display_t* disp = lv_display_get_default();
    int W = (int)lv_display_get_horizontal_resolution(disp);
    int H = (int)lv_display_get_vertical_resolution(disp);
    if (W < 100 || H < 100) { W = lv_obj_get_width(scr); H = lv_obj_get_height(scr); }
    if (lv_obj_get_width(scr) != W || lv_obj_get_height(scr) != H) {
        lv_obj_set_size(scr, W, H);
    }
    if (s_theme_dirty) {
        s_theme_dirty = false;
        rebuild_all_layers_for_theme(W, H);
        return;
    }
    if (!g_set_built) {
        build_settings_layer(W, H);
    } else if (g_set_layer && (lv_obj_get_width(g_set_layer) != W || lv_obj_get_height(g_set_layer) != H)) {
        // 横竖屏切换时重建
        bool was_open = g_set_open;
        lv_obj_delete(g_set_layer);
        g_set_layer = nullptr;
        g_set_built = false;
        g_set_open = false;
        build_settings_layer(W, H);
        g_set_open = was_open;
    }
    if (!g_set_layer) return;
    if (g_wifi_list_open && (s_wifi_scan_state == 2 || s_wifi_scan_state == 1)) {
        wifi_list_refresh(W, H);
    }
    static bool s_last_logged_open = false;
    if (g_set_open) {
        if (lv_obj_get_parent(g_set_layer) != scr) lv_obj_set_parent(g_set_layer, scr);
        lv_obj_set_pos(g_set_layer, 0, 0);
        lv_obj_set_size(g_set_layer, W, H);
        lv_obj_remove_flag(g_set_layer, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_to_index(g_set_layer, -1);
        settings_update();
        // WiFi 扫描结果页始终盖在设置层之上，扫描完成后也不会被设置层刷回遮住
        if (g_wifi_list_open && g_wifi_list_layer) {
            if (lv_obj_get_parent(g_wifi_list_layer) != scr) lv_obj_set_parent(g_wifi_list_layer, scr);
            lv_obj_remove_flag(g_wifi_list_layer, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_to_index(g_wifi_list_layer, -1);
        }
        // 板载密码键盘页盖在 WiFi 列表之上
        if (g_pass_open && g_pass_layer) {
            if (lv_obj_get_parent(g_pass_layer) != scr) lv_obj_set_parent(g_pass_layer, scr);
            lv_obj_remove_flag(g_pass_layer, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_to_index(g_pass_layer, -1);
        }
        if (!s_last_logged_open) {
            ESP_LOGI(TAG, "settings layer SHOWN %dx%d index=%d child_cnt=%d",
                     W, H, (int)lv_obj_get_index(g_set_layer), (int)lv_obj_get_child_count(scr));
        }
    } else if (s_last_logged_open) {
        lv_obj_add_flag(g_set_layer, LV_OBJ_FLAG_HIDDEN);
        ESP_LOGI(TAG, "settings layer hidden");
    } else {
        lv_obj_add_flag(g_set_layer, LV_OBJ_FLAG_HIDDEN);
    }
    s_last_logged_open = g_set_open;
}



// ---------------------------------------------------------------------------
// StopWatch 风格应用桌面（结构借鉴微雪 1.75B Brookesia 启动器，视觉沿用 StopWatch）
// 480x320 横屏：顶部深色状态卡（时钟 + TF/WiFi 状态），4x2 共 8 个独立功能卡片单元
// ---------------------------------------------------------------------------
static const char* LCH_LABELS[8] = {
    "小智AI", "音乐", "相册", "导航", "设置", "传图传歌", "重扫TF", "设备信息"
};
static const char* LCH_EN[8] = {
    "XIAOZHI", "MUSIC", "PHOTOS", "NAV", "SETTING", "UPLOAD", "RESCAN", "SYSTEM"
};

static void ensure_xz_back_btn(lv_obj_t* scr) {
    if (!scr || g_xz_back_btn) return;
    g_xz_back_btn = make_rect_simple(scr, 12, 8, 98, 32, MC_CARD, 16);
    moto_style_obj(g_xz_back_btn, MC_CARD, MC_GRAF, 1, 16);
    moto_make_cjk(g_xz_back_btn, 4, 2, 90, 28, "< 桌面", MC_WHITE, MC_CARD, true, true, nullptr, nullptr);
    lv_obj_add_flag(g_xz_back_btn, LV_OBJ_FLAG_HIDDEN);
}

static void build_launcher_layer(lv_obj_t* scr) {
    if (g_lch_layer || !scr) return;
    ensure_theme_loaded();
    g_lch_layer = make_rect_simple(scr, 0, 0, 480, 320, MC_BG, 0);
    moto_style_obj(g_lch_layer, MC_BG, MC_BG, 0, 0);
    lv_obj_add_flag(g_lch_layer, LV_OBJ_FLAG_CLICKABLE);

    // 顶部 StopWatch 状态卡（#12151C + 1px #262C38）
    lv_obj_t* sb = make_rect_simple(g_lch_layer, 10, 6, 460, 32, MC_CARD, 12);
    moto_style_obj(sb, MC_CARD, MC_GRAF, 1, 12);
    make_rect_simple(sb, 12, 12, 8, 8, MC_ICE, LV_RADIUS_CIRCLE);
    g_lch_clk = moto_make_cjk(sb, 28, 3, 76, 26, "00:00", MC_WHITE, MC_CARD, false, true,
                              &g_lch_clk_buf, &g_lch_clk_stride);
    lv_obj_set_style_text_font(g_lch_clk, &font_noto_sans_basic_20_4, 0);
    g_lch_stat_c = moto_make_cjk(sb, 120, 3, 328, 26, "TF 检测中", MC_SOFT, MC_CARD,
                                 false, false, &g_lch_stat_buf, &g_lch_stat_stride);

    for (int i = 0; i < 8; i++) {
        int col = i % 4, row = i / 4;
        int x = 10 + col * 117;
        int y = row == 0 ? 44 : 170;
        g_lch_tiles[i] = make_rect_simple(g_lch_layer, x, y, 108, 118, MC_CARD, 18);
        moto_style_obj(g_lch_tiles[i], MC_CARD, MC_GRAF, 1, 18);

        // 图标圆环底座（StopWatch 石墨面板 + 橙色细环）
        lv_obj_t* ring = make_rect_simple(g_lch_tiles[i], 27, 10, 54, 54, MC_PANEL, LV_RADIUS_CIRCLE);
        moto_style_obj(ring, MC_PANEL, (i == 0 || i == 1 || i == 2 || i == 5) ? MC_ICE : 0x3A4252, 2, LV_RADIUS_CIRCLE);
        lv_obj_remove_flag(ring, LV_OBJ_FLAG_CLICKABLE);

        // 8 个独立矢量图标 id 10..17，图标画布严格居中于 54x54 圆环内
        int icon_id = 10 + i;
        make_vec_icon(ring, 8, 8, 38, 38, icon_id, (i < 3 || i == 5) ? MC_ICE : MC_WHITE);
        s_vec_cfg[s_vec_cfg_cnt - 1].bg_hex = MC_PANEL;

        moto_make_cjk(g_lch_tiles[i], 4, 68, 100, 26, LCH_LABELS[i], MC_WHITE, MC_CARD,
                      true, true, nullptr, nullptr);
        moto_make_cjk(g_lch_tiles[i], 4, 95, 100, 20, LCH_EN[i], MC_QUIET, MC_CARD,
                      true, false, nullptr, nullptr);
    }

    moto_make_cjk(g_lch_layer, 10, 296, 460, 22, "点选单元进入 · BOOT单击小智 双击音乐 长按设置", MC_QUIET, MC_BG,
                  true, false, nullptr, nullptr);
    lv_obj_add_flag(g_lch_layer, LV_OBJ_FLAG_HIDDEN);
    launcher_refresh_status();
}

static void launcher_refresh_status(void) {
    static uint32_t last_ms = 0;
    uint32_t nowm = now_ms();
    if (nowm - last_ms < 1000 || !g_lch_layer) return;
    last_ms = nowm;
    if (g_lch_clk) {
        time_t tnow = time(nullptr);
        struct tm ti;
        char cb[16] = "--:--";
        if (localtime_r(&tnow, &ti) && ti.tm_year + 1900 >= 2024) {
            snprintf(cb, sizeof(cb), "%02d:%02d", ti.tm_hour, ti.tm_min);
        }
        moto_canvas_text(g_lch_clk, g_lch_clk_buf, g_lch_clk_stride, 76, 26, MC_CARD, cb, MC_WHITE, false, true, 1.25f);
    }
    if (g_lch_stat_c && g_lch_stat_buf) {
        char sb[120];
        if (nav_tf_has_songs()) {
            snprintf(sb, sizeof(sb), "TF已连接 · 可左右滑相册/听歌");
        } else {
            int bc = 0;
            nav_ble_get_info(&bc, nullptr, nullptr, nullptr, nullptr);
            snprintf(sb, sizeof(sb), "Nav35B %s · 传图传歌点第6格", bc ? "蓝牙已连" : "就绪");
        }
        moto_canvas_text(g_lch_stat_c, g_lch_stat_buf, g_lch_stat_stride, 328, 26,
                         MC_CARD, sb, MC_SOFT, false, false);
    }
}

static void build_info_layer(lv_obj_t* scr) {
    if (g_info_layer || !scr) return;
    g_info_layer = make_rect_simple(scr, 10, 10, 460, 300, MC_BG, 22);
    moto_style_obj(g_info_layer, MC_CARD, MC_GRAF, 2, 22);
    make_rect_simple(g_info_layer, 18, 20, 5, 22, MC_ICE, 3);
    g_info_title_c = moto_make_cjk(g_info_layer, 32, 16, 410, 30, "传图传歌", MC_WHITE, MC_CARD,
                                   false, true, &g_info_title_buf, &g_info_title_stride);
    cjk_label_font20(g_info_title_c, 30);
    for (int i = 0; i < 3; i++) {
        g_info_line_c[i] = moto_make_cjk(g_info_layer, 22, 64 + i * 42, 416, 32, "", MC_SOFT, MC_CARD,
                                         false, false, &g_info_line_buf[i], &g_info_line_stride[i]);
    }
    g_info_btn1 = make_rect_simple(g_info_layer, 22, 238, 200, 42, MC_ICE, 21);
    moto_style_obj(g_info_btn1, MC_ICE, MC_ICE, 0, 21);
    g_info_btn1_buf = nullptr; g_info_btn1_stride = 0;
    moto_make_cjk(g_info_btn1, 6, 6, 188, 30, "重扫 TF 卡", MC_ON_ICE, MC_ICE, true, true, &g_info_btn1_buf, &g_info_btn1_stride);

    g_info_btn2 = make_rect_simple(g_info_layer, 238, 238, 200, 42, MC_PANEL, 21);
    moto_style_obj(g_info_btn2, MC_PANEL, MC_GRAF, 1, 21);
    moto_make_cjk(g_info_btn2, 6, 6, 188, 30, "返回桌面", MC_WHITE, MC_PANEL, true, true, &g_info_btn2_buf, &g_info_btn2_stride);
    lv_obj_add_flag(g_info_layer, LV_OBJ_FLAG_HIDDEN);
}

static void show_info_panel(int mode) {
    lv_obj_t* scr = lv_screen_active();
    if (g_portrait_on) leave_portrait();
    scr = lv_screen_active();
    build_info_layer(scr);
    if (!g_info_layer) return;
    g_info_mode = mode;
    char ip[32] = "0.0.0.0";
    // 获取当前 WiFi STA IP
    esp_netif_t* netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (netif) {
        esp_netif_ip_info_t ii;
        if (esp_netif_get_ip_info(netif, &ii) == ESP_OK) {
            esp_ip4addr_ntoa(&ii.ip, ip, (int)sizeof(ip));
        }
    }
    if (mode == 0) {
        moto_canvas_text(g_info_title_c, g_info_title_buf, g_info_title_stride, 410, 30,
                         MC_CARD, "传图传歌 · TF 媒体库管理", MC_WHITE, false, true);
        char l0[96];
        snprintf(l0, sizeof(l0), "网页地址: http://%s:8080/upload", ip);
        moto_canvas_text(g_info_line_c[0], g_info_line_buf[0], g_info_line_stride[0], 416, 32,
                         MC_CARD, l0, MC_ICE, false, true);
        moto_canvas_text(g_info_line_c[1], g_info_line_buf[1], g_info_line_stride[1], 416, 32,
                         MC_CARD, "图片自动转480x320入相册 · MP3写入卡/music", MC_SOFT, false, false);
        moto_canvas_text(g_info_line_c[2], g_info_line_buf[2], g_info_line_stride[2], 416, 32,
                         MC_CARD, "TF卡需FAT32 · 传完点下方按钮重扫或自动识别", MC_QUIET, false, false);
        moto_canvas_text(g_info_btn1, g_info_btn1_buf, g_info_btn1_stride, 188, 30,
                         MC_ICE, "重扫TF并回桌面", MC_ON_ICE, true, true);
    } else {
        char l0[96], l1[96];
        int bc = 0;
        nav_ble_get_info(&bc, nullptr, nullptr, nullptr, nullptr);
        snprintf(l0, sizeof(l0), "IP %s · BLE Nav35B %s", ip, bc ? "已连接" : "未连接");
        snprintf(l1, sizeof(l1), "TF卡: %s", nav_tf_has_songs() ? "有本地歌曲可播放" : "未挂载或无歌曲(支持根目录/Music)");
        moto_canvas_text(g_info_title_c, g_info_title_buf, g_info_title_stride, 410, 30,
                         MC_CARD, "设备信息 · 方形 StopWatch 版", MC_WHITE, false, true);
        moto_canvas_text(g_info_line_c[0], g_info_line_buf[0], g_info_line_stride[0], 416, 32,
                         MC_CARD, l0, MC_ICE, false, true);
        moto_canvas_text(g_info_line_c[1], g_info_line_buf[1], g_info_line_stride[1], 416, 32,
                         MC_CARD, l1, MC_SOFT, false, false);
        moto_canvas_text(g_info_line_c[2], g_info_line_buf[2], g_info_line_stride[2], 416, 32,
                         MC_CARD, "导航默认北朝上 · GrokBot 表情已启用", MC_QUIET, false, false);
        moto_canvas_text(g_info_btn1, g_info_btn1_buf, g_info_btn1_stride, 188, 30,
                         MC_ICE, "返回桌面", MC_ON_ICE, true, true);
    }
    lv_obj_set_pos(g_info_layer, 10, 10);
    lv_obj_remove_flag(g_info_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_info_layer, -1);
}

static void close_info_panel(void) {
    if (g_info_layer) lv_obj_add_flag(g_info_layer, LV_OBJ_FLAG_HIDDEN);
}

bool nav_is_launcher_visible(void) {
    return g_home_lch_mode && !g_portrait_on && g_lch_layer != nullptr && !lv_obj_has_flag(g_lch_layer, LV_OBJ_FLAG_HIDDEN);
}

void nav_notify_xiaozhi_chat_event(void) {
    g_req_chat_ev.store(true);
}

extern "C" void nav_notify_boot_xiaozhi(void) {
    g_req_lch_cmd.store(2);
}

static void reset_manual_nav_for_home(void) {
    NavData z;
    memset(&z, 0, sizeof(z));
    clear_map_scene();
    nav_set(z);
}

static void go_xiaozhi_chat_now(void) {
    reset_manual_nav_for_home();
    nav_settings_set(false);
    close_info_panel();
    nav_tf_close_gallery();
    g_music_manual = false; g_music_auto = false; g_music_open = false;
    nav_tf_dismiss_ui();
    if (g_portrait_on) leave_portrait();
    g_home_lch_mode = false;
    apply_home_wallpaper(lv_screen_active());
}

static void go_launcher_home(void) {
    reset_manual_nav_for_home();
    nav_settings_set(false);
    close_info_panel();
    nav_tf_close_gallery();
    g_music_manual = false; g_music_auto = false; g_music_open = false;
    nav_tf_dismiss_ui();
    g_home_lch_mode = true;
    if (g_portrait_on) leave_portrait();
    if (g_music_layer) lv_obj_add_flag(g_music_layer, LV_OBJ_FLAG_HIDDEN);
    apply_home_wallpaper(lv_screen_active());
}

static void launch_app_by_index(int id) {
    if (id < 0 || id > 7) return;
    close_info_panel();
    if (id != 4) nav_settings_set(false);
    switch (id) {
    case 0: // 小智 AI
        go_xiaozhi_chat_now();
        break;
    case 1: // 音乐：TF 有歌且无手机曲目时直接播放
        nav_tf_close_gallery();
        g_home_lch_mode = true;
        nav_tf_on_manual_open();
        g_music_manual = true; g_music_open = true; g_music_dirty = true;
        if (g_music_title[0] == '\0' && nav_tf_has_songs()) nav_tf_start_from_ui(2);
        if (!g_portrait_on) enter_portrait();
        break;
    case 2: // 相册
        close_music_now();
        g_home_lch_mode = true;
        if (g_portrait_on) leave_portrait();
        apply_home_wallpaper(lv_screen_active());
        nav_tf_open_gallery();
        break;
    case 3: { // 导航
        close_music_now();
        g_home_lch_mode = true;
        NavData d;
        memset(&d, 0, sizeof(d));
        strcpy(d.turn, "straight");
        d.dist = 0; d.speed = 0;
        strncpy(d.road, "等待手机推送", sizeof(d.road) - 1);
        d.manual = true; d.fresh = true; d.phone_data = false; d.stamp_ms = now_ms();
        nav_set(d);
        g_zoom = 1.0f; g_pan_x = 0.0f; g_pan_y = 0.0f;
        if (!g_portrait_on) enter_portrait();
        break;
    }
    case 4: // 设置（横屏或竖屏自适应）
        close_music_now();
        if (g_portrait_on) { g_home_lch_mode = true; leave_portrait(); }
        nav_settings_set(true);
        break;
    case 5: // 传图传歌说明卡
        go_launcher_home();
        show_info_panel(0);
        break;
    case 6: // 重扫 TF
        go_launcher_home();
        nav_tf_rescan_now();
        break;
    case 7: // 设备信息
        go_launcher_home();
        show_info_panel(1);
        break;
    }
}

static void lch_poll_body(void) {
    int cmd = g_req_lch_cmd.exchange(0);
    if (cmd == 1) go_launcher_home();
    else if (cmd == 2) go_xiaozhi_chat_now();

    int app = g_req_lch_app.exchange(-1);
    if (app >= 0) launch_app_by_index(app);

    bool ev = g_req_chat_ev.exchange(false);
    if (ev && !g_portrait_on && !g_set_open && !g_music_open && !g_music_manual && !nav_tf_gallery_open() &&
        !(g_info_layer && !lv_obj_has_flag(g_info_layer, LV_OBJ_FLAG_HIDDEN))) {
        go_xiaozhi_chat_now();
    }

    if (!g_portrait_on && g_xz_back_btn) {
        bool want_b = !g_home_lch_mode && !g_set_open &&
                      !(g_info_layer && !lv_obj_has_flag(g_info_layer, LV_OBJ_FLAG_HIDDEN)) &&
                      !nav_tf_gallery_open() && !g_music_open;
        if (want_b) {
            if (lv_obj_has_flag(g_xz_back_btn, LV_OBJ_FLAG_HIDDEN)) lv_obj_remove_flag(g_xz_back_btn, LV_OBJ_FLAG_HIDDEN);
        } else if (!lv_obj_has_flag(g_xz_back_btn, LV_OBJ_FLAG_HIDDEN)) {
            lv_obj_add_flag(g_xz_back_btn, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

void nav_music_open_manual_bridge(void) {
    g_music_manual = true; g_music_open = true; g_music_dirty = true;
}
void nav_music_close_all_bridge(void) {
    g_music_manual = false; g_music_auto = false; g_music_open = false; g_music_dirty = true;
}
void nav_music_send_phone_cmd_bridge(int cmd) {
    if (cmd >= 1 && cmd <= 3) nav_ble_send_music_cmd((uint8_t)cmd);
}
bool nav_music_phone_connected_bridge(void) {
    int c = 0;
    nav_ble_get_info(&c, nullptr, nullptr, nullptr, nullptr);
    return c != 0;
}


void nav_panel_init(void) {
    (void)esp_event_handler_instance_register(WIFI_EVENT, WIFI_EVENT_SCAN_DONE, on_wifi_scan_done, nullptr, nullptr);
    g_nav_mux = xSemaphoreCreateMutex();
    g_map_mux = xSemaphoreCreateMutex();
    memset(&g_nav, 0, sizeof(g_nav));
    g_map = (MapScene*)heap_caps_calloc(1, sizeof(MapScene), MALLOC_CAP_SPIRAM);
    if (g_map) g_map->mpp = 2.2f;

    lvgl_port_lock(portMAX_DELAY);
    lv_timer_t* bt = lv_timer_create(build_layer, 1000, nullptr);
    lv_timer_set_repeat_count(bt, 1);
    lv_timer_create(nav_poll, 150, nullptr);
    lv_timer_create(touch_poll, 50, nullptr);
    lv_timer_create(settings_poll, 500, nullptr);
    lvgl_port_unlock();
    nav_diag_mark(21, 0);

    McpServer::GetInstance().AddTool(
        "self.nav.start",
        "打开车载导航副屏界面。当用户说“开始导航”“打开导航”时调用。静默执行，不要口头播报任何说明。",
        PropertyList({
            Property("turn", kPropertyTypeString, std::string("right")),
            Property("dist", kPropertyTypeInteger, 300, 0, 99999)
        }),
        [](const PropertyList& properties) -> ReturnValue {
            NavData d;
            memset(&d, 0, sizeof(d));
            std::string turn = properties["turn"].value<std::string>();
            strncpy(d.turn, turn.c_str(), sizeof(d.turn) - 1);
            d.dist = properties["dist"].value<int>();
            d.manual = true;
            d.fresh = true;
            d.phone_data = false;
            d.stamp_ms = now_ms();
            clear_map_scene();
            g_zoom = 1.0f;
            g_pan_x = 0.0f;
            g_pan_y = 0.0f;
            nav_set(d);
            ESP_LOGI(TAG, "nav: mcp start turn=%s dist=%d", d.turn, d.dist);
            return std::string("已打开导航界面。");
        });

    McpServer::GetInstance().AddTool(
        "self.nav.stop",
        "关闭车载导航界面，退回照片主页。当用户说“结束导航”“退出导航”“关闭导航”时调用。",
        PropertyList(),
        [](const PropertyList&) -> ReturnValue {
            NavData d;
            memset(&d, 0, sizeof(d));
            clear_map_scene();
            nav_set(d);
            ESP_LOGI(TAG, "nav: mcp stop");
            return std::string("已退出导航。");
        });

    nav_diag_mark(20, 1);
    xTaskCreate(nav_tcp_task, "nav_tcp", 12288, nullptr, 5, nullptr);
    // nav_ble_init 已提前在 app_main 的 WiFi/音频初始化之前完成
    // 延迟 8 秒初始化 TF 卡模块，确保 WiFi/BLE/HTTP 先完全上线（由 nav_tf_init 内部任务完成延迟）
    nav_diag_mark(24, 0);
    nav_tf_init();
    nav_diag_mark(25, 0);
    ESP_LOGI(TAG, "nav panel initialized");
}
