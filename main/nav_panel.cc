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
#include <errno.h>
#include <lwip/errno.h>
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
extern "C" const char* nav_xiaozhi_status_text(void);
extern "C" const char* nav_xiaozhi_real_status(void);
extern "C" const char* nav_xiaozhi_act_code(void);
extern "C" uint32_t nav_lcd_flush_timeouts(void);
static volatile uint32_t g_ui_hb = 0;
#include "settings.h"
#include "nav_imu.h"

#include <lvgl.h>
#include "src/font/fmt_txt/lv_font_fmt_txt.h"
#include <esp_lvgl_port.h>
#include "esp_log.h"
#include "esp_system.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include <stdlib.h>
#include "esp_netif.h"
#include "esp_sntp.h"
#include <ssid_manager.h>
#include "wifi_manager.h"
#include "board.h"
#include "display/display.h"
#include "application.h"
#include "audio_codec.h"
#include "backlight.h"
#include "mcp_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "lwip/ip_addr.h"
#include <sys/time.h>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <string>

// Unified button UI palette (defined at top so every UI section can use)
#define UI_BTN_BG_HEX 0x0E1A28u
#define UI_BTN_BD_HEX 0x2E8CB8u
#define UI_BTN_RAD 10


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
LV_FONT_DECLARE(nav_smooth_12);
LV_FONT_DECLARE(nav_smooth_16);
LV_FONT_DECLARE(nav_smooth_22);
LV_FONT_DECLARE(nav_smooth_30);
LV_FONT_DECLARE(nav_smooth_40);
LV_FONT_DECLARE(nav_smooth_54);
LV_FONT_DECLARE(nav_smooth_76);

#define TAG "nav_panel"

static bool g_ui_light = false;   // esp32_Navigation 曜石黑微光：全局唯一底色，锁定暗色
#define MC_BG     (g_ui_light ? 0xF2F4F7u : 0x06090Fu)
#define MC_CARD   (g_ui_light ? 0xFFFFFFu : 0x0F1520u)
#define MC_PANEL  (g_ui_light ? 0xE6EAF2u : 0x17202Eu)
#define MC_GRAF   (g_ui_light ? 0xB8C2D2u : 0x2A3648u)
#define MC_WHITE  (g_ui_light ? 0x11141Bu : 0xF5F8FFu)
#define MC_ICE    (g_ui_light ? 0xD84300u : 0x38BDF8u)   // 科技深空青蓝强调色（脱离橙色叙事）
#define MC_SOFT   (g_ui_light ? 0x2B3442u : 0xC8D4E4u)
#define MC_QUIET  (g_ui_light ? 0x4D586Cu : 0x8B98AEu)
#define MC_AMBER  (g_ui_light ? 0x9A5B00u : 0xFFB300u)
#define MC_GREEN  (g_ui_light ? 0x007A36u : 0x00E676u)
#define MC_ON_ICE (g_ui_light ? 0xFFFFFFu : 0x000000u)
#define MC_MAP_BG (g_ui_light ? 0xEDF1F6u : 0x101418u)
#define MC_RUBY   0xFF2E55u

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
#define MAP_MAX_AREAS    40
#define MAP_MAX_APOLY    22
#define MAP_MAX_ROUTE    256
#define MAP_3D_TOP_Y     118.0f   // 3D 地平线与路网向上延伸到雾感淡出带起点（不再硬卡在 184px）

static uint16_t rgb565(int r, int g, int b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
static uint16_t g_col_bg;

struct MapPreset { const char* name; uint32_t block, road, park, water, route, route2, blip, major; int style; bool dark; };
static const MapPreset kMapPresets[] = {
    {"极简夜", 0x101418u, 0x39455Au, 0x181C29u, 0x182431u, 0x0865FFu, 0x003494u, 0x0865FFu, 0x9099B0u, 5, true},
    {"罪恶都市", 0x211839u, 0x634D8Cu, 0x104139u, 0x08455Au, 0xF749C6u, 0x520839u, 0xF749C6u, 0x634D8Cu, 1, true},
    {"VICE日", 0xE7DBCEu, 0x313039u, 0x73C36Bu, 0x4AC7DEu, 0xF749C6u, 0x7B1C63u, 0xF749C6u, 0x313039u, 1, false},
    {"GTA暗夜", 0x101818u, 0x5A5D6Bu, 0x102C18u, 0x102039u, 0xAD65FFu, 0x31145Au, 0xFFD339u, 0x5A5D6Bu, 2, true},
    {"霓虹夜", 0x000408u, 0x0096B5u, 0x002018u, 0x180839u, 0xFF00ADu, 0x520039u, 0xFFE700u, 0x0096B5u, 3, true},
    {"极简日", 0xF7FBFFu, 0xC6CFDEu, 0xE7EFF7u, 0xDEE7F7u, 0x0865FFu, 0x0045B5u, 0x0865FFu, 0x4A5166u, 5, false},
    {"蓝图", 0x001839u, 0xADC7EFu, 0x10305Au, 0x184984u, 0xFFD339u, 0x001429u, 0xFFD339u, 0xADC7EFu, 6, true},
    {"雷达夜", 0x001808u, 0x086931u, 0x003018u, 0x001021u, 0x52FF84u, 0x003810u, 0xCEFFCEu, 0x086931u, 8, true},
    {"黑白极简", 0xE6E5E2u, 0x1B1C1Eu, 0xB8D4C8u, 0xA6C8EAu, 0xE65AB8u, 0x28202Eu, 0x1B1C1Eu, 0x101012u, 5, false},
    {"洛圣都", 0x252628u, 0x9EA2A8u, 0x3F5149u, 0x42535Eu, 0xA45CFFu, 0x3A244Fu, 0xFFFFFFu, 0xD8DADDu, 2, true},
    {"赛博脉冲", 0x0D101Au, 0x2D6E70u, 0x102D2Eu, 0x101D37u, 0xFF3D9Au, 0x4A1236u, 0x42CBD0u, 0x42CBD0u, 3, true},
    {"高德经典", 0xDCE3EDu, 0xFFFFFFu, 0xBEE8B8u, 0xA8D8F0u, 0x1A66FFu, 0x0B3B8Fu, 0x1A66FFu, 0xFFC533u, 5, false},
};
#define MAP_PRESET_N 12
static int g_map_preset_idx = 0;
static int  g_cfg_trail_mode = 0;      // 0=走过路线变灰 1=擦除走过路线
static bool g_cfg_clean_mode = false;  // 清爽模式：隐藏海拔/温度卡与主题切换胶囊
static int  g_cfg_area_mask  = 15;     // bit0建筑(3) bit1水系(1) bit2绿地(2) bit3街区(4)
static lv_obj_t* g_alt_card_obj = nullptr;
static lv_obj_t* g_temp_card_obj = nullptr;
struct BoardCfgPend { int th, br, nu, cl, tm, am; int m3d, pitch; };
static BoardCfgPend s_pend_cfg = {0, 0, 1, 0, 0, 15, -1, -1};
static std::atomic<uint32_t> g_cfg_seq{0};
static lv_obj_t* g_alt_val_c = nullptr;
static lv_obj_t* g_temp_val_c = nullptr;
static lv_obj_t* g_map_theme_btn = nullptr;
static lv_obj_t* g_map_theme_lab = nullptr;
static bool g_map_3d = true;            // 3D 针孔透视导航默认开启（全览时自动切回 2D）
static float g_map_3d_pitch = 48.0f;    // 俯仰角 20..80
static bool g_map_3d_dirty = true;
static lv_obj_t* g_map_3d_btn = nullptr;
static lv_obj_t* g_map_3d_lab = nullptr;

// AI / Agent 用量监控（横屏 480x320 独立层，局域网桥接，零 NVS 写入）
static bool g_ai_open = false;
static lv_obj_t* g_ai_layer = nullptr;
static lv_obj_t* g_ai_dot = nullptr;
static lv_obj_t* g_ai_upd_lbl = nullptr;
static lv_obj_t* g_ai_card[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_ai_name[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_ai_sub[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_ai_l1[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_ai_v1[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_ai_l2[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_ai_v2[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_ai_b1[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_ai_b2[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_ai_tnum[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_ai_hm_obj = nullptr;
static lv_obj_t* g_ai_mname[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* g_ai_mtok[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* g_ai_back_btn = nullptr;
static lv_obj_t* g_ai_refresh_btn = nullptr;
static lv_obj_t* g_ai_test_btn = nullptr;
static lv_obj_t* g_lch_loc_pill = nullptr;
static char g_ai_url[160] = "http://192.168.88.51:8767/api/summary"; // 默认地址；实际由 NVS / 局域网 UDP 自动发现覆盖（v41.55）
static uint32_t g_ai_test_until_ms = 0;
// AI 任务页（0=用量总览 1=任务进行；参考 dust365/claude_claw 的 Approval/Stop 状态机）
static lv_obj_t* g_ai_task_layer = nullptr;
static lv_obj_t* g_ai_task_banner = nullptr;
static lv_obj_t* g_ai_task_banner_lbl = nullptr;
static lv_obj_t* g_ai_task_title = nullptr;
static lv_obj_t* g_ai_task_name = nullptr;
static lv_obj_t* g_ai_task_model = nullptr;
static lv_obj_t* g_ai_task_pct = nullptr;
static lv_obj_t* g_ai_task_bar = nullptr;
static lv_obj_t* g_ai_task_hint = nullptr;
static lv_obj_t* g_ai_task_to_usage_btn = nullptr;
static lv_obj_t* g_ai_task_back_btn = nullptr;
static lv_obj_t* g_ai_task_test_btn = nullptr;
// v41.72 Glance 大字三态页（页 2）：on it.(绿) / your turn.(琥珀闪) / all set.(蓝) / idle.(灰)
static lv_obj_t* g_ai_glance_layer = nullptr;
static lv_obj_t* g_ai_glance_word = nullptr;
static lv_obj_t* g_ai_glance_sub = nullptr;
static lv_obj_t* g_ai_glance_hint = nullptr;
static lv_obj_t* g_ai_glance_task_btn = nullptr;
static lv_obj_t* g_ai_glance_back_btn = nullptr;
static int g_ai_page_idx = 1; // 默认进入「任务进行」页，0=用量 1=任务 2=Glance
static volatile int s_ai_task_state = 0;   // 0=空闲 1=待确认(橙闪) 2=进行中 3=完成(绿)
static volatile int s_ai_task_pct = 0;     // 0..100
static char s_ai_task_name[64] = "暂无进行中的任务";
static char s_ai_task_detail[1024] = "";
static char s_ai_opts[1024] = "";
static char s_ai_optsig[48] = "";
static char s_ai_pick[96] = "";
static std::atomic<uint32_t> s_ai_pick_seq{0};
static char s_ai_pick_pmsg[260] = "";
static std::atomic<int> g_ai_nav_cmd{0};
static char s_ai_task_model[48] = "WorkBuddy";
static uint32_t s_ai_task_stamp_ms = 0;
static std::atomic<uint32_t> s_ai_task_seq{1};
static volatile bool s_ai_task_popup_pending = false;
static void open_ai_page(void);
static void close_ai_page(void);
static void ai_ui_tick(void);
static void ai_task_show_page(int idx);
static void ai_task_ui_tick(uint32_t now);
static void build_bat_overlay(lv_obj_t* scr);
static void bat_ov_poll(uint32_t nowm);
static void ai_task_apply_http(int state, int pct, const char* name, const char* model, bool popup);
void nav_mirror_ai_state(void);   // v41.71 AI 状态镜像上行（实现在 ai_task_apply_http 后）
extern const char* nav_mirror_topic(void);
static void close_ai_page(void);
static void ai_ui_tick(void);
static void ai_request_fetch(bool force);

// 本机 Wi-Fi 网络收音机（MicroMkr 大时钟 + 五蓝键布局）与选路线面板
static bool g_rad_open = false;
static bool g_rad_menu = false;
static int g_rad_cat = 0;          // 0 全部 1 国内 2 交通 3 音乐 4 播客
static int g_rad_page = 0;
static lv_obj_t* g_rad_layer = nullptr;
static void open_radio_page(void);
static void close_radio_page(bool stop_audio);
static void radio_ui_tick(void);
static void radio_handle_tap(int x, int y);

static bool g_rp_open = false;
static int g_rp_mode = 0;          // 0 驾车(car) 1 骑行 2 步行
static int g_rp_sel = 0;
static lv_obj_t* g_rp_layer = nullptr;
static void open_route_picker_page(void);
static void close_route_picker_page(void);
static void route_picker_tick(void);
static void route_picker_handle_tap(int x, int y);
static bool g_bd_open = false;
static lv_obj_t* g_bd_layer = nullptr;
static void open_badge_page(void);
static void close_badge_page(void);
static void badge_tick(void);
static void badge_handle_tap(int x, int y);
static uint32_t s_bd_slide_ms = 0;
static void call_banner_tick(void);
static lv_obj_t* g_speed_bar_fill = nullptr;
static lv_obj_t* g_lch_date_lbl = nullptr;
static lv_obj_t* g_lch_dot = nullptr;
static lv_obj_t* g_lch_dot_glow = nullptr;
static lv_obj_t* g_lch_bat_body = nullptr;
static lv_obj_t* g_lch_bat_cap = nullptr;
static lv_obj_t* g_lch_bat_fill = nullptr;
static lv_obj_t* g_lch_bat_lbl = nullptr;
static lv_obj_t* g_bat_ov = nullptr;       // 全局右上角电量角标（每个功能页常显、置顶不被遮挡）
static lv_obj_t* g_bat_ov_body = nullptr;
static lv_obj_t* g_bat_ov_cap = nullptr;
static lv_obj_t* g_bat_ov_fill = nullptr;
static lv_obj_t* g_bat_ov_lbl = nullptr;
static int s_bat_pct = -1;
static bool s_bat_chg = false;
static uint32_t s_bat_read_ms = 0;
static lv_obj_t* g_lch_bt_ic = nullptr;
static uint8_t* g_lch_bt_ic_buf = nullptr;
static int g_lch_bt_ic_stride = 20;
static lv_obj_t* g_lch_imu_btn = nullptr;
static lv_obj_t* g_set_imu_btn = nullptr;
static lv_obj_t* g_music_like_btn = nullptr;
static bool g_music_liked = false;
static int s_pending_push_target = 0;  // 1=设置从右滑入 2=音乐从左滑入

static void push_layer_from(lv_obj_t* o, int from_x, int from_y);
static void on_glow_bg_draw(lv_event_t* e);
static void cycle_map_theme(void);
static void badge_refresh_view(void);
static void enter_portrait();
static void leave_portrait();
static lv_obj_t* glass_style(lv_obj_t* o, uint32_t bg, uint32_t border, int radius, lv_opa_t bg_opa);
static void set_label_font(lv_obj_t* l, const lv_font_t* f, int box_h);


static void init_colors() {
    g_col_bg = g_ui_light ? rgb565(0xF2, 0xF4, 0xF7) : rgb565(0, 0, 0);
}

bool nav_ui_is_light(void) { return g_ui_light; }

static void ensure_theme_loaded(void) {
    static bool s_loaded = false;
    if (s_loaded) return;
    s_loaded = true;
    Settings st("nav_ui", false);
    // v41.55 局域网自动发现：恢复上次已发现的电脑 8767 服务地址，换 WiFi 无需重编固件
    std::string saved_ai_url = st.GetString("ai_url", "");
    if (saved_ai_url.rfind("http://", 0) == 0 && saved_ai_url.size() < sizeof(g_ai_url)) {
        snprintf(g_ai_url, sizeof(g_ai_url), "%s", saved_ai_url.c_str());
    }
    // 曜石黑微光为全局唯一 UI 底色：忽略旧 NVS 残留的 light=1（曾导致深色玻璃底上白字翻黑不可见）
    g_ui_light = false;
    if (st.GetInt("pal_ver", 0) < 3 || st.GetInt("light", 0) != 0) {
        Settings stw("nav_ui", true);
        stw.SetInt("light", 0);
        stw.SetInt("pal_ver", 3);
    }
    g_map_preset_idx = st.GetInt("map_th", 0);
    if (g_map_preset_idx < 0 || g_map_preset_idx >= MAP_PRESET_N) g_map_preset_idx = 0;
    g_cfg_trail_mode = st.GetInt("trail_m", 0) != 0 ? 1 : 0;
    g_cfg_clean_mode = st.GetInt("clean_m", 0) != 0;
    int am = st.GetInt("area_m", 15);
    g_cfg_area_mask = am & 15;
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

struct MapArea {
    uint8_t kind;              // 1水系 2绿地公园 3建筑轮廓 4街区地块
    uint8_t n;
    int16_t dx[MAP_MAX_APOLY];
    int16_t dy[MAP_MAX_APOLY];
};

static const int MAP_MAX_FAVS = 8;
struct MapFav {
    char n[18];                // 收藏点名称（手机下发，副屏仅显示图钉）
    int16_t x, y;              // 相对自车东/北米，与路线/道路同坐标系
};

struct MapScene {
    uint32_t rev;
    bool has_data;
    float hdg;                 // 航向角（正北 0° 顺时针），用于车头朝上
    float mpp;                 // 基准米/像素
    uint8_t road_cnt;
    RoadLine roads[MAP_MAX_ROADS];
    uint8_t area_cnt;
    MapArea areas[MAP_MAX_AREAS];
    int16_t route_n;
    int16_t rx[MAP_MAX_ROUTE];
    int16_t ry[MAP_MAX_ROUTE];
    uint8_t fav_cnt;           // v41.55 副屏收藏点标记
    MapFav favs[MAP_MAX_FAVS];
};

static NavData      g_nav;
static SemaphoreHandle_t g_nav_mux = nullptr;
static SemaphoreHandle_t g_map_mux = nullptr;
static MapScene*    g_map = nullptr;   // PSRAM 分配

struct WeatherState {
    bool valid;
    bool daily_mode;           // true=5格显示未来5天预报，false=逐小时（APP推送兼容）
    int icon;                  // 0晴昼 1晴夜 2多云间晴 3阴/多云 4雾霾 5雨 6雷暴 7雪
    int temp_c10, feels_c10, high_c10, low_c10;
    int humidity, wind_deg, wind_ms10, wind_level, pressure_hpa;
    int aqi, pm25, pm10, precip_prob, precip_mm10;
    int min_mm10[4];
    int h_hour[5], h_icon[5], h_temp_c10[5], h_prob[5];
    int alert_lvl;             // 0无官方预警 1蓝 2黄 3橙 4红
    char cond[24];
    char loc[28];              // 区县/片区地名（如 天河区）
    char lmk[32];              // 附近著名地标（如 广州塔）
    char alert_title[64];
    char alert_text[180];
    uint32_t upd_ms;
};
static WeatherState g_w = {};
static volatile uint32_t s_app_loc_ms = 0;   // 最近一次手机 APP/BLE 推送中文 loc 的时间（热点下信手机 GPS）
static volatile uint32_t s_ext_wx_ms = 0;    // 最近一次外部（手机 APP）推送天气的时间
static volatile bool     s_force_self_wx = false;
static char      s_wloc_src[8]   = "-";      // 位置来源：app / ip / -
static float     s_self_lat      = 0.0f;
static float     s_self_lon      = 0.0f;
static bool      g_weather_open  = false;
static int       g_weather_page  = 0;
static bool      g_w_dirty       = false;
static lv_obj_t* g_weather_layer = nullptr;
static lv_obj_t* w_pg[3]         = {nullptr, nullptr, nullptr};
static lv_obj_t* w_back_btn      = nullptr;
static lv_obj_t* w_page_hint     = nullptr;
static lv_obj_t* w_loc_lbl        = nullptr;
static lv_obj_t* w_icon_box      = nullptr;
static lv_obj_t* w_big_temp      = nullptr;
static lv_obj_t* w_cond_lbl      = nullptr;
static lv_obj_t* w_hilo_lbl      = nullptr;
static lv_obj_t* w_hum_lbl       = nullptr;
static lv_obj_t* w_feel_lbl      = nullptr;
static lv_obj_t* w_wind_lbl      = nullptr;
static lv_obj_t* w_pres_lbl      = nullptr;
static lv_obj_t* w_upd_lbl       = nullptr;
static lv_obj_t* w_h_time[5]     = {};
static lv_obj_t* w_h_temp[5]     = {};
static lv_obj_t* w_h_prob[5]     = {};
static lv_obj_t* w_p_desc        = nullptr;
static lv_obj_t* w_p_now         = nullptr;
static lv_obj_t* w_p_bar[4]      = {};
static lv_obj_t* w_p_val[4]      = {};
static lv_obj_t* w_aqi_big       = nullptr;
static lv_obj_t* w_aqi_lvl       = nullptr;
static lv_obj_t* w_aqi_ptr       = nullptr;
static lv_obj_t* w_pm25_lbl      = nullptr;
static lv_obj_t* w_pm10_lbl      = nullptr;
static lv_obj_t* w_aqi_tip       = nullptr;
static lv_obj_t* w_al_dot        = nullptr;
static lv_obj_t* w_al_title      = nullptr;
static lv_obj_t* w_al_text       = nullptr;
static std::atomic<int> g_req_w_cmd{-1};
static std::atomic<bool> g_req_mu_close{false};
// v41.67：手机显式唤醒导航页（第一优先级），由 BLE TYPE_UI cmd=6 / HTTP /nav/wake 调用
void nav_panel_ble_wake_nav(void);
// v41.70：手机显式唤醒音乐页（第一优先级），由 BLE TYPE_UI cmd=7 / HTTP /music?open=1 调用
void nav_panel_ble_wake_music(void);

// BikeHud 仪表模式借鉴（纯用我们的 SmoothFont + 曜石黑微光 + 主题色渲染）：大速度进度圆环页
static bool      g_dash_open     = false;
static lv_obj_t* g_dash_layer    = nullptr;
static lv_obj_t* d_clk_lbl       = nullptr;
static lv_obj_t* d_w_lbl         = nullptr;
static lv_obj_t* d_hum_lbl       = nullptr;
static lv_obj_t* d_spd_lbl       = nullptr;
static lv_obj_t* d_kmh_lbl       = nullptr;
static lv_obj_t* d_turn_lbl      = nullptr;
static lv_obj_t* d_rem_val       = nullptr;
static lv_obj_t* d_eta_val       = nullptr;
static lv_obj_t* d_alt_val       = nullptr;
static lv_obj_t* d_ring_obj      = nullptr;
static lv_obj_t* g_sp_card_obj   = nullptr;
static lv_obj_t* g_lch_w_btn     = nullptr;
static lv_obj_t* g_lch_w_lbl     = nullptr;
static lv_obj_t* g_lch_w_ic      = nullptr;
static lv_obj_t* g_lch_w_lmk_ic  = nullptr;
static lv_obj_t* g_lch_w_loc     = nullptr;
static lv_obj_t* g_lch_w_alt     = nullptr;
static uint8_t*  g_lch_w_ic_buf  = nullptr;
static uint8_t*  g_lch_w_lmk_buf = nullptr;
static int       g_lch_w_ic_stride = 28;
static int       g_lch_w_lmk_stride = 22;
static bool      s_lch_w_lmk_drawn = false;
static int       s_lch_w_icon_cur = -1;
static lv_obj_t* s_w_dots[3]     = {nullptr, nullptr, nullptr};
static portMUX_TYPE g_w_lock = portMUX_INITIALIZER_UNLOCKED;
static int       s_w_icon_cur    = 3;

static void open_weather_page(void);
static void close_weather_page(void);
static void weather_poll(lv_timer_t* timer);
static void weather_refresh_view(void);
static void open_dash_page(void);
static void close_dash_page(void);
static void dash_poll(lv_timer_t* timer);
static void close_info_panel(void);
static void close_music_now(void);
void nav_settings_set(bool open);
static void parse_weather_json(const char* body);
static void weather_store_from_ble(const uint8_t* b, int len);
static void close_settings_now();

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
static uint32_t  s_home_latch_ms = 0;      // 用户主动「返回桌面」后的导航/音乐免打扰锁存时间戳（AI 唤醒不受此限）
static bool      s_nav_manual_open = false; // 用户是否主动打开导航页（点图标/语音明确命令）；false 时手机导航推送绝不自动弹页
static std::atomic<int> g_req_lch_cmd{0};   // 1=回桌面 2=去小智对话页
static std::atomic<int> g_req_lch_app{-1};  // 请求启动应用：统一传语义 ID（0小智 1音乐 2徽章 3导航 4设置 5AI监控 6收音机 7天气），消费端转格位
static std::atomic<int> g_req_rad_view{-1}; // 0 主时钟页 1..5 Menu 对应分类(0..4)  （HTTP 跨线程请求由 LVGL tick 消费）
static std::atomic<int> g_req_rad_vol{-1};  // HTTP 音量请求由 LVGL 线程落到 codec
static std::atomic<int> g_req_rad_vol_delta{0}; // v41.64 相对音量（手机音量±，蓝牙/HTTP 共用）
static std::atomic<bool> g_req_chat_ev{false};
static bool      g_music_has_cover = false;
static bool      g_music_dirty = false;
static bool      g_music_manual = false;
// v41.61 用户定稿：APP 推送新会话可唤醒副屏；用户主动退回桌面/叉掉后，本次会话内绝不自动弹回
static bool      s_music_push_open   = false;
static bool      s_music_home_latch  = false;
static bool      s_rad_home_latch    = false; // 收音机回桌面锁存：主动退回桌面后不再自动弹收音机页
static std::atomic<bool> g_req_rad_open{false}; // HTTP 显式点收音机唤醒请求（LVGL 线程消费）
static bool      s_music_push_sess   = false;
static bool      s_nav_push_open     = false;
static bool      s_nav_home_latch    = false;
static bool      s_nav_push_sess     = false;
static volatile uint32_t s_nav_last_push_ms = 0; // v41.66 最近一次手机导航推送时间：会话空闲 20s 即结束，下一轮推送按新会话唤醒
static std::atomic<bool> s_phone_wake_close_others{false}; // v41.68 手机显式唤醒：由 LVGL 线程关闭其它前台页
static lv_obj_t* s_set_btns[8] = {nullptr};
static int       s_set_btn_cnt = 0;
static lv_obj_t* s_music_btns[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* s_zoom_in_btn = nullptr;
static lv_obj_t* s_zoom_out_btn = nullptr;
static lv_obj_t* g_set_layer = nullptr;
static bool      g_set_open = false;
static bool      g_set_built = false;
static volatile bool     g_music_auto = false;
static volatile bool     g_music_snooze = false; // 用户叉掉/回桌面/切应用后的免打扰锁存
static volatile uint32_t g_music_last_ms = 0;
static char      g_music_title[121] = "";
static char      g_music_artist[61] = "";
static char      g_music_lyric[121] = "";
static EXT_RAM_BSS_ATTR uint16_t g_music_cover565[144 * 144]; // 144x144 RGB565 = 41472B < 45056 上限

// ---- MOTO 开源矢量 UI（kBlack/kWhite/kIce/kGraphite）专用控件句柄与前置声明 ----
static lv_obj_t* g_set_close_btn = nullptr;
static lv_obj_t* g_set_theme_btn = nullptr;
static lv_obj_t* g_set_theme_lbl = nullptr;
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
static int hex4_val(const char* p) {
    int v = 0;
    for (int i = 0; i < 4; i++) {
        char c = p[i];
        int d;
        if (c >= '0' && c <= '9') d = c - '0';
        else if (c >= 'a' && c <= 'f') d = c - 'a' + 10;
        else if (c >= 'A' && c <= 'F') d = c - 'A' + 10;
        else return -1;
        v = (v << 4) | d;
    }
    return v;
}

static size_t utf8_put_cp(char* out, size_t cap, size_t i, unsigned cp) {
    unsigned char b[4]; int n = 0;
    if (cp < 0x80) { b[n++] = (unsigned char)cp; }
    else if (cp < 0x800) { b[n++] = 0xC0 | (cp >> 6); b[n++] = 0x80 | (cp & 0x3F); }
    else if (cp < 0x10000) { b[n++] = 0xE0 | (cp >> 12); b[n++] = 0x80 | ((cp >> 6) & 0x3F); b[n++] = 0x80 | (cp & 0x3F); }
    else { b[n++] = 0xF0 | (cp >> 18); b[n++] = 0x80 | ((cp >> 12) & 0x3F); b[n++] = 0x80 | ((cp >> 6) & 0x3F); b[n++] = 0x80 | (cp & 0x3F); }
    if (i + (size_t)n >= cap) return i;
    for (int k = 0; k < n; k++) out[i++] = (char)b[k];
    return i;
}

// Decode any remaining literal \uXXXX sequences in a buffer (handles double-escaped JSON from Tasker etc.)
static void decode_residual_u_escapes(char* s, size_t cap) {
    size_t n = strlen(s);
    if (n < 6) return;
    char tmp[192];
    if (cap > sizeof(tmp)) cap = sizeof(tmp);
    size_t j = 0;
    for (size_t i = 0; i < n && j + 1 < cap; ) {
        if (s[i] == '\\' && i + 5 < n && s[i+1] == 'u') {
            int cp = hex4_val(s + i + 2);
            if (cp >= 0 && !(cp >= 0xD800 && cp <= 0xDFFF)) {
                j = utf8_put_cp(tmp, cap, j, (unsigned)cp);
                i += 6;
                continue;
            }
        }
        tmp[j++] = s[i++];
    }
    tmp[j] = '\0';
    memcpy(s, tmp, j + 1);
}

static void json_get_str(const char* json, const char* key, char* out, size_t cap) {
    if (cap == 0) return;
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
    while (*p) {
        if (*p == '"') break;
        unsigned char ch = (unsigned char)*p;
        if (ch != '\\' && ch >= 0x80) {
            // Raw UTF-8 byte sequence: copy verbatim (never re-encode via utf8_put_cp)
            if (i + 1 < cap) out[i++] = (char)ch;
            p += 1;
            continue;
        }
        unsigned cp = 0;
        size_t adv = 1;
        if (ch == '\\' && p[1]) {
            char e = p[1];
            adv = 2;
            if (e == '"' || e == '\\' || e == '/') cp = (unsigned char)e;
            else if (e == 'n') cp = '\n';
            else if (e == 'r') cp = '\r';
            else if (e == 't') cp = '\t';
            else if (e == 'b') cp = 8;
            else if (e == 'f') cp = 12;
            else if (e == 'u') {
                int v = hex4_val(p + 2);
                if (v < 0) { cp = '?'; }
                else {
                    cp = (unsigned)v;
                    adv = 6;
                    if (cp >= 0xD800 && cp <= 0xDBFF && p[6] == '\\' && p[7] == 'u') {
                        int v2 = hex4_val(p + 8);
                        if (v2 >= 0xDC00 && v2 <= 0xDFFF) {
                            cp = 0x10000u + (((cp - 0xD800u) << 10) | (v2 - 0xDC00u));
                            adv = 12;
                        }
                    }
                }
            } else { cp = (unsigned char)e; }
        } else {
            cp = ch;
        }
        p += adv;
        if (cp < 0x20) cp = ' ';
        i = utf8_put_cp(out, cap, i, cp);
    }
    out[i] = '\0';
    decode_residual_u_escapes(out, cap);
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

// turn 映射（0右 1左 2直 3左掉头 4到达 保持历史索引；新增 5左前 6右前 7左后 8右后 9右掉头 10环岛 11靠左 12靠右 13途经 14收费 15服务区 16隧道）
static int turn_index(const char* t) {
    if (!t || !t[0]) return 2;
    if (strstr(t, "slight_left") || strstr(t, "左前")) return 5;
    if (strstr(t, "slight_right") || strstr(t, "右前")) return 6;
    if (strstr(t, "hard_left") || strstr(t, "左后")) return 7;
    if (strstr(t, "hard_right") || strstr(t, "右后")) return 8;
    if (strstr(t, "uturn_right") || strstr(t, "右掉")) return 9;
    if (strstr(t, "roundabout") || strstr(t, "环岛")) return 10;
    if (strstr(t, "merge_left") || strstr(t, "靠左")) return 11;
    if (strstr(t, "merge_right") || strstr(t, "靠右")) return 12;
    if (strstr(t, "waypoint") || strstr(t, "途经")) return 13;
    if (strstr(t, "tollgate") || strstr(t, "收费站")) return 14;
    if (strstr(t, "sapa") || strstr(t, "服务区")) return 15;
    if (strstr(t, "tunnel") || strstr(t, "隧道")) return 16;
    if (strstr(t, "uturn") || strstr(t, "掉头") || strstr(t, "调头")) return 3;
    if (strstr(t, "arrive") || strstr(t, "到达")) return 4;
    if (strstr(t, "right") || strstr(t, "右")) return 0;
    if (strstr(t, "left") || strstr(t, "左")) return 1;
    return 2;
}

static uint32_t now_ms() {
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static int s_alt_cache_val = 0;
static uint32_t s_alt_cache_ms = 0;
static bool s_alt_cache_ok = false;
static volatile int s_wx_elev_m = 0;
static volatile bool s_wx_elev_ok = false;
static uint32_t s_wx_elev_ms = 0;
static float s_wx_elev_lat = 0.0f;
static float s_wx_elev_lon = 0.0f;

static void nav_set(const NavData& d) {
    if (g_nav_mux) {
        xSemaphoreTake(g_nav_mux, portMAX_DELAY);
        g_nav = d;
        xSemaphoreGive(g_nav_mux);
    } else {
        g_nav = d;
    }
    // 只缓存真实手机导航/GPS 推送（排除 manual 模拟测试数据与 stop 清零帧），避免脏值长期压过真实海拔
    if (!d.stop && !d.manual && d.phone_data && d.alt > -150 && d.alt < 9000) {
        s_alt_cache_val = d.alt;
        s_alt_cache_ms = now_ms();
        s_alt_cache_ok = true;
    }
}

// 统一海拔来源：手机实时定位(10分钟内且非manual测试) -> 当地天气地形海拔(Open-Meteo) -> 近期手机海拔缓存(5分钟内)
static bool get_display_alt(int& out_alt, bool& approx) {
    NavData nd;
    memset(&nd, 0, sizeof(nd));
    if (g_nav_mux && xSemaphoreTake(g_nav_mux, 0) == pdTRUE) { nd = g_nav; xSemaphoreGive(g_nav_mux); }
    else nd = g_nav;
    uint32_t now = now_ms();
    if (nd.phone_data && !nd.manual && !nd.stop && nd.stamp_ms != 0 && (now - nd.stamp_ms) < 600000u
        && nd.alt > -150 && nd.alt < 9000) {
        out_alt = nd.alt; approx = false; return true;
    }
    if (s_wx_elev_ok && s_wx_elev_m > -150 && s_wx_elev_m < 9000) {
        out_alt = (int)s_wx_elev_m; approx = true; return true;
    }
    if (s_alt_cache_ok && (now - s_alt_cache_ms) < 300000u) {
        out_alt = s_alt_cache_val; approx = false; return true;
    }
    return false;
}

static int disp_alt_now(void) {
    int a = 0; bool ap = false;
    return get_display_alt(a, ap) ? a : -9999;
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
        g_map->area_cnt = 0;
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

// ---------------------------------------------------------------------------
// esp32_Navigation UiModern 风格底层矢量助手（LVGL 原生抗锯齿绘制，零大栈数组）
// ---------------------------------------------------------------------------
static inline uint32_t hex565(uint16_t c) {
    uint32_t r = (c >> 11) & 31u, g = (c >> 5) & 63u, b = c & 31u;
    r = (r << 3) | (r >> 2); g = (g << 2) | (g >> 4); b = (b << 3) | (b >> 3);
    return (r << 16) | (g << 8) | b;
}

static uint32_t map_dim_hex(uint32_t hex, int ratio) {
    uint32_t r = ((hex >> 16) & 0xFFu) * (uint32_t)ratio >> 8;
    uint32_t g = ((hex >> 8) & 0xFFu) * (uint32_t)ratio >> 8;
    uint32_t b = (hex & 0xFFu) * (uint32_t)ratio >> 8;
    return (r << 16) | (g << 8) | b;
}

static uint32_t map_mix_hex(uint32_t a, uint32_t b, int wa) {
    if (wa < 0) wa = 0;
    if (wa > 256) wa = 256;
    uint32_t wb = 256u - (uint32_t)wa;
    uint32_t r = (((a >> 16) & 0xFFu) * (uint32_t)wa + ((b >> 16) & 0xFFu) * wb) >> 8;
    uint32_t g = (((a >> 8) & 0xFFu) * (uint32_t)wa + ((b >> 8) & 0xFFu) * wb) >> 8;
    uint32_t bl = ((a & 0xFFu) * (uint32_t)wa + (b & 0xFFu) * wb) >> 8;
    return (r << 16) | (g << 8) | bl;
}

// 半透明毛玻璃圆角底座：LVGL 原生 alpha 混合 + 精细柔和边界 + 锁定 PRESSED 样式
static lv_obj_t* glass_style(lv_obj_t* o, uint32_t bg, uint32_t border, int radius, lv_opa_t bg_opa) {
    if (!o) return nullptr;
    (void)bg_opa; // 3.5B 普通 LCD 像素密度低，取消半透明透底，统一实色曜石黑卡片提升文字对比度
    lv_obj_set_style_bg_color(o, lv_color_hex(bg), 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(o, 1, 0);
    lv_obj_set_style_border_color(o, lv_color_hex(border), 0);
    lv_obj_set_style_border_opa(o, LV_OPA_80, 0);
    lv_obj_set_style_pad_all(o, 0, 0);
    lv_obj_set_style_radius(o, radius, 0);
    lv_obj_set_style_shadow_width(o, 0, 0);
    lv_obj_set_style_recolor_opa(o, LV_OPA_TRANSP, 0);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_bg_color(o, lv_color_hex(bg), LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, LV_STATE_PRESSED);
    lv_obj_set_style_border_color(o, lv_color_hex(border), LV_STATE_PRESSED);
    lv_obj_set_style_border_width(o, 1, LV_STATE_PRESSED);
    lv_obj_set_style_radius(o, radius, LV_STATE_PRESSED);
    lv_obj_set_style_shadow_width(o, 0, LV_STATE_PRESSED);
    lv_obj_set_style_recolor_opa(o, LV_OPA_TRANSP, LV_STATE_PRESSED);
    lv_obj_set_style_transform_width(o, 0, LV_STATE_PRESSED);
    lv_obj_set_style_transform_height(o, 0, LV_STATE_PRESSED);
    return o;
}

static void set_label_font(lv_obj_t* l, const lv_font_t* f, int box_h) {
    if (!l || !f) return;
    int lh = (int)f->line_height;
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_height(l, box_h >= lh ? box_h : lh);
    lv_obj_set_style_pad_top(l, box_h > lh ? (box_h - lh) / 2 : 0, 0);
    lv_obj_set_style_pad_bottom(l, 0, 0);
}

static void map_line_seg(lv_layer_t* layer, uint32_t hex, lv_opa_t opa, int w,
                         float x1, float y1, float x2, float y2) {
    lv_draw_line_dsc_t ln;
    lv_draw_line_dsc_init(&ln);
    ln.color = lv_color_hex(hex);
    ln.opa = opa;
    ln.width = w < 1 ? 1 : w;
    ln.round_start = 1;
    ln.round_end = 1;
    ln.p1.x = (lv_value_precise_t)x1; ln.p1.y = (lv_value_precise_t)y1;
    ln.p2.x = (lv_value_precise_t)x2; ln.p2.y = (lv_value_precise_t)y2;
    lv_draw_line(layer, &ln);
}

static void map_fill_rect(lv_layer_t* layer, int32_t x0, int32_t y0, int32_t w, int32_t h,
                          int rad, uint32_t hex, lv_opa_t opa) {
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.bg_color = lv_color_hex(hex);
    d.bg_opa = opa;
    d.border_width = 0;
    d.border_opa = LV_OPA_TRANSP;
    d.radius = rad;
    lv_area_t a = {x0, y0, x0 + w - 1, y0 + h - 1};
    lv_draw_rect(layer, &d, &a);
}

static void map_disc(lv_layer_t* layer, uint32_t hex, lv_opa_t opa, float cx, float cy, float dia) {
    int icx = (int)(cx + 0.5f), icy = (int)(cy + 0.5f);
    int r = (int)(dia * 0.5f + 0.5f);
    if (r < 0) r = 0;
    lv_draw_rect_dsc_t d;
    lv_draw_rect_dsc_init(&d);
    d.radius = LV_RADIUS_CIRCLE;
    d.bg_color = lv_color_hex(hex);
    d.bg_opa = opa;
    d.border_opa = LV_OPA_TRANSP;
    lv_area_t a = {icx - r, icy - r, icx + r, icy + r};
    lv_draw_rect(layer, &d, &a);
}

static void map_ring(lv_layer_t* layer, float cx, float cy, float r, int width, uint32_t hex, lv_opa_t opa) {
    lv_draw_arc_dsc_t arc;
    lv_draw_arc_dsc_init(&arc);
    arc.center.x = (lv_value_precise_t)cx;
    arc.center.y = (lv_value_precise_t)cy;
    arc.radius = (uint16_t)(r < 1.0f ? 1.0f : r + 0.5f);
    arc.width = width;
    arc.rounded = 0;
    arc.opa = opa;
    arc.color = lv_color_hex(hex);
    arc.start_angle = 0;
    arc.end_angle = 359;
    lv_draw_arc(layer, &arc);
}

static void draw_shifted_grid(lv_layer_t* layer, int32_t ax, int32_t ay, float lw, float lh,
                              float ox, float oy, float step, int major_every,
                              uint32_t c_minor, uint32_t c_major) {
    if (step < 12.0f) step = 12.0f;
    float offx = fmodf(ox, step); if (offx < 0) offx += step;
    int idx = (int)floorf((-ox) / step);
    for (float x = offx; x <= lw; x += step, idx++) {
        bool maj = (major_every > 0) && ((idx % major_every) == 0);
        map_line_seg(layer, maj ? c_major : c_minor, LV_OPA_COVER, maj ? 4 : 2,
                     (float)ax + x, (float)ay, (float)ax + x, (float)ay + lh);
    }
    float offy = fmodf(oy, step); if (offy < 0) offy += step;
    int idy = (int)floorf((-oy) / step);
    for (float y = offy; y <= lh; y += step, idy++) {
        bool maj = (major_every > 0) && ((idy % major_every) == 0);
        map_line_seg(layer, maj ? c_major : c_minor, LV_OPA_COVER, maj ? 4 : 2,
                     (float)ax, (float)ay + y, (float)ax + lw, (float)ay + y);
    }
}

// drawThemedMapBackground 移植底纹：水系正弦带 + 公园色块 + 风格专属网格/主干道 + 历史轨迹
static void draw_themed_backdrop(lv_layer_t* layer, const lv_area_t& area, const MapPreset& P,
                                 float ox, float oy, int ratio, bool real_areas) {
    int32_t ax = area.x1, ay = area.y1;
    float lw = (float)lv_area_get_width(&area), lh = (float)lv_area_get_height(&area);
    map_fill_rect(layer, ax, ay, (int32_t)lw, (int32_t)lh, 0, P.block, LV_OPA_COVER);

    // 水系蜿蜒带（左侧）
    if (!real_areas && P.water != 0 && P.water != P.block) {
        uint32_t wc = map_dim_hex(P.water, ratio);
        for (float y = -12.0f; y <= lh + 12.0f; y += 9.0f) {
            float wx = lw * 0.21f + 24.0f * sinf((y + oy * 0.5f) * 0.0105f);
            map_line_seg(layer, wc, LV_OPA_COVER, 36, (float)ax + wx, (float)ay + y - 8.0f,
                         (float)ax + wx, (float)ay + y + 8.0f);
        }
    }
    // 公园绿地色块（集中在中央无遮挡窗口附近）
    if (!real_areas && P.park != 0 && P.park != P.block && P.park != P.water) {
        uint32_t pc = map_dim_hex(P.park, ratio);
        map_fill_rect(layer, ax + (int32_t)(lw * 0.46f), ay + (int32_t)(lh * 0.43f), 68, 52, 10, pc, LV_OPA_COVER);
        map_fill_rect(layer, ax + (int32_t)(lw * 0.12f), ay + (int32_t)(lh * 0.65f), 52, 44, 10, pc, LV_OPA_COVER);
        map_fill_rect(layer, ax + (int32_t)(lw * 0.68f), ay + (int32_t)(lh * 0.62f), 54, 56, 10, pc, LV_OPA_COVER);
    }

    uint32_t rc = map_dim_hex(P.road, ratio);
    if (P.style == 6) {
        // 蓝图：工程图纸微细方格 + 大格主网
        draw_shifted_grid(layer, ax, ay, lw, lh, ox, oy, 24.0f, 0, map_dim_hex(P.road, 62), rc);
        draw_shifted_grid(layer, ax, ay, lw, lh, ox, oy, 96.0f, 1, map_dim_hex(P.road, 120), rc);
    } else if (P.style == 5) {
        // 极简：细腻次路 64px + 醒目斜交/纵贯主干道
        draw_shifted_grid(layer, ax, ay, lw, lh, ox, oy, 64.0f, 0, rc, P.major);
        uint32_t mc = map_dim_hex(P.major, ratio + 24);
        for (int d = -2; d <= 2; d++) {
            map_line_seg(layer, mc, LV_OPA_COVER, 2, (float)ax + ox - 120 + d, (float)ay + 250 + d,
                         (float)ax + ox + 210 + d, (float)ay + 318 + d);
            map_line_seg(layer, mc, LV_OPA_COVER, 2, (float)ax + ox + 40 + d, (float)ay + 60 + d,
                         (float)ax + ox - 28 + d, (float)ay + 420 + d);
        }
    } else {
        draw_shifted_grid(layer, ax, ay, lw, lh, ox, oy, 52.0f, 4, rc, map_dim_hex(P.major, ratio));
    }

    if (P.style == 8) {
        // 雷达：以自车为中心的极坐标同心刻度圆
        float cx = (float)ax + ox, cy = (float)ay + oy;
        uint32_t rcol = map_dim_hex(P.road, ratio + 30);
        for (int r = 60; r <= 240; r += 60) map_ring(layer, cx, cy, (float)r, 2, rcol, LV_OPA_COVER);
        map_line_seg(layer, rcol, LV_OPA_COVER, 1, (float)ax, cy, (float)ax + lw, cy);
        map_line_seg(layer, rcol, LV_OPA_COVER, 1, cx, (float)ay, cx, (float)ay + lh);
    }
}

static void map_tri(lv_layer_t* layer, uint32_t hex, lv_opa_t opa,
                    float x0, float y0, float x1, float y1, float x2, float y2) {
    lv_draw_triangle_dsc_t t;
    lv_draw_triangle_dsc_init(&t);
    t.opa = opa;
    t.color = lv_color_hex(hex);
    t.p[0].x = (lv_value_precise_t)x0; t.p[0].y = (lv_value_precise_t)y0;
    t.p[1].x = (lv_value_precise_t)x1; t.p[1].y = (lv_value_precise_t)y1;
    t.p[2].x = (lv_value_precise_t)x2; t.p[2].y = (lv_value_precise_t)y2;
    lv_draw_triangle(layer, &t);
}

static float tri_cross2(float ax, float ay, float bx, float by, float cx, float cy) {
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
}

static bool pt_in_tri2(float px, float py, float ax, float ay, float bx, float by, float cx, float cy, float sgn) {
    float c0 = tri_cross2(ax, ay, bx, by, px, py) * sgn;
    float c1 = tri_cross2(bx, by, cx, cy, px, py) * sgn;
    float c2 = tri_cross2(cx, cy, ax, ay, px, py) * sgn;
    return c0 >= -0.01f && c1 >= -0.01f && c2 >= -0.01f;
}

static uint32_t area_fill_color(int kind, const MapPreset& P) {
    switch (kind) {
        case 1: return map_mix_hex(P.water, 0x38BDF8u, P.dark ? 42 : 14);           // 水系
        case 2: return P.dark ? map_mix_hex(P.park, 0x2E9E63u, 52) : P.park;       // 绿地公园
        case 3: return map_mix_hex(P.block, P.major, P.dark ? 58 : 42);            // 建筑轮廓
        default: return map_mix_hex(P.block, P.road, P.dark ? 40 : 22);            // 4 街区地块
    }
}

// 耳切法三角化填充任意简单多边形（退化/自交时回退扇形三角化，绝不丢色块）
static void draw_filled_area(lv_layer_t* layer, const MapArea& a, const MapPreset& P,
                             float ox, float oy, float ch, float sh, float ppm,
                             int32_t ax, int32_t ay) {
    int n = a.n;
    if (n < 3 || n > MAP_MAX_APOLY) return;
    float px[MAP_MAX_APOLY], py[MAP_MAX_APOLY];
    float area2 = 0.0f;
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        float xi = ox + ((float)a.dx[i] * ch - (float)a.dy[i] * sh) * ppm;
        float yi = oy - ((float)a.dx[i] * sh + (float)a.dy[i] * ch) * ppm;
        float xj = ox + ((float)a.dx[j] * ch - (float)a.dy[j] * sh) * ppm;
        float yj = oy - ((float)a.dx[j] * sh + (float)a.dy[j] * ch) * ppm;
        if (i == 0) { px[0] = xi; py[0] = yi; }
        px[i] = xi; py[i] = yi;
        area2 += px[i] * py[j] - px[j] * py[i];
    }
    if (fabsf(area2) < 6.0f) return;
    uint32_t col = area_fill_color(a.kind, P);
    lv_opa_t opa = (a.kind == 4) ? LV_OPA_90 : LV_OPA_COVER;

    uint8_t idx[MAP_MAX_APOLY];
    for (int i = 0; i < n; i++) idx[i] = (uint8_t)i;
    float sgn = area2 > 0.0f ? 1.0f : -1.0f;
    int m = n, guard = 0;
    while (m >= 3 && guard < 260) {
        guard++;
        bool found = false;
        for (int k = 0; k < m; k++) {
            int ip = idx[(k + m - 1) % m], ic = idx[k], in = idx[(k + 1) % m];
            float cr = tri_cross2(px[ip], py[ip], px[ic], py[ic], px[in], py[in]);
            if (cr * sgn <= 0.05f) continue;
            bool inside = false;
            for (int t = 0; t < m; t++) {
                int it = idx[t];
                if (it == ip || it == ic || it == in) continue;
                if (pt_in_tri2(px[it], py[it], px[ip], py[ip], px[ic], py[ic], px[in], py[in], sgn)) {
                    inside = true; break;
                }
            }
            if (inside) continue;
            map_tri(layer, col, opa, ax + px[ip], ay + py[ip], ax + px[ic], ay + py[ic], ax + px[in], ay + py[in]);
            for (int s = k; s < m - 1; s++) idx[s] = idx[s + 1];
            m--;
            found = true;
            break;
        }
        if (!found) break;
    }
    if (m >= 3) {
        for (int k = 1; k < m - 1; k++) {
            map_tri(layer, col, opa, ax + px[idx[0]], ay + py[idx[0]],
                    ax + px[idx[k]], ay + py[idx[k]], ax + px[idx[k + 1]], ay + py[idx[k + 1]]);
        }
    }
}

// BikeHud rd_ring 借鉴：屏幕四周边框行程进度条（走过的暗灰、剩余主题色高亮，沿周长连续映射）
static void draw_perim_seg_range(lv_layer_t* layer, uint32_t hex, int width, float x0, float y0, float w, float h,
                                 float a0, float a1) {
    // 参数 s 从 (x0, y0+h) 出发顺时针（左上->右上->右下->左下），单边长度依次为 h,w,h,w
    float lens[4] = {h, w, h, w};
    float off = 0.0f;
    for (int i = 0; i < 4 && a1 > a0 + 0.5f; i++) {
        float s0 = a0 > off ? a0 : off;
        float s1 = a1 < (off + lens[i]) ? a1 : (off + lens[i]);
        if (s1 > s0) {
            float t0 = (s0 - off) / lens[i], t1 = (s1 - off) / lens[i];
            float p0x = x0, p0y = y0 + h, p1x = x0, p1y = y0 + h;
            if (i == 0)      { p0x = x0;     p0y = y0 + h - t0 * h; p1x = x0;     p1y = y0 + h - t1 * h; }
            else if (i == 1) { p0x = x0 + t0 * w; p0y = y0;         p1x = x0 + t1 * w; p1y = y0; }
            else if (i == 2) { p0x = x0 + w; p0y = y0 + t0 * h;     p1x = x0 + w; p1y = y0 + t1 * h; }
            else             { p0x = x0 + w - t0 * w; p0y = y0 + h; p1x = x0 + w - t1 * w; p1y = y0 + h; }
            map_line_seg(layer, hex, LV_OPA_COVER, width, p0x, p0y, p1x, p1y);
        }
        off += lens[i];
    }
}

static void draw_perimeter_ring(lv_layer_t* layer, const lv_area_t& area, const MapPreset& P, int prog) {
    if (prog < 0) prog = 0;
    if (prog > 100) prog = 100;
    static float s_prog_sm = -1.0f;
    if (s_prog_sm < 0.0f || fabsf((float)prog - s_prog_sm) > 35.0f) s_prog_sm = (float)prog;
    else {
        s_prog_sm += ((float)prog - s_prog_sm) * 0.28f;
        if (fabsf((float)prog - s_prog_sm) < 0.15f) s_prog_sm = (float)prog;
    }
    const float m = 3.0f;
    float x0 = (float)area.x1 + m, y0 = (float)area.y1 + m;
    float w = (float)lv_area_get_width(&area) - 2.0f * m;
    float h = (float)lv_area_get_height(&area) - 2.0f * m;
    if (w < 20.0f || h < 20.0f) return;
    float total = 2.0f * (w + h);
    float done = total * s_prog_sm / 100.0f;
    draw_perim_seg_range(layer, 0x1E293Bu, 5, x0, y0, w, h, 0.0f, total);
    if (done > 0.5f) draw_perim_seg_range(layer, map_dim_hex(P.route, 115), 5, x0, y0, w, h, 0.0f, done);
    if (done < total - 0.5f) draw_perim_seg_range(layer, P.route, 5, x0, y0, w, h, done, total);
    if (done > 8.0f && done < total - 8.0f) {
        float px = x0, py = y0 + h;
        if (done < h) { px = x0; py = y0 + h - done; }
        else if (done < h + w) { px = x0 + (done - h); py = y0; }
        else if (done < 2.0f * h + w) { px = x0 + w; py = y0 + (done - h - w); }
        else { px = x0 + w - (done - 2.0f * h - w); py = y0 + h; }
        map_disc(layer, 0x0B1018u, LV_OPA_COVER, px, py, 13.0f);
        map_disc(layer, 0xFFFFFFu, LV_OPA_COVER, px, py, 8.0f);
    }
}

// 微光路网背景（桌面 / 音乐页底层）：曜石黑微光底 + 程序化矢量道路网络
static void on_glow_bg_draw(lv_event_t* e) {
    if (lv_event_get_code(e) != LV_EVENT_DRAW_MAIN) return;
    lv_obj_t* obj = lv_event_get_target_obj(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    if (!obj || !layer) return;
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    int32_t ax = a.x1, ay = a.y1;
    float lw = (float)lv_area_get_width(&a), lh = (float)lv_area_get_height(&a);
    map_fill_rect(layer, ax, ay, (int32_t)lw, (int32_t)lh, 0, 0x070B12u, LV_OPA_COVER);
    // 水系与微光公园块
    map_fill_rect(layer, ax + (int32_t)(lw * 0.68f), ay + (int32_t)(lh * 0.54f), 92, 68, 14, 0x0A1826u, LV_OPA_COVER);
    map_fill_rect(layer, ax + (int32_t)(lw * 0.18f), ay + (int32_t)(lh * 0.58f), 84, 64, 14, 0x0B1B19u, LV_OPA_COVER);
    // 纵横路网细线
    for (float x = 26.0f; x < lw; x += 46.0f)
        map_line_seg(layer, 0x131C29u, LV_OPA_COVER, 2, (float)ax + x, (float)ay, (float)ax + x, (float)ay + lh);
    for (float y = 24.0f; y < lh; y += 46.0f)
        map_line_seg(layer, 0x131C29u, LV_OPA_COVER, 2, (float)ax, (float)ay + y, (float)ax + lw, (float)ay + y);
    // 深空蓝微光斜交干道（低透明度铺底，不抢前景）
    for (int d = -1; d <= 1; d++) {
        map_line_seg(layer, 0x0865FFu, LV_OPA_20, 3, (float)ax - 20, (float)ay + 40.0f * d + 60.0f,
                     (float)ax + lw + 20, (float)ay + 40.0f * d + lh * 0.85f);
        map_line_seg(layer, 0x38BDF8u, LV_OPA_10, 3, (float)ax + lw * 0.3f + d * 8.0f, (float)ay,
                     (float)ax + lw * 0.72f + d * 8.0f, (float)ay + lh);
    }
}

// ---------------------------------------------------------------------------
// 3D 针孔透视追尾相机（参考 esp32_Navigation StopWatch Map3D.h Cam3D，适配 320x480）
// ---------------------------------------------------------------------------
struct Cam3DPersp {
    float camF, py3d, sinP, cosP, camBack, camH, nearZ, horizonY, ls;
    float ch, sh, cxS, lw, lh;
    int32_t ax, ay;

    void setup(float mpp, float gzoom, float hdg, bool north_up, float pitchDeg,
               float panx, float pany, int32_t _ax, int32_t _ay, float _lw, float _lh) {
        ax = _ax; ay = _ay; lw = _lw; lh = _lh;
        camF = 340.0f;
        if (pitchDeg < 20.0f) pitchDeg = 20.0f;
        if (pitchDeg > 80.0f) pitchDeg = 80.0f;
        float tiltT = (90.0f - pitchDeg) / 70.0f;
        if (tiltT < 0.0f) tiltT = 0.0f;
        if (tiltT > 1.0f) tiltT = 1.0f;
        py3d = 288.0f + 20.0f * tiltT + pany;
        float pr = pitchDeg * 0.0174532925f;
        sinP = sinf(pr); cosP = cosf(pr);
        float baseLs = 0.80f / sqrtf((mpp < 0.5f ? 0.5f : mpp) / 1.6f);
        if (baseLs < 0.40f) baseLs = 0.40f;
        if (baseLs > 1.60f) baseLs = 1.60f;
        ls = baseLs * (1.0f + 0.62f * tiltT) * (gzoom > 0.1f ? gzoom : 1.0f);
        if (ls < 0.25f) ls = 0.25f;
        float camDist = camF / ls;
        camBack = camDist * cosP;
        camH = camDist * sinP;
        nearZ = fmaxf(8.0f, camDist * 0.07f);
        horizonY = py3d - camF * (sinP / fmaxf(cosP, 0.001f));
        float rad = hdg * 0.0174532925f;
        ch = north_up ? 1.0f : cosf(rad);
        sh = north_up ? 0.0f : sinf(rad);
        cxS = lw * 0.5f + panx;
    }

    inline void toCam(float east, float north, float& rx, float& ry) const {
        rx = east * ch - north * sh;
        ry = east * sh + north * ch;
    }
    inline void fromCam(float rx, float ry, float& east, float& north) const {
        east = rx * ch + ry * sh;
        north = -rx * sh + ry * ch;
    }
    inline float zcOfRy(float ry) const { return (ry + camBack) * cosP + camH * sinP; }

    inline bool projectRxRy(float rx, float ry, float z, float& sx, float& sy, float& sOut) const {
        float vy = ry + camBack, vz = z - camH;
        float zc = vy * cosP - vz * sinP;
        if (zc < nearZ) return false;
        float yc = vy * sinP + vz * cosP;
        sOut = camF / zc;
        sx = (float)ax + cxS + rx * sOut;
        sy = (float)ay + py3d - yc * sOut;
        return true;
    }

    inline bool seg(float e0, float n0, float e1, float n1,
                    float& x0, float& y0, float& s0, float& x1, float& y1, float& s1) const {
        float rx0, ry0, rx1, ry1;
        toCam(e0, n0, rx0, ry0);
        toCam(e1, n1, rx1, ry1);
        float zc0 = zcOfRy(ry0), zc1 = zcOfRy(ry1);
        if (zc0 < nearZ && zc1 < nearZ) return false;
        if (zc0 < nearZ) {
            float t = (nearZ - zc0) / (zc1 - zc0);
            rx0 += (rx1 - rx0) * t; ry0 += (ry1 - ry0) * t; zc0 = nearZ;
        } else if (zc1 < nearZ) {
            float t = (nearZ - zc1) / (zc0 - zc1);
            rx1 += (rx0 - rx1) * t; ry1 += (ry0 - ry1) * t; zc1 = nearZ;
        }
        float yc0 = (ry0 + camBack) * sinP - camH * cosP;
        float yc1 = (ry1 + camBack) * sinP - camH * cosP;
        s0 = camF / zc0; x0 = (float)ax + cxS + rx0 * s0; y0 = (float)ay + py3d - yc0 * s0;
        s1 = camF / zc1; x1 = (float)ax + cxS + rx1 * s1; y1 = (float)ay + py3d - yc1 * s1;
        return true;
    }
};

// 屏幕空间耳切法填充多边形（坐标已含画布原点偏移）
static void fill_screen_poly(lv_layer_t* layer, const float* inx, const float* iny, int n,
                             uint32_t col, lv_opa_t opa) {
    if (n < 3 || n > MAP_MAX_APOLY + 4) return;
    float px[MAP_MAX_APOLY + 4], py[MAP_MAX_APOLY + 4];
    float area2 = 0.0f;
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        px[i] = inx[i]; py[i] = iny[i];
        area2 += px[i] * py[j] - px[j] * py[i];
    }
    if (fabsf(area2) < 5.0f) return;
    uint8_t idx[MAP_MAX_APOLY + 4];
    for (int i = 0; i < n; i++) idx[i] = (uint8_t)i;
    float sgn = area2 > 0.0f ? 1.0f : -1.0f;
    int m = n, guard = 0;
    while (m >= 3 && guard < 320) {
        guard++;
        bool found = false;
        for (int k = 0; k < m; k++) {
            int ip = idx[(k + m - 1) % m], ic = idx[k], in = idx[(k + 1) % m];
            float cr = tri_cross2(px[ip], py[ip], px[ic], py[ic], px[in], py[in]);
            if (cr * sgn <= 0.05f) continue;
            bool inside = false;
            for (int t = 0; t < m; t++) {
                int it = idx[t];
                if (it == ip || it == ic || it == in) continue;
                if (pt_in_tri2(px[it], py[it], px[ip], py[ip], px[ic], py[ic], px[in], py[in], sgn)) {
                    inside = true; break;
                }
            }
            if (inside) continue;
            map_tri(layer, col, opa, px[ip], py[ip], px[ic], py[ic], px[in], py[in]);
            for (int s = k; s < m - 1; s++) idx[s] = idx[s + 1];
            m--;
            found = true;
            break;
        }
        if (!found) break;
    }
    if (m >= 3) {
        for (int k = 1; k < m - 1; k++) {
            map_tri(layer, col, opa, px[idx[0]], py[idx[0]], px[idx[k]], py[idx[k]], px[idx[k + 1]], py[idx[k + 1]]);
        }
    }
}

// 地面多边形按近裁剪线 ry >= ry_min 做一维 Sutherland-Hodgman 裁剪后投影填充
static void draw_ground_poly_3d(lv_layer_t* layer, const int16_t* dxs, const int16_t* dys, int n,
                                const Cam3DPersp& cam, uint32_t col, lv_opa_t opa, float ry_min) {
    if (n < 3 || n > MAP_MAX_APOLY) return;
    float crx[MAP_MAX_APOLY + 4], cry[MAP_MAX_APOLY + 4];
    for (int i = 0; i < n; i++) cam.toCam((float)dxs[i], (float)dys[i], crx[i], cry[i]);
    float ox[MAP_MAX_APOLY + 6], oy[MAP_MAX_APOLY + 6];
    int m = 0;
    for (int i = 0; i < n && m < MAP_MAX_APOLY + 4; i++) {
        int j = (i + 1) % n;
        float x0 = crx[i], y0 = cry[i], x1 = crx[j], y1 = cry[j];
        bool in0 = (y0 >= ry_min), in1 = (y1 >= ry_min);
        if (in0) { ox[m] = x0; oy[m++] = y0; }
        if (in0 != in1 && m < MAP_MAX_APOLY + 4) {
            float t = (ry_min - y0) / (y1 - y0);
            ox[m] = x0 + (x1 - x0) * t; oy[m++] = ry_min;
        }
    }
    if (m < 3) return;
    float sx[MAP_MAX_APOLY + 6], sy[MAP_MAX_APOLY + 6];
    int sc = 0;
    for (int i = 0; i < m; i++) {
        float px, py, ps;
        if (cam.projectRxRy(ox[i], oy[i], 0.0f, px, py, ps)) { sx[sc] = px; sy[sc] = py; sc++; }
    }
    if (sc < 3) return;
    // 屏幕空间完全不可见剔除
    float miny = 1e9f, maxy = -1e9f, minx = 1e9f, maxx = -1e9f;
    for (int i = 0; i < sc; i++) {
        if (sx[i] < minx) minx = sx[i];
        if (sx[i] > maxx) maxx = sx[i];
        if (sy[i] < miny) miny = sy[i];
        if (sy[i] > maxy) maxy = sy[i];
    }
    if (maxy < (float)cam.ay + 182.0f || miny > (float)cam.ay + cam.lh + 20.0f ||
        maxx < (float)cam.ax || minx > (float)cam.ax + cam.lw) return;
    fill_screen_poly(layer, sx, sy, sc, col, opa);
}

// 单段世界线按 <=step_m 细分并做近大远小透视宽度绘制（圆头线段自动弥合拐角缝隙）
static void draw_seg_ribbon_3d(lv_layer_t* layer, const Cam3DPersp& cam, float x0, float y0, float x1, float y1,
                              float w_m, float w_mul, float min_px, float max_px, uint32_t hex, lv_opa_t opa,
                              float top_clip, float step_m) {
    float L = sqrtf((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
    int nch = (int)(L / step_m + 0.999f);
    if (nch < 1) nch = 1;
    if (nch > 12) nch = 12;
    float top_lim = (float)cam.ay + top_clip;
    for (int k = 0; k < nch; k++) {
        float t0 = (float)k / nch, t1 = (float)(k + 1) / nch;
        float ax0, ay0, as0, ax1, ay1, as1;
        if (!cam.seg(x0 + (x1 - x0) * t0, y0 + (y1 - y0) * t0, x0 + (x1 - x0) * t1, y0 + (y1 - y0) * t1,
                     ax0, ay0, as0, ax1, ay1, as1)) continue;
        if (ay0 < top_lim && ay1 < top_lim) continue;
        if (ay0 > (float)cam.ay + cam.lh + 24.0f && ay1 > (float)cam.ay + cam.lh + 24.0f) continue;
        if (((ax0 < (float)cam.ax - 30.0f && ax1 < (float)cam.ax - 30.0f)) ||
            ((ax0 > (float)cam.ax + cam.lw + 30.0f && ax1 > (float)cam.ax + cam.lw + 30.0f))) continue;
        float w = w_m * w_mul * (as0 + as1) * 0.5f;
        if (w < min_px) w = min_px;
        if (w > max_px) w = max_px;
        map_line_seg(layer, hex, opa, (int)(w + 0.5f), ax0, ay0, ax1, ay1);
    }
}

// 参考 Mapbox Navigation / OsmAnd 路线绘制：先整段铺完外圈 casing 再铺内芯，避免分段块之间外圈叠盖内芯形成「串珠锯齿」
static void draw_route_3d_ribbon(lv_layer_t* layer, const Cam3DPersp& cam, const int16_t* rx, const int16_t* ry, int n,
                                 const MapPreset& P, bool travelled) {
    if (n < 2) return;
    float top_lim = (float)cam.ay + MAP_3D_TOP_Y;
    // 路线宽度改用与 3D 道路相同的「物理米宽 * 透视比例 s_avg」模型，任意缩放/远近均与道路同步增减
    if (travelled) {
        for (int i = 0; i < n - 1; i++) {
            float x0 = (float)rx[i], y0 = (float)ry[i], x1 = (float)rx[i + 1], y1 = (float)ry[i + 1];
            float L = sqrtf((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
            int nch = (int)(L / 11.0f + 0.999f);
            if (nch < 1) nch = 1;
            if (nch > 14) nch = 14;
            for (int k = 0; k < nch; k++) {
                float t0 = (float)k / nch, t1 = (float)(k + 1) / nch;
                float ax0, ay0, as0, ax1, ay1, as1;
                if (!cam.seg(x0 + (x1 - x0) * t0, y0 + (y1 - y0) * t0, x0 + (x1 - x0) * t1, y0 + (y1 - y0) * t1,
                             ax0, ay0, as0, ax1, ay1, as1)) continue;
                if (ay0 < top_lim && ay1 < top_lim) continue;
                float w = 6.0f * (as0 + as1) * 0.5f;
                if (w < 1.2f) w = 1.2f;
                if (w > 36.0f) w = 36.0f;
                map_line_seg(layer, map_dim_hex(P.road, 125), LV_OPA_COVER, (int)(w + 0.5f), ax0, ay0, ax1, ay1);
            }
        }
        return;
    }
    for (int pass = 0; pass < 2; pass++) {
        for (int i = 0; i < n - 1; i++) {
            float x0 = (float)rx[i], y0 = (float)ry[i], x1 = (float)rx[i + 1], y1 = (float)ry[i + 1];
            float L = sqrtf((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
            int nch = (int)(L / 11.0f + 0.999f);
            if (nch < 1) nch = 1;
            if (nch > 14) nch = 14;
            for (int k = 0; k < nch; k++) {
                float t0 = (float)k / nch, t1 = (float)(k + 1) / nch;
                float ax0, ay0, as0, ax1, ay1, as1;
                if (!cam.seg(x0 + (x1 - x0) * t0, y0 + (y1 - y0) * t0, x0 + (x1 - x0) * t1, y0 + (y1 - y0) * t1,
                             ax0, ay0, as0, ax1, ay1, as1)) continue;
                if (ay0 < top_lim && ay1 < top_lim) continue;
                float s_avg = (as0 + as1) * 0.5f;
                if (pass == 0) {
                    float w = 9.8f * s_avg;
                    if (w < 2.0f) w = 2.0f;
                    if (w > 44.0f) w = 44.0f;
                    map_line_seg(layer, P.route2, LV_OPA_COVER, (int)(w + 0.5f), ax0, ay0, ax1, ay1);
                } else {
                    float w = 7.0f * s_avg;
                    if (w < 1.4f) w = 1.4f;
                    if (w > 36.0f) w = 36.0f;
                    map_line_seg(layer, P.route, LV_OPA_COVER, (int)(w + 0.5f), ax0, ay0, ax1, ay1);
                }
            }
        }
    }
}

// 通用折线转向箭头：线段圆头连接 + 末端精确朝向三角头（顶栏转向图标与车道小箭头共用）
static void draw_poly_arrow(lv_layer_t* layer, uint32_t hex, lv_opa_t opa,
                            const float* rel, int npts, float cx, float cy, float sc,
                            int w, float hl, float hw) {
    if (!layer || !rel || npts < 2) return;
    for (int i = 0; i < npts - 1; i++) {
        map_line_seg(layer, hex, opa, w,
                     cx + rel[i * 2] * sc, cy + rel[i * 2 + 1] * sc,
                     cx + rel[i * 2 + 2] * sc, cy + rel[i * 2 + 3] * sc);
    }
    float x1 = cx + rel[(npts - 1) * 2] * sc, y1 = cy + rel[(npts - 1) * 2 + 1] * sc;
    float x0 = cx + rel[(npts - 2) * 2] * sc, y0 = cy + rel[(npts - 2) * 2 + 1] * sc;
    float dx = x1 - x0, dy = y1 - y0;
    float L = sqrtf(dx * dx + dy * dy);
    float ux = L > 0.01f ? dx / L : 0.0f, uy = L > 0.01f ? dy / L : -1.0f;
    float tipx = x1 + ux * hl * 0.2f, tipy = y1 + uy * hl * 0.2f;
    float bcx = x1 - ux * hl * 0.8f, bcy = y1 - uy * hl * 0.8f;
    map_tri(layer, hex, opa, tipx, tipy, bcx - uy * hw, bcy + ux * hw, bcx + uy * hw, bcy - ux * hw);
}

// 带朝向光束与白色描边的导航自车箭头（替代旧版四圈同心圆靶心）
// v41.67 实机反馈：北朝上模式下蓝色车头箭头与实际行驶方向相反，
// 增加 180° 航向补偿；默认启用，可通过 GET /arrowflip?on=0|1 实时切换验证，无需重刷固件。
static volatile bool s_car_arrow_flip = true;

static void draw_nav_car_blip(lv_layer_t* layer, float bx, float by, float hdg_rad, bool north_up, const MapPreset& P) {
    float ang = north_up ? (hdg_rad + (s_car_arrow_flip ? 3.14159265f : 0.0f)) : 0.0f;
    float ca = cosf(ang), sa = sinf(ang);
    // 前向柔和光束（两层低透明度扇形三角）
    map_tri(layer, P.blip, LV_OPA_10,
            bx, by, bx + (-42.0f * ca + 82.0f * sa), by + (-42.0f * sa - 82.0f * ca),
            bx + (42.0f * ca + 82.0f * sa), by + (42.0f * sa - 82.0f * ca));
    map_tri(layer, P.blip, LV_OPA_20,
            bx, by, bx + (-24.0f * ca + 60.0f * sa), by + (-24.0f * sa - 60.0f * ca),
            bx + (24.0f * ca + 60.0f * sa), by + (24.0f * sa - 60.0f * ca));
    map_disc(layer, P.blip, LV_OPA_20, bx, by, 52.0f);
    // 外描边（深底细黑边 + 白圈）+ 蓝色箭芯：双三角拼出凹口箭羽
    draw_rot_tri(layer, bx, by, 0, -24, -18, 16, 0, 7.5f, ca, sa, lv_color_hex(0x05080Eu));
    draw_rot_tri(layer, bx, by, 0, -24, 18, 16, 0, 7.5f, ca, sa, lv_color_hex(0x05080Eu));
    draw_rot_tri(layer, bx, by, 0, -21.5f, -15.5f, 14, 0, 5.5f, ca, sa, lv_color_hex(0xFFFFFFu));
    draw_rot_tri(layer, bx, by, 0, -21.5f, 15.5f, 14, 0, 5.5f, ca, sa, lv_color_hex(0xFFFFFFu));
    draw_rot_tri(layer, bx, by, 0, -15, -10, 9.5f, 0, 4.5f, ca, sa, lv_color_hex(P.blip));
    draw_rot_tri(layer, bx, by, 0, -15, 10, 9.5f, 0, 4.5f, ca, sa, lv_color_hex(P.blip));
}

// 沿剩余路线按距离（米）取转向点坐标（用于真实转向点标记，替代旧的 1/4,2/4,3/4 等分圆点）
static bool route_point_at_dist(const MapScene* m, int cut, float dist_m, float& out_e, float& out_n) {
    if (!m || m->route_n < 2 || dist_m <= 0.0f) return false;
    if (cut < 0) cut = 0;
    if (cut > m->route_n - 2) cut = m->route_n - 2;
    float acc = 0.0f;
    for (int i = cut; i < m->route_n - 1; i++) {
        float x0 = (float)m->rx[i], y0 = (float)m->ry[i], x1 = (float)m->rx[i + 1], y1 = (float)m->ry[i + 1];
        float L = hypotf(x1 - x0, y1 - y0);
        if (L < 0.01f) continue;
        if (acc + L >= dist_m) {
            float t = (dist_m - acc) / L;
            out_e = x0 + (x1 - x0) * t;
            out_n = y0 + (y1 - y0) * t;
            return true;
        }
        acc += L;
    }
    return false;
}

// 车道级引导状态（BLE 0x25 或 HTTP /lanes 写入，LVGL 绘制线程读取）
static uint8_t s_lane_code[6] = {0};
static int s_lane_cnt = 0;
static uint32_t s_lane_rx_ms = 0;
static uint32_t s_lane_seq = 0;

void nav_panel_ble_lanes(const uint8_t* p, int len) {
    if (!p || len < 1) return;
    if (p[0] == 0) {
        s_lane_cnt = 0; s_lane_rx_ms = 0;
    } else {
        int avail = len - 1;
        int n = (int)p[0];
        if (n > avail) n = avail;
        if (n > 6) n = 6;
        if (n > 0) {
            uint8_t tmp[6];
            for (int i = 0; i < n; i++) tmp[i] = p[1 + i];
            for (int i = 0; i < n; i++) s_lane_code[i] = tmp[i];
            s_lane_cnt = n;
            s_lane_rx_ms = now_ms();
        }
    }
    s_lane_seq++;
    g_map_dirty = true;
}

static bool lane_bar_active(void) {
    return s_lane_cnt > 0 && s_lane_rx_ms != 0 && (now_ms() - s_lane_rx_ms) < 18000u &&
           g_nav.phone_data && !g_overview;
}

static void draw_lane_glyph(lv_layer_t* layer, int ic, uint32_t col, float cx, float cy) {
    if (ic == 1) {          // 左转
        static const float p[] = {6, 12, 6, -2, -11, -2};
        draw_poly_arrow(layer, col, LV_OPA_COVER, p, 3, cx, cy, 1.0f, 3, 8.5f, 6.0f);
    } else if (ic == 2) {   // 右转
        static const float p[] = {-6, 12, -6, -2, 11, -2};
        draw_poly_arrow(layer, col, LV_OPA_COVER, p, 3, cx, cy, 1.0f, 3, 8.5f, 6.0f);
    } else if (ic == 3 || ic == 4) { // 直+左 / 直+右
        static const float up_p[] = {0, 12, 0, -11};
        static const float br_l[] = {0, 2, -13, -5};
        static const float br_r[] = {0, 2, 13, -5};
        float mx = (ic == 3) ? (cx + 3.0f) : (cx - 3.0f);
        draw_poly_arrow(layer, col, LV_OPA_COVER, up_p, 2, mx, cy, 1.0f, 2, 8.0f, 5.2f);
        draw_poly_arrow(layer, col, LV_OPA_COVER, ic == 3 ? br_l : br_r, 2, mx, cy + 1.0f, 1.0f, 2, 7.0f, 5.0f);
    } else if (ic == 5) {   // 左掉头
        static const float p[] = {5, 12, 5, -4, 1, -10, -5, -10, -8, -4, -8, 3};
        draw_poly_arrow(layer, col, LV_OPA_COVER, p, 6, cx, cy, 1.0f, 3, 7.5f, 5.5f);
    } else if (ic == 6) {   // 左+右
        static const float l[] = {0, 0, -11, 0};
        static const float r[] = {0, 0, 11, 0};
        draw_poly_arrow(layer, col, LV_OPA_COVER, l, 2, cx, cy, 1.0f, 3, 8.0f, 6.0f);
        draw_poly_arrow(layer, col, LV_OPA_COVER, r, 2, cx, cy, 1.0f, 3, 8.0f, 6.0f);
    } else if (ic == 7) {   // 直+左+右
        static const float u[] = {0, 12, 0, -11};
        static const float l[] = {0, 2, -12, -4};
        static const float r[] = {0, 2, 12, -4};
        draw_poly_arrow(layer, col, LV_OPA_COVER, u, 2, cx, cy, 1.0f, 2, 7.5f, 5.0f);
        draw_poly_arrow(layer, col, LV_OPA_COVER, l, 2, cx, cy, 1.0f, 2, 7.0f, 5.0f);
        draw_poly_arrow(layer, col, LV_OPA_COVER, r, 2, cx, cy, 1.0f, 2, 7.0f, 5.0f);
    } else if (ic == 8) {   // 右掉头
        static const float p[] = {-5, 12, -5, -4, -1, -10, 5, -10, 8, -4, 8, 3};
        draw_poly_arrow(layer, col, LV_OPA_COVER, p, 6, cx, cy, 1.0f, 3, 7.5f, 5.5f);
    } else if (ic == 9) {   // 直+掉头
        static const float u[] = {3, 12, 3, -11};
        static const float l[] = {3, 2, -10, -7};
        draw_poly_arrow(layer, col, LV_OPA_COVER, u, 2, cx, cy, 1.0f, 3, 8.0f, 5.2f);
        draw_poly_arrow(layer, col, LV_OPA_COVER, l, 2, cx, cy, 1.0f, 2, 7.0f, 5.0f);
    } else if (ic == 10) {  // 特殊/可变/公交/潮汐：菱形标
        map_line_seg(layer, col, LV_OPA_COVER, 2, (int)cx, (int)(cy - 11.0f), (int)(cx + 9.0f), (int)cy);
        map_line_seg(layer, col, LV_OPA_COVER, 2, (int)(cx + 9.0f), (int)cy, (int)cx, (int)(cy + 11.0f));
        map_line_seg(layer, col, LV_OPA_COVER, 2, (int)cx, (int)(cy + 11.0f), (int)(cx - 9.0f), (int)cy);
        map_line_seg(layer, col, LV_OPA_COVER, 2, (int)(cx - 9.0f), (int)cy, (int)cx, (int)(cy - 11.0f));
    } else {                // 0 直行
        static const float u[] = {0, 12, 0, -11};
        draw_poly_arrow(layer, col, LV_OPA_COVER, u, 2, cx, cy, 1.0f, 3, 9.0f, 6.2f);
    }
}

static void draw_lane_bar_overlay(lv_layer_t* layer, const lv_area_t& area, const MapPreset& P) {
    if (!lane_bar_active()) return;
    int cnt = s_lane_cnt;
    if (cnt > 6) cnt = 6;
    int cw = 40;
    int pw = cnt * cw + 16;
    int32_t ax = (int32_t)((float)area.x1 + ((float)lv_area_get_width(&area) - (float)pw) * 0.5f);
    int32_t ay = (int32_t)((float)area.y1 + (float)lv_area_get_height(&area) - 136.0f); // y=344..390，位于 ETA 条正上方
    map_fill_rect(layer, ax, ay, pw, 46, 22, MC_GRAF, LV_OPA_COVER);
    map_fill_rect(layer, ax + 1, ay + 1, pw - 2, 44, 21, 0x0B1018u, LV_OPA_COVER);
    for (int i = 0; i < cnt; i++) {
        uint8_t c = s_lane_code[i];
        bool rec = (c & 0x80) != 0;
        int ic = (int)(c & 0x3F);
        float cx = (float)ax + 8.0f + (float)i * (float)cw + (float)cw * 0.5f;
        float cy = (float)ay + 23.0f;
        if (rec) {
            map_fill_rect(layer, (int32_t)(cx - 17.0f), ay + 4, 34, 38, 11, P.route, LV_OPA_COVER);
            draw_lane_glyph(layer, ic, 0xFFFFFFu, cx, cy);
        } else {
            draw_lane_glyph(layer, ic, 0x7E90A8u, cx, cy);
        }
    }
}

static bool clip_line_box(float& x0, float& y0, float& x1, float& y1, float xmin, float ymin, float xmax, float ymax) {
    float dx = x1 - x0, dy = y1 - y0;
    float t0 = 0.0f, t1 = 1.0f;
    float p[4] = {-dx, dx, -dy, dy};
    float q[4] = {x0 - xmin, xmax - x0, y0 - ymin, ymax - y0};
    for (int i = 0; i < 4; i++) {
        if (fabsf(p[i]) < 1e-6f) { if (q[i] < 0.0f) return false; }
        else {
            float r = q[i] / p[i];
            if (p[i] < 0.0f) { if (r > t1) return false; if (r > t0) t0 = r; }
            else { if (r < t0) return false; if (r < t1) t1 = r; }
        }
    }
    x1 = x0 + t1 * dx; y1 = y0 + t1 * dy;
    x0 = x0 + t0 * dx; y0 = y0 + t0 * dy;
    return true;
}

static float g_map_hdg_render = 0.0f;
static float s_hdg_smooth_v = 0.0f;
static uint32_t s_hdg_smooth_ms = 0;

// 镜头朝向平滑：短时间连续更新时做最短角插值，刚打开页或跳变超 120° 立即对齐
static float map_smooth_hdg_step(float target) {
    uint32_t now = (uint32_t)now_ms();
    float diff = target - s_hdg_smooth_v;
    while (diff > 180.0f) diff -= 360.0f;
    while (diff < -180.0f) diff += 360.0f;
    if (s_hdg_smooth_ms == 0 || now - s_hdg_smooth_ms > 450u || fabsf(diff) > 120.0f) {
        s_hdg_smooth_v = target;
    } else {
        s_hdg_smooth_v += diff * 0.34f;
        if (fabsf(diff) < 0.12f) s_hdg_smooth_v = target;
        while (s_hdg_smooth_v >= 360.0f) s_hdg_smooth_v -= 360.0f;
        while (s_hdg_smooth_v < 0.0f) s_hdg_smooth_v += 360.0f;
    }
    s_hdg_smooth_ms = now;
    return s_hdg_smooth_v;
}

// 弯道识别缓存（借鉴 New-MotoNav RouteRenderer routeCurv：前后 20m 方向差 >=44° 视为急弯）
static uint8_t s_curv_flag[MAP_MAX_ROUTE];
static uint32_t s_curv_rev = 0xFFFFFFFFu;

static void refresh_curve_flags(const MapScene* m) {
    if (!m || m->rev == s_curv_rev) return;
    s_curv_rev = m->rev;
    int n = m->route_n;
    if (n > MAP_MAX_ROUTE) n = MAP_MAX_ROUTE;
    for (int i = 0; i < MAP_MAX_ROUTE; i++) s_curv_flag[i] = 0;
    for (int i = 1; i < n - 1; i++) {
        int j0 = i, j1 = i;
        float acc = 0.0f;
        while (j0 > 0 && acc < 20.0f) {
            acc += hypotf((float)(m->rx[j0] - m->rx[j0 - 1]), (float)(m->ry[j0] - m->ry[j0 - 1]));
            j0--;
        }
        acc = 0.0f;
        while (j1 < n - 1 && acc < 20.0f) {
            acc += hypotf((float)(m->rx[j1 + 1] - m->rx[j1]), (float)(m->ry[j1 + 1] - m->ry[j1]));
            j1++;
        }
        if (i <= j0 || i >= j1) continue;
        float a0 = atan2f((float)(m->ry[i] - m->ry[j0]), (float)(m->rx[i] - m->rx[j0]));
        float a1 = atan2f((float)(m->ry[j1] - m->ry[i]), (float)(m->rx[j1] - m->rx[i]));
        float d = fabsf(a1 - a0);
        while (d > 6.2831853f) d -= 6.2831853f;
        if (d > 3.14159265f) d = 6.2831853f - d;
        if (d * 57.29578f >= 44.0f) s_curv_flag[i] = 1;
    }
}

// 多边形星形/菱形填充（星形相对圆心为星凸集，圆心扇形三角化精确且极快）
static void draw_star_fan(lv_layer_t* layer, float cx, float cy, float scale, uint32_t col, lv_opa_t opa, bool gta, float rot_rad) {
    static const float cross16[16][2] = {
        {0,-14},{3,-10},{4,-4},{10,-3},{14,0},{10,3},{4,4},{3,10},
        {0,14},{-3,10},{-4,4},{-10,3},{-14,0},{-10,-3},{-4,-4},{-3,-10}
    };
    float xs[16], ys[16];
    int n = gta ? 16 : 4;
    if (gta) {
        for (int i = 0; i < 16; i++) { xs[i] = cross16[i][0]; ys[i] = cross16[i][1]; }
    } else {
        xs[0] = 0; ys[0] = -14; xs[1] = 10.5f; ys[1] = 0; xs[2] = 0; ys[2] = 14; xs[3] = -10.5f; ys[3] = 0;
    }
    float cr = cosf(rot_rad), sr = sinf(rot_rad);
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        float x0 = xs[i] * scale * 0.0714286f, y0 = ys[i] * scale * 0.0714286f;
        float x1 = xs[j] * scale * 0.0714286f, y1 = ys[j] * scale * 0.0714286f;
        map_tri(layer, col, opa, cx, cy, cx + x0 * cr - y0 * sr, cy + x0 * sr + y0 * cr,
                cx + x1 * cr - y1 * sr, cy + x1 * sr + y1 * cr);
    }
}

static void draw_dest_symbol_2d(lv_layer_t* layer, float cx, float cy, float r, const MapPreset& P) {
    bool gta = (P.style == 1 || P.style == 2);
    map_disc(layer, P.blip, LV_OPA_20, cx, cy, r * 3.4f);
    draw_star_fan(layer, cx, cy, r * 1.45f, 0x090D14u, LV_OPA_COVER, gta, 0.0f);
    draw_star_fan(layer, cx, cy, r * 1.06f, P.route, LV_OPA_COVER, gta, 0.0f);
    if (!gta) map_disc(layer, 0xFFFFFFu, LV_OPA_COVER, cx, cy, r * 0.36f);
    else map_disc(layer, 0xFFFFFFu, LV_OPA_COVER, cx, cy, r * 0.30f);
}

// 2D 流光能量点：沿路线每 14m 一颗并随时间前向流动，借鉴 New-MotoNav GameRouteDots
static void draw_flow_dots_2d(lv_layer_t* layer, const MapScene* m, int cut,
                              int32_t ax, int32_t ay, float lw, float lh,
                              float ox, float oy, float ch, float sh, float ppm, const MapPreset& P) {
    if (!m || m->route_n - cut < 2) return;
    float dotD = fmodf((float)((uint32_t)now_ms() % 100000u) * 0.0075f, 14.0f) + 6.0f;
    float segAcc = 0.0f;
    int drawn = 0;
    float zk = ppm / 0.65f;
    if (zk < 0.75f) zk = 0.75f;
    if (zk > 1.35f) zk = 1.35f;
    for (int i = cut; i < m->route_n - 1 && drawn < 40; i++) {
        float x0 = (float)m->rx[i], y0 = (float)m->ry[i];
        float x1 = (float)m->rx[i + 1], y1 = (float)m->ry[i + 1];
        float L = hypotf(x1 - x0, y1 - y0);
        if (L < 0.05f) continue;
        while (dotD <= segAcc + L && drawn < 40) {
            float t = (dotD - segAcc) / L;
            float px = x0 + (x1 - x0) * t, py = y0 + (y1 - y0) * t;
            dotD += 14.0f;
            float sx = (float)ax + ox + (px * ch - py * sh) * ppm;
            float sy = (float)ay + oy - (px * sh + py * ch) * ppm;
            if (sx < (float)ax + 8.0f || sx > (float)ax + lw - 8.0f || sy < (float)ay + 122.0f || sy > (float)ay + lh - 30.0f) continue;
            map_disc(layer, P.blip, LV_OPA_20, sx, sy, 15.0f * zk);
            map_disc(layer, 0xFFFFFFu, LV_OPA_90, sx, sy, 5.2f * zk);
            drawn++;
        }
        segAcc += L;
        if (dotD > segAcc + 900.0f) break;
    }
}

// 3D 透视流光能量点：贴地按透视比例缩放
static void draw_flow_dots_3d(lv_layer_t* layer, const MapScene* m, int cut, const Cam3DPersp& cam, const MapPreset& P) {
    if (!m || m->route_n - cut < 2) return;
    float dotD = fmodf((float)((uint32_t)now_ms() % 100000u) * 0.0075f, 14.0f) + 6.0f;
    float segAcc = 0.0f;
    int drawn = 0;
    float top_lim = (float)cam.ay + MAP_3D_TOP_Y + 6.0f;
    for (int i = cut; i < m->route_n - 1 && drawn < 38; i++) {
        float x0 = (float)m->rx[i], y0 = (float)m->ry[i];
        float x1 = (float)m->rx[i + 1], y1 = (float)m->ry[i + 1];
        float L = hypotf(x1 - x0, y1 - y0);
        if (L < 0.05f) continue;
        while (dotD <= segAcc + L && drawn < 38) {
            float t = (dotD - segAcc) / L;
            float px = x0 + (x1 - x0) * t, py = y0 + (y1 - y0) * t;
            dotD += 14.0f;
            float crx, cry, sx, sy, ps;
            cam.toCam(px, py, crx, cry);
            if (!cam.projectRxRy(crx, cry, 0.6f, sx, sy, ps) || sy < top_lim || sy > (float)cam.ay + cam.lh - 10.0f ||
                sx < (float)cam.ax + 8.0f || sx > (float)cam.ax + cam.lw - 8.0f) continue;
            float r = 2.3f * ps;
            if (r < 1.6f) r = 1.6f;
            if (r > 4.6f) r = 4.6f;
            map_disc(layer, P.blip, LV_OPA_20, sx, sy, r * 4.4f);
            map_disc(layer, 0xFFFFFFu, LV_OPA_90, sx, sy, r * 2.0f);
            drawn++;
        }
        segAcc += L;
        if (dotD > segAcc + 950.0f) break;
    }
}

static void draw_dest_beacon_2d(lv_layer_t* layer, float ex, float ey, const MapPreset& P, float ppm) {
    float zk = ppm / 0.65f;
    if (zk < 0.8f) zk = 0.8f;
    if (zk > 1.3f) zk = 1.3f;
    map_ring(layer, ex, ey, 20.0f * zk, 2, P.blip, LV_OPA_50);
    draw_dest_symbol_2d(layer, ex, ey, 13.0f * zk, P);
}

// 3D 悬浮目的地信标：地面脉冲光环 + 白色立杆 + 悬浮星标（GTA 16 角星 / 菱形罗盘星）
static void draw_dest_beacon_3d(lv_layer_t* layer, const Cam3DPersp& cam, float east, float north, const MapPreset& P, float top_lim) {
    float crx, cry, gx, gy, gs, tx, ty, ts;
    cam.toCam(east, north, crx, cry);
    if (!cam.projectRxRy(crx, cry, 0.0f, gx, gy, gs) || gy < top_lim) return;
    float r_ground = 11.0f;
    for (int k = 0; k < 12; k++) {
        float a0 = k * 0.5235988f, a1 = (k + 1) * 0.5235988f;
        float ax0, ay0, s0, ax1, ay1, s1;
        cam.toCam(east + cosf(a0) * r_ground, north + sinf(a0) * r_ground, crx, cry);
        if (!cam.projectRxRy(crx, cry, 0.0f, ax0, ay0, s0)) continue;
        cam.toCam(east + cosf(a1) * r_ground, north + sinf(a1) * r_ground, crx, cry);
        if (!cam.projectRxRy(crx, cry, 0.0f, ax1, ay1, s1)) continue;
        map_line_seg(layer, P.blip, LV_OPA_60, 2, ax0, ay0, ax1, ay1);
    }
    cam.toCam(east, north, crx, cry);
    if (!cam.projectRxRy(crx, cry, 26.0f, tx, ty, ts)) return;
    if (ty < top_lim - 12.0f) return;
    map_line_seg(layer, 0x10161Eu, LV_OPA_80, 5, gx, gy, tx, ty);
    map_line_seg(layer, 0xFFFFFFu, LV_OPA_COVER, 3, gx, gy, tx, ty);
    float r = 15.0f * ts;
    if (r < 11.0f) r = 11.0f;
    if (r > 24.0f) r = 24.0f;
    draw_dest_symbol_2d(layer, tx, ty, r, P);
}

// v41.55 收藏点图钉（2D）：琥珀色发光图钉，名字编辑与导航反推仍在手机 APP 完成
static void draw_fav_markers_2d(lv_layer_t* layer, float bx, float by, float ch, float sh,
                                float ppm, float ax, float ay, float lw, float lh) {
    if (!g_map || g_map->fav_cnt == 0) return;
    for (int i = 0; i < g_map->fav_cnt; i++) {
        const MapFav& f = g_map->favs[i];
        float sx = bx + ((float)f.x * ch - (float)f.y * sh) * ppm;
        float sy = by - ((float)f.x * sh + (float)f.y * ch) * ppm;
        if (sx < ax + 6 || sx > ax + lw - 6 || sy < ay + 6 || sy > ay + lh - 6) continue;
        map_ring(layer, sx, sy, 13.0f, 2, MC_AMBER, LV_OPA_60);
        map_disc(layer, 0x0B1018u, LV_OPA_COVER, sx, sy, 9.0f);
        map_disc(layer, MC_AMBER, LV_OPA_COVER, sx, sy, 6.0f);
        map_disc(layer, 0xFFFFFFu, LV_OPA_COVER, sx, sy, 2.5f);
    }
}

// v41.55 收藏点图钉（3D）：地面光环 + 琥珀色立杆 + 悬浮标记
static void draw_fav_markers_3d(lv_layer_t* layer, const Cam3DPersp& cam, float top_lim) {
    if (!g_map || g_map->fav_cnt == 0) return;
    for (int i = 0; i < g_map->fav_cnt; i++) {
        const MapFav& f = g_map->favs[i];
        float crx, cry, gx, gy, gs, tx, ty, ts;
        cam.toCam((float)f.x, (float)f.y, crx, cry);
        if (!cam.projectRxRy(crx, cry, 0.0f, gx, gy, gs) || gy < top_lim) continue;
        cam.toCam((float)f.x, (float)f.y, crx, cry);
        if (!cam.projectRxRy(crx, cry, 20.0f, tx, ty, ts)) continue;
        if (ty < top_lim - 8.0f) continue;
        map_ring(layer, gx, gy, 8.0f * gs, 2, MC_AMBER, LV_OPA_60);
        map_line_seg(layer, 0x0B1018u, LV_OPA_80, 4, gx, gy, tx, ty);
        map_line_seg(layer, MC_AMBER, LV_OPA_COVER, 2, gx, gy, tx, ty);
        float r = 8.0f * ts;
        if (r < 7.0f) r = 7.0f;
        if (r > 16.0f) r = 16.0f;
        map_disc(layer, 0x0B1018u, LV_OPA_COVER, tx, ty, r + 1.5f);
        map_disc(layer, MC_AMBER, LV_OPA_COVER, tx, ty, r);
        map_disc(layer, 0xFFFFFFu, LV_OPA_COVER, tx, ty, r * 0.38f);
    }
}

// 雷达扫掠扇面（借鉴 DragonRadar / RadarEffects：4 秒一圈旋转波束 + 同心距离环）
static void draw_radar_sweep_2d(lv_layer_t* layer, const lv_area_t& area, const MapPreset& P, float cx, float cy) {
    float ang = fmodf((float)((uint32_t)now_ms() % 4000u) * 0.09f, 360.0f);
    static const lv_opa_t opas[3] = {LV_OPA_30, LV_OPA_20, LV_OPA_10};
    for (int k = 0; k < 15; k++) {
        float a0 = (ang - (k + 1) * 2.6f) * 0.0174532925f;
        float a1 = (ang - k * 2.6f) * 0.0174532925f;
        float r = 215.0f;
        map_tri(layer, P.route, opas[k % 3], cx, cy,
                cx + sinf(a0) * r, cy - cosf(a0) * r,
                cx + sinf(a1) * r, cy - cosf(a1) * r);
    }
    float ar = ang * 0.0174532925f;
    map_line_seg(layer, P.blip, LV_OPA_90, 2, cx, cy, cx + sinf(ar) * 205.0f, cy - cosf(ar) * 205.0f);
    map_ring(layer, cx, cy, 220.0f, 2, P.road, LV_OPA_80);
}

static void draw_map_3d_scene(lv_layer_t* layer, const lv_area_t& area, const MapPreset& P, float mpp) {
    Cam3DPersp cam;
    cam.setup(mpp, g_zoom, g_map_hdg_render, g_north_up, g_map_3d_pitch, g_pan_x, g_pan_y,
              area.x1, area.y1, (float)lv_area_get_width(&area), (float)lv_area_get_height(&area));
    float lw = cam.lw, lh = cam.lh;
    int32_t ax = area.x1, ay = area.y1;

    // 1) 地面主题底色 + 透视网格线
    map_fill_rect(layer, ax, ay, (int32_t)lw, (int32_t)lh, 0, P.block, LV_OPA_COVER);
    uint32_t gcol = P.dark ? map_dim_hex(P.road, 116) : map_mix_hex(P.road, P.block, 150);
    float ry_min = cam.nearZ / cam.cosP - cam.camBack + 1.0f;
    float gxmin = (float)ax - 2.0f, gxmax = (float)ax + lw + 2.0f;
    float gymin = (float)ay + MAP_3D_TOP_Y + 4.0f, gymax = (float)ay + lh + 2.0f;
    float grid_step = 50.0f;
    while (grid_step * g_zoom / mpp < 28.0f && grid_step < 200.0f) grid_step *= 2.0f;
    for (int k = -14; k <= 14; k++) {
        float rx = (float)k * grid_step;
        float e0, n0, e1, n1;
        cam.fromCam(rx, ry_min + 1.0f, e0, n0);
        cam.fromCam(rx, 760.0f, e1, n1);
        float x0, y0, s0, x1, y1, s1;
        if (cam.seg(e0, n0, e1, n1, x0, y0, s0, x1, y1, s1) &&
            clip_line_box(x0, y0, x1, y1, gxmin, gymin, gxmax, gymax)) {
            map_line_seg(layer, gcol, LV_OPA_COVER, 1, x0, y0, x1, y1);
        }
    }
    for (int k = 0; k < 22; k++) {
        float ry = (float)k * grid_step;
        if (ry < ry_min) continue;
        float e0, n0, e1, n1;
        cam.fromCam(-560.0f, ry, e0, n0);
        cam.fromCam(560.0f, ry, e1, n1);
        float x0, y0, s0, x1, y1, s1;
        if (cam.seg(e0, n0, e1, n1, x0, y0, s0, x1, y1, s1) &&
            clip_line_box(x0, y0, x1, y1, gxmin, gymin, gxmax, gymax)) {
            map_line_seg(layer, gcol, LV_OPA_COVER, 1, x0, y0, x1, y1);
        }
    }

    // 2) 地面真实地块：街区(4) -> 绿地(2) -> 水系(1)（建筑改走 3D 立体拉伸）
    if (g_map->area_cnt > 0) {
        static const int kGroundOrder[3] = {4, 2, 1};
        for (int pass = 0; pass < 3; pass++) {
            for (int i = 0; i < g_map->area_cnt && i < MAP_MAX_AREAS; i++) {
                const MapArea& a = g_map->areas[i];
                if ((int)a.kind != kGroundOrder[pass]) continue;
                int abit = (a.kind == 1) ? 2 : (a.kind == 2) ? 4 : 8;
                if (!(g_cfg_area_mask & abit)) continue;
                lv_opa_t opa = (a.kind == 4) ? LV_OPA_90 : LV_OPA_COVER;
                draw_ground_poly_3d(layer, a.dx, a.dy, (int)a.n, cam, area_fill_color(a.kind, P), opa, ry_min);
            }
        }
    }

    // 3) 3D 透视道路（路肩外圈 + 分级路芯，近宽远窄）
    static const float kRoadW[5] = {5.0f, 6.0f, 8.0f, 10.5f, 13.5f};
    uint32_t casing = P.dark ? map_dim_hex(P.block, 72) : map_dim_hex(P.block, 92);
    for (int pass_cls = 1; pass_cls <= 4; pass_cls++) {
        for (int i = 0; i < g_map->road_cnt && i < MAP_MAX_ROADS; i++) {
            const RoadLine& r = g_map->roads[i];
            int c = r.cls; if (c < 1) c = 1; if (c > 4) c = 4;
            if (c != pass_cls || r.n < 2) continue;
            for (int j = 0; j < r.n - 1; j++) {
                draw_seg_ribbon_3d(layer, cam, (float)r.dx[j], (float)r.dy[j], (float)r.dx[j + 1], (float)r.dy[j + 1],
                                   kRoadW[c], 1.0f, 2.0f, 44.0f, casing, LV_OPA_COVER, MAP_3D_TOP_Y, 22.0f);
            }
        }
    }
    for (int pass_cls = 1; pass_cls <= 4; pass_cls++) {
        uint32_t col = P.road;
        if (pass_cls == 1) col = P.dark ? map_dim_hex(P.road, 212) : map_mix_hex(P.road, P.major, 28);
        else if (pass_cls == 2) col = P.dark ? map_dim_hex(P.road, 224) : map_mix_hex(P.road, P.major, 16);
        else if (pass_cls == 4) col = map_mix_hex(P.major, P.road, 70);
        for (int i = 0; i < g_map->road_cnt && i < MAP_MAX_ROADS; i++) {
            const RoadLine& r = g_map->roads[i];
            int c = r.cls; if (c < 1) c = 1; if (c > 4) c = 4;
            if (c != pass_cls || r.n < 2) continue;
            for (int j = 0; j < r.n - 1; j++) {
                draw_seg_ribbon_3d(layer, cam, (float)r.dx[j], (float)r.dy[j], (float)r.dx[j + 1], (float)r.dy[j + 1],
                                   kRoadW[c], 0.82f, 1.2f, 36.0f, col, LV_OPA_COVER, MAP_3D_TOP_Y, 22.0f);
            }
        }
    }

    // 4) 3D 立体建筑：远 -> 近画家排序，剔除自车走廊/车后，屋顶 + 背向剔除的两个立面
    if (g_map->area_cnt > 0 && (g_cfg_area_mask & 1)) {
        static float b_d[MAP_MAX_AREAS], b_h[MAP_MAX_AREAS];
        static int b_i[MAP_MAX_AREAS];
        static float c_rx[MAP_MAX_APOLY], c_ry[MAP_MAX_APOLY];
        static float bx0[MAP_MAX_APOLY], by0[MAP_MAX_APOLY], tx0[MAP_MAX_APOLY], ty0[MAP_MAX_APOLY];
        static float qx[4], qy[4], shx[MAP_MAX_APOLY], shy[MAP_MAX_APOLY];
        int bn = 0;
        for (int i = 0; i < g_map->area_cnt && i < MAP_MAX_AREAS; i++) {
            const MapArea& a = g_map->areas[i];
            if (a.kind != 3 || a.n < 3 || a.n > MAP_MAX_APOLY) continue;
            float cx = 0.0f, cy = 0.0f, area2 = 0.0f;
            for (int k = 0; k < a.n; k++) {
                cam.toCam((float)a.dx[k], (float)a.dy[k], c_rx[k], c_ry[k]);
                cx += c_rx[k]; cy += c_ry[k];
                int j = (k + 1) % a.n;
                area2 += (float)a.dx[k] * (float)a.dy[j] - (float)a.dx[j] * (float)a.dy[k];
            }
            cx /= (float)a.n; cy /= (float)a.n;
            float br = 0.0f;
            for (int k = 0; k < a.n; k++) {
                float d = hypotf(c_rx[k] - cx, c_ry[k] - cy);
                if (d > br) br = d;
            }
            if (br < 1.0f) continue;
            if (fabsf(cx) < br + 8.0f && cy < br + 16.0f) continue; // 自车走廊避让
            float zc_c = cam.zcOfRy(cy);
            if (zc_c < cam.nearZ * 1.35f) continue;
            float h = 22.0f + sqrtf(fabsf(area2) * 0.5f) * 0.85f;
            if (h < 26.0f) h = 26.0f;
            if (h > 95.0f) h = 95.0f;
            int pos = bn++;
            while (pos > 0 && b_d[pos - 1] < zc_c) {
                b_d[pos] = b_d[pos - 1]; b_i[pos] = b_i[pos - 1]; b_h[pos] = b_h[pos - 1];
                pos--;
            }
            b_d[pos] = zc_c; b_i[pos] = i; b_h[pos] = h;
        }
        uint32_t col_roof = P.dark ? map_mix_hex(P.block, P.major, 145) : map_mix_hex(P.block, P.major, 95);
        uint32_t col_b = P.dark ? map_dim_hex(col_roof, 238) : map_mix_hex(col_roof, 0xFFFFFFu, 110);
        uint32_t col_d = P.dark ? map_dim_hex(col_roof, 168) : map_mix_hex(col_roof, P.major, 85);
        uint32_t col_edge = P.dark ? map_dim_hex(col_roof, 125) : map_mix_hex(col_roof, P.major, 55);

        for (int bi = 0; bi < bn; bi++) {
            const MapArea& a = g_map->areas[b_i[bi]];
            int n = (int)a.n;
            float h = b_h[bi];
            for (int k = 0; k < n; k++) cam.toCam((float)a.dx[k], (float)a.dy[k], c_rx[k], c_ry[k]);
            bool ok = true;
            for (int k = 0; k < n; k++) {
                float s_tmp;
                if (!cam.projectRxRy(c_rx[k], c_ry[k], 0.0f, bx0[k], by0[k], s_tmp)) { ok = false; break; }
                if (!cam.projectRxRy(c_rx[k], c_ry[k], h, tx0[k], ty0[k], s_tmp)) { ok = false; break; }
            }
            if (!ok) continue;
            // 地面接触柔和阴影（半透明黑）
            for (int k = 0; k < n; k++) { shx[k] = bx0[k] + 3.0f; shy[k] = by0[k] + 2.0f; }
            fill_screen_poly(layer, shx, shy, n, 0x000000u, P.dark ? LV_OPA_50 : LV_OPA_30);

            float a2 = 0.0f;
            for (int k = 0; k < n; k++) {
                int j = (k + 1) % n;
                a2 += c_rx[k] * c_ry[j] - c_rx[j] * c_ry[k];
            }
            float sgn = a2 > 0.0f ? 1.0f : -1.0f;
            for (int k = 0; k < n; k++) {
                int j = (k + 1) % n;
                float ex = c_rx[j] - c_rx[k], ey = c_ry[j] - c_ry[k];
                float onx = ey * sgn, ony = -ex * sgn; // 外法线（CCW 多边形边方向右侧）
                float mx = (c_rx[k] + c_rx[j]) * 0.5f, my = (c_ry[k] + c_ry[j]) * 0.5f;
                float dot = onx * (0.0f - mx) + ony * (-cam.camBack - my);
                if (dot <= 0.0f) continue;
                float ldir = onx * 0.6f + ony * 0.4f;
                uint32_t fc = (ldir >= 0.0f) ? col_b : col_d;
                qx[0] = bx0[k]; qy[0] = by0[k];
                qx[1] = bx0[j]; qy[1] = by0[j];
                qx[2] = tx0[j]; qy[2] = ty0[j];
                qx[3] = tx0[k]; qy[3] = ty0[k];
                map_tri(layer, fc, LV_OPA_COVER, qx[0], qy[0], qx[1], qy[1], qx[2], qy[2]);
                map_tri(layer, fc, LV_OPA_COVER, qx[0], qy[0], qx[2], qy[2], qx[3], qy[3]);
            }
            fill_screen_poly(layer, tx0, ty0, n, col_roof, LV_OPA_COVER);
            for (int k = 0; k < n; k++) {
                int j = (k + 1) % n;
                map_line_seg(layer, col_edge, LV_OPA_COVER, 1, tx0[k], ty0[k], tx0[j], ty0[j]);
            }
        }
    }

    // 5) 地平线大气透视渐隐带（从 MAP_3D_TOP_Y 向下渐淡，远端融入毛玻璃背景而无硬切边）
    {
        static const lv_opa_t kHazeOpa[8] = {LV_OPA_80, LV_OPA_70, LV_OPA_60, LV_OPA_50, LV_OPA_40, LV_OPA_30, LV_OPA_20, LV_OPA_10};
        for (int k = 0; k < 8; k++) {
            map_fill_rect(layer, ax, (int32_t)(ay + (int32_t)MAP_3D_TOP_Y + k * 10), (int32_t)lw, 12, 0, P.block, kHazeOpa[k]);
        }
    }

    // 6) 3D 导航路线色带（近宽远窄 + 外晕/主线/亮芯；无路线时仅在非手机导航下画 3D 展示路线）
    if (g_map->route_n >= 2) {
        // APP 下发的 routeXY 已是「投影点起步的前方局部窗口」（AmapNav.java:765），禁止按全程 progress 二次裁剪
        int cut = g_nav.phone_data ? 0 : (int)((int64_t)g_map->route_n * (int)g_nav.progress / 100);
        if (cut < 0) cut = 0;
        if (cut > g_map->route_n - 2) cut = g_map->route_n - 2;
        if (cut >= 1 && g_cfg_trail_mode == 0) {
            draw_route_3d_ribbon(layer, cam, g_map->rx, g_map->ry, cut + 1, P, true);
        }
        draw_route_3d_ribbon(layer, cam, g_map->rx + cut, g_map->ry + cut, g_map->route_n - cut, P, false);
        // 弯道预警赛车线（借鉴 routeCurv 急弯高亮）
        for (int j = cut; j < g_map->route_n - 1; j++) {
            if (!s_curv_flag[j]) continue;
            float x0 = (float)g_map->rx[j], y0 = (float)g_map->ry[j];
            float x1 = (float)g_map->rx[j + 1], y1 = (float)g_map->ry[j + 1];
            float L = hypotf(x1 - x0, y1 - y0);
            if (L < 0.5f) continue;
            int nch = (int)(L / 11.0f + 0.999f);
            if (nch > 10) nch = 10;
            for (int k = 0; k < nch; k++) {
                float t0 = (float)k / nch, t1 = (float)(k + 1) / nch;
                float ax0, ay0, as0, ax1, ay1, as1;
                if (!cam.seg(x0 + (x1 - x0) * t0, y0 + (y1 - y0) * t0, x0 + (x1 - x0) * t1, y0 + (y1 - y0) * t1,
                             ax0, ay0, as0, ax1, ay1, as1)) continue;
                if (ay0 < (float)ay + MAP_3D_TOP_Y && ay1 < (float)ay + MAP_3D_TOP_Y) continue;
                float ww = 3.2f * ((as0 + as1) * 0.5f);
                if (ww < 2.0f) ww = 2.0f;
                if (ww > 8.0f) ww = 8.0f;
                map_line_seg(layer, 0xFFB020u, LV_OPA_90, (int)(ww + 0.5f), ax0, ay0, ax1, ay1);
            }
        }
        draw_flow_dots_3d(layer, g_map, cut, cam, P);
        float sx, sy, ps;
        draw_dest_beacon_3d(layer, cam, (float)g_map->rx[g_map->route_n - 1], (float)g_map->ry[g_map->route_n - 1], P,
                            (float)ay + MAP_3D_TOP_Y + 8.0f);
        draw_fav_markers_3d(layer, cam, (float)ay + MAP_3D_TOP_Y + 8.0f);
        if (g_nav.phone_data && g_nav.dist > 8) {
            float me = 0.0f, mn = 0.0f;
            if (route_point_at_dist(g_map, cut, (float)g_nav.dist, me, mn)) {
                float tex, tey;
                cam.toCam(me, mn, tex, tey);
                if (cam.projectRxRy(tex, tey, 0.0f, sx, sy, ps) && sy > (float)ay + MAP_3D_TOP_Y + 8.0f) {
                    float dd = 20.0f * ps;
                    if (dd < 9.0f) dd = 9.0f;
                    if (dd > 26.0f) dd = 26.0f;
                    map_disc(layer, 0xFFFFFFu, LV_OPA_COVER, sx, sy, dd);
                    map_disc(layer, P.route, LV_OPA_COVER, sx, sy, dd * 0.62f);
                }
            }
        }
    } else if (!g_nav.phone_data) {
        static const int16_t drx[3] = {0, 0, 95};
        static const int16_t dry[3] = {-30, 112, 112};
        draw_route_3d_ribbon(layer, cam, drx, dry, 3, P, false);
        float sx, sy, ps;
        if (cam.projectRxRy(0.0f, 112.0f, 0.0f, sx, sy, ps)) {
            map_disc(layer, P.route2, LV_OPA_COVER, sx, sy, 20);
            map_disc(layer, P.route, LV_OPA_COVER, sx, sy, 11);
            map_disc(layer, 0xFFFFFFu, LV_OPA_COVER, sx, sy, 4);
        }
        if (cam.projectRxRy(95.0f, 112.0f, 0.0f, sx, sy, ps) && sy > (float)ay + MAP_3D_TOP_Y + 8.0f) {
            map_disc(layer, 0x0B1018u, LV_OPA_COVER, sx, sy, 22);
            map_disc(layer, P.blip, LV_OPA_COVER, sx, sy, 14);
            map_disc(layer, 0xFFFFFFu, LV_OPA_COVER, sx, sy, 5);
        }
    }

    // 7) 自车定位：带前向光束与白描边的导航蓝箭头（位于 3D 透视锚点）
    draw_nav_car_blip(layer, (float)ax + cam.cxS, (float)ay + cam.py3d, g_map_hdg_render * 0.0174532925f, g_north_up, P);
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

    if (g_map_preset_idx < 0 || g_map_preset_idx >= MAP_PRESET_N) g_map_preset_idx = 0;
    const MapPreset& P = kMapPresets[g_map_preset_idx];
    uint32_t r_b = (P.block >> 16) & 0xFF, g_b = (P.block >> 8) & 0xFF, b_b = P.block & 0xFF;
    uint32_t lum = r_b * 3u + g_b * 6u + b_b;
    int ratio = (lum > 1500u) ? 150 : 212;   // 亮底适度压暗突出毛玻璃白字，深底保留通透感

    float mpp = g_map->mpp;
    if (mpp < 0.3f || mpp > 50.0f) mpp = 2.2f;
    refresh_curve_flags(g_map);
    g_map_hdg_render = map_smooth_hdg_step(g_map->hdg);
    float rad = g_map_hdg_render * 0.0174532925f;
    float ch = g_north_up ? 1.0f : cosf(rad);
    float sh = g_north_up ? 0.0f : sinf(rad);
    float ppm = (1.0f / mpp) * g_zoom;
    if (ppm <= 0.001f) ppm = 0.45f;
    g_cur_ppm = ppm;
    g_hdg_for_compass = g_map->hdg;

    float lw = (float)lv_area_get_width(&area);
    float lh = (float)lv_area_get_height(&area);
    float ox = lw * 0.5f + g_pan_x;
    float oy = lh * 0.58f + g_pan_y;  // 自车位于中下方（约 y=278），上方留给转向/速度/海拔/温度毛玻璃浮层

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
        const float sx0 = 24.0f, sx1 = lw - 24.0f;
        const float sy0 = 196.0f, sy1 = lh - 122.0f;  // 全览也收在中央地图窗口内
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

    int32_t ax = area.x1, ay = area.y1;
    float bx = (float)ax + ox, by = (float)ay + oy;

    if (g_map_3d && !g_overview && P.style != 8) {
        draw_map_3d_scene(layer, area, P, mpp);
        draw_perimeter_ring(layer, area, P, (int)g_nav.progress);
        draw_lane_bar_overlay(layer, area, P);
        xSemaphoreGive(g_map_mux);
        return;
    }

    // 0) 全屏主题地图画布底纹
    draw_themed_backdrop(layer, area, P, ox, oy, ratio, g_map->area_cnt > 0);
    if (P.style == 8) draw_radar_sweep_2d(layer, area, P, bx, by);
    // 0.5) 真实多边形地块：街区(4) -> 绿地(2) -> 水系(1) -> 建筑(3) 叠加在底图之上、道路之下
    if (g_map->area_cnt > 0) {
        static const int kOrder[4] = {4, 2, 1, 3};
        for (int pass = 0; pass < 4; pass++) {
            for (int i = 0; i < g_map->area_cnt && i < MAP_MAX_AREAS; i++) {
                const MapArea& a = g_map->areas[i];
                if ((int)a.kind != kOrder[pass]) continue;
                int abit = (a.kind == 3) ? 1 : (a.kind == 1) ? 2 : (a.kind == 2) ? 4 : 8;
                if (!(g_cfg_area_mask & abit)) continue;
                draw_filled_area(layer, a, P, ox, oy, ch, sh, ppm, ax, ay);
            }
        }
    }

    // 统一缩放联动系数（标准比例尺 ppm=0.75 时为 1.0，道路与路线同步增减）
    float zrw = ppm / 0.75f;
    if (zrw < 0.55f) zrw = 0.55f;
    if (zrw > 1.80f) zrw = 1.80f;
    // 1) 真实道路（路肩外圈 + 主题色路芯分级）
    if (g_map->road_cnt > 0) {
        for (int pass_cls = 1; pass_cls <= 4; pass_cls++) {
            int32_t wsh_base = 7;
            if (pass_cls == 2) wsh_base = 8;
            else if (pass_cls == 3) wsh_base = 10;
            else if (pass_cls == 4) wsh_base = 12;
            int32_t wsh = (int32_t)(wsh_base * zrw + 0.5f);
            if (wsh < 3) wsh = 3;
            for (int i = 0; i < g_map->road_cnt && i < MAP_MAX_ROADS; i++) {
                const RoadLine& r = g_map->roads[i];
                if (r.n < 2) continue;
                int c = r.cls;
    if (c < 1) c = 1;
    if (c > 4) c = 4;
                if (c != pass_cls) continue;
                draw_poly_native(layer, r.dx, r.dy, r.n, ox, oy, ch, sh, ppm, ax, ay, lw, lh,
                                 lv_color_hex(map_dim_hex(P.block, 95)), wsh);
            }
        }
        for (int pass_cls = 1; pass_cls <= 4; pass_cls++) {
            lv_color_t col = lv_color_hex(map_dim_hex(P.road, ratio + 20));
            float wpx_base = 3.0f;
            if (pass_cls == 2)      { col = lv_color_hex(map_dim_hex(P.road, ratio + 30)); wpx_base = 4.0f; }
            else if (pass_cls == 3) { col = lv_color_hex(P.road); wpx_base = 5.0f; }
            else if (pass_cls == 4) { col = lv_color_hex(map_dim_hex(P.major, ratio + 36)); wpx_base = 6.0f; }
            int32_t wpx = (int32_t)(wpx_base * zrw + 0.5f);
            if (wpx < (pass_cls <= 2 ? 2 : 3)) wpx = (pass_cls <= 2 ? 2 : 3);
            for (int i = 0; i < g_map->road_cnt && i < MAP_MAX_ROADS; i++) {
                const RoadLine& r = g_map->roads[i];
                if (r.n < 2) continue;
                int c = r.cls;
    if (c < 1) c = 1;
    if (c > 4) c = 4;
                if (c != pass_cls) continue;
                draw_poly_native(layer, r.dx, r.dy, r.n, ox, oy, ch, sh, ppm, ax, ay, lw, lh, col, wpx);
            }
        }
    }

    // 2) 导航路线：宽度与主路一致并随缩放同步增减（参考 esp32_Navigation 缩放联动）
    if (g_map->route_n >= 2) {
        float zk2 = zrw;
        int rw = (int)(4.8f * zk2 + 0.5f);
        if (rw < 3) rw = 3;
        if (rw > 7) rw = 7;
        // BikeHud 借鉴：已走过的路线变灰，剩余路线保持主题高亮
        // APP 下发的 routeXY 已是「投影点起步的前方局部窗口」（AmapNav.java:765），禁止按全程 progress 二次裁剪
        int cut = g_nav.phone_data ? 0 : (int)((int64_t)g_map->route_n * (int)g_nav.progress / 100);
        if (cut < 0) cut = 0;
        if (cut > g_map->route_n - 2) cut = g_map->route_n - 2;
        if (cut >= 1 && g_cfg_trail_mode == 0) {
            draw_poly_native(layer, g_map->rx, g_map->ry, cut + 1, ox, oy, ch, sh, ppm,
                             ax, ay, lw, lh, lv_color_hex(0x202B3Bu), rw + 2);
            draw_poly_native(layer, g_map->rx, g_map->ry, cut + 1, ox, oy, ch, sh, ppm,
                             ax, ay, lw, lh, lv_color_hex(map_dim_hex(P.road, 135)), rw - 1);
        }
        draw_poly_native(layer, g_map->rx + cut, g_map->ry + cut, g_map->route_n - cut, ox, oy, ch, sh, ppm,
                         ax, ay, lw, lh, lv_color_hex(P.route2), rw + 2);
        draw_poly_native(layer, g_map->rx + cut, g_map->ry + cut, g_map->route_n - cut, ox, oy, ch, sh, ppm,
                         ax, ay, lw, lh, lv_color_hex(P.route), rw);
        // 细亮芯（极轻发光，不再喧宾夺主）
        {
            lv_draw_line_dsc_t hl;
            lv_draw_line_dsc_init(&hl);
            hl.color = lv_color_hex(0xFFFFFF); hl.width = 1; hl.opa = LV_OPA_30;
            hl.round_start = 1; hl.round_end = 1;
            float px0 = 0.0f, py0 = 0.0f; bool hp = false;
            for (int j = cut; j < g_map->route_n; j++) {
                float east = (float)g_map->rx[j], north = (float)g_map->ry[j];
                float lx = ox + (east * ch - north * sh) * ppm;
                float ly = oy - (east * sh + north * ch) * ppm;
                if (hp) {
                    hl.p1.x = (lv_value_precise_t)(ax + px0); hl.p1.y = (lv_value_precise_t)(ay + py0);
                    hl.p2.x = (lv_value_precise_t)(ax + lx); hl.p2.y = (lv_value_precise_t)(ay + ly);
                    lv_draw_line(layer, &hl);
                }
                px0 = lx; py0 = ly; hp = true;
            }
        }
        // 弯道预警赛车线（急弯段叠琥珀细线）
        for (int j = cut; j < g_map->route_n - 1; j++) {
            if (!s_curv_flag[j]) continue;
            float x0 = (float)g_map->rx[j], y0 = (float)g_map->ry[j];
            float x1 = (float)g_map->rx[j + 1], y1 = (float)g_map->ry[j + 1];
            float sx0 = (float)ax + ox + (x0 * ch - y0 * sh) * ppm, sy0 = (float)ay + oy - (x0 * sh + y0 * ch) * ppm;
            float sx1 = (float)ax + ox + (x1 * ch - y1 * sh) * ppm, sy1 = (float)ay + oy - (x1 * sh + y1 * ch) * ppm;
            map_line_seg(layer, 0xFFB020u, LV_OPA_90, (int)(rw * 0.34f) + 2, sx0, sy0, sx1, sy1);
        }
        draw_flow_dots_2d(layer, g_map, cut, ax, ay, lw, lh, ox, oy, ch, sh, ppm, P);
        // 真实转向点标记（沿剩余路线按手机回报的 dist 米数插值定位），替代旧的 1/4,2/4,3/4 等分圆点
        if (g_nav.phone_data && g_nav.dist > 8) {
            float me = 0.0f, mn = 0.0f;
            if (route_point_at_dist(g_map, cut, (float)g_nav.dist, me, mn)) {
                float nx = bx + (me * ch - mn * sh) * ppm;
                float ny = by - (me * sh + mn * ch) * ppm;
                if (nx > (float)ax + 6.0f && nx < (float)ax + lw - 6.0f && ny > (float)ay + 118.0f && ny < (float)ay + lh - 60.0f) {
                    map_disc(layer, 0xFFFFFFu, LV_OPA_COVER, nx, ny, 20);
                    map_disc(layer, P.route, LV_OPA_COVER, nx, ny, 12);
                }
            }
        }
        float east = (float)g_map->rx[g_map->route_n - 1], north = (float)g_map->ry[g_map->route_n - 1];
        float ex = bx + (east * ch - north * sh) * ppm;
        float ey = by - (east * sh + north * ch) * ppm;
        draw_dest_beacon_2d(layer, ex, ey, P, ppm);
    } else if (!g_nav.phone_data) {
        // 展示路线（未推送手机道路数据时呈现 esp32_Navigation 标志性发光路线画布）
        float y_turn = by - 54.0f;
        if (y_turn < 202.0f) y_turn = 202.0f;
        float dx_end = bx + 98.0f;
        if (dx_end > (float)ax + lw - 34.0f) dx_end = (float)ax + lw - 34.0f;
        // 历史轨迹
        map_line_seg(layer, map_dim_hex(P.route2, 190), LV_OPA_COVER, 4, bx, by + 118.0f, bx, by);
        // L 形发光主路线
        map_line_seg(layer, P.route2, LV_OPA_COVER, 12, bx, by, bx, y_turn);
        map_line_seg(layer, P.route2, LV_OPA_COVER, 12, bx, y_turn, dx_end, y_turn);
        map_line_seg(layer, P.route, LV_OPA_COVER, 7, bx, by, bx, y_turn);
        map_line_seg(layer, P.route, LV_OPA_COVER, 7, bx, y_turn, dx_end, y_turn);
        map_line_seg(layer, 0xFFFFFFu, LV_OPA_40, 3, bx, by - 4.0f, bx, y_turn);
        map_line_seg(layer, 0xFFFFFFu, LV_OPA_40, 3, bx, y_turn, dx_end - 4.0f, y_turn);
        // 转弯节点圆环
        map_disc(layer, P.route2, LV_OPA_COVER, bx, y_turn, 20);
        map_disc(layer, P.route, LV_OPA_COVER, bx, y_turn, 11);
        map_disc(layer, 0xFFFFFFu, LV_OPA_COVER, bx, y_turn, 4);
        // 终点徽章
        map_disc(layer, 0x0B1018u, LV_OPA_COVER, dx_end, y_turn, 22);
        map_disc(layer, P.blip, LV_OPA_COVER, dx_end, y_turn, 14);
        map_disc(layer, 0xFFFFFFu, LV_OPA_COVER, dx_end, y_turn, 5);
    }

    // 3) 自车定位：带前向光束与白描边的导航蓝箭头
    draw_nav_car_blip(layer, bx, by, rad, g_north_up, P);
    draw_fav_markers_2d(layer, bx, by, ch, sh, ppm, ax, ay, lw, lh);

    draw_perimeter_ring(layer, area, P, (int)g_nav.progress);
    draw_lane_bar_overlay(layer, area, P);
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
    build_bat_overlay(scr);
    if (g_home_lch_mode) {
        if (g_xz_back_btn) lv_obj_add_flag(g_xz_back_btn, LV_OBJ_FLAG_HIDDEN);
        if (need_switch || !g_lch_layer) build_launcher_layer(scr);
        if (g_lch_layer) {
            if (lv_obj_get_parent(g_lch_layer) != scr) lv_obj_set_parent(g_lch_layer, scr);
            if (lv_obj_has_flag(g_lch_layer, LV_OBJ_FLAG_HIDDEN)) {
                lv_obj_set_pos(g_lch_layer, 0, 0);
                lv_obj_set_size(g_lch_layer, 480, 320);
                lv_obj_remove_flag(g_lch_layer, LV_OBJ_FLAG_HIDDEN);
                if (!g_set_open && !g_ai_open && !g_rad_open && !g_rp_open && !g_bd_open && !g_weather_open) lv_obj_move_to_index(g_lch_layer, -1);
            }
            if (g_ai_open && g_ai_layer) lv_obj_move_to_index(g_ai_layer, -1);
            if (g_rad_open && g_rad_layer) lv_obj_move_to_index(g_rad_layer, -1);
            if (g_rp_open && g_rp_layer) lv_obj_move_to_index(g_rp_layer, -1);
            if (g_bd_open && g_bd_layer) lv_obj_move_to_index(g_bd_layer, -1);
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
    lv_obj_t* b = make_rect(parent, x, y, 36, 34, 0x0B1018u, 17);
    glass_style(b, 0x0B1018u, MC_GRAF, 17, LV_OPA_80);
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
    const lv_font_t* f = &nav_smooth_16;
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
    const lv_font_t* f = &nav_smooth_22;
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
static EXT_RAM_BSS_ATTR VecIconCfg s_vec_cfg[512];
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
    case 15: { // AI 用量监控：三根渐升立体柱状条 + 底部坐标轴（严格居中）
        lv_draw_rect_dsc_t bd;
        lv_draw_rect_dsc_init(&bd);
        bd.radius = 2; bd.bg_color = col; bd.bg_opa = LV_OPA_COVER; bd.border_opa = LV_OPA_TRANSP;
        lv_area_t b0 = {(int32_t)(cx - 11.5f * s), (int32_t)(cy + 1.0f * s), (int32_t)(cx - 6.0f * s), (int32_t)(cy + 9.0f * s)};
        lv_area_t b1 = {(int32_t)(cx - 2.75f * s), (int32_t)(cy - 4.0f * s), (int32_t)(cx + 2.75f * s), (int32_t)(cy + 9.0f * s)};
        lv_area_t b2 = {(int32_t)(cx + 6.0f * s), (int32_t)(cy - 9.5f * s), (int32_t)(cx + 11.5f * s), (int32_t)(cy + 9.0f * s)};
        lv_draw_rect(layer, &bd, &b0);
        lv_draw_rect(layer, &bd, &b1);
        lv_draw_rect(layer, &bd, &b2);
        vline_seg(layer, col, (int)(2.4f * s + 0.5f), cx - 12.5f * s, cy + 11.0f * s, cx + 12.5f * s, cy + 11.0f * s);
        break;
    }
    case 16: { // 收音机：天线 + 圆角机身 + 喇叭圆网 + 右侧双旋钮
        vline_seg(layer, col, 2, cx - 8 * s, cy - 4 * s, cx + 8 * s, cy - 13 * s);
        lv_draw_rect_dsc_t rd;
        lv_draw_rect_dsc_init(&rd);
        rd.bg_color = lv_color_hex(cfg->bg_hex);
        rd.bg_opa = LV_OPA_COVER;
        rd.border_color = col;
        rd.border_width = 2;
        rd.border_opa = LV_OPA_COVER;
        rd.radius = (int)(4 * s + 0.5f);
        lv_area_t body = {(int)(cx - 13 * s), (int)(cy - 5 * s), (int)(cx + 13 * s), (int)(cy + 12 * s)};
        lv_draw_rect(layer, &rd, &body);
        vring(layer, col, cfg->bg_hex, cx - 5 * s, cy + 3.5f * s, 10 * s, 2.0f * s);
        vdisc(layer, col, cx + 7 * s, cy + 0.5f * s, 3.2f * s);
        vdisc(layer, col, cx + 7 * s, cy + 6.5f * s, 3.2f * s);
        break;
    }
    case 17: { // 天气：暖阳（右上露半轮+光芒）+ 圆润云朵
        lv_color_t sun_c = lv_color_hex(0xFFD166u);
        vdisc(layer, sun_c, cx + 5 * s, cy - 5 * s, 6.5f * s);
        vline_seg(layer, sun_c, (int)(1.8f * s + 1), cx + 5 * s, cy - 14 * s, cx + 5 * s, cy - 11.5f * s);
        vline_seg(layer, sun_c, (int)(1.8f * s + 1), cx + 12 * s, cy - 11 * s, cx + 10 * s, cy - 9 * s);
        vline_seg(layer, sun_c, (int)(1.8f * s + 1), cx + 13 * s, cy - 3 * s, cx + 11 * s, cy - 3 * s);
        vdisc(layer, col, cx - 5 * s, cy + 3 * s, 6.5f * s);
        vdisc(layer, col, cx + 2 * s, cy, 8.0f * s);
        vdisc(layer, col, cx + 8 * s, cy + 4 * s, 5.0f * s);
        vline_seg(layer, col, (int)(9.0f * s), cx - 5 * s, cy + 7 * s, cx + 8 * s, cy + 7 * s);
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
    uint32_t col = s_turn_near ? MC_ICE : MC_WHITE;
    int w = (int)(7.5f * s + 0.5f);
    int ti = s_turn_icon_ti;
    if (ti == 0) {          // 右转
        static const float p[] = {-14, 21, -14, -5, 12, -5};
        draw_poly_arrow(layer, col, LV_OPA_COVER, p, 3, cx, cy, s, w, 12.0f * s, 10.0f * s);
    } else if (ti == 1) {   // 左转
        static const float p[] = {14, 21, 14, -5, -12, -5};
        draw_poly_arrow(layer, col, LV_OPA_COVER, p, 3, cx, cy, s, w, 12.0f * s, 10.0f * s);
    } else if (ti == 3) {   // 左掉头
        static const float p[] = {11, 21, 11, -5, 9, -14, 2, -19, -6, -17, -12, -9, -12, 3};
        draw_poly_arrow(layer, col, LV_OPA_COVER, p, 7, cx, cy, s, w, 11.0f * s, 9.0f * s);
    } else if (ti == 4) {   // 到达旗
        map_line_seg(layer, col, LV_OPA_COVER, (int)(4.5f * s + 0.5f), (int)(cx - 11 * s), (int)(cy - 20 * s), (int)(cx - 11 * s), (int)(cy + 19 * s));
        map_tri(layer, col, LV_OPA_COVER, cx - 7 * s, cy - 19 * s, cx + 20 * s, cy - 10 * s, cx - 7 * s, cy - 1 * s);
        map_disc(layer, col, LV_OPA_COVER, cx - 11 * s, cy + 20 * s, 11.0f * s);
    } else if (ti == 5) {   // 左前（稍向左）
        static const float p[] = {9, 21, 4, -1, -14, -17};
        draw_poly_arrow(layer, col, LV_OPA_COVER, p, 3, cx, cy, s, w, 11.0f * s, 9.0f * s);
    } else if (ti == 6) {   // 右前（稍向右）
        static const float p[] = {-9, 21, -4, -1, 14, -17};
        draw_poly_arrow(layer, col, LV_OPA_COVER, p, 3, cx, cy, s, w, 11.0f * s, 9.0f * s);
    } else if (ti == 7) {   // 左后（急向左）
        static const float p[] = {11, 21, 11, 3, -4, 3, -14, -11};
        draw_poly_arrow(layer, col, LV_OPA_COVER, p, 4, cx, cy, s, w, 11.0f * s, 9.0f * s);
    } else if (ti == 8) {   // 右后（急向右）
        static const float p[] = {-11, 21, -11, 3, 4, 3, 14, -11};
        draw_poly_arrow(layer, col, LV_OPA_COVER, p, 4, cx, cy, s, w, 11.0f * s, 9.0f * s);
    } else if (ti == 9) {   // 右掉头
        static const float p[] = {-11, 21, -11, -5, -9, -14, -2, -19, 6, -17, 12, -9, 12, 3};
        draw_poly_arrow(layer, col, LV_OPA_COVER, p, 7, cx, cy, s, w, 11.0f * s, 9.0f * s);
    } else if (ti == 10) {  // 环岛：圆环 + 顶部出口箭头
        const int SEG = 18;
        float px0 = 0.0f, py0 = 0.0f;
        for (int i = 0; i <= SEG; i++) {
            float ang = (float)i * 6.2831853f / (float)SEG;
            float x = cx + cosf(ang) * 12.5f * s, y = (cy + 4.0f * s) + sinf(ang) * 12.5f * s;
            if (i > 0) map_line_seg(layer, col, LV_OPA_COVER, (int)(4.2f * s + 0.5f), (int)px0, (int)py0, (int)x, (int)y);
            px0 = x; py0 = y;
        }
        static const float ex[] = {0, -4, 0, -21};
        draw_poly_arrow(layer, col, LV_OPA_COVER, ex, 2, cx, cy, s, (int)(5.0f * s + 0.5f), 9.0f * s, 7.5f * s);
    } else if (ti == 11 || ti == 12) { // 靠左 / 靠右（Y 分叉主路加粗）
        static const float l[] = {0, 20, 0, 3, -13, -11};
        static const float r[] = {0, 20, 0, 3, 13, -11};
        int wl = (ti == 11) ? (int)(8.0f * s + 0.5f) : (int)(5.0f * s + 0.5f);
        int wr = (ti == 12) ? (int)(8.0f * s + 0.5f) : (int)(5.0f * s + 0.5f);
        draw_poly_arrow(layer, col, LV_OPA_COVER, l, 3, cx, cy, s, wl, 10.0f * s, 8.0f * s);
        draw_poly_arrow(layer, col, LV_OPA_COVER, r, 3, cx, cy, s, wr, 10.0f * s, 8.0f * s);
    } else if (ti == 13) {  // 途经点水滴 pin
        map_disc(layer, col, LV_OPA_COVER, cx, cy - 6 * s, 28.0f * s);
        map_tri(layer, col, LV_OPA_COVER, cx - 11 * s, cy - 1 * s, cx + 11 * s, cy - 1 * s, cx, cy + 21 * s);
        map_disc(layer, 0x0B1018u, LV_OPA_COVER, cx, cy - 6 * s, 11.0f * s);
    } else if (ti == 14) {  // 收费站：顶棚 + 双立柱 + 通行箭头
        map_line_seg(layer, col, LV_OPA_COVER, (int)(7.0f * s + 0.5f), (int)(cx - 22 * s), (int)(cy - 12 * s), (int)(cx + 22 * s), (int)(cy - 12 * s));
        map_line_seg(layer, col, LV_OPA_COVER, (int)(4.0f * s + 0.5f), (int)(cx - 18 * s), (int)(cy - 10 * s), (int)(cx - 18 * s), (int)(cy + 20 * s));
        map_line_seg(layer, col, LV_OPA_COVER, (int)(4.0f * s + 0.5f), (int)(cx + 18 * s), (int)(cy - 10 * s), (int)(cx + 18 * s), (int)(cy + 20 * s));
        static const float up[] = {0, 17, 0, -4};
        draw_poly_arrow(layer, col, LV_OPA_COVER, up, 2, cx, cy, s, (int)(4.5f * s + 0.5f), 8.5f * s, 7.0f * s);
    } else if (ti == 15) {  // 服务区：咖啡杯 + 杯把 + 热气
        static const float cup[] = {-12, -3, -11, 11, 7, 11, 8, -3};
        static const float handle[] = {8, -1, 14, -1, 14, 6, 8, 6};
        int cw = (int)(3.8f * s + 0.5f);
        for (int i = 0; i < 3; i++) map_line_seg(layer, col, LV_OPA_COVER, cw, (int)(cx + cup[i*2]*s), (int)(cy + cup[i*2+1]*s), (int)(cx + cup[i*2+2]*s), (int)(cy + cup[i*2+3]*s));
        for (int i = 0; i < 3; i++) map_line_seg(layer, col, LV_OPA_COVER, (int)(3.0f*s + 0.5f), (int)(cx + handle[i*2]*s), (int)(cy + handle[i*2+1]*s), (int)(cx + handle[i*2+2]*s), (int)(cy + handle[i*2+3]*s));
        map_line_seg(layer, col, LV_OPA_COVER, cw, (int)(cx - 14 * s), (int)(cy - 3 * s), (int)(cx + 10 * s), (int)(cy - 3 * s));
        map_line_seg(layer, col, LV_OPA_COVER, (int)(3.0f*s + 0.5f), (int)(cx - 5 * s), (int)(cy - 18 * s), (int)(cx - 5 * s), (int)(cy - 9 * s));
        map_line_seg(layer, col, LV_OPA_COVER, (int)(3.0f*s + 0.5f), (int)(cx + 2 * s), (int)(cy - 19 * s), (int)(cx + 2 * s), (int)(cy - 9 * s));
    } else if (ti == 16) {  // 隧道：拱圈 + 洞内双车道线
        static const float arch[] = {-16, 20, -16, -3, -12, -13, -4, -18, 4, -18, 12, -13, 16, -3, 16, 20};
        int aw = (int)(4.0f * s + 0.5f);
        for (int i = 0; i < 7; i++) map_line_seg(layer, col, LV_OPA_COVER, aw, (int)(cx + arch[i*2]*s), (int)(cy + arch[i*2+1]*s), (int)(cx + arch[i*2+2]*s), (int)(cy + arch[i*2+3]*s));
        map_line_seg(layer, col, LV_OPA_COVER, (int)(3.0f*s + 0.5f), (int)(cx - 5 * s), (int)(cy + 19 * s), (int)(cx - 2.5f * s), (int)(cy + 2 * s));
        map_line_seg(layer, col, LV_OPA_COVER, (int)(3.0f*s + 0.5f), (int)(cx + 5 * s), (int)(cy + 19 * s), (int)(cx + 2.5f * s), (int)(cy + 2 * s));
    } else {                // 2 直行
        static const float p[] = {0, 21, 0, -16};
        draw_poly_arrow(layer, col, LV_OPA_COVER, p, 2, cx, cy, s, w, 12.0f * s, 11.0f * s);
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
static void __attribute__((unused)) on_speed_dial_draw(lv_event_t* e) {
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

// ---- 音乐页（StopWatch 交互与画面结构借鉴 × 我们的曜石黑微光 + SmoothFont） ----
// 只做手机/车机媒体仪表与遥控：封面、封面主色氛围、歌词、进度外推、音量调节、切歌、播放暂停。
// 副屏 ES8311 喇叭不再外放歌曲；所有播放指令经 BLE 回传手机执行。
static lv_obj_t* g_music_dur_lbl   = nullptr;
static lv_obj_t* g_music_vol_lbl   = nullptr;
static lv_obj_t* g_mu_vol_track    = nullptr;
static lv_obj_t* g_mu_vol_fill     = nullptr;
static lv_obj_t* g_mu_vol_minus    = nullptr;
static lv_obj_t* g_mu_vol_plus     = nullptr;
static lv_obj_t* g_mu_cover_play_wrap = nullptr;
static lv_obj_t* g_vol_hud         = nullptr;
static lv_obj_t* g_vol_hud_pct_lbl = nullptr;

static uint32_t  g_music_accent_hex = 0x2B7FFFu;
static uint32_t  g_mp_pos_ms       = 0;
static uint32_t  g_mp_dur_ms       = 0;
static uint32_t  g_mp_pos_at       = 0;
static int       g_phone_vol_pct   = -1;   // 手机媒体音量 0..100（-1 尚未同步）
static uint32_t  g_vol_hud_until   = 0;
static uint32_t  s_last_cover_sig  = 0xFFFFFFFFu;
static uint32_t  s_last_vol_send_ms = 0;
static int       s_last_vol_sent_pct = -1;
static void set_label_if_changed(lv_obj_t* lab, const char* s);

static void music_set_vol_pct(int pct, int force_send) {
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    bool changed = (pct != g_phone_vol_pct);
    g_phone_vol_pct = pct;
    g_vol_hud_until = now_ms() + 1600;
    if (changed) g_music_dirty = true;
    uint32_t now = now_ms();
    if (force_send || (pct != s_last_vol_sent_pct && now - s_last_vol_send_ms >= 60)) {
        s_last_vol_send_ms = now;
        s_last_vol_sent_pct = pct;
        nav_ble_send_music_cmd_arg(7, (uint8_t)pct);
    }
}

static void music_exec_cmd(int cmd) {
    // 任何音乐控制都确保本地 TF 外放会话处于关闭状态（副屏不放歌）
    if (nav_tf_is_source()) nav_tf_yield_to_phone();
    if (cmd == 1 || cmd == 2 || cmd == 3 || cmd == 4) {
        nav_ble_send_music_cmd((uint8_t)cmd);
        return;
    }
    if (cmd == 5 || cmd == 6) {
        // 乐观本地预览音量 HUD，手机随后用 0x1A 回传精确音量对齐
        int base = (g_phone_vol_pct >= 0) ? g_phone_vol_pct : 50;
        int nv = base + (cmd == 6 ? 5 : -5);
        if (nv < 0) nv = 0;
        if (nv > 100) nv = 100;
        g_phone_vol_pct = nv;
        g_vol_hud_until = now_ms() + 1600;
        g_music_dirty = true;
        nav_ble_send_music_cmd((uint8_t)cmd);
    }
}

void nav_panel_ble_media_state(uint32_t pos_ms, uint32_t dur_ms, int vol_pct) {
    uint32_t now = now_ms();
    uint32_t cur_extrap = g_mp_pos_ms + (g_music_playing ? (now - g_mp_pos_at) : 0);
    // 防止周期同步因网络往返延迟把正在平滑外推的进度往回拉；仅在暂停、时长变化或大跳变（拖动/切歌）时重锚
    if (!g_music_playing || dur_ms != g_mp_dur_ms ||
        (pos_ms > cur_extrap ? (pos_ms - cur_extrap) : (cur_extrap - pos_ms)) > 1800) {
        g_mp_pos_ms = pos_ms;
        g_mp_pos_at = now;
    }
    g_mp_dur_ms = dur_ms;
    if (vol_pct >= 0 && vol_pct <= 100) {
        if (g_phone_vol_pct >= 0 && vol_pct != g_phone_vol_pct) {
            // 手机端音量变化（含本页加减键确认）弹出中央音量 HUD
            g_vol_hud_until = now + 1600;
            g_music_dirty = true;
        }
        g_phone_vol_pct = vol_pct;
    }
}

static void music_set_vol_pct(int pct, int force_send);

static void apply_cfg_now(const BoardCfgPend& c) {
    if (c.br >= 0) {
        int br = c.br;
        if (br < 10) br = 10;
        if (br > 100) br = 100;
        settings_set_bri_pct(br);
        Settings ds("display", true);
        ds.SetInt("brightness", br);
    }
    if (c.nu >= 0) {
        g_north_up = (c.nu != 0);
        g_orient_dirty = true;
    }
    if (c.cl >= 0) g_cfg_clean_mode = (c.cl != 0);
    if (c.tm >= 0) g_cfg_trail_mode = (c.tm != 0) ? 1 : 0;
    if (c.am >= 0) g_cfg_area_mask = c.am & 15;
    {
        Settings st("nav_ui", true);
        st.SetInt("clean_m", g_cfg_clean_mode ? 1 : 0);
        st.SetInt("trail_m", g_cfg_trail_mode);
        st.SetInt("area_m", g_cfg_area_mask);
    }
    if (c.th >= 0 && c.th < MAP_PRESET_N && c.th != g_map_preset_idx) {
        g_map_preset_idx = c.th;
        {
            Settings st("nav_ui", true);
            st.SetInt("map_th", c.th);
        }
        if (g_map_theme_lab) lv_label_set_text(g_map_theme_lab, kMapPresets[c.th].name);
        if (g_set_theme_lbl) lv_label_set_text(g_set_theme_lbl, kMapPresets[c.th].name);
        s_theme_dirty = true;  // 由 settings_poll 在 LVGL 线程重建全套主题层
    }
    if (c.m3d >= 0) g_map_3d = (c.m3d != 0);
    if (c.pitch >= 20 && c.pitch <= 80) g_map_3d_pitch = (float)c.pitch;
    g_map_3d_dirty = true;
    g_map_dirty = true;
    if (g_map_obj) lv_obj_invalidate(g_map_obj);
    ESP_LOGI(TAG, "board cfg applied: th=%d br=%d nu=%d cl=%d tm=%d am=%d",
             g_map_preset_idx, c.br, (int)g_north_up, (int)g_cfg_clean_mode, g_cfg_trail_mode, g_cfg_area_mask);
}

void nav_panel_ble_cfg(const uint8_t* b) {
    if (!b) return;
    s_pend_cfg.th = (b[0] < MAP_PRESET_N) ? (int)b[0] : -1;
    s_pend_cfg.br = (b[1] >= 5 && b[1] <= 100) ? (int)b[1] : -1;
    s_pend_cfg.nu = (b[2] & 0x01) ? 1 : 0;
    s_pend_cfg.cl = (b[2] & 0x02) ? 1 : 0;
    s_pend_cfg.tm = (b[3] != 0) ? 1 : 0;
    s_pend_cfg.am = (int)(b[4] & 0x0F);
    s_pend_cfg.m3d = -1;
    s_pend_cfg.pitch = -1;
    g_cfg_seq.fetch_add(1);
}

static void apply_clean_visibility(void) {
    // 地图风格切换已移至手机 APP 选择，副屏不再显示风格按钮
    lv_obj_t* items[2] = {g_alt_card_obj, g_temp_card_obj};
    for (int i = 0; i < 2; i++) {
        lv_obj_t* o = items[i];
        if (!o) continue;
        bool hid = lv_obj_has_flag(o, LV_OBJ_FLAG_HIDDEN);
        if (g_cfg_clean_mode && !hid) lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
        else if (!g_cfg_clean_mode && hid) lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN);
    }
}

static void on_music_cmd(lv_event_t* e) {
    music_exec_cmd((int)(intptr_t)lv_event_get_user_data(e));
}

#define MUSIC_CW 160
#define MUSIC_CH 160
#define MUSIC_COVER_DIM 144

static uint32_t music_compute_accent(void) {
    if (!g_music_has_cover) return 0x2B7FFFu;
    uint64_t sr = 0, sg = 0, sb = 0, sw = 0;
    int cnt = 0;
    for (int y = 0; y < 64; y += 2) {
        for (int x = 0; x < 64; x += 2) {
            uint16_t px = g_music_cover565[y * MUSIC_COVER_DIM + x];
            int r = ((px >> 11) & 31) * 255 / 31;
            int g = ((px >> 5) & 63) * 255 / 63;
            int b = (px & 31) * 255 / 31;
            int mx = r > g ? (r > b ? r : b) : (g > b ? g : b);
            int mn = r < g ? (r < b ? r : b) : (g < b ? g : b);
            int sat = mx - mn;
            if (mx < 45 || sat < 28) continue;  // 跳过黑/白/灰像素，取饱和主色
            uint32_t w = (uint32_t)(sat * mx / 128);
            sr += (uint64_t)r * w;
            sg += (uint64_t)g * w;
            sb += (uint64_t)b * w;
            sw += w;
            cnt++;
        }
    }
    if (cnt < 12 || sw == 0) return 0x2B7FFFu;
    int r = (int)(sr / sw), g = (int)(sg / sw), b = (int)(sb / sw);
    // 适度提亮保证进度条在曜石黑底上清晰醒目
    int mx = r > g ? (r > b ? r : b) : (g > b ? g : b);
    if (mx < 140 && mx > 0) {
        int scale = 170 / mx;
        r = r * scale < 255 ? r * scale : 255;
        g = g * scale < 255 ? g * scale : 255;
        b = b * scale < 255 ? b * scale : 255;
    }
    return (uint32_t)((r << 16) | (g << 8) | b);
}

// 封面微光氛围底：曜石黑 + 封面主色同心柔光晕 + 极浅网格线
static void on_music_bg_draw(lv_event_t* e) {
    if (lv_event_get_code(e) != LV_EVENT_DRAW_MAIN) return;
    lv_obj_t* obj = lv_event_get_target_obj(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    if (!obj || !layer) return;
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    int32_t ax = a.x1, ay = a.y1;
    map_fill_rect(layer, ax, ay, (int32_t)lv_area_get_width(&a), (int32_t)lv_area_get_height(&a), 0, 0x070B12u, LV_OPA_COVER);
    uint32_t acc = g_music_accent_hex;
    float cx = (float)ax + 160.0f, cy = (float)ay + 132.0f;
    map_disc(layer, acc, LV_OPA_10, cx, cy, 560.0f);
    map_disc(layer, acc, LV_OPA_10, cx, cy, 440.0f);
    map_disc(layer, acc, LV_OPA_10, cx, cy, 330.0f);
    for (float x = 20.0f; x < 320.0f; x += 44.0f)
        map_line_seg(layer, 0x101824u, LV_OPA_COVER, 1, (float)ax + x, (float)ay, (float)ax + x, (float)ay + 480.0f);
    for (float y = 20.0f; y < 480.0f; y += 44.0f)
        map_line_seg(layer, 0x101824u, LV_OPA_COVER, 1, (float)ax, (float)ay + y, (float)ax + 320.0f, (float)ay + y);
}

static void music_draw_cover_px(void) {
    if (!g_music_cover || !g_music_cover_buf) return;
    uint16_t* dst = (uint16_t*)g_music_cover_buf;
    int stride = g_music_cover_stride > 0 ? g_music_cover_stride : MUSIC_CW;
    if (g_music_has_cover) {
        // 144x144 原图双线性插值到 160x160 画布（Q8 定点权重，消颗粒锯齿、避免最近邻硬放大）
        static int s_x0[MUSIC_CW], s_xw[MUSIC_CW], s_y0[MUSIC_CH], s_yw[MUSIC_CH];
        static bool s_bil_init = false;
        if (!s_bil_init) {
            s_bil_init = true;
            for (int x = 0; x < MUSIC_CW; x++) {
                int q = (x * (MUSIC_COVER_DIM - 1) * 256) / (MUSIC_CW - 1);
                s_x0[x] = q >> 8;
                s_xw[x] = q & 255;
            }
            for (int y = 0; y < MUSIC_CH; y++) {
                int q = (y * (MUSIC_COVER_DIM - 1) * 256) / (MUSIC_CH - 1);
                s_y0[y] = q >> 8;
                s_yw[y] = q & 255;
            }
        }
        for (int y = 0; y < MUSIC_CH; y++) {
            int y0 = s_y0[y], yw = s_yw[y];
            if (y0 > MUSIC_COVER_DIM - 2) y0 = MUSIC_COVER_DIM - 2;
            const uint16_t* r0 = g_music_cover565 + y0 * MUSIC_COVER_DIM;
            const uint16_t* r1 = r0 + MUSIC_COVER_DIM;
            uint16_t* row = dst + (size_t)y * stride;
            for (int x = 0; x < MUSIC_CW; x++) {
                int x0 = s_x0[x], xw = s_xw[x];
                if (x0 > MUSIC_COVER_DIM - 2) x0 = MUSIC_COVER_DIM - 2;
                uint16_t p00 = r0[x0], p10 = r0[x0 + 1], p01 = r1[x0], p11 = r1[x0 + 1];
                int r00 = p00 >> 11, g00 = (p00 >> 5) & 63, b00 = p00 & 31;
                int r10 = p10 >> 11, g10 = (p10 >> 5) & 63, b10 = p10 & 31;
                int r01 = p01 >> 11, g01 = (p01 >> 5) & 63, b01 = p01 & 31;
                int r11 = p11 >> 11, g11 = (p11 >> 5) & 63, b11 = p11 & 31;
                int rt = r00 + (((r10 - r00) * xw) >> 8), rb = r01 + (((r11 - r01) * xw) >> 8);
                int gt = g00 + (((g10 - g00) * xw) >> 8), gb = g01 + (((g11 - g01) * xw) >> 8);
                int bt = b00 + (((b10 - b00) * xw) >> 8), bb = b01 + (((b11 - b01) * xw) >> 8);
                int r = rt + (((rb - rt) * yw) >> 8);
                int g = gt + (((gb - gt) * yw) >> 8);
                int b = bt + (((bb - bt) * yw) >> 8);
                row[x] = (uint16_t)((r << 11) | (g << 5) | b);
            }
        }
    } else {
        // 无封面时画拟物黑胶唱片：同心凹槽 + 封面主色圆标 + 对角高光
        uint16_t groove_a = mc565(0x0C1018u), groove_b = mc565(0x182130u);
        uint16_t bg_c = mc565(0x070B12u), lbl_c = mc565(g_music_accent_hex);
        for (int y = 0; y < MUSIC_CH; y++) {
            uint16_t* row = dst + (size_t)y * stride;
            int dy = y - 80;
            for (int x = 0; x < MUSIC_CW; x++) {
                int dx = x - 80;
                int r2 = dx * dx + dy * dy;
                uint16_t c = bg_c;
                if (r2 <= 76 * 76) {
                    int r = (int)sqrtf((float)r2);
                    if (r < 20) c = lbl_c;
                    else if (r < 4) c = bg_c;
                    else {
                        c = ((r / 4) % 2 == 0) ? groove_a : groove_b;
                        int sh = dx * 3 - dy * 4;
                        if (sh < 0) sh = -sh;
                        if (sh < 22 && r > 24) c = mc565(0x1E2838u);
                    }
                    if (r >= 73) c = mc565(0x283447u);
                }
                row[x] = c;
            }
        }
    }
    lv_obj_invalidate(g_music_cover);
}

// SDF 感平滑矢量心形：红宝石 Like
static void on_heart_draw(lv_event_t* e) {
    if (lv_event_get_code(e) != LV_EVENT_DRAW_MAIN) return;
    lv_obj_t* obj = lv_event_get_target_obj(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    if (!obj || !layer) return;
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    float cx = ((float)a.x1 + (float)a.x2) * 0.5f;
    float cy = ((float)a.y1 + (float)a.y2) * 0.5f;
    float sc = 0.62f;
    uint32_t hc = g_music_liked ? 0xFF2E55u : 0x5B6678u;
    const int N = 24;
    float px[25], py[25];
    for (int i = 0; i <= N; i++) {
        float t = (float)i * 6.2831853f / (float)N;
        float x = 16.0f * sinf(t) * sinf(t) * sinf(t);
        float y = -(13.0f * cosf(t) - 5.0f * cosf(2.0f * t) - 2.0f * cosf(3.0f * t) - cosf(4.0f * t));
        px[i] = cx + x * sc;
        py[i] = cy + y * sc - 0.5f;
    }
    for (int i = 0; i < N; i++) {
        vtri(layer, lv_color_hex(hc), cx, cy - 1.5f, px[i], py[i], px[i + 1], py[i + 1]);
    }
}

static void fmt_mmss(uint32_t ms, char* out, size_t sz) {
    uint32_t s = ms / 1000u;
    if (s > 59999u) s = 59999u;
    snprintf(out, sz, "%02lu:%02lu", (unsigned long)(s / 60u), (unsigned long)(s % 60u));
}

// 估算 16px SmoothFont 文本宽度（中文约 16px，ASCII 平均 9px），超宽切平滑循环滚动
static int music_est_text_w(const char* s) {
    if (!s) return 0;
    int w = 0;
    const char* p = s;
    while (*p) {
        uint32_t cp = utf8_next(&p);
        if (cp == '\r' || cp == '\n') continue;
        w += (cp < 128) ? 9 : 16;
    }
    return w;
}

static void music_set_full_label(lv_obj_t* lab, const char* txt, int box_w) {
    if (!lab || !txt) return;
    if (strcmp(lv_label_get_text(lab), txt) == 0) return;
    lv_label_set_text(lab, txt);
    if (music_est_text_w(txt) > box_w - 8) {
        lv_label_set_long_mode(lab, LV_LABEL_LONG_SCROLL_CIRCULAR);
        lv_obj_set_style_text_align(lab, LV_TEXT_ALIGN_LEFT, 0);
    } else {
        lv_label_set_long_mode(lab, LV_LABEL_LONG_DOT);
        lv_obj_set_style_text_align(lab, LV_TEXT_ALIGN_CENTER, 0);
    }
}

static void music_redraw(void) {
    bool disp_playing = g_music_playing;
    uint32_t new_acc = music_compute_accent();
    bool acc_chg = (new_acc != g_music_accent_hex);
    g_music_accent_hex = new_acc;

    uint32_t csig = g_music_has_cover ? 1u : 0u;
    for (int i = 0; i < MUSIC_COVER_DIM * MUSIC_COVER_DIM; i += 193) csig = csig * 131u + g_music_cover565[i];
    if (g_music_has_cover || csig != s_last_cover_sig || acc_chg) {
        s_last_cover_sig = csig;
        music_draw_cover_px();
    }

    if (g_music_cover_ring) {
        lv_obj_set_style_border_color(g_music_cover_ring,
                                      lv_color_hex(disp_playing ? g_music_accent_hex : MC_GRAF), 0);
        lv_obj_set_style_border_width(g_music_cover_ring, disp_playing ? 3 : 2, 0);
    }
    if (g_mu_cover_play_wrap) {
        if (disp_playing) lv_obj_add_flag(g_mu_cover_play_wrap, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_remove_flag(g_mu_cover_play_wrap, LV_OBJ_FLAG_HIDDEN);
    }
    if (g_music_dot) {
        lv_obj_set_style_bg_color(g_music_dot, lv_color_hex(disp_playing ? MC_GREEN : MC_QUIET), 0);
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
        set_label_if_changed(g_music_src_lbl, disp_playing ? "手机播放中 · 遥控" : "手机媒体 · 遥控");
        lv_obj_set_style_text_color(g_music_src_lbl, lv_color_hex(disp_playing ? MC_ICE : MC_QUIET), 0);
    }
    music_set_full_label(g_music_title_c, g_music_title[0] ? g_music_title : "未播放音乐", 280);
    music_set_full_label(g_music_artist_c, g_music_artist[0] ? g_music_artist : "连接手机音乐 App 后自动同步封面与歌词", 280);
    const char* lyr = g_music_lyric[0] ? g_music_lyric : "歌词来自手机媒体会话 / 通知栏歌词";
    set_label_if_changed(g_music_lyric_c, lyr);
    if (g_music_lyric_c) lv_obj_set_style_text_color(g_music_lyric_c, lv_color_hex(g_music_lyric[0] ? 0xBFE3FFu : MC_QUIET), 0);
    if (g_music_like_btn) lv_obj_invalidate(g_music_like_btn);
    if (g_music_prog_fill) lv_obj_set_style_bg_color(g_music_prog_fill, lv_color_hex(g_music_accent_hex), 0);
    if (g_mu_vol_fill) lv_obj_set_style_bg_color(g_mu_vol_fill, lv_color_hex(g_music_accent_hex), 0);
    if (s_music_btns[1]) lv_obj_set_style_bg_color(s_music_btns[1], lv_color_hex(g_music_accent_hex), 0);
    if (acc_chg && g_music_layer) lv_obj_invalidate(g_music_layer);
}

// iPhone 风格中央毛玻璃音量 HUD
static void on_vol_hud_draw(lv_event_t* e) {
    if (lv_event_get_code(e) != LV_EVENT_DRAW_MAIN) return;
    lv_obj_t* obj = lv_event_get_target_obj(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    if (!obj || !layer) return;
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    int pct = g_phone_vol_pct >= 0 ? g_phone_vol_pct : 0;
    float sx = (float)a.x1 + 56.0f, sy = (float)a.y1 + 68.0f;

    // 喇叭本体：方腔 + 双三角锥形喇叭口
    map_fill_rect(layer, (int32_t)sx - 16, (int32_t)sy - 10, 13, 20, 3, MC_WHITE, LV_OPA_COVER);
    map_tri(layer, MC_WHITE, LV_OPA_COVER, sx - 5.0f, sy - 11.0f, sx + 15.0f, sy - 27.0f, sx + 15.0f, sy + 27.0f);
    map_tri(layer, MC_WHITE, LV_OPA_COVER, sx - 5.0f, sy - 11.0f, sx + 15.0f, sy + 27.0f, sx - 5.0f, sy + 11.0f);

    if (pct == 0) {
        map_line_seg(layer, 0xFF4D6D, LV_OPA_COVER, 5, sx + 22, sy - 20, sx + 50, sy + 20);
        map_line_seg(layer, 0xFF4D6D, LV_OPA_COVER, 5, sx + 50, sy - 20, sx + 22, sy + 20);
    } else {
        int waves = pct >= 70 ? 3 : (pct >= 35 ? 2 : 1);
        for (int w = 0; w < waves; w++) {
            lv_draw_arc_dsc_t arc;
            lv_draw_arc_dsc_init(&arc);
            arc.center.x = (lv_value_precise_t)(sx + 14.0f);
            arc.center.y = (lv_value_precise_t)sy;
            arc.radius = (uint16_t)(22 + w * 11);
            arc.width = 4;
            arc.rounded = 1;
            arc.opa = LV_OPA_COVER;
            arc.color = lv_color_hex(MC_WHITE);
            arc.start_angle = 312;
            arc.end_angle = 360;
            lv_draw_arc(layer, &arc);
            arc.start_angle = 0;
            arc.end_angle = 48;
            lv_draw_arc(layer, &arc);
        }
    }
    // 底部白色胶囊音量条
    map_fill_rect(layer, (int32_t)a.x1 + 30, (int32_t)a.y1 + 124, 128, 8, 4, 0x2A3546u, LV_OPA_COVER);
    int fw = pct * 128 / 100;
    if (fw > 0) map_fill_rect(layer, (int32_t)a.x1 + 30, (int32_t)a.y1 + 124, fw, 8, 4, MC_WHITE, LV_OPA_COVER);
}

static void music_live_poll(lv_timer_t* /*timer*/) {
    uint32_t now = now_ms();
    if (g_vol_hud && g_music_layer) {
        bool hud_vis = !lv_obj_has_flag(g_vol_hud, LV_OBJ_FLAG_HIDDEN);
        bool want = (g_music_open && now < g_vol_hud_until);
        if (want) {
            if (!hud_vis) {
                lv_obj_remove_flag(g_vol_hud, LV_OBJ_FLAG_HIDDEN);
                lv_obj_move_to_index(g_vol_hud, -1);
            }
            lv_obj_invalidate(g_vol_hud);
            if (g_vol_hud_pct_lbl) {
                char pb[16];
                snprintf(pb, sizeof(pb), "%d%%", g_phone_vol_pct >= 0 ? g_phone_vol_pct : 0);
                set_label_if_changed(g_vol_hud_pct_lbl, pb);
            }
        } else if (hud_vis) {
            lv_obj_add_flag(g_vol_hud, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (g_music_vol_lbl) {
        char vb[32];
        if (g_phone_vol_pct >= 0) snprintf(vb, sizeof(vb), "音量 %d%%", g_phone_vol_pct);
        else snprintf(vb, sizeof(vb), "音量 --");
        set_label_if_changed(g_music_vol_lbl, vb);
    }
    if (g_mu_vol_fill) {
        int vp = g_phone_vol_pct >= 0 ? g_phone_vol_pct : 0;
        int fw = vp * 196 / 100;
        if (lv_obj_get_width(g_mu_vol_fill) != fw) lv_obj_set_width(g_mu_vol_fill, fw);
    }
    if (g_music_open && g_music_prog_fill) {
        uint32_t pos = g_mp_pos_ms;
        if (g_music_playing && now > g_mp_pos_at) pos += (now - g_mp_pos_at);
        if (g_mp_dur_ms > 0 && pos > g_mp_dur_ms) pos = g_mp_dur_ms;
        int w = (g_mp_dur_ms > 0) ? (int)((uint64_t)pos * 272ULL / (uint64_t)g_mp_dur_ms) : 0;
        if (w < 0) w = 0;
        if (w > 272) w = 272;
        if (lv_obj_get_width(g_music_prog_fill) != w) lv_obj_set_width(g_music_prog_fill, w);
        if (g_music_time_lbl) {
            char tb[24];
            fmt_mmss(pos, tb, sizeof(tb));
            set_label_if_changed(g_music_time_lbl, tb);
        }
        if (g_music_dur_lbl) {
            char tb[24];
            fmt_mmss(g_mp_dur_ms, tb, sizeof(tb));
            set_label_if_changed(g_music_dur_lbl, tb);
        }
    }
}

static lv_obj_t* mu_lbl(lv_obj_t* parent, int x, int y, int w, int h, const char* t, uint32_t col,
                        const lv_font_t* f, bool center, bool align_right) {
    lv_obj_t* l = moto_make_cjk(parent, x, y, w, h, t, col, 0x0F1520u, center, false, nullptr, nullptr);
    set_label_font(l, f, h);
    if (align_right) lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_RIGHT, 0);
    return l;
}

static lv_obj_t* mu_circle_btn(lv_obj_t* parent, int x, int y, int d, uint32_t bg, uint32_t border, int bw) {
    lv_obj_t* b = make_rect(parent, x, y, d, d, bg, LV_RADIUS_CIRCLE);
    moto_style_obj(b, bg, border, bw, LV_RADIUS_CIRCLE);
    return b;
}

static void build_music_layer(lv_obj_t* scr) {
    if (g_music_layer || !scr) return;
    g_music_layer = make_rect(scr, 0, 0, NAV_W, NAV_H, 0x070B12u, 0);
    moto_style_obj(g_music_layer, 0x070B12u, 0x070B12u, 0, 0);
    lv_obj_add_event_cb(g_music_layer, on_music_bg_draw, LV_EVENT_DRAW_MAIN, nullptr);
    lv_obj_move_to_index(g_music_layer, -1);
    lv_obj_add_flag(g_music_layer, LV_OBJ_FLAG_HIDDEN);

    // 顶栏：状态点 + 手机源标签 + 实时音量读数 + 关闭圆钮（无 TF 切换，无本地放歌）
    g_music_dot = make_rect(g_music_layer, 20, 22, 8, 8, MC_GREEN, LV_RADIUS_CIRCLE);
    moto_style_obj(g_music_dot, MC_GREEN, MC_GREEN, 0, LV_RADIUS_CIRCLE);
    g_music_src_lbl = mu_lbl(g_music_layer, 34, 12, 136, 28, "手机媒体 · 遥控", MC_ICE, &nav_smooth_16, false, false);
    g_music_vol_lbl = mu_lbl(g_music_layer, 166, 12, 100, 28, "音量 --", MC_QUIET, &nav_smooth_12, false, true);
    g_music_close_btn = mu_circle_btn(g_music_layer, 274, 8, 36, 0x101722u, MC_GRAF, 1);
    lv_obj_set_style_bg_opa(g_music_close_btn, LV_OPA_COVER, 0);
    make_vec_icon(g_music_close_btn, 10, 10, 16, 16, 8, MC_WHITE);

    // 黑胶底座大圆 + 圆角封面外框（封面主色呼吸描边）
    lv_obj_t* vinyl = mu_circle_btn(g_music_layer, 68, 40, 184, 0x0B0F17u, 0x202B3Cu, 2);
    (void)vinyl;
    g_music_cover_ring = make_rect(g_music_layer, 74, 46, 172, 172, 0x0F1520u, 24);
    moto_style_obj(g_music_cover_ring, 0x0F1520u, MC_GRAF, 2, 24);
    // ring 为 172x172、bw=2，子坐标相对内容原点（内框左上角在外框 +2,+2 处）；
    // 子坐标 (4,4) 使画布落在外框内 (6,6)..(166,166)，四边各留 6px，中心精确等于环中心 (86,86)
    g_music_cover = moto_make_canvas(g_music_cover_ring, &g_music_cover_buf, &g_music_cover_stride,
                                     4, 4, MUSIC_CW, MUSIC_CH);
    lv_obj_set_style_pad_all(g_music_cover, 0, 0);
    lv_obj_set_style_border_width(g_music_cover, 0, 0);
    lv_obj_set_style_radius(g_music_cover, 18, 0);
    lv_obj_set_style_clip_corner(g_music_cover, true, 0);
    g_music_note_ph = nullptr;

    // 暂停时封面中央半透明圆底播放三角（播放时自动隐藏）
    g_mu_cover_play_wrap = mu_circle_btn(g_music_cover_ring, 58, 58, 52, 0x05080Eu, 0xFFFFFFu, 1);
    lv_obj_set_style_bg_opa(g_mu_cover_play_wrap, LV_OPA_COVER, 0);
    lv_obj_set_style_border_opa(g_mu_cover_play_wrap, LV_OPA_40, 0);
    make_vec_icon(g_mu_cover_play_wrap, 11, 11, 28, 28, 6, 0xFFFFFFu);
    lv_obj_add_flag(g_mu_cover_play_wrap, LV_OBJ_FLAG_HIDDEN);

    // 封面右下角红宝石心形
    g_music_like_btn = make_rect(g_music_layer, 204, 180, 44, 36, 0x141B28u, 18);
    glass_style(g_music_like_btn, 0x141B28u, 0xFF2E55u, 18, LV_OPA_80);
    lv_obj_add_event_cb(g_music_like_btn, on_heart_draw, LV_EVENT_DRAW_MAIN, nullptr);

    // 歌名 / 歌手 / 歌词玻璃卡（全部 SmoothFont）
    g_music_title_c = mu_lbl(g_music_layer, 20, 224, 280, 32, "", MC_WHITE, &nav_smooth_16, true, false);
    g_music_artist_c = mu_lbl(g_music_layer, 20, 256, 280, 24, "", MC_QUIET, &nav_smooth_16, true, false);
    g_music_state_c = nullptr;

    lv_obj_t* lcard = make_rect(g_music_layer, 14, 284, 292, 50, 0x0F1520u, 16);
    glass_style(lcard, 0x0F1520u, MC_GRAF, 16, LV_OPA_80);
    g_music_lyric_c = mu_lbl(lcard, 10, 3, 272, 44, "", 0xBFE3FFu, &nav_smooth_16, true, false);
    lv_label_set_long_mode(g_music_lyric_c, LV_LABEL_LONG_DOT);

    // 手机播放进度条 + 当前/总时长
    g_music_prog_bg = make_rect(g_music_layer, 24, 344, 272, 5, 0x1B2432u, 3);
    lv_obj_set_style_border_width(g_music_prog_bg, 0, 0);
    g_music_prog_fill = make_rect(g_music_layer, 24, 344, 0, 5, g_music_accent_hex, 3);
    lv_obj_set_style_border_width(g_music_prog_fill, 0, 0);
    g_music_time_lbl = mu_lbl(g_music_layer, 24, 352, 130, 20, "00:00", MC_QUIET, &nav_smooth_12, false, false);
    g_music_dur_lbl = mu_lbl(g_music_layer, 166, 352, 130, 20, "00:00", MC_QUIET, &nav_smooth_12, false, true);

    // 上一首 / 播放暂停 / 下一首
    s_music_btns[0] = mu_circle_btn(g_music_layer, 44, 372, 48, 0x101722u, MC_GRAF, 1);
    make_vec_icon(s_music_btns[0], 12, 12, 24, 24, 4, MC_WHITE);

    s_music_btns[1] = mu_circle_btn(g_music_layer, 126, 366, 64, g_music_accent_hex, 0xFFFFFFu, 1);
    lv_obj_set_style_border_opa(s_music_btns[1], LV_OPA_30, 0);
    g_music_play_icon  = make_vec_icon(s_music_btns[1], 17, 16, 32, 32, 6, 0xFFFFFFu);
    g_music_pause_icon = make_vec_icon(s_music_btns[1], 16, 16, 32, 32, 7, 0xFFFFFFu);

    s_music_btns[2] = mu_circle_btn(g_music_layer, 228, 372, 48, 0x101722u, MC_GRAF, 1);
    make_vec_icon(s_music_btns[2], 12, 12, 24, 24, 5, MC_WHITE);

    // 手机媒体音量条：- 按钮 / 可点按拖动音量条 / + 按钮
    g_mu_vol_minus = make_rect(g_music_layer, 14, 444, 40, 30, 0x101722u, 12);
    glass_style(g_mu_vol_minus, 0x101722u, MC_GRAF, 12, LV_OPA_80);
    mu_lbl(g_mu_vol_minus, 0, 1, 40, 28, "-", MC_WHITE, &nav_smooth_22, true, false);

    g_mu_vol_track = make_rect(g_music_layer, 62, 455, 196, 8, 0x1B2432u, 4);
    lv_obj_set_style_border_width(g_mu_vol_track, 0, 0);
    g_mu_vol_fill = make_rect(g_music_layer, 62, 455, 0, 8, g_music_accent_hex, 4);
    lv_obj_set_style_border_width(g_mu_vol_fill, 0, 0);

    g_mu_vol_plus = make_rect(g_music_layer, 266, 444, 40, 30, 0x101722u, 12);
    glass_style(g_mu_vol_plus, 0x101722u, MC_GRAF, 12, LV_OPA_80);
    mu_lbl(g_mu_vol_plus, 0, 1, 40, 28, "+", MC_WHITE, &nav_smooth_22, true, false);

    // 中央音量 HUD（初始隐藏，音量变化时弹出 1.6s）
    g_vol_hud = make_rect(g_music_layer, 66, 128, 188, 192, 0x141C28u, 36);
    glass_style(g_vol_hud, 0x141C28u, 0x3A4A63u, 36, LV_OPA_90);
    lv_obj_add_event_cb(g_vol_hud, on_vol_hud_draw, LV_EVENT_DRAW_MAIN, nullptr);
    g_vol_hud_pct_lbl = mu_lbl(g_vol_hud, 14, 142, 160, 34, "0%", MC_WHITE, &nav_smooth_22, true, false);
    lv_obj_add_flag(g_vol_hud, LV_OBJ_FLAG_HIDDEN);

    music_redraw();
}

// 方形 320x480 竖屏不重叠网格布局（已按真实位图尺寸逐行核算 y 区间）：
// 顶栏 10..36 | 箭头 42..142 | 大数字 146..208 | 字幕 212..236 | 地图 240..372 | 提示 376..404 | 卡片 410..456 | 底栏 460..477
// 全屏多主题地图画布（0,0,320,480）+ 16~24dp 毛玻璃胶囊 HUD（左上转向 / 右上速度 / 海拔温度 / ETA）
static void build_layer(lv_timer_t* /*timer*/) {
    if (g_layer) return;
    nav_diag_mark(30, 0);
    ensure_theme_loaded();
    init_colors();

    if (g_map_preset_idx < 0 || g_map_preset_idx >= MAP_PRESET_N) g_map_preset_idx = 0;
    const MapPreset& MP = kMapPresets[g_map_preset_idx];

    lv_obj_t* scr = lv_screen_active();
    apply_home_wallpaper(scr);

    g_layer = lv_obj_create(scr);
    lv_obj_set_size(g_layer, NAV_W, NAV_H);
    lv_obj_set_pos(g_layer, 0, 0);
    lv_obj_set_style_bg_color(g_layer, lv_color_hex(MP.block), 0);
    lv_obj_set_style_bg_opa(g_layer, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_layer, 0, 0);
    lv_obj_set_style_pad_all(g_layer, 0, 0);
    lv_obj_set_style_radius(g_layer, 0, 0);
    lv_obj_remove_flag(g_layer, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(g_layer, LV_OBJ_FLAG_CLICKABLE);

    // 0) 地图画布铺满全屏
    g_map_card = make_rect(g_layer, 0, 0, NAV_W, NAV_H, MP.block, 0);
    lv_obj_set_style_border_width(g_map_card, 0, 0);
    lv_obj_remove_flag(g_map_card, LV_OBJ_FLAG_CLICKABLE);

    g_map_obj = lv_obj_create(g_map_card);
    lv_obj_remove_style_all(g_map_obj);
    lv_obj_remove_flag(g_map_obj, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(g_map_obj, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_pos(g_map_obj, 0, 0);
    lv_obj_set_size(g_map_obj, NAV_W, NAV_H);
    lv_obj_add_event_cb(g_map_obj, on_map_draw, LV_EVENT_DRAW_MAIN, nullptr);
    lv_obj_add_event_cb(g_map_obj, on_map_double_click, LV_EVENT_DOUBLE_CLICKED, nullptr);

    // 1) 左上：转向毛玻璃卡 (8,10,222,108) r=24
    lv_obj_t* badge = make_rect(g_layer, 8, 10, 222, 108, 0x0B1018u, 24);
    glass_style(badge, 0x0B1018u, MC_GRAF, 24, LV_OPA_80);

    s_turn_icon_ti = 2;
    g_turn_icon = make_turn_icon(badge, 6, 14, 66, 68);

    g_dist_big_c = moto_make_cjk(badge, 70, 4, 148, 50, "--", MC_WHITE, 0x0B1018u, false, false,
                                 &g_dist_big_buf, &g_dist_big_stride);
    lv_obj_set_style_text_font(g_dist_big_c, &nav_smooth_40, 0);
    set_label_font(g_dist_big_c, &nav_smooth_40, 50);
    lv_label_set_long_mode(g_dist_big_c, LV_LABEL_LONG_CLIP);
    g_dist_label = nullptr;
    g_dist_prefix = nullptr;

    // 路名行（左对齐 SmoothFont 16 + CJK16 共基线）
    g_road_buf = nullptr;
    g_road_canvas = moto_make_cjk(badge, 72, 58, 146, 24, "请推送",
                                  MC_SOFT, 0x0B1018u, false, false, &g_road_buf, &g_road_stride_px);
    lv_obj_set_style_text_color(g_road_canvas, lv_color_hex(MC_SOFT), 0);

    // 过弯接近进度条（内宽 196）
    make_rect(badge, 13, 95, 196, 4, 0x202B3Bu, 2);
    g_turn_prog_fill = make_rect(badge, 13, 95, 0, 4, MP.route, 2);

    // 2) 右上：速度毛玻璃卡 (238,10,74,108) r=24
    lv_obj_t* sp_card = make_rect(g_layer, 238, 10, 74, 108, 0x0B1018u, 24);
    glass_style(sp_card, 0x0B1018u, MP.route, 24, LV_OPA_80);
    lv_obj_set_style_border_color(sp_card, lv_color_hex(MP.route), 0);
    lv_obj_set_style_border_opa(sp_card, LV_OPA_60, 0);
    g_sp_card_obj = sp_card;
    g_speed_dial = nullptr;  // 矩形重排：去掉圆屏 270° 弧表，改极简大数字 + 底部速度条
    g_speed_num_c = moto_make_cjk(sp_card, 2, 14, 70, 42, "0", MC_WHITE, 0x0B1018u, true, false,
                                  &g_speed_num_buf, &g_speed_num_stride);
    set_label_font(g_speed_num_c, &nav_smooth_30, 42);
    moto_make_cjk(sp_card, 2, 58, 70, 22, "km/h", MC_QUIET, 0x0B1018u, true, false, nullptr, nullptr);
    make_rect(sp_card, 11, 95, 52, 4, 0x202B3Bu, 2);
    g_speed_bar_fill = make_rect(sp_card, 11, 95, 0, 4, MP.route, 2);

    // 3) 第二排：海拔与温度胶囊加宽到 296（'1234m' 实测 84px 给 92px 标签，绝不把 'm' 裁成 'n'）
    lv_obj_t* alt_strip = make_rect(g_layer, 8, 126, 296, 34, 0x0B1018u, 17);
    glass_style(alt_strip, 0x0B1018u, MC_GRAF, 17, LV_OPA_80);
    moto_make_cjk(alt_strip, 12, 3, 38, 28, "海拔", MC_QUIET, 0x0B1018u, false, false, nullptr, nullptr);
    g_alt_val_c = moto_make_cjk(alt_strip, 52, 2, 92, 30, "--", MC_WHITE, 0x0B1018u, false, true, nullptr, nullptr);
    set_label_font(g_alt_val_c, &nav_smooth_22, 30);
    lv_label_set_long_mode(g_alt_val_c, LV_LABEL_LONG_CLIP);
    make_rect(alt_strip, 150, 9, 2, 16, 0x2A3648u, 1);
    moto_make_cjk(alt_strip, 160, 3, 38, 28, "温度", MC_QUIET, 0x0B1018u, false, false, nullptr, nullptr);
    g_temp_val_c = moto_make_cjk(alt_strip, 200, 2, 92, 30, "--", MC_AMBER, 0x0B1018u, false, true, nullptr, nullptr);
    set_label_font(g_temp_val_c, &nav_smooth_22, 30);
    lv_label_set_long_mode(g_temp_val_c, LV_LABEL_LONG_CLIP);
    g_alt_card_obj = alt_strip;
    g_temp_card_obj = nullptr;

    g_telem_canvas = nullptr;
    g_telem_buf = nullptr;

    // 4) 底行第一排 y=392：行程 ETA 毛玻璃胶囊 + 桌面按钮
    lv_obj_t* eta_card = make_rect(g_layer, 8, 392, 228, 46, 0x0B1018u, 23);
    glass_style(eta_card, 0x0B1018u, MC_GRAF, 23, LV_OPA_80);
    g_eta_buf = nullptr;
    g_eta_c = moto_make_cjk(eta_card, 12, 3, 200, 24, "等待手机连接",
                            MC_WHITE, 0x0B1018u, false, true, &g_eta_buf, &g_eta_stride);
    make_rect(eta_card, 14, 33, 200, 5, 0x202B3Bu, 2);
    g_prog_fill = make_rect(eta_card, 14, 33, 0, 5, MP.route, 2);
    g_dot = make_rect(eta_card, 214, 9, 8, 8, MC_AMBER, LV_RADIUS_CIRCLE);
    lv_obj_remove_flag(g_dot, LV_OBJ_FLAG_CLICKABLE);

    g_nav_home_btn = make_rect(g_layer, 244, 392, 68, 46, 0x0B1018u, 23);
    glass_style(g_nav_home_btn, 0x0B1018u, MP.route, 23, LV_OPA_80);
    lv_obj_set_style_border_color(g_nav_home_btn, lv_color_hex(MP.route), 0);
    lv_obj_t* hl = moto_make_cjk(g_nav_home_btn, 0, 8, 68, 28, "桌面", MP.route, 0x0B1018u, true, true, nullptr, nullptr);
    lv_obj_set_style_text_color(hl, lv_color_hex(MP.route), 0);

    // 5) 底行第二排 y=444：朝向 / 全览 / 3D透视切换 / 地图主题 / 罗盘圆钮
    g_orient_pill = make_rect(g_layer, 8, 444, 74, 30, 0x0B1018u, 15);
    glass_style(g_orient_pill, 0x0B1018u, MC_GRAF, 15, LV_OPA_80);
    g_orient_lab = moto_make_cjk(g_orient_pill, 2, 1, 70, 28, "北朝上",
                                 MP.route, 0x0B1018u, true, true, &g_orient_buf, &g_orient_stride);
    g_orient_dirty = true;

    g_overview_btn = make_rect(g_layer, 86, 444, 52, 30, 0x0B1018u, 15);
    glass_style(g_overview_btn, 0x0B1018u, MC_GRAF, 15, LV_OPA_80);
    lv_obj_add_flag(g_overview_btn, LV_OBJ_FLAG_CLICKABLE);
    g_overview_lab = moto_make_cjk(g_overview_btn, 2, 1, 48, 28, "全览",
                                   MC_WHITE, 0x0B1018u, true, true, &g_ov_buf, &g_ov_stride);
    g_overview_dirty = true;

    g_map_3d_btn = make_rect(g_layer, 142, 444, 46, 30, MP.route, 15);
    glass_style(g_map_3d_btn, MP.route, MP.route, 15, LV_OPA_90);
    g_map_3d_lab = moto_make_cjk(g_map_3d_btn, 2, 1, 42, 28, "3D",
                                 0xFFFFFFu, 0x0B1018u, true, true, nullptr, nullptr);
    g_map_3d_dirty = true;

    g_map_theme_btn = make_rect(g_layer, 192, 444, 78, 30, 0x0B1018u, 15);
    glass_style(g_map_theme_btn, 0x0B1018u, MP.route, 15, LV_OPA_80);
    lv_obj_set_style_border_color(g_map_theme_btn, lv_color_hex(MP.route), 0);
    lv_obj_set_style_border_opa(g_map_theme_btn, LV_OPA_80, 0);
    g_map_theme_lab = moto_make_cjk(g_map_theme_btn, 2, 1, 74, 28, MP.name,
                                    MC_WHITE, 0x0B1018u, true, true, nullptr, nullptr);
    lv_obj_add_flag(g_map_theme_btn, LV_OBJ_FLAG_HIDDEN); // 风格只在手机 APP 选

    g_orient_btn = make_rect(g_layer, 274, 442, 34, 34, 0x0B1018u, LV_RADIUS_CIRCLE);
    glass_style(g_orient_btn, 0x0B1018u, MC_GRAF, LV_RADIUS_CIRCLE, LV_OPA_80);
    lv_obj_set_style_border_opa(g_orient_btn, LV_OPA_80, 0);
    lv_obj_add_event_cb(g_orient_btn, on_orient_compass_draw, LV_EVENT_DRAW_MAIN, nullptr);

    // 缩放圆钮（右侧 y=198 / 238，避开上下胶囊）
    make_zoom_btn(g_layer, 276, 198, "+", 1);
    make_zoom_btn(g_layer, 276, 238, "-", -1);

    // 比例尺（左下玻璃小胶囊内）
    lv_obj_t* sc_bg = make_rect(g_layer, 8, 310, 90, 26, 0x0B1018u, 13);
    glass_style(sc_bg, 0x0B1018u, MC_GRAF, 13, LV_OPA_80);
    g_scale_lab = moto_make_cjk(g_layer, 14, 312, 76, 20, "50m",
                                MC_SOFT, 0x0B1018u, false, false, &g_scale_buf, &g_scale_stride);
    lv_obj_remove_flag(g_scale_lab, LV_OBJ_FLAG_CLICKABLE);
    make_rect(g_layer, 14, 330, 2, 5, MC_SOFT, 1);
    g_scale_line = make_rect(g_layer, 14, 334, 46, 2, MC_SOFT, 1);
    g_scale_tick2 = make_rect(g_layer, 58, 330, 2, 5, MC_SOFT, 1);

    // 未连接提示胶囊（悬浮于地图中部偏上，避开比例尺与车道栏）
    g_tip_pill = make_rect(g_layer, 24, 206, 244, 34, 0x0B1018u, 17);
    glass_style(g_tip_pill, 0x0B1018u, MP.route, 17, LV_OPA_80);
    lv_obj_set_style_border_color(g_tip_pill, lv_color_hex(MP.route), 0);
    moto_make_cjk(g_tip_pill, 4, 3, 236, 28, "请用手机网页开始推送", MC_WHITE, 0x0B1018u, true, true, nullptr, nullptr);
    lv_obj_add_flag(g_tip_pill, LV_OBJ_FLAG_HIDDEN);

    build_music_layer(scr);
    lv_obj_add_flag(g_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_layer, -1);
    g_ready = true;
    ESP_LOGI(TAG, "nav layer built (esp32_Navigation full-screen themed map, glass capsules, SmoothFont)");
}

// ---------------------------------------------------------------------------
// 刷新仪表盘控件（仅在数值/内容变化时更新，减少重绘）
// ---------------------------------------------------------------------------
static void set_label_if_changed(lv_obj_t* lab, const char* s) {
    if (lab && strcmp(lv_label_get_text(lab), s) != 0) lv_label_set_text(lab, s);
}

static void update_nav_widgets(const NavData& d) {
    if (g_map_preset_idx < 0 || g_map_preset_idx >= MAP_PRESET_N) g_map_preset_idx = 0;
    const MapPreset& MP = kMapPresets[g_map_preset_idx];

    int ti = turn_index(d.turn);
    bool near_turn = (d.phone_data && ti != 2 && ti != 4 && d.dist <= 300);
    if (ti != g_last_arrow || near_turn != s_turn_near) {
        g_last_arrow = ti;
        s_turn_icon_ti = ti;
        s_turn_near = near_turn;
        if (g_turn_icon) lv_obj_invalidate(g_turn_icon);
    }
    static int last_tpw = -1;
    int tpw = (d.phone_data && ti != 2 && ti != 4) ? (int)(196.0f * (1.0f - (float)(d.dist > 1000 ? 1000 : (d.dist < 0 ? 0 : d.dist)) / 1000.0f)) : 0;
    if (tpw < 0) tpw = 0;
    if (tpw > 196) tpw = 196;
    if (tpw != last_tpw && g_turn_prog_fill) {
        last_tpw = tpw;
        lv_obj_set_width(g_turn_prog_fill, tpw);
    }

    if (g_overview_dirty) {
        g_overview_dirty = false;
        moto_canvas_text(g_overview_lab, g_ov_buf, g_ov_stride, 58, 28, 0x0B1018u,
                         g_overview ? "跟随" : "全览", g_overview ? MP.route : MC_WHITE, true, true);
        if (g_overview_btn) {
            lv_obj_set_style_border_color(g_overview_btn, lv_color_hex(g_overview ? MP.route : MC_GRAF), 0);
            lv_obj_set_style_border_opa(g_overview_btn, LV_OPA_80, 0);
        }
    }

    if (g_orient_dirty) {
        g_orient_dirty = false;
        moto_canvas_text(g_orient_lab, g_orient_buf, g_orient_stride, 70, 28, 0x0B1018u,
                         g_north_up ? "北朝上" : "车头朝上", MP.route, true, true);
        if (g_orient_lab) lv_obj_set_style_text_color(g_orient_lab, lv_color_hex(MP.route), 0);
        if (g_orient_btn) lv_obj_invalidate(g_orient_btn);
    }

    if (g_map_3d_dirty) {
        g_map_3d_dirty = false;
        if (g_map_3d_lab) {
            set_label_if_changed(g_map_3d_lab, g_map_3d ? "3D" : "2D");
            lv_obj_set_style_text_color(g_map_3d_lab, lv_color_hex(g_map_3d ? 0xFFFFFFu : MP.route), 0);
        }
        if (g_map_3d_btn) {
            lv_obj_set_style_bg_color(g_map_3d_btn, lv_color_hex(g_map_3d ? MP.route : 0x0B1018u), 0);
            lv_obj_set_style_bg_opa(g_map_3d_btn, LV_OPA_COVER, 0);
            lv_obj_set_style_bg_color(g_map_3d_btn, lv_color_hex(g_map_3d ? MP.route : 0x0B1018u), LV_STATE_PRESSED);
            lv_obj_set_style_border_color(g_map_3d_btn, lv_color_hex(g_map_3d ? MP.route : MC_GRAF), 0);
        }
        if (g_map_obj) lv_obj_invalidate(g_map_obj);
    }

    // 大号 SmoothFont 抗锯齿距离读数（SF40）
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
    if (strcmp(ds, last_ds) != 0) {
        snprintf(last_ds, sizeof(last_ds), "%s", ds);
        set_label_if_changed(g_dist_big_c, ds);
        bool wide40 = (strlen(ds) <= 4 || strcmp(ds, "--") == 0 || (strlen(ds) == 5 && strchr(ds, '.') != nullptr));
        set_label_font(g_dist_big_c, wide40 ? &nav_smooth_40 : &nav_smooth_30, 50);
    }

    // 转向副行：转向词 + 中文路名（统一 SmoothFont + CJK16 同基线，字色统一柔和亮白）
    static const char* const kTurnCn[17] = {"右转", "左转", "直行", "掉头", "到达", "左前", "右前", "左后", "右后", "右掉头", "环岛", "靠左", "靠右", "途经", "收费站", "服务区", "隧道"};
    const char* tc = d.phone_data ? kTurnCn[(ti >= 0 && ti < 17) ? ti : 2] : "";
    const char* road = (d.phone_data && d.road[0]) ? d.road : (d.phone_data ? "" : "请推送");
    if (g_road_canvas) {
        char rb[160];
        snprintf(rb, sizeof(rb), "%s%s%s", tc, (tc[0] && road[0]) ? " " : "", road);
        set_label_if_changed(g_road_canvas, rb);
        lv_obj_set_style_text_color(g_road_canvas, lv_color_hex(near_turn ? MP.route : MC_SOFT), 0);
    }

    // 速度读数与底部速度条
    int spd = (d.phone_data && d.speed > 0) ? d.speed : 0;
    if (spd > 199) spd = 199;
    g_speed_val = spd;
    char sb_cur[12];
    snprintf(sb_cur, sizeof(sb_cur), "%d", spd);
    set_label_if_changed(g_speed_num_c, sb_cur);
    if (g_speed_bar_fill) {
        int bw = spd * 52 / 180;
        if (bw < 0) bw = 0;
        if (bw > 52) bw = 52;
        if (lv_obj_get_width(g_speed_bar_fill) != bw) lv_obj_set_width(g_speed_bar_fill, bw);
    }

    // 剩余里程 / ETA 行
    static char last_eta[64] = "";
    char eb[64];
    if (d.phone_data && d.rem_m > 0) {
        int km10 = (int)((d.rem_m + 50) / 100);
        int mins = (int)((d.rem_s + 30) / 60);
        if (mins >= 60) snprintf(eb, sizeof(eb), "余%d.%dkm 约%d小时%d分", km10 / 10, km10 % 10, mins / 60, mins % 60);
        else snprintf(eb, sizeof(eb), "余%d.%dkm 约%d分", km10 / 10, km10 % 10, mins);
    } else if (d.phone_data && d.eta[0]) {
        snprintf(eb, sizeof(eb), "%s 到达", d.eta);
    } else if (d.phone_data) {
        strcpy(eb, "已接近目的地");
    } else {
        strcpy(eb, "等待手机连接");
    }
    if (strcmp(eb, last_eta) != 0 && g_eta_c) {
        snprintf(last_eta, sizeof(last_eta), "%s", eb);
        set_label_if_changed(g_eta_c, eb);
        lv_obj_set_style_text_color(g_eta_c, lv_color_hex(d.phone_data ? MC_WHITE : MC_QUIET), 0);
    }

    // 行程进度条（内宽 200）
    static int last_prog_w = -1;
    int pw = d.phone_data ? (int)((200 * (int)d.progress) / 100) : 0;
    if (d.phone_data && pw < 4 && d.progress > 0) pw = 4;
    if (pw != last_prog_w && g_prog_fill) {
        last_prog_w = pw;
        lv_obj_set_width(g_prog_fill, pw);
    }

    int dot_state = d.phone_data ? 1 : 0;
    if (dot_state != g_last_dot_state && g_dot) {
        g_last_dot_state = dot_state;
        lv_obj_set_style_bg_color(g_dot, lv_color_hex(dot_state ? MC_GREEN : MC_AMBER), 0);
    }

    if (g_tip_pill) {
        if (!d.phone_data) lv_obj_remove_flag(g_tip_pill, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(g_tip_pill, LV_OBJ_FLAG_HIDDEN);
    }

    // 海拔 / 温度独立胶囊读数（车机缺少的环境数据重点呈现）
    static char last_alt[24] = "", last_tmp[24] = "";
    char ab[24], tb[24];
    bool alt_approx = false;
    if (d.phone_data && d.alt > -150 && d.alt < 9000) {
        snprintf(ab, sizeof(ab), "%dm", d.alt);
    } else {
        int da = 0; bool ap = false;
        if (get_display_alt(da, ap)) snprintf(ab, sizeof(ab), "%dm", da);
        else strcpy(ab, "--");
    }
    (void)alt_approx;
    if (d.has_temp) {
        snprintf(tb, sizeof(tb), "%d°C", d.temp);
    } else {
        bool wok = false; int wt10 = 0;
        portENTER_CRITICAL(&g_w_lock);
        wok = g_w.valid; wt10 = g_w.temp_c10;
        portEXIT_CRITICAL(&g_w_lock);
        if (wok) snprintf(tb, sizeof(tb), "%d°C", (wt10 + (wt10 >= 0 ? 5 : -5)) / 10);
        else strcpy(tb, "--");
    }
    if (strcmp(ab, last_alt) != 0) {
        snprintf(last_alt, sizeof(last_alt), "%s", ab);
        set_label_if_changed(g_alt_val_c, ab);
        if (g_alt_val_c) lv_obj_set_style_text_color(g_alt_val_c, lv_color_hex(d.phone_data ? MC_WHITE : MC_SOFT), 0);
    }
    if (strcmp(tb, last_tmp) != 0) {
        snprintf(last_tmp, sizeof(last_tmp), "%s", tb);
        set_label_if_changed(g_temp_val_c, tb);
        if (g_temp_val_c) lv_obj_set_style_text_color(g_temp_val_c, lv_color_hex(strcmp(tb, "--") != 0 ? MC_AMBER : MC_QUIET), 0);
    }

    // 比例尺（宽 34..68px，保持在比例尺胶囊内）
    static int last_bar_px = -1;
    int bar_px = (int)(g_scale_m * g_cur_ppm + 0.5f);
    if (bar_px < 12) bar_px = 12;
    if (bar_px > 66) bar_px = 66;
    const int kScaleM[] = {10, 20, 50, 100, 200, 500, 1000};
    for (int k = 0; k < 7; k++) {
        int cand = (int)(kScaleM[k] * g_cur_ppm + 0.5f);
        if (cand >= 30 && cand <= 62) { bar_px = cand; g_scale_m = kScaleM[k]; break; }
    }
    if (bar_px != last_bar_px) {
        last_bar_px = bar_px;
        if (g_scale_line) lv_obj_set_width(g_scale_line, bar_px);
        if (g_scale_tick2) lv_obj_set_x(g_scale_tick2, 14 + bar_px - 2);
        if (g_scale_lab) {
            char sl[16];
            if (g_scale_m >= 1000) snprintf(sl, sizeof(sl), "%dkm", g_scale_m / 1000);
            else snprintf(sl, sizeof(sl), "%dm", g_scale_m);
            set_label_if_changed(g_scale_lab, sl);
        }
    }
}


// ---------------------------------------------------------------------------
// 220ms Ease-Out 推屏动画（PageRouter showPageAnimated 矩形重排）与倾角/G 值页
// ---------------------------------------------------------------------------
static void push_layer_from(lv_obj_t* o, int from_x, int from_y) {
    if (!o) return;
    lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(o, -1);
    lv_obj_set_pos(o, from_x, from_y);
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, o);
    lv_anim_set_values(&a, from_x, 0);
    lv_anim_set_duration(&a, 220);
    lv_anim_set_exec_cb(&a, (lv_anim_exec_xcb_t)lv_obj_set_x);
    lv_anim_set_path_cb(&a, lv_anim_path_ease_out);
    lv_anim_start(&a);
    if (from_y != 0) {
        lv_anim_init(&a);
        lv_anim_set_var(&a, o);
        lv_anim_set_values(&a, from_y, 0);
        lv_anim_set_duration(&a, 220);
        lv_anim_set_exec_cb(&a, (lv_anim_exec_xcb_t)lv_obj_set_y);
        lv_anim_set_path_cb(&a, lv_anim_path_ease_out);
        lv_anim_start(&a);
    }
}

static void cycle_map_theme(void) {
    // 风格选择已完全移至手机 APP（BLE cfg th 下发），副屏按钮不再循环切换
    (void)MAP_PRESET_N;
    return;
    g_map_preset_idx = (g_map_preset_idx + 1) % MAP_PRESET_N;
    Settings st("nav_ui", true);
    st.SetInt("map_th", g_map_preset_idx);
    const MapPreset& P = kMapPresets[g_map_preset_idx];
    if (g_map_theme_lab) lv_label_set_text(g_map_theme_lab, P.name);
    if (g_map_theme_btn) {
        lv_obj_set_style_border_color(g_map_theme_btn, lv_color_hex(P.route), 0);
        lv_obj_set_style_border_color(g_map_theme_btn, lv_color_hex(P.route), LV_STATE_PRESSED);
        lv_obj_set_style_border_opa(g_map_theme_btn, LV_OPA_80, 0);
    }
    if (g_map_card) lv_obj_set_style_bg_color(g_map_card, lv_color_hex(P.block), 0);
    if (g_set_theme_btn) lv_obj_set_style_border_color(g_set_theme_btn, lv_color_hex(P.route), 0);
    if (g_set_theme_lbl) lv_label_set_text(g_set_theme_lbl, P.name);
    if (g_map_obj) lv_obj_invalidate(g_map_obj);
    g_map_dirty = true;
    ESP_LOGI(TAG, "map theme switch -> %s (idx=%d)", P.name, g_map_preset_idx);
}

// ---------------------------------------------------------------------------
// 车载天气三页屏（横屏 480x320 独立覆盖层，曜石黑微光 + SmoothFont + 主题色）
// ---------------------------------------------------------------------------
static const char* wind_dir_cn(int deg) {
    static const char* const d[8] = {"北风", "东北风", "东风", "东南风", "南风", "西南风", "西风", "西北风"};
    int k = ((deg % 360) + 360) % 360;
    return d[((k + 22) / 45) % 8];
}

static const char* weather_icon_char(int icon) {
    static const char* const t[8] = {"晴", "晴", "云", "阴", "雾", "雨", "雷", "雪"};
    if (icon < 0 || icon > 7) icon = 3;
    return t[icon];
}

static int c10_round_int(int c10) {
    return c10 >= 0 ? (c10 + 5) / 10 : (c10 - 5) / 10;
}

static uint32_t aqi_color_hex(int aqi) {
    if (aqi < 0) return 0x64748Bu;
    if (aqi <= 50) return 0x00C96Bu;
    if (aqi <= 100) return 0xD8B400u;
    if (aqi <= 150) return 0xF97316u;
    if (aqi <= 200) return 0xEF4444u;
    if (aqi <= 300) return 0xA855F7u;
    return 0x7F1D1Du;
}

static const char* aqi_level_short(int aqi) {
    if (aqi < 0) return "--";
    if (aqi <= 50) return "优";
    if (aqi <= 100) return "良";
    if (aqi <= 150) return "轻度";
    if (aqi <= 200) return "中度";
    if (aqi <= 300) return "重度";
    return "严重";
}

static uint32_t alert_color_hex(int lvl) {
    switch (lvl) {
        case 1: return 0x3B82F6u;
        case 2: return 0xEAB308u;
        case 3: return 0xF97316u;
        case 4: return 0xEF4444u;
        default: return MC_ICE;
    }
}

static void utf8_trim_partial(char* s) {
    if (!s) return;
    size_t n = strlen(s);
    if (n == 0) return;
    size_t i = n - 1;
    while (i > 0 && ((unsigned char)s[i] & 0xC0u) == 0x80u) i--;
    unsigned char c = (unsigned char)s[i];
    size_t need = 1;
    if ((c & 0x80u) == 0) need = 1;
    else if ((c & 0xE0u) == 0xC0u) need = 2;
    else if ((c & 0xF0u) == 0xE0u) need = 3;
    else if ((c & 0xF8u) == 0xF0u) need = 4;
    if (n - i < need) s[i] = '\0';
}

static void draw_cloud_shape(lv_layer_t* layer, float cx, float cy, float sc, uint32_t hex) {
    map_fill_rect(layer, (int32_t)(cx - 22 * sc), (int32_t)(cy - 2 * sc), (int32_t)(44 * sc), (int32_t)(14 * sc), (int)(7 * sc), hex, LV_OPA_COVER);
    map_disc(layer, hex, LV_OPA_COVER, cx - 10 * sc, cy - 4 * sc, 22 * sc);
    map_disc(layer, hex, LV_OPA_COVER, cx + 4 * sc, cy - 9 * sc, 28 * sc);
    map_disc(layer, hex, LV_OPA_COVER, cx + 14 * sc, cy - 2 * sc, 19 * sc);
}

static void draw_sun_shape(lv_layer_t* layer, float cx, float cy, float r, uint32_t hex) {
    for (int i = 0; i < 8; i++) {
        float a = (float)i * 0.7853982f;
        float ca = cosf(a), sa = sinf(a);
        map_line_seg(layer, hex, LV_OPA_COVER, 3, cx + ca * (r + 5.0f), cy + sa * (r + 5.0f),
                     cx + ca * (r + 11.0f), cy + sa * (r + 11.0f));
    }
    map_disc(layer, hex, LV_OPA_COVER, cx, cy, r * 2.0f);
}

// 纯软件像素光栅化到 RGB565 canvas（不依赖 DRAW_MAIN 回调，保证底栏图标必显示）
static void sw_px(uint16_t* d, int st, int w, int h, int x, int y, uint16_t c) {
    if (!d || x < 0 || y < 0 || x >= w || y >= h) return;
    d[(size_t)y * st + x] = c;
}

static void sw_disc(uint16_t* d, int st, int w, int h, float cx, float cy, float r, uint16_t c) {
    if (!d || r <= 0) return;
    int x0 = (int)floorf(cx - r - 1), x1 = (int)ceilf(cx + r + 1);
    int y0 = (int)floorf(cy - r - 1), y1 = (int)ceilf(cy + r + 1);
    float rr = r * r;
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            float dx = (x + 0.5f) - cx, dy = (y + 0.5f) - cy;
            if (dx * dx + dy * dy <= rr) sw_px(d, st, w, h, x, y, c);
        }
    }
}

static void sw_seg(uint16_t* d, int st, int w, int h, float x0, float y0, float x1, float y1, float t, uint16_t c) {
    if (!d) return;
    float r = t * 0.5f, r2 = r * r;
    float minx = fminf(x0, x1) - r - 1, maxx = fmaxf(x0, x1) + r + 1;
    float miny = fminf(y0, y1) - r - 1, maxy = fmaxf(y0, y1) + r + 1;
    float vx = x1 - x0, vy = y1 - y0, len2 = vx * vx + vy * vy;
    for (int y = (int)floorf(miny); y <= (int)ceilf(maxy); ++y) {
        for (int x = (int)floorf(minx); x <= (int)ceilf(maxx); ++x) {
            float px = (x + 0.5f) - x0, py = (y + 0.5f) - y0;
            float u = len2 > 0.0001f ? (px * vx + py * vy) / len2 : 0.0f;
            if (u < 0) u = 0; else if (u > 1) u = 1;
            float dx = px - u * vx, dy = py - u * vy;
            if (dx * dx + dy * dy <= r2) sw_px(d, st, w, h, x, y, c);
        }
    }
}

static void sw_tri(uint16_t* d, int st, int w, int h, float x0, float y0, float x1, float y1, float x2, float y2, uint16_t c) {
    if (!d) return;
    int bx0 = (int)floorf(fminf(x0, fminf(x1, x2))), bx1 = (int)ceilf(fmaxf(x0, fmaxf(x1, x2)));
    int by0 = (int)floorf(fminf(y0, fminf(y1, y2))), by1 = (int)ceilf(fmaxf(y0, fmaxf(y1, y2)));
    auto edge = [](float ax, float ay, float bx, float by, float px, float py) {
        return (bx - ax) * (py - ay) - (by - ay) * (px - ax);
    };
    for (int y = by0; y <= by1; ++y) {
        for (int x = bx0; x <= bx1; ++x) {
            float px = x + 0.5f, py = y + 0.5f;
            float e1 = edge(x0, y0, x1, y1, px, py);
            float e2 = edge(x1, y1, x2, y2, px, py);
            float e3 = edge(x2, y2, x0, y0, px, py);
            if ((e1 >= 0 && e2 >= 0 && e3 >= 0) || (e1 <= 0 && e2 <= 0 && e3 <= 0))
                sw_px(d, st, w, h, x, y, c);
        }
    }
}

static void sw_rect(uint16_t* d, int st, int w, int h, float x0, float y0, float x1, float y1, uint16_t c) {
    for (int y = (int)floorf(y0); y < (int)ceilf(y1); ++y) {
        for (int x = (int)floorf(x0); x < (int)ceilf(x1); ++x) {
            float px = x + 0.5f, py = y + 0.5f;
            if (px >= x0 && px <= x1 && py >= y0 && py <= y1) sw_px(d, st, w, h, x, y, c);
        }
    }
}

static void sw_cloud(uint16_t* d, int st, int w, int h, float cx, float cy, float sc, uint16_t c) {
    sw_rect(d, st, w, h, cx - 10 * sc, cy - 1 * sc, cx + 10 * sc, cy + 5.5f * sc, c);
    sw_disc(d, st, w, h, cx - 5.5f * sc, cy - 0.5f * sc, 5.2f * sc, c);
    sw_disc(d, st, w, h, cx + 1.0f * sc, cy - 3.8f * sc, 6.8f * sc, c);
    sw_disc(d, st, w, h, cx + 6.8f * sc, cy - 0.5f * sc, 4.6f * sc, c);
}

static void sw_fill_bg(uint16_t* d, int st, int w, int h, uint16_t bg) {
    if (!d) return;
    for (int y = 0; y < h; ++y) {
        uint16_t* row = d + (size_t)y * st;
        for (int x = 0; x < w; ++x) row[x] = bg;
    }
}

static void sw_draw_weather_icon(uint16_t* d, int st, int w, int h, int ic) {
    uint16_t bg = mc565(0x0E1520u), gold = mc565(0xFFC53Du), moon = mc565(0xFFE58Fu);
    uint16_t ice = mc565(0x38BDF8u), wht = mc565(0xE2E8F0u), gry = mc565(0xCBD5E1u);
    uint16_t gry2 = mc565(0x94A3B8u), bolt = mc565(0xFACC15u), snow = mc565(0xBAE6FDu);
    sw_fill_bg(d, st, w, h, bg);
    if (ic < 0 || ic > 7) ic = 3;
    if (ic == 0) {
        for (int k = 0; k < 8; k++) {
            float a = (float)k * 0.7853982f, ca = cosf(a), sa = sinf(a);
            sw_seg(d, st, w, h, 14 + ca * 7.5f, 14 + sa * 7.5f, 14 + ca * 11.5f, 14 + sa * 11.5f, 1.8f, gold);
        }
        sw_disc(d, st, w, h, 14, 14, 6.2f, gold);
    } else if (ic == 1) {
        sw_disc(d, st, w, h, 13, 14, 8.8f, moon);
        sw_disc(d, st, w, h, 17.2f, 10.8f, 7.6f, bg);
        sw_disc(d, st, w, h, 6, 6, 1.4f, moon);
        sw_disc(d, st, w, h, 21.5f, 5.5f, 1.3f, moon);
    } else if (ic == 2) {
        for (int k = 0; k < 8; k++) {
            float a = (float)k * 0.7853982f, ca = cosf(a), sa = sinf(a);
            sw_seg(d, st, w, h, 19 + ca * 5.2f, 7.5f + sa * 5.2f, 19 + ca * 6.8f, 7.5f + sa * 6.8f, 1.4f, gold);
        }
        sw_disc(d, st, w, h, 19, 7.5f, 4.5f, gold);
        sw_cloud(d, st, w, h, 12.5f, 16.5f, 0.95f, wht);
    } else if (ic == 3) {
        sw_cloud(d, st, w, h, 14, 14.5f, 1.1f, gry);
    } else if (ic == 4) {
        sw_cloud(d, st, w, h, 14, 10.5f, 0.88f, gry2);
        sw_seg(d, st, w, h, 5, 18.5f, 23, 18.5f, 1.8f, gry);
        sw_seg(d, st, w, h, 7, 23, 21, 23, 1.8f, gry);
    } else if (ic == 5) {
        sw_cloud(d, st, w, h, 14, 11.5f, 0.95f, gry);
        for (int k = 0; k < 3; k++)
            sw_seg(d, st, w, h, 8 + k * 6.0f, 19, 6 + k * 6.0f, 25, 2.0f, ice);
    } else if (ic == 6) {
        sw_cloud(d, st, w, h, 14, 10, 0.95f, gry2);
        sw_tri(d, st, w, h, 15, 15.5f, 9.5f, 21.5f, 14, 21.5f, bolt);
        sw_tri(d, st, w, h, 13.5f, 20, 18.5f, 20, 10.5f, 26.5f, bolt);
    } else {
        sw_cloud(d, st, w, h, 14, 10.5f, 0.95f, wht);
        sw_disc(d, st, w, h, 7.5f, 20, 2.0f, snow);
        sw_disc(d, st, w, h, 14, 23, 2.0f, snow);
        sw_disc(d, st, w, h, 20.5f, 20, 2.0f, snow);
    }
}

static void sw_draw_landmark_icon(uint16_t* d, int st, int w, int h) {
    uint16_t bg = mc565(0x0E1520u), gold = mc565(0xFFC53Du), ice = mc565(0x38BDF8u);
    sw_fill_bg(d, st, w, h, bg);
    // 小蛮腰式地标塔剪影（竖屏 22x28）：塔尖 + 顶环 + 双曲腰线 + 交叉桁架 + 底盘
    sw_seg(d, st, w, h, 11, 1.5f, 11, 5.5f, 2.0f, gold);
    sw_rect(d, st, w, h, 7.5f, 5.5f, 14.5f, 7.0f, gold);
    const float lx[5] = {5.5f, 7.2f, 8.6f, 7.4f, 4.2f};
    const float ly[5] = {8, 12, 16, 20.5f, 25.5f};
    const float rx[5] = {16.5f, 14.8f, 13.4f, 14.6f, 17.8f};
    for (int i = 0; i < 4; i++) {
        sw_seg(d, st, w, h, lx[i], ly[i], lx[i + 1], ly[i + 1], 2.1f, gold);
        sw_seg(d, st, w, h, rx[i], ly[i], rx[i + 1], ly[i + 1], 2.1f, gold);
    }
    sw_seg(d, st, w, h, 5.8f, 10, 14.3f, 14, 1.2f, ice);
    sw_seg(d, st, w, h, 16.2f, 10, 7.7f, 14, 1.2f, ice);
    sw_seg(d, st, w, h, 7.8f, 14.5f, 14.2f, 20.5f, 1.2f, ice);
    sw_seg(d, st, w, h, 14.2f, 14.5f, 7.8f, 20.5f, 1.2f, ice);
    sw_seg(d, st, w, h, 7.8f, 21.5f, 12.0f, 24.5f, 1.2f, ice);
    sw_seg(d, st, w, h, 14.2f, 21.5f, 10.0f, 24.5f, 1.2f, ice);
    sw_rect(d, st, w, h, 7.6f, 15.2f, 14.4f, 16.6f, gold);
    sw_rect(d, st, w, h, 2.5f, 25.0f, 19.5f, 26.8f, gold);
}

static void draw_lch_w_icons(int wic, bool force) {
    if (wic < 0 || wic > 7) wic = 3;
    if (g_lch_w_ic && g_lch_w_ic_buf && (force || wic != s_lch_w_icon_cur)) {
        s_lch_w_icon_cur = wic;
        sw_draw_weather_icon((uint16_t*)g_lch_w_ic_buf, g_lch_w_ic_stride > 0 ? g_lch_w_ic_stride : 28, 28, 28, wic);
        lv_obj_invalidate(g_lch_w_ic);
    }
    if (g_lch_w_lmk_ic && g_lch_w_lmk_buf && (force || !s_lch_w_lmk_drawn)) {
        s_lch_w_lmk_drawn = true;
        sw_draw_landmark_icon((uint16_t*)g_lch_w_lmk_buf, g_lch_w_lmk_stride > 0 ? g_lch_w_lmk_stride : 22, 22, 28);
        lv_obj_invalidate(g_lch_w_lmk_ic);
    }
}

static void on_w_icon_draw(lv_event_t* e) {
    if (lv_event_get_code(e) != LV_EVENT_DRAW_MAIN) return;
    lv_obj_t* obj = lv_event_get_target_obj(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    if (!obj || !layer) return;
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    float cx = (float)(a.x1 + a.x2) * 0.5f, cy = (float)(a.y1 + a.y2) * 0.5f + 2.0f;
    const float S = 1.25f;
    int ic = s_w_icon_cur;
    if (ic == 0) {
        draw_sun_shape(layer, cx, cy, 15.0f * S, 0xFFC53Du);
    } else if (ic == 1) {
        map_disc(layer, 0xFFE58Fu, LV_OPA_COVER, cx, cy, 36.0f * S);
        map_disc(layer, 0x0F1520u, LV_OPA_COVER, cx + 12.0f * S, cy - 7.0f * S, 32.0f * S);
        map_disc(layer, 0xFFE58Fu, LV_OPA_COVER, cx - 22.0f * S, cy - 18.0f * S, 4.0f);
        map_disc(layer, 0xFFE58Fu, LV_OPA_COVER, cx + 20.0f * S, cy + 18.0f * S, 3.5f);
    } else if (ic == 2) {
        draw_sun_shape(layer, cx + 11.0f, cy - 11.0f, 11.0f * S, 0xFFC53Du);
        draw_cloud_shape(layer, cx - 4.0f, cy + 4.0f, S, 0xE2E8F0u);
    } else if (ic == 3) {
        draw_cloud_shape(layer, cx, cy, S, 0xCBD5E1u);
    } else if (ic == 4) {
        draw_cloud_shape(layer, cx, cy - 6.0f, S * 0.95f, 0x94A3B8u);
        for (int k = 0; k < 3; k++)
            map_line_seg(layer, 0xCBD5E1u, LV_OPA_COVER, 3, cx - 24.0f, cy + 12.0f + k * 7.0f, cx + 24.0f, cy + 12.0f + k * 7.0f);
    } else if (ic == 5) {
        draw_cloud_shape(layer, cx, cy - 8.0f, S, 0xCBD5E1u);
        for (int k = -1; k <= 1; k++)
            map_line_seg(layer, 0x38BDF8u, LV_OPA_COVER, 4, cx + k * 15.0f + 2.0f, cy + 8.0f, cx + k * 15.0f - 4.0f, cy + 25.0f);
    } else if (ic == 6) {
        draw_cloud_shape(layer, cx, cy - 10.0f, S, 0x94A3B8u);
        map_tri(layer, 0xFACC15u, LV_OPA_COVER, cx + 2, cy - 2, cx - 11, cy + 16, cx + 2, cy + 16);
        map_tri(layer, 0xFACC15u, LV_OPA_COVER, cx + 2, cy + 14, cx + 11, cy + 14, cx - 4, cy + 31);
    } else {
        draw_cloud_shape(layer, cx, cy - 8.0f, S, 0xE2E8F0u);
        for (int k = -1; k <= 1; k++) {
            map_disc(layer, 0xBAE6FDu, LV_OPA_COVER, cx + k * 16.0f, cy + 15.0f + (k == 0 ? 5.0f : 0.0f), 6.0f);
        }
    }
}

static lv_obj_t* w_card(lv_obj_t* parent, int x, int y, int w, int h) {
    lv_obj_t* c = make_rect(parent, x, y, w, h, 0x0F1520u, 20);
    glass_style(c, 0x0F1520u, MC_GRAF, 20, LV_OPA_80);
    return c;
}

static lv_obj_t* w_lbl(lv_obj_t* parent, int x, int y, int w, int h, const char* t, uint32_t col, const lv_font_t* f, bool center) {
    lv_obj_t* l = moto_make_cjk(parent, x, y, w, h, t, col, 0x0F1520u, center, false, nullptr, nullptr);
    set_label_font(l, f, h);
    return l;
}

static void build_weather_layer(lv_obj_t* scr) {
    if (g_weather_layer || !scr) return;
    g_weather_layer = make_rect(scr, 0, 0, 480, 320, 0x06090Fu, 0);
    lv_obj_set_style_border_width(g_weather_layer, 0, 0);
    lv_obj_add_event_cb(g_weather_layer, on_glow_bg_draw, LV_EVENT_DRAW_MAIN, nullptr);
    lv_obj_add_flag(g_weather_layer, LV_OBJ_FLAG_CLICKABLE);

    for (int i = 0; i < 3; i++) {
        w_pg[i] = make_rect(g_weather_layer, 0, 48, 480, 246, 0x06090Fu, 0);
        lv_obj_set_style_bg_opa(w_pg[i], LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(w_pg[i], 0, 0);
        lv_obj_remove_flag(w_pg[i], (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
    }

    // --- 第 1 页：主天气 + 湿度/风况/体感/气压 + 未来5小时 ---
    lv_obj_t* main_c = w_card(w_pg[0], 12, 2, 212, 160);
    w_icon_box = make_rect(main_c, 12, 10, 78, 78, 0x0F1520u, 16);
    lv_obj_set_style_border_width(w_icon_box, 0, 0);
    lv_obj_remove_flag(w_icon_box, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(w_icon_box, on_w_icon_draw, LV_EVENT_DRAW_MAIN, nullptr);
    w_big_temp = w_lbl(main_c, 94, 6, 112, 62, "--°", MC_WHITE, &nav_smooth_40, false);
    w_cond_lbl = w_lbl(main_c, 14, 92, 188, 32, "等待天气", MC_WHITE, &nav_smooth_22, false);
    w_hilo_lbl = w_lbl(main_c, 14, 126, 192, 24, "--", MC_QUIET, &nav_smooth_16, false);

    lv_obj_t* ch = w_card(w_pg[0], 232, 2, 112, 76);
    w_lbl(ch, 10, 4, 94, 20, "空气湿度", MC_QUIET, &nav_smooth_16, false);
    w_hum_lbl = w_lbl(ch, 10, 26, 96, 40, "--%", MC_WHITE, &nav_smooth_22, false);

    lv_obj_t* cw = w_card(w_pg[0], 352, 2, 116, 76);
    w_lbl(cw, 10, 4, 98, 20, "风力风向", MC_QUIET, &nav_smooth_16, false);
    w_wind_lbl = w_lbl(cw, 10, 28, 100, 36, "--", MC_WHITE, &nav_smooth_16, false);

    lv_obj_t* cf = w_card(w_pg[0], 232, 86, 112, 76);
    w_lbl(cf, 10, 4, 94, 20, "体感温度", MC_QUIET, &nav_smooth_16, false);
    w_feel_lbl = w_lbl(cf, 10, 30, 96, 38, "--°", MC_AMBER, &nav_smooth_22, false);

    lv_obj_t* cp = w_card(w_pg[0], 352, 86, 116, 76);
    w_lbl(cp, 10, 4, 98, 20, "大气压强", MC_QUIET, &nav_smooth_16, false);
    w_pres_lbl = w_lbl(cp, 10, 30, 98, 38, "----", MC_WHITE, &nav_smooth_22, false);

    lv_obj_t* hc = w_card(w_pg[0], 12, 170, 456, 68);
    for (int i = 0; i < 5; i++) {
        int x = 4 + i * 91;
        if (i > 0) make_rect(hc, x - 4, 12, 1, 44, 0x202B3Bu, 0);
        w_h_time[i] = w_lbl(hc, x, 2, 86, 20, "--:--", MC_QUIET, &nav_smooth_12, true);
        w_h_temp[i] = w_lbl(hc, x, 21, 86, 28, "--°", MC_WHITE, &nav_smooth_22, true);
        w_h_prob[i] = w_lbl(hc, x, 46, 86, 20, "", MC_ICE, &nav_smooth_16, true);
    }

    // --- 第 2 页：15~60 分钟短时降水柱状图 + AQI / PM2.5 / PM10 ---
    lv_obj_t* pc = w_card(w_pg[1], 12, 2, 456, 126);
    w_p_desc = w_lbl(pc, 14, 6, 428, 24, "短时降水 · 未来 15~60 分钟", MC_WHITE, &nav_smooth_16, false);
    w_p_now = w_lbl(pc, 14, 30, 428, 24, "--", MC_ICE, &nav_smooth_16, false);
    static const char* const p_titles[4] = {"15分", "30分", "45分", "60分"};
    for (int j = 0; j < 4; j++) {
        int cx = 62 + j * 108;
        lv_obj_t* track = make_rect(pc, cx - 17, 62, 34, 38, 0x1A2433u, 6);
        lv_obj_remove_flag(track, LV_OBJ_FLAG_CLICKABLE);
        w_p_bar[j] = make_rect(track, 2, 34, 30, 2, 0x38BDF8u, 4);
        w_p_val[j] = w_lbl(pc, cx - 29, 101, 58, 22, p_titles[j], MC_QUIET, &nav_smooth_16, true);
    }

    lv_obj_t* ac = w_card(w_pg[1], 12, 136, 456, 102);
    w_aqi_big = w_lbl(ac, 14, 8, 152, 42, "空气质量 --", MC_WHITE, &nav_smooth_22, false);
    w_aqi_lvl = w_lbl(ac, 170, 12, 78, 34, "--", 0x0B1018u, &nav_smooth_16, true);
    lv_obj_set_style_bg_opa(w_aqi_lvl, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(w_aqi_lvl, lv_color_hex(0x00C96Bu), 0);
    lv_obj_set_style_radius(w_aqi_lvl, 17, 0);
    w_pm25_lbl = w_lbl(ac, 270, 8, 174, 26, "细颗粒物 --", MC_SOFT, &nav_smooth_16, false);
    w_pm10_lbl = w_lbl(ac, 270, 36, 174, 26, "可吸入颗粒物 --", MC_SOFT, &nav_smooth_16, false);
    static const uint32_t aqi_seg_c[6] = {0x00C96Bu, 0xD8B400u, 0xF97316u, 0xEF4444u, 0xA855F7u, 0x7F1D1Du};
    for (int s = 0; s < 6; s++) make_rect(ac, 14 + s * 30, 56, 28, 7, aqi_seg_c[s], 3);
    w_aqi_ptr = make_rect(ac, 14, 52, 4, 15, 0xFFFFFFu, 2);
    w_aqi_tip = w_lbl(ac, 14, 72, 428, 24, "", MC_QUIET, &nav_smooth_16, false);

    // --- 第 3 页：官方预警 / 本地行车气象提示 ---
    lv_obj_t* alc = w_card(w_pg[2], 12, 2, 456, 236);
    w_al_dot = make_rect(alc, 14, 16, 6, 32, MC_ICE, 3);
    w_al_title = w_lbl(alc, 30, 12, 410, 40, "预警与提示", MC_WHITE, &nav_smooth_22, false);
    w_al_text = w_lbl(alc, 22, 62, 414, 164, "", MC_SOFT, &nav_smooth_16, false);
    lv_label_set_long_mode(w_al_text, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_line_space(w_al_text, 5, 0);
    lv_obj_set_style_text_align(w_al_text, LV_TEXT_ALIGN_LEFT, 0);
    lv_obj_set_style_pad_top(w_al_text, 2, 0);

    // 顶栏（最后创建保证在页卡之上）
    make_rect(g_weather_layer, 14, 15, 4, 22, MC_ICE, 2);
    w_lbl(g_weather_layer, 24, 9, 104, 34, "车载天气", MC_WHITE, &nav_smooth_22, false);
    w_loc_lbl = w_lbl(g_weather_layer, 130, 13, 138, 28, "位置反查中…", MC_ICE, &nav_smooth_16, false);
    lv_obj_set_style_text_align(w_loc_lbl, LV_TEXT_ALIGN_LEFT, 0);
    lv_label_set_long_mode(w_loc_lbl, LV_LABEL_LONG_DOT);
    w_page_hint = w_lbl(g_weather_layer, 272, 13, 58, 28, "第1页", MC_ICE, &nav_smooth_16, false);
    w_upd_lbl = w_lbl(g_weather_layer, 332, 13, 60, 28, "待同步", MC_QUIET, &nav_smooth_16, false);
    lv_obj_set_style_text_align(w_upd_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    w_back_btn = make_rect(g_weather_layer, 398, 9, 70, 32, 0x0B1018u, 16);
    glass_style(w_back_btn, 0x0B1018u, MC_ICE, 16, LV_OPA_80);
    w_lbl(w_back_btn, 0, 2, 70, 28, "桌面", MC_WHITE, &nav_smooth_16, true);

    for (int i = 0; i < 3; i++) {
        s_w_dots[i] = make_rect(g_weather_layer, 198 + i * 34, 301, 26, 6, 0x2A3648u, 3);
    }
    lv_obj_add_flag(g_weather_layer, LV_OBJ_FLAG_HIDDEN);
}

static void weather_refresh_view(void) {
    if (!g_weather_layer) return;
    WeatherState w;
    portENTER_CRITICAL(&g_w_lock);
    w = g_w;
    portEXIT_CRITICAL(&g_w_lock);
    if (g_weather_page < 0 || g_weather_page > 2) g_weather_page = 0;

    static const char* const hints[3] = {"第1页", "第2页", "第3页"};
    for (int i = 0; i < 3; i++) {
        if (w_pg[i]) {
            if (i == g_weather_page) lv_obj_remove_flag(w_pg[i], LV_OBJ_FLAG_HIDDEN);
            else lv_obj_add_flag(w_pg[i], LV_OBJ_FLAG_HIDDEN);
        }
        if (s_w_dots[i]) lv_obj_set_style_bg_color(s_w_dots[i], lv_color_hex(i == g_weather_page ? MC_ICE : 0x2A3648u), 0);
    }
    set_label_if_changed(w_page_hint, hints[g_weather_page]);
    set_label_if_changed(w_upd_lbl, w.valid ? "已同步" : "待同步");
    set_label_if_changed(w_loc_lbl, w.loc[0] ? w.loc : "位置反查中…");

    char b[64];
    s_w_icon_cur = w.valid ? w.icon : 3;
    lv_obj_invalidate(w_icon_box);
    snprintf(b, sizeof(b), "%d°", w.valid ? c10_round_int(w.temp_c10) : 0);
    set_label_if_changed(w_big_temp, w.valid ? b : "--°");
    set_label_if_changed(w_cond_lbl, w.valid ? w.cond : "等待手机天气");
    snprintf(b, sizeof(b), "高 %d°  低 %d°", c10_round_int(w.high_c10), c10_round_int(w.low_c10));
    set_label_if_changed(w_hilo_lbl, w.valid ? b : "请从手机同步天气");

    snprintf(b, sizeof(b), "%d%%", w.humidity);
    set_label_if_changed(w_hum_lbl, w.valid ? b : "--%");
    snprintf(b, sizeof(b), "%.9s%d级", wind_dir_cn(w.wind_deg), w.wind_level);
    set_label_if_changed(w_wind_lbl, w.valid ? b : "--");
    snprintf(b, sizeof(b), "%d.%d°", w.feels_c10 / 10, abs(w.feels_c10 % 10));
    set_label_if_changed(w_feel_lbl, w.valid ? b : "--°");
    snprintf(b, sizeof(b), "%d", w.pressure_hpa);
    set_label_if_changed(w_pres_lbl, w.valid ? b : "----");

    static const char* const w_future_day[5] = {"明天", "后天", "3天后", "4天后", "5天后"};
    for (int i = 0; i < 5; i++) {
        if (w.valid && w.daily_mode && w.h_hour[i] > 0) {
            set_label_if_changed(w_h_time[i], w_future_day[i]);
        } else if (w.valid && w.h_hour[i] > 0) {
            snprintf(b, sizeof(b), "%02d:00", w.h_hour[i] % 24);
            set_label_if_changed(w_h_time[i], b);
        } else set_label_if_changed(w_h_time[i], "--:--");
        snprintf(b, sizeof(b), "%d°", c10_round_int(w.h_temp_c10[i]));
        set_label_if_changed(w_h_temp[i], w.valid ? b : "--°");
        set_label_if_changed(w_h_prob[i], w.valid ? weather_icon_char(w.h_icon[i]) : "");
    }

    int mx = w.precip_mm10;
    for (int j = 0; j < 4; j++) if (w.min_mm10[j] > mx) mx = w.min_mm10[j];
    int scale = mx < 15 ? 15 : mx;
    if (scale > 300) scale = 300;
    for (int j = 0; j < 4; j++) {
        int mm = w.valid ? w.min_mm10[j] : 0;
        int bh = mm > 0 ? (mm * 32 / scale) : 0;
        if (bh < 3 && mm > 0) bh = 3;
        if (bh > 34) bh = 34;
        if (w_p_bar[j]) {
            lv_obj_set_pos(w_p_bar[j], 2, 36 - bh);
            lv_obj_set_size(w_p_bar[j], 30, bh + 2);
        }
    }
    set_label_if_changed(w_p_desc, w.valid ? "短时降水 · 未来 15~60 分钟" : "短时降水（等待天气数据）");
    if (w.valid) {
        if (mx == 0) set_label_if_changed(w_p_now, "未来一小时无明显降水，路面干爽");
        else if (w.min_mm10[0] > 0 || w.precip_mm10 > 0) set_label_if_changed(w_p_now, "正在或即将降水，驾车注意路滑与车距");
        else {
            int first = 0;
            for (int j = 0; j < 4; j++) if (w.min_mm10[j] > 0) { first = j * 15 + 10; break; }
            snprintf(b, sizeof(b), "预计约 %d 分钟后有降水，注意路况", first);
            set_label_if_changed(w_p_now, b);
        }
    } else set_label_if_changed(w_p_now, "在手机点击「立即拉取并推天气」");

    if (w.valid) {
        snprintf(b, sizeof(b), "空气质量 %d", w.aqi);
        set_label_if_changed(w_aqi_big, w.aqi >= 0 ? b : "空气质量 --");
        uint32_t ac = aqi_color_hex(w.aqi);
        lv_obj_set_style_text_color(w_aqi_big, lv_color_hex(ac), 0);
        set_label_if_changed(w_aqi_lvl, aqi_level_short(w.aqi));
        lv_obj_set_style_bg_color(w_aqi_lvl, lv_color_hex(w.aqi >= 0 && w.aqi <= 100 ? 0x00C96Bu : ac), 0);
        snprintf(b, sizeof(b), "细颗粒物 %d", w.pm25);
        set_label_if_changed(w_pm25_lbl, b);
        snprintf(b, sizeof(b), "可吸入颗粒物 %d", w.pm10);
        set_label_if_changed(w_pm10_lbl, b);
        int px = w.aqi < 0 ? 0 : w.aqi;
        if (px > 300) px = 300;
        if (w_aqi_ptr) lv_obj_set_pos(w_aqi_ptr, 14 + px * 174 / 300, 52);
        const char* tip = w.aqi < 0 ? "空气质量数据暂缺" :
                          (w.aqi <= 50 ? "空气清新，适合开窗通风" :
                          (w.aqi <= 100 ? "空气质量良，适宜驾车出行" :
                          (w.aqi <= 150 ? "轻度污染，建议车内开内循环" : "污染较重，关紧车窗开启内循环")));
        set_label_if_changed(w_aqi_tip, tip);
    } else {
        set_label_if_changed(w_aqi_big, "空气质量 --");
        set_label_if_changed(w_aqi_lvl, "--");
        set_label_if_changed(w_pm25_lbl, "细颗粒物 --");
        set_label_if_changed(w_pm10_lbl, "可吸入颗粒物 --");
        set_label_if_changed(w_aqi_tip, "");
    }

    uint32_t alcol = alert_color_hex(w.alert_lvl);
    lv_obj_set_style_bg_color(w_al_dot, lv_color_hex(alcol), 0);
    if (w.alert_lvl > 0) {
        lv_obj_set_style_text_color(w_al_title, lv_color_hex(alcol), 0);
        set_label_if_changed(w_al_title, w.alert_title[0] ? w.alert_title : "官方气象预警");
    } else {
        lv_obj_set_style_text_color(w_al_title, lv_color_hex(MC_ICE), 0);
        set_label_if_changed(w_al_title, w.alert_title[0] ? w.alert_title : "本地气象提示（非官方预警）");
    }
    set_label_if_changed(w_al_text, w.valid && w.alert_text[0] ? w.alert_text :
                         "暂无天气内容。请保持手机应用后台运行，天气数据会自动同步到副屏。");
}

static void open_weather_page(void) {
    close_settings_now();
    close_info_panel();
    close_music_now();
    g_music_auto = false;
    g_dash_open = false;
    if (g_dash_layer) lv_obj_add_flag(g_dash_layer, LV_OBJ_FLAG_HIDDEN);
    if (g_portrait_on) leave_portrait();
    g_home_lch_mode = true;
    lv_obj_t* scr = lv_screen_active();
    apply_home_wallpaper(scr);
    build_weather_layer(scr);
    if (!g_weather_layer) return;
    g_weather_page = 0;
    g_weather_open = true;
    g_w_dirty = true;
    weather_refresh_view();
    lv_anim_delete(g_weather_layer, (lv_anim_exec_xcb_t)lv_obj_set_x);
    lv_anim_delete(g_weather_layer, (lv_anim_exec_xcb_t)lv_obj_set_y);
    lv_obj_set_size(g_weather_layer, 480, 320);
    lv_obj_set_pos(g_weather_layer, 0, 0);
    lv_obj_remove_flag(g_weather_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_weather_layer, -1);
}

static void close_weather_page(void) {
    g_weather_open = false;
    if (g_weather_layer) {
        lv_anim_delete(g_weather_layer, (lv_anim_exec_xcb_t)lv_obj_set_x);
        lv_anim_delete(g_weather_layer, (lv_anim_exec_xcb_t)lv_obj_set_y);
        lv_obj_add_flag(g_weather_layer, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_pos(g_weather_layer, 0, 0);
    }
    if (!g_portrait_on && !g_set_open) apply_home_wallpaper(lv_screen_active());
}

static void weather_poll(lv_timer_t* /*timer*/) {
    if (!g_weather_open || !g_weather_layer) return;
    if (g_portrait_on || g_set_open) { close_weather_page(); return; }
    lv_obj_t* scr = lv_screen_active();
    if (lv_obj_get_parent(g_weather_layer) != scr) lv_obj_set_parent(g_weather_layer, scr);
    lv_obj_set_size(g_weather_layer, 480, 320);
    lv_obj_set_pos(g_weather_layer, 0, 0);
    if (lv_obj_has_flag(g_weather_layer, LV_OBJ_FLAG_HIDDEN)) lv_obj_remove_flag(g_weather_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_weather_layer, -1);
    if (g_w_dirty) { g_w_dirty = false; weather_refresh_view(); }
}

// ---------------------------------------------------------------------------
// BikeHud 借鉴 · 大圆环车速仪表模式（竖屏 320x480，叠在地图之上，SmoothFont 渲染）
// ---------------------------------------------------------------------------
static void map_arc_deg(lv_layer_t* layer, float cx, float cy, float r, int width, uint32_t hex, lv_opa_t opa,
                        float start_deg, float span_deg) {
    if (span_deg <= 0.1f) return;
    if (span_deg > 360.0f) span_deg = 360.0f;
    lv_draw_arc_dsc_t arc;
    lv_draw_arc_dsc_init(&arc);
    arc.center.x = (lv_value_precise_t)cx;
    arc.center.y = (lv_value_precise_t)cy;
    arc.radius = (uint16_t)(r + 0.5f);
    arc.width = width;
    arc.rounded = 1;
    arc.opa = opa;
    arc.color = lv_color_hex(hex);
    float s = fmodf(start_deg, 360.0f);
    if (s < 0.0f) s += 360.0f;
    float e = s + span_deg;
    arc.start_angle = (uint16_t)(s + 0.5f);
    arc.end_angle = (uint16_t)((e > 360.0f ? 360.0f : e) + 0.5f);
    lv_draw_arc(layer, &arc);
    if (e > 360.0f) {
        arc.start_angle = 0;
        arc.end_angle = (uint16_t)(e - 360.0f + 0.5f);
        lv_draw_arc(layer, &arc);
    }
}

static void on_dash_ring_draw(lv_event_t* e) {
    if (lv_event_get_code(e) != LV_EVENT_DRAW_MAIN) return;
    lv_obj_t* obj = lv_event_get_target_obj(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    if (!obj || !layer) return;
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    if (g_map_preset_idx < 0 || g_map_preset_idx >= MAP_PRESET_N) g_map_preset_idx = 0;
    const MapPreset& P = kMapPresets[g_map_preset_idx];
    int spd = g_nav.speed;
    if (spd < 0) spd = 0;
    if (spd > 180) spd = 180;
    int prog = g_nav.progress;
    if (prog < 0) prog = 0;
    if (prog > 100) prog = 100;
    float cx = (float)a.x1 + 160.0f, cy = (float)a.y1 + 132.0f;
    // 外圈速度弧：150° -> 390°（270° 视觉表盘、底部开口），汽车量程 0..180km/h
    map_arc_deg(layer, cx, cy, 114.0f, 15, 0x1A2433u, LV_OPA_COVER, 150.0f, 240.0f);
    map_arc_deg(layer, cx, cy, 114.0f, 15, spd > 120 ? MC_AMBER : P.route, LV_OPA_COVER, 150.0f, 240.0f * (float)spd / 180.0f);
    // 内圈细环：行程进度
    map_arc_deg(layer, cx, cy, 94.0f, 4, 0x182230u, LV_OPA_COVER, 150.0f, 240.0f);
    map_arc_deg(layer, cx, cy, 94.0f, 4, P.route2, LV_OPA_COVER, 150.0f, 240.0f * (float)prog / 100.0f);
    // 表盘刻度短线
    for (int k = 0; k <= 6; k++) {
        float deg = (150.0f + k * 40.0f) * 0.0174532925f;
        float ca = cosf(deg), sa = sinf(deg);
        map_line_seg(layer, 0x4B5B73u, LV_OPA_COVER, 2, cx + ca * 122.0f, cy + sa * 122.0f, cx + ca * 129.0f, cy + sa * 129.0f);
    }
}

static void build_dash_layer(lv_obj_t* scr) {
    if (g_dash_layer || !scr) return;
    g_dash_layer = make_rect(scr, 0, 0, 320, 480, 0x06090Fu, 0);
    lv_obj_set_style_border_width(g_dash_layer, 0, 0);
    lv_obj_add_event_cb(g_dash_layer, on_glow_bg_draw, LV_EVENT_DRAW_MAIN, nullptr);
    lv_obj_add_flag(g_dash_layer, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t* top = make_rect(g_dash_layer, 12, 10, 296, 52, 0x0B111Au, 18);
    glass_style(top, 0x0B111Au, MC_GRAF, 18, LV_OPA_80);
    d_clk_lbl = w_lbl(top, 12, 9, 92, 34, "--:--", MC_WHITE, &nav_smooth_22, false);
    d_w_lbl = w_lbl(top, 108, 10, 112, 32, "--°", MC_AMBER, &nav_smooth_16, true);
    d_hum_lbl = w_lbl(top, 222, 10, 66, 32, "--%", MC_QUIET, &nav_smooth_16, true);

    d_ring_obj = lv_obj_create(g_dash_layer);
    lv_obj_remove_style_all(d_ring_obj);
    lv_obj_remove_flag(d_ring_obj, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
    lv_obj_set_pos(d_ring_obj, 0, 76);
    lv_obj_set_size(d_ring_obj, 320, 272);
    lv_obj_add_event_cb(d_ring_obj, on_dash_ring_draw, LV_EVENT_DRAW_MAIN, nullptr);

    d_turn_lbl = w_lbl(g_dash_layer, 30, 118, 260, 32, "等待导航", MC_SOFT, &nav_smooth_22, true);
    d_spd_lbl = w_lbl(g_dash_layer, 40, 150, 240, 86, "0", MC_WHITE, &nav_smooth_76, true);
    d_kmh_lbl = w_lbl(g_dash_layer, 90, 238, 140, 28, "km/h", MC_QUIET, &nav_smooth_22, true);

    static const char* const caps[3] = {"剩余里程", "预计到达", "海拔"};
    for (int i = 0; i < 3; i++) {
        lv_obj_t* c = make_rect(g_dash_layer, 10 + i * 102, 362, 96, 104, 0x0B111Au, 18);
        glass_style(c, 0x0B111Au, MC_GRAF, 18, LV_OPA_80);
        w_lbl(c, 2, 8, 92, 24, caps[i], MC_QUIET, &nav_smooth_12, true);
        lv_obj_t** vp[3] = {&d_rem_val, &d_eta_val, &d_alt_val};
        *vp[i] = w_lbl(c, 2, 42, 92, 36, "--", MC_WHITE, &nav_smooth_16, true);
    }
    w_lbl(g_dash_layer, 10, 466 - 2, 300, 16, "", MC_QUIET, &nav_smooth_12, true);
    lv_obj_add_flag(g_dash_layer, LV_OBJ_FLAG_HIDDEN);
}

static void open_dash_page(void) {
    if (!g_portrait_on) return;
    close_dash_page();
    lv_obj_t* scr = lv_screen_active();
    build_dash_layer(scr);
    if (!g_dash_layer) return;
    if (lv_obj_get_parent(g_dash_layer) != scr) lv_obj_set_parent(g_dash_layer, scr);
    lv_obj_set_size(g_dash_layer, 320, 480);
    lv_obj_set_pos(g_dash_layer, 0, 0);
    g_dash_open = true;
    lv_obj_remove_flag(g_dash_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_dash_layer, -1);
    if (g_set_open && g_set_layer) lv_obj_move_to_index(g_set_layer, -1);
    lv_obj_invalidate(g_dash_layer);
}

static void close_dash_page(void) {
    g_dash_open = false;
    if (g_dash_layer) lv_obj_add_flag(g_dash_layer, LV_OBJ_FLAG_HIDDEN);
}

static void dash_poll(lv_timer_t* /*timer*/) {
    if (!g_dash_open || !g_dash_layer) return;
    if (!g_portrait_on || g_set_open || g_music_open) { close_dash_page(); return; }
    lv_obj_t* scr = lv_screen_active();
    if (lv_obj_get_parent(g_dash_layer) != scr) lv_obj_set_parent(g_dash_layer, scr);
    lv_obj_remove_flag(g_dash_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_dash_layer, -1);

    NavData d;
    if (xSemaphoreTake(g_nav_mux, 0) == pdTRUE) { d = g_nav; xSemaphoreGive(g_nav_mux); }
    else return;

    char b[48];
    time_t tnow = time(nullptr);
    struct tm ti;
    if (localtime_r(&tnow, &ti) && ti.tm_year + 1900 >= 2024) snprintf(b, sizeof(b), "%02d:%02d", ti.tm_hour, ti.tm_min);
    else snprintf(b, sizeof(b), "--:--");
    set_label_if_changed(d_clk_lbl, b);

    portENTER_CRITICAL(&g_w_lock);
    int w_icon = g_w.icon, w_t = g_w.temp_c10, w_h = g_w.humidity;
    bool w_ok = g_w.valid;
    portEXIT_CRITICAL(&g_w_lock);
    if (w_ok) {
        snprintf(b, sizeof(b), "%.6s%d°", weather_icon_char(w_icon), c10_round_int(w_t));
        set_label_if_changed(d_w_lbl, b);
        snprintf(b, sizeof(b), "%d%%", w_h);
        set_label_if_changed(d_hum_lbl, b);
    } else if (d.has_temp) {
        snprintf(b, sizeof(b), "%d°", d.temp);
        set_label_if_changed(d_w_lbl, b);
        set_label_if_changed(d_hum_lbl, "车外");
    } else {
        set_label_if_changed(d_w_lbl, "--°");
        set_label_if_changed(d_hum_lbl, "--%");
    }

    snprintf(b, sizeof(b), "%d", d.speed < 0 ? 0 : d.speed);
    set_label_if_changed(d_spd_lbl, b);
    lv_obj_set_style_text_color(d_spd_lbl, lv_color_hex(d.speed > 120 ? MC_AMBER : MC_WHITE), 0);

    static const char* const kTurn[5] = {"右转", "左转", "直行", "掉头", "到达"};
    int ti2 = turn_index(d.turn);
    if (ti2 >= 0 && ti2 < 5) {
        if (d.dist >= 1000) snprintf(b, sizeof(b), "%.6s %.1fkm", kTurn[ti2], d.dist / 1000.0);
        else snprintf(b, sizeof(b), "%.6s %dm", kTurn[ti2], d.dist);
    } else snprintf(b, sizeof(b), "保持车速");
    set_label_if_changed(d_turn_lbl, d.phone_data || d.manual ? b : "自由巡航 · 点屏返回地图");

    int rem_m = d.rem_m > 0 ? (int)d.rem_m : d.dist;
    if (rem_m >= 1000) snprintf(b, sizeof(b), "%.1fkm", rem_m / 1000.0);
    else snprintf(b, sizeof(b), "%dm", rem_m);
    set_label_if_changed(d_rem_val, rem_m > 0 ? b : "--");

    if (d.eta_h != 255 && (d.eta_h > 0 || d.eta_m > 0)) {
        snprintf(b, sizeof(b), "%02u:%02u", (unsigned)d.eta_h, (unsigned)d.eta_m);
        set_label_if_changed(d_eta_val, b);
    } else if (d.rem_s > 0) {
        unsigned hh = (unsigned)(d.rem_s / 3600), mm = (unsigned)((d.rem_s % 3600) / 60);
        if (hh > 0) snprintf(b, sizeof(b), "%uh%02um", hh, mm);
        else snprintf(b, sizeof(b), "%um", mm);
        set_label_if_changed(d_eta_val, b);
    } else if (d.eta[0]) {
        snprintf(b, sizeof(b), "%.11s", d.eta);
        set_label_if_changed(d_eta_val, b);
    } else set_label_if_changed(d_eta_val, "--");

    {
        int da = 0; bool ap = false;
        if (get_display_alt(da, ap)) snprintf(b, sizeof(b), "%dm", da);
        else snprintf(b, sizeof(b), "--");
        set_label_if_changed(d_alt_val, b);
    }
    lv_obj_invalidate(d_ring_obj);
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
    g_weather_open = false;
    if (g_weather_layer) lv_obj_add_flag(g_weather_layer, LV_OBJ_FLAG_HIDDEN);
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
    s_nav_manual_open = false;
    close_dash_page();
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
    g_music_snooze = true; // 叉掉/切应用：本次连续播放内不再自动弹出
    s_music_home_latch = true;
    s_music_push_open = false;
    g_music_manual = false;
    g_music_auto = false;
    g_music_open = false;
    nav_tf_dismiss_ui();
    if (g_music_layer) lv_obj_add_flag(g_music_layer, LV_OBJ_FLAG_HIDDEN);
}

static void leave_nav_to_launcher(void) {
    s_nav_home_latch = true;
    s_nav_push_open = false;
    s_music_home_latch = true;
    s_music_push_open = false;
    s_rad_home_latch = true;
    if (g_rad_open) close_radio_page(true);
    g_music_snooze = true; g_music_auto = false; g_music_open = false;
    if (g_weather_open) close_weather_page();
    NavData z;
    memset(&z, 0, sizeof(z));
    clear_map_scene();
    nav_set(z);
    g_home_lch_mode = true;
    if (g_portrait_on) leave_portrait();
    else apply_home_wallpaper(lv_screen_active());
}

static __attribute__((noinline)) void nav_read_proto_diag(int* mcfg, int* wcfg, char* ou, int ou_sz) {
    Settings sota_d("wifi", false), smq_d("mqtt", false), sws_d("websocket", false);
    std::string ou_s = sota_d.GetString("ota_url");
    if (ou_s.empty()) ou_s = "default";
    std::string cut = ou_s.substr(0, (size_t)(ou_sz - 1));
    snprintf(ou, (size_t)ou_sz, "%s", cut.c_str());
    for (char* p = ou; *p; ++p) if (*p == '"' || *p == '\\') *p = '_';
    *mcfg = smq_d.GetString("endpoint").size() > 0 ? 1 : 0;
    *wcfg = sws_d.GetString("url").size() > 0 ? 1 : 0;
}

static void touch_poll(lv_timer_t* /*timer*/) {
    g_ui_hb = g_ui_hb + 1;
    bat_ov_poll(now_ms());
    if (g_set_open && g_portrait_on) close_settings_now(); // 竖屏导航下禁止设置层残留吞触摸
    int ai_cmd = g_ai_nav_cmd.exchange(0);
    if (ai_cmd == 3) { close_ai_page(); go_launcher_home(); }
    else if (ai_cmd == 1 && g_ai_open) { ai_task_show_page(0); }
    else if (ai_cmd == 2 && g_ai_open) { ai_task_show_page(1); }
    else if (ai_cmd == 4 && g_ai_open) { ai_request_fetch(true); }
    else if (ai_cmd == 5 && g_ai_open) { g_ai_test_until_ms = now_ms() + 6000u; ai_task_ui_tick(now_ms()); }
    else if (ai_cmd == 6 && g_ai_open) { ai_task_show_page(2); } // v41.72 Glance 大字页
    bool gal_open = nav_tf_gallery_open();
    bool lch_vis = (g_home_lch_mode && !g_portrait_on && !g_set_open && !g_music_open && !g_music_manual && !gal_open && !g_weather_open && !g_rad_open && !g_rp_open);
    bool info_vis = (g_info_layer != nullptr && !lv_obj_has_flag(g_info_layer, LV_OBJ_FLAG_HIDDEN) && !g_portrait_on);
    bool overlay_ui = (g_portrait_on || g_set_open || g_music_open || g_music_manual || gal_open || lch_vis || info_vis || g_weather_open || g_rad_open || g_rp_open || g_ai_open);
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
            } else if (g_weather_open) {
                s_act = 0;
            } else if (g_music_open) {
                if (obj_hit(g_music_close_btn, ix, iy, 8) || (iy >= 0 && iy <= 46 && ix >= 258)) {
                    close_music_now();
                } else if (obj_hit(g_music_like_btn, ix, iy, 8)) {
                    g_music_liked = !g_music_liked;
                    if (g_music_like_btn) lv_obj_invalidate(g_music_like_btn);
                } else if (obj_hit(g_mu_vol_minus, ix, iy, 4)) {
                    music_exec_cmd(5);
                } else if (obj_hit(g_mu_vol_plus, ix, iy, 4)) {
                    music_exec_cmd(6);
                } else if (slider_hit(g_mu_vol_track, ix, iy)) {
                    s_act = 31;
                    music_set_vol_pct(slider_pct_from_x(g_mu_vol_track, ix), 1);
                } else {
                    bool hit_btn = false;
                    for (int i = 0; i < 3; i++) {
                        if (obj_hit(s_music_btns[i], ix, iy, 8)) {
                            music_exec_cmd(i + 1);
                            hit_btn = true;
                            break;
                        }
                    }
                    if (!hit_btn && iy >= 40 && iy <= 222 && ix >= 56 && ix <= 264) {
                        s_act = 32; // 封面：轻点播放/暂停，左右滑切歌
                    } else if (!hit_btn && iy >= 222 && iy <= 282) {
                        s_act = 33; // 歌名/歌手：拉起手机播放器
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
            } else if (g_music_open && s_act == 31) {
                static int s_drag_last_pct = -1;
                int pv = slider_pct_from_x(g_mu_vol_track, ix);
                if (pv != s_drag_last_pct) {
                    s_drag_last_pct = pv;
                    music_set_vol_pct(pv, 0);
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
                int gdx = s_lx - s_sx, gdy = s_ly - s_sy;
                if (obj_hit(g_set_close_btn, s_sx, s_sy, 12) ||
                    (s_act == 7 && gdy > 38) || (s_moved && gdy > 64) || (s_moved && gdx > 90)) {
                    close_settings_now(); // 支持任意位置下滑/右滑退出设置，不再只认顶栏窄条
                }
            } else if (g_music_open) {
                int adx = s_lx - s_sx; if (adx < 0) adx = -adx;
                int ady = s_ly - s_sy; if (ady < 0) ady = -ady;
                if (s_act == 31) {
                    music_set_vol_pct(slider_pct_from_x(g_mu_vol_track, s_lx), 1);
                } else if (s_moved && adx > 60 && adx > ady && s_sy >= 40 && s_sy <= 222) {
                    music_exec_cmd(s_lx < s_sx ? 3 : 1);
                } else if (!s_moved && s_act == 32) {
                    music_exec_cmd(2);  // StopWatch 交互：点封面播放/暂停
                } else if (!s_moved && s_act == 33) {
                    music_exec_cmd(4);  // 点歌名/歌手反向拉起手机播放器
                }
            } else if (g_rad_open) {
                int adx = s_lx - s_sx; if (adx < 0) adx = -adx;
                int ady = s_ly - s_sy; if (ady < 0) ady = -ady;
                if (s_moved && ady > 60 && ady > adx && s_ly > s_sy) {
                    close_radio_page(true);
                    go_launcher_home();
                } else if (!s_moved) {
                    radio_handle_tap(s_sx, s_sy);
                }
            } else if (g_rp_open) {
                int adx = s_lx - s_sx; if (adx < 0) adx = -adx;
                int ady = s_ly - s_sy; if (ady < 0) ady = -ady;
                if (s_moved && ady > 60 && ady > adx && s_ly > s_sy) {
                    close_route_picker_page();
                    go_launcher_home();
                } else if (!s_moved) {
                    route_picker_handle_tap(s_sx, s_sy);
                }
            } else if (g_bd_open) {
                int ddx = s_lx - s_sx; int adx = ddx < 0 ? -ddx : ddx;
                int ady = s_ly - s_sy; if (ady < 0) ady = -ady;
                if (s_moved && adx > 42 && adx > ady * 1.4f && s_sy > 46 && s_sy < 286) {
                    int cur = nav_badge_active_slot();
                    int sn = nav_badge_slot_count(); if (sn <= 0) sn = 8;
                    nav_badge_set_active(ddx > 0 ? ((cur + 1) % sn) : ((cur + sn - 1) % sn));
                    s_bd_slide_ms = now_ms();
                    badge_refresh_view();
                } else if (s_moved && ady > 60 && ady > adx && s_ly > s_sy) {
                    close_badge_page();
                    go_launcher_home();
                } else if (!s_moved) {
                    badge_handle_tap(s_sx, s_sy);
                }
            } else if (g_ai_open) {
                // AI 页滑动/按钮由独立 25ms 手势采样任务处理并经 g_ai_nav_cmd 投递，LVGL 慢帧下不丢点也不二次触发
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
            } else if (g_weather_open) {
                int wdx = s_lx - s_sx, wdy = s_ly - s_sy;
                int wadx = wdx < 0 ? -wdx : wdx, wady = wdy < 0 ? -wdy : wdy;
                if (s_moved && wady > 56 && wady > wadx && wdy > 0) {
                    close_weather_page();
                } else if (s_moved && wadx > 60 && wadx > wady) {
                    g_weather_page = (wdx < 0) ? ((g_weather_page + 1) % 3) : ((g_weather_page + 2) % 3);
                    weather_refresh_view();
                } else if (!s_moved) {
                    if (obj_hit(w_back_btn, s_sx, s_sy, 10)) {
                        close_weather_page();
                    } else if (s_sy >= 288 && s_sy <= 318 && s_sx >= 180 && s_sx <= 300) {
                        int idx = (s_sx - 182) / 34;
                        if (idx < 0) idx = 0;
                        if (idx > 2) idx = 2;
                        g_weather_page = idx;
                        weather_refresh_view();
                    } else {
                        g_weather_page = (g_weather_page + 1) % 3;
                        weather_refresh_view();
                    }
                }
            } else if (lch_vis) {
                int ldx = s_lx - s_sx, ldy = s_ly - s_sy;
                int ladx = ldx < 0 ? -ldx : ldx, lady = ldy < 0 ? -ldy : ldy;
                if (s_moved && ladx > 64 && ladx > lady) {
                    if (ldx < 0) { s_pending_push_target = 1; launch_app_by_index(4); }
                    else { s_pending_push_target = 2; launch_app_by_index(1); }
                } else if (s_moved && lady > 64 && lady > ladx && ldy > 0) {
                    open_weather_page();
                } else if (!s_moved) {
                    if (obj_hit(g_lch_w_btn, s_sx, s_sy, 8)) {
                        open_weather_page();
                    } else {
                        for (int i = 0; i < 8; i++) {
                            if (obj_hit(g_lch_tiles[i], s_sx, s_sy, 4)) {
                                launch_app_by_index(i);
                                break;
                            }
                        }
                    }
                }
            } else if (!g_portrait_on) {
                if (!s_moved && obj_hit(g_xz_back_btn, s_sx, s_sy, 8)) {
                    go_launcher_home();
                }
            } else if (g_portrait_on && g_layer &&
                       !lv_obj_has_flag(g_layer, LV_OBJ_FLAG_HIDDEN)) {
                if (g_dash_open) {
                    if (!s_moved || (s_moved && (s_ly - s_sy) > 36)) close_dash_page();
                    s_down = false; s_act = 0; s_moved = false; s_up_cnt = 0;
                    return;
                }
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
                    } else if (obj_hit(g_sp_card_obj, s_sx, s_sy, 4)) {
                        open_dash_page();
                    } else if (obj_hit(g_overview_btn, s_sx, s_sy, 4)) {
                        set_overview(!g_overview);
                    } else if (obj_hit(g_map_3d_btn, s_sx, s_sy, 4)) {
                        g_map_3d = !g_map_3d;
                        g_map_3d_dirty = true;
                        g_map_dirty = true;
                        if (g_map_obj) lv_obj_invalidate(g_map_obj);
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

    if (g_set_open || g_music_open || gal_open || lch_vis || info_vis || g_weather_open || g_dash_open || g_ai_open || !g_portrait_on || !g_layer) {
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
        bool on_btn = (py[0] < 190 || py[0] > 362 || (px[0] > 272 && py[0] < 280));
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

    // 注意：绝不在这里强制 SetDeviceState(Idle)！上游激活/重试循环检测到 Idle 会提前 break，
    // 之前 20s 强退正是导致小智永远拿不到服务器协议配置、语音与 BOOT 都无法对话的根因。

    int wcmd = g_req_w_cmd.exchange(-1); // -1=空闲无命令，0 仅显式 open=0 关天气，防空闲轮询秒关
    if (wcmd == 1) { open_weather_page(); }
    else if (wcmd == 0) { if (g_weather_open) close_weather_page(); }
    else if (wcmd == 2) {
        if (g_weather_open) { g_weather_page = (g_weather_page + 1) % 3; weather_refresh_view(); }
        else open_weather_page();
    } else if (wcmd == 4) { if (!g_dash_open) open_dash_page(); }
    else if (wcmd == 5) { if (g_dash_open) close_dash_page(); }
    // v41.67 用户定稿：BLE TYPE_UI cmd=6 是手机显式唤醒导航页（第一优先级，无条件解除回桌面锁存）
    else if (wcmd == 6) { nav_panel_ble_wake_nav(); }
    // v41.70 用户定稿：BLE TYPE_UI cmd=7 是手机显式唤醒音乐页（第一优先级，无条件解除回桌面锁存）
    else if (wcmd == 7) { nav_panel_ble_wake_music(); }
    // v41.68：手机发起第一优先级，在 LVGL 线程内关闭其它前台页并置顶导航层，确保推送真正可见
    if (s_phone_wake_close_others.exchange(false)) {
        if (g_weather_open) close_weather_page();
        nav_settings_set(false);
        close_info_panel();
        close_ai_page();
        close_radio_page(true);
        close_route_picker_page();
        close_badge_page();
        close_music_now();
        s_nav_home_latch = false;
        s_nav_push_open = true;
        s_nav_push_sess = true;
        s_nav_last_push_ms = now_ms();
        s_home_latch_ms = 0;
    }
    if (g_req_mu_close.exchange(false)) close_music_now();
    static uint32_t s_last_cfg_seq = 0;
    uint32_t cfg_seq_now = g_cfg_seq.load();
    if (cfg_seq_now != s_last_cfg_seq) {
        s_last_cfg_seq = cfg_seq_now;
        BoardCfgPend pc = s_pend_cfg;
        apply_cfg_now(pc);
    }

    if (!g_ready || !g_layer) return;
    lch_poll_body();
    if (g_weather_open) return;

    // 激活码顶栏浮层：原生 Alert 的激活验证码画在 content_ 里且被我们桌面层压住，这里直接置顶显示
    if (tick_cnt % 2 == 0) {
        static lv_obj_t* s_act_pill = nullptr;
        static lv_obj_t* s_act_pill_lbl = nullptr;
        const char* acode = nav_xiaozhi_act_code();
        int W = (int)lv_display_get_horizontal_resolution(lv_display_get_default());
        int H = (int)lv_display_get_vertical_resolution(lv_display_get_default());
        if (W < 100 || H < 100) { W = 480; H = 320; }
        if (acode[0] != '\0' && s_act_pill == nullptr) {
            lv_obj_t* scr = lv_screen_active();
            int pw = W - 48; if (pw > 400) pw = 400;
            s_act_pill = make_rect_simple(scr, (W - pw) / 2, H - 54, pw, 40, 0x16283Cu, 18);
            moto_style_obj(s_act_pill, 0x16283Cu, MC_ICE, 2, 18);
            lv_obj_remove_flag(s_act_pill, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
            s_act_pill_lbl = moto_make_cjk(s_act_pill, 4, 3, pw - 8, 34, "", 0xFFFFFFu, 0x16283Cu, true, true, nullptr, nullptr);
            cjk_label_font20(s_act_pill_lbl, 32);
        }
        if (s_act_pill) {
            bool show_ac = (acode[0] != '\0') && !g_portrait_on;
            if (show_ac) {
                char ab[48];
                snprintf(ab, sizeof(ab), "小智激活码 %s", acode);
                set_label_if_changed(s_act_pill_lbl, ab);
                lv_obj_set_pos(s_act_pill, (W - (int)lv_obj_get_width(s_act_pill)) / 2, H - 54);
                lv_obj_remove_flag(s_act_pill, LV_OBJ_FLAG_HIDDEN);
                lv_obj_move_to_index(s_act_pill, -1);
            } else {
                lv_obj_add_flag(s_act_pill, LV_OBJ_FLAG_HIDDEN);
            }
        }
    }

    NavData d;
    if (xSemaphoreTake(g_nav_mux, 0) == pdTRUE) {
        d = g_nav;
        xSemaphoreGive(g_nav_mux);
    } else {
        return;
    }

    uint32_t now = now_ms();
    // v41.61 用户定稿规则：
    // 1) APP 新会话推送（开播音乐/新导航会话）允许唤醒副屏对应页；
    // 2) 用户主动退回桌面/叉掉后（home_latch=true），本次会话内的切歌/暂停恢复/导航心跳绝不自动弹回；
    // 3) 只有用户手动再点开、语音命令、APP 明确 open=1 或下一段全新会话才解除锁存。
    // v41.66：推送会话是否结束只看「最近一次手机推送」是否已静默 20s；不得依赖 g_nav.fresh/stamp
    // （回桌面清零 g_nav 后原判据永不成立，导致会话永远不结束、新一轮导航推送永远被旧锁存挡住）
    if (s_nav_push_sess && !s_nav_manual_open && s_nav_last_push_ms != 0 &&
        (uint32_t)(now - s_nav_last_push_ms) > 20000u) {
        // v41.67 用户定稿：超时只结束旧推送会话，绝不在此自主清除 s_nav_home_latch；
        // 回桌面后由板端自行解锁 = 自主弹回唤醒界面，必须等手机再次发起（首包/显式唤醒）才解锁。
        s_nav_push_sess = false;
        s_nav_push_open = false;
        s_nav_last_push_ms = 0;
    }
    static uint32_t s_manual_empty_ms = 0;
    if ((g_music_manual || s_music_push_open) && g_music_title[0] == '\0') {
        if (s_manual_empty_ms == 0) s_manual_empty_ms = now;
        if (now - s_manual_empty_ms > 12000u) close_music_now();
    } else {
        s_manual_empty_ms = 0;
    }
    bool other_app_focus = (g_rad_open || g_bd_open || g_rp_open || g_ai_open || g_set_open || g_weather_open || nav_tf_gallery_open());
    g_music_auto = false;
    bool music_live = ((g_music_manual || s_music_push_open) && !s_music_home_latch && !other_app_focus);
    bool show = ((s_nav_manual_open || s_nav_push_open) && !s_nav_home_latch && !other_app_focus);

    if (!show && !music_live) {
        if (g_music_open && !(g_music_manual || s_music_push_open)) g_music_open = false;
        if (other_app_focus) {
            if (g_music_layer) lv_obj_add_flag(g_music_layer, LV_OBJ_FLAG_HIDDEN);
            if (g_music_open && !(g_music_manual || s_music_push_open)) g_music_open = false;
            if (g_portrait_on && !s_nav_manual_open) leave_portrait();
            return;
        }
        if (g_portrait_on) leave_portrait();
        else apply_home_wallpaper(lv_screen_active());
        return;
    }

    if (!g_portrait_on && (music_live || show) && !other_app_focus) enter_portrait();
    if (music_live) g_music_open = true;
    else g_music_open = false;

    // 设置面板打开时，禁止导航/音乐层抢置顶，并始终保证设置层在最上面
    if (g_set_open && g_set_layer) {
        lv_obj_move_to_index(g_set_layer, -1);
        if (s_pending_push_target == 1) {
            s_pending_push_target = 0;
            push_layer_from(g_set_layer, HOME_W, 0);
        }
    }

    // 音乐页显隐与内容重绘（全部在 LVGL 定时器线程内执行，且置于导航层之上、设置层之下）
    if (g_music_layer) {
        if (g_music_open) {
            lv_obj_remove_flag(g_music_layer, LV_OBJ_FLAG_HIDDEN);
            if (!g_set_open) lv_obj_move_to_index(g_music_layer, -1);
            if (s_pending_push_target == 2) {
                s_pending_push_target = 0;
                if (!g_set_open) push_layer_from(g_music_layer, -NAV_W, 0);
            }
            if (g_music_dirty) { g_music_dirty = false; music_redraw(); }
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
            if (g_dash_open && g_dash_layer) lv_obj_move_to_index(g_dash_layer, -1);
            if (g_music_open && g_music_layer) lv_obj_move_to_index(g_music_layer, -1);
        }
        if (g_set_open && g_set_layer) lv_obj_move_to_index(g_set_layer, -1);

        update_nav_widgets(d);
    }

    apply_clean_visibility();
// 地图重绘（原生 LVGL 矢量绘制，由 LVGL 自己完成抗锯齿光栅化；限频避免手势拖动时任务堆积）
    if (g_map_obj && g_map_mux) {
        static uint32_t last_rev = 0;
        static uint32_t last_draw_ms = 0;
        static uint32_t s_lane_seen_seq = 0;
        static bool s_lane_seen_vis = false;
        bool lane_vis_now = lane_bar_active();
        if (s_lane_seq != s_lane_seen_seq || lane_vis_now != s_lane_seen_vis) {
            s_lane_seen_seq = s_lane_seq;
            s_lane_seen_vis = lane_vis_now;
            g_map_dirty = true;
        }
        int rn_now = 0;
        bool need = false;
        uint32_t rev_now = last_rev;
        if (xSemaphoreTake(g_map_mux, 0) == pdTRUE) {
            need = g_map_dirty || (g_map->rev != last_rev);
            rn_now = g_map->route_n;
            rev_now = g_map->rev;
            xSemaphoreGive(g_map_mux);
        }
        bool map_vis_now = (g_portrait_on && g_layer && !lv_obj_has_flag(g_layer, LV_OBJ_FLAG_HIDDEN) &&
                            g_map_obj && !lv_obj_has_flag(g_map_obj, LV_OBJ_FLAG_HIDDEN));
        bool anim_now = map_vis_now && (rn_now >= 2 || g_map_preset_idx == 7);
        if (map_vis_now && (need || anim_now) && (now - last_draw_ms >= (g_map_dirty ? 55u : 140u))) {
            last_rev = rev_now;
            last_draw_ms = now;
            g_map_dirty = false;
            lv_obj_invalidate(g_map_obj);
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
    if (xSemaphoreTake(g_map_mux, pdMS_TO_TICKS(120)) != pdTRUE) return;

    g_map->hdg = json_get_float(body, "hdg", g_map->hdg);
    float mpp = json_get_float(body, "mpp", g_map->mpp);
    if (mpp > 0.2f && mpp < 100.0f) g_map->mpp = mpp;

    if (json_has_key(body, "route")) {
        int rcount = parse_pairs(body, "route", g_map->rx, g_map->ry, MAP_MAX_ROUTE, nullptr);
        g_map->route_n = (int16_t)rcount;
    }

    const char* rp = find_val(body, "roads");
    if (rp && *rp == '[') {
        int road_cnt = 0;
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
                if (cp && cp < close) {
                    cp = strchr(cp, ':');
                    if (cp && cp < close) cls = atoi(cp + 1);
                }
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
        g_map->road_cnt = (uint8_t)road_cnt;
    }

    // 水系/绿地/建筑/街区多边形：[{"k":1..4,"p":[x1,y1,...]}, ...]
    if (json_has_key(body, "areas")) {
        const char* ap = find_val(body, "areas");
        int area_cnt = 0;
        if (ap && *ap == '[') {
            const char* p = ap + 1;
            while (area_cnt < MAP_MAX_AREAS) {
                const char* obj = strchr(p, '{');
                if (!obj) break;
                const char* close = strchr(obj, '}');
                if (!close) break;
                int kind = 2;
                const char* kp = strstr(obj, "\"k\"");
                if (kp && kp < close) {
                    kp = strchr(kp, ':');
                    if (kp && kp < close) kind = atoi(kp + 1);
                }
                if (kind < 1 || kind > 4) kind = 2;
                MapArea tmp;
                tmp.kind = (uint8_t)kind;
                int n = parse_pairs(obj, "p", tmp.dx, tmp.dy, MAP_MAX_APOLY, close);
                if (n >= 3) {
                    tmp.n = (uint8_t)n;
                    g_map->areas[area_cnt] = tmp;
                    area_cnt++;
                }
                p = close + 1;
            }
        }
        g_map->area_cnt = (uint8_t)area_cnt;
    }

    // v41.55 收藏点标记：[{"n":"公司","x":120,"y":-45}, ...]（相对自车东/北米）
    if (json_has_key(body, "favs")) {
        const char* fp = find_val(body, "favs");
        int fc = 0;
        if (fp && *fp == '[') {
            const char* p = fp + 1;
            while (fc < MAP_MAX_FAVS) {
                const char* obj = strchr(p, '{');
                if (!obj) break;
                const char* close = strchr(obj, '}');
                if (!close) break;
                const char* nx = strstr(obj, "\"n\"");
                const char* xx = strstr(obj, "\"x\"");
                const char* yy = strstr(obj, "\"y\"");
                if (nx && xx && yy && nx < close && xx < close && yy < close) {
                    const char* col = strchr(nx, ':');
                    const char* q0 = col ? strchr(col + 1, '"') : nullptr;
                    const char* q1 = q0 ? strchr(q0 + 1, '"') : nullptr;
                    const char* xc = strchr(xx, ':');
                    const char* yc = strchr(yy, ':');
                    if (q0 && q1 && q1 < close && xc && yc) {
                        int len = (int)(q1 - q0 - 1);
                        if (len < 0) len = 0;
                        if (len >= (int)sizeof(g_map->favs[fc].n)) len = (int)sizeof(g_map->favs[fc].n) - 1;
                        memcpy(g_map->favs[fc].n, q0 + 1, (size_t)len);
                        g_map->favs[fc].n[len] = '\0';
                        g_map->favs[fc].x = (int16_t)atoi(xc + 1);
                        g_map->favs[fc].y = (int16_t)atoi(yc + 1);
                        fc++;
                    }
                }
                p = close + 1;
            }
        }
        g_map->fav_cnt = (uint8_t)fc;
    }

    g_map->has_data = (g_map->road_cnt > 0 || g_map->route_n >= 2 || g_map->area_cnt > 0);
    g_map->rev++;
    xSemaphoreGive(g_map_mux);
    g_map_dirty = true;
}

static bool str_has_cjk(const char* s) {
    if (!s) return false;
    for (const unsigned char* p = (const unsigned char*)s; *p; ++p) {
        if (*p >= 0xE4 && *p <= 0xE9 && (p[1] & 0xC0) == 0x80 && (p[2] & 0xC0) == 0x80) return true;
    }
    return false;
}

static bool lmk_is_junk(const char* s) {
    if (!s || !s[0]) return false; // 空串不算脏数据
    if (strchr(s, '/') || strstr(s, "Asia") || strstr(s, "时区")) return true;
    if (!strcmp(s, "亚洲") || !strcmp(s, "中国") || !strcmp(s, "亚洲中国")) return true;
    if (!str_has_cjk(s)) return true; // 纯英文/拼音地标不显示
    return false;
}

static void note_app_loc_if_valid(const char* loc, char* lmk) {
    s_ext_wx_ms = now_ms();
    if (lmk && lmk_is_junk(lmk)) lmk[0] = '\0';
    if (loc && loc[0] && str_has_cjk(loc)) {
        s_app_loc_ms = now_ms();
        portENTER_CRITICAL(&g_w_lock);
        memcpy(s_wloc_src, "app", 4);
        portEXIT_CRITICAL(&g_w_lock);
    }
}

static void preserve_w_loc_lmk(WeatherState& nw) {
    if (lmk_is_junk(nw.lmk)) nw.lmk[0] = '\0';
    // 非中文地名（如 Chengdu 拼音）绝不直接落屏：优先保留已有中文地名，等 IP/GPS 中文反查补齐
    if (nw.loc[0] && !str_has_cjk(nw.loc)) nw.loc[0] = '\0';
    portENTER_CRITICAL(&g_w_lock);
    if (!nw.loc[0] && g_w.loc[0]) {
        if (str_has_cjk(g_w.loc)) { memcpy(nw.loc, g_w.loc, sizeof(nw.loc)); nw.loc[sizeof(nw.loc) - 1] = '\0'; }
    }
    if (!nw.lmk[0] && g_w.lmk[0] && !lmk_is_junk(g_w.lmk)) {
        memcpy(nw.lmk, g_w.lmk, sizeof(nw.lmk)); nw.lmk[sizeof(nw.lmk) - 1] = '\0';
    }
    if (nw.loc[0]) {
        // 若来自手机则前面已刷新 s_app_loc_ms；若沿用旧 loc 则保持原 s_wloc_src
        if (s_app_loc_ms && now_ms() - s_app_loc_ms < 10 * 60 * 1000) memcpy(s_wloc_src, "app", 4);
    }
    portEXIT_CRITICAL(&g_w_lock);
}

static void commit_weather_state(const WeatherState& nw) {
    portENTER_CRITICAL(&g_w_lock);
    g_w = nw;
    portEXIT_CRITICAL(&g_w_lock);
    g_w_dirty = true;
    if (g_nav_mux && xSemaphoreTake(g_nav_mux, pdMS_TO_TICKS(30)) == pdTRUE) {
        g_nav.temp = c10_round_int(nw.temp_c10);
        g_nav.has_temp = true;
        xSemaphoreGive(g_nav_mux);
    }
    if (g_map) g_map_dirty = true;
}

static void weather_store_from_ble(const uint8_t* b, int len) {
    if (!b || len < 322) return;
    WeatherState nw = {};
    auto rd16 = [](const uint8_t* p) -> int { return (int)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); };
    nw.valid = true;
    nw.upd_ms = now_ms();
    nw.icon = rd16(b + 2); if (nw.icon < 0 || nw.icon > 7) nw.icon = 3;
    nw.temp_c10 = (int16_t)rd16(b + 4);
    nw.feels_c10 = (int16_t)rd16(b + 6);
    nw.high_c10 = (int16_t)rd16(b + 8);
    nw.low_c10 = (int16_t)rd16(b + 10);
    nw.humidity = rd16(b + 12);
    nw.wind_deg = rd16(b + 14);
    nw.wind_ms10 = rd16(b + 16);
    nw.wind_level = rd16(b + 18);
    nw.pressure_hpa = rd16(b + 20);
    nw.aqi = (int16_t)rd16(b + 22);
    nw.pm25 = rd16(b + 24);
    nw.pm10 = rd16(b + 26);
    nw.precip_prob = rd16(b + 28);
    nw.precip_mm10 = rd16(b + 30);
    for (int i = 0; i < 4; i++) nw.min_mm10[i] = rd16(b + 32 + i * 2);
    for (int i = 0; i < 5; i++) {
        int off = 40 + i * 4;
        nw.h_hour[i] = b[off];
        nw.h_icon[i] = b[off + 1] % 8;
        nw.h_temp_c10[i] = (int16_t)rd16(b + off + 2);
    }
    nw.alert_lvl = rd16(b + 60);
    if (nw.alert_lvl > 4) nw.alert_lvl = 0;
    memcpy(nw.cond, b + 62, 15); nw.cond[15] = '\0';
    memcpy(nw.alert_title, b + 78, sizeof(nw.alert_title) - 1); nw.alert_title[sizeof(nw.alert_title) - 1] = '\0';
    memcpy(nw.alert_text, b + 142, sizeof(nw.alert_text) - 1); nw.alert_text[sizeof(nw.alert_text) - 1] = '\0';
    utf8_trim_partial(nw.cond);
    utf8_trim_partial(nw.alert_title);
    utf8_trim_partial(nw.alert_text);
    if (len >= 354) {
        memcpy(nw.loc, b + 322, 27); nw.loc[27] = '\0';
        utf8_trim_partial(nw.loc);
    }
    if (len >= 390) {
        memcpy(nw.lmk, b + 354, 31); nw.lmk[31] = '\0';
        utf8_trim_partial(nw.lmk);
    }
    note_app_loc_if_valid(nw.loc, nw.lmk);
    preserve_w_loc_lmk(nw);
    commit_weather_state(nw);
}

static void parse_weather_json(const char* body) {
    if (!body) return;
    const char* wp = find_val(body, "w");
    if (!wp || *wp != '{') return;
    WeatherState nw = {};
    nw.valid = true;
    nw.upd_ms = now_ms();
    nw.daily_mode = json_get_int(wp, "dm", 0) != 0;
    nw.icon = json_get_int(wp, "wi", 3); if (nw.icon < 0 || nw.icon > 7) nw.icon = 3;
    nw.temp_c10 = json_get_int(wp, "wt", 0);
    nw.feels_c10 = json_get_int(wp, "wf", 0);
    nw.high_c10 = json_get_int(wp, "wH", 0);
    nw.low_c10 = json_get_int(wp, "wL", 0);
    nw.humidity = json_get_int(wp, "wh", 0);
    nw.wind_deg = json_get_int(wp, "wd", 0);
    nw.wind_ms10 = json_get_int(wp, "wm", 0);
    nw.wind_level = json_get_int(wp, "wl", 0);
    nw.pressure_hpa = json_get_int(wp, "wp", 1013);
    nw.aqi = json_get_int(wp, "wa", -1);
    nw.pm25 = json_get_int(wp, "p25", 0);
    nw.pm10 = json_get_int(wp, "p10", 0);
    nw.precip_prob = json_get_int(wp, "pp", 0);
    nw.precip_mm10 = json_get_int(wp, "pm", 0);
    for (int i = 0; i < 4; i++) {
        char k[8]; snprintf(k, sizeof(k), "m%d", i);
        nw.min_mm10[i] = json_get_int(wp, k, 0);
    }
    for (int i = 0; i < 5; i++) {
        char k[8];
        snprintf(k, sizeof(k), "hk%d", i);
        int hk = json_get_int(wp, k, 0);
        nw.h_hour[i] = (hk >> 8) & 0xFF;
        nw.h_icon[i] = hk & 0xFF;
        snprintf(k, sizeof(k), "ht%d", i);
        nw.h_temp_c10[i] = json_get_int(wp, k, 0);
        nw.h_prob[i] = 0;
    }
    nw.alert_lvl = json_get_int(wp, "al", 0);
    if (nw.alert_lvl < 0 || nw.alert_lvl > 4) nw.alert_lvl = 0;
    json_get_str(wp, "cond", nw.cond, sizeof(nw.cond));
    json_get_str(wp, "loc", nw.loc, sizeof(nw.loc));
    json_get_str(wp, "lmk", nw.lmk, sizeof(nw.lmk));
    json_get_str(wp, "at", nw.alert_title, sizeof(nw.alert_title));
    json_get_str(wp, "ax", nw.alert_text, sizeof(nw.alert_text));
    utf8_trim_partial(nw.cond);
    utf8_trim_partial(nw.alert_title);
    utf8_trim_partial(nw.alert_text);
    utf8_trim_partial(nw.loc);
    utf8_trim_partial(nw.lmk);
    // 天气同源海拔与经纬度：APP 计算天气所用的坐标与 Open-Meteo 地形海拔一起下发，杜绝地名与海拔来自两地
    {
        int welev = json_get_int(wp, "welev", -99999);
        float wlat = json_get_float(wp, "wlat", 0.0f);
        float wlon = json_get_float(wp, "wlon", 0.0f);
        if (welev > -1000 && welev < 9000) {
            s_wx_elev_m = welev;
            s_wx_elev_ok = true;
            s_wx_elev_ms = now_ms();
            s_wx_elev_lat = wlat;
            s_wx_elev_lon = wlon;
        }
        if ((wlat != 0.0f || wlon != 0.0f) && wlat > -85.0f && wlat < 85.0f && wlon > -180.0f && wlon < 180.0f) {
            s_self_lat = wlat;
            s_self_lon = wlon;
        }
    }
    note_app_loc_if_valid(nw.loc, nw.lmk);
    preserve_w_loc_lmk(nw);
    commit_weather_state(nw);
}

static void handle_nav_json(const char* body) {
    bool has_w = json_has_key(body, "w") && find_val(body, "w") && *find_val(body, "w") == '{';
    bool has_areas = json_has_key(body, "areas");
    if (has_w) parse_weather_json(body);
    if (json_has_key(body, "roads") || json_has_key(body, "route") || has_areas ||
        json_has_key(body, "hdg") || json_has_key(body, "mpp")) {
        parse_map_json(body);
    }
    bool has_nav_fields = json_has_key(body, "turn") || json_has_key(body, "dist") ||
                          json_has_key(body, "speed") || json_get_bool(body, "stop");
    if (has_nav_fields || (!json_has_key(body, "roads") && !has_areas && !has_w)) {
        NavData d;
        memset(&d, 0, sizeof(d));
        json_get_str(body, "turn", d.turn, sizeof(d.turn));
        json_get_str(body, "road", d.road, sizeof(d.road));
        json_get_str(body, "eta",  d.eta,  sizeof(d.eta));
        d.dist     = json_get_int(body, "dist", 0);
        d.alt      = json_has_key(body, "alt") ? json_get_int(body, "alt", 0) : -9999;
        d.speed    = json_get_int(body, "speed", 0);
        d.temp     = json_get_int(body, "temp", 0);
        d.has_temp = json_has_key(body, "temp");
        d.stop     = json_get_bool(body, "stop");
        d.manual   = json_get_bool(body, "manual");
        d.fresh    = !d.stop;
        d.phone_data = !d.stop;
        d.stamp_ms = now_ms();
        if (json_has_key(body, "progress")) {
            int pr = json_get_int(body, "progress", 0);
            if (pr < 0) pr = 0;
            if (pr > 100) pr = 100;
            d.progress = (uint8_t)pr;
        }
        uint32_t old_rem = g_nav.rem_m;
        if (d.stop) {
            s_nav_push_sess = false; s_nav_push_open = false; s_nav_home_latch = false;
            s_nav_last_push_ms = 0;
        } else {
            // v41.69：仅「新导航会话首包」解锁唤醒（首包=上一会话静默20s结束后的第一包，或显式唤醒后）；
            // 同会话心跳绝不调用 wake，绝不翻转用户在副屏退回桌面的操作。显式唤醒仍走 /nav/wake 与 BLE cmd=6。
            s_nav_last_push_ms = d.stamp_ms;
            if (!s_nav_push_sess) {
                s_nav_push_sess = true;
                s_nav_home_latch = false;
                s_nav_push_open = true;
            }
        }
        nav_set(d);
        (void)old_rem;
        if (d.stop) clear_map_scene();
        ESP_LOGI(TAG, "nav: push turn=%s dist=%d alt=%d spd=%d temp=%d road=%s",
                 d.turn, d.dist, d.alt, d.speed, d.temp, d.road);
    } else if (!has_areas && !has_w) {
        // 纯道路地图包：刷新导航存活时间，不重置仪表
        xSemaphoreTake(g_nav_mux, portMAX_DELAY);
        g_nav.stamp_ms = now_ms();
        g_nav.phone_data = true;
        g_nav.fresh = true;
        g_nav.stop = false;
        xSemaphoreGive(g_nav_mux);
    }
    // 纯 areas / 纯 w 边带包绝不触发或续命导航页（避免每 30s 天气包把空导航屏幕拉起）
}

// query 参数提取（URL decode 简单的 %XX）
// 简单 JSON 字符串转义（用于手机拉取 AI 任务名/模型名）
static void json_escape_str(const char* in, char* out, size_t out_sz) {
    size_t o = 0;
    if (!out_sz) return;
    for (const char* p = in; p && *p && o + 8 < out_sz; p++) {
        unsigned char c = (unsigned char)*p;
        if (c == '"' || c == '\\') { out[o++] = '\\'; out[o++] = (char)c; }
        else if (c == '\n') { out[o++] = '\\'; out[o++] = 'n'; }
        else if (c == '\r') { out[o++] = '\\'; out[o++] = 'r'; }
        else if (c >= 0x20) { out[o++] = (char)c; }
    }
    out[o] = '\0';
}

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

static bool board_has_wifi_ip(void);
static volatile bool s_wifi_scan_retry_busy = false;
static void wifi_scan_retry_task(void* /*arg*/) {
    wifi_scan_config_t sc = {};
    sc.scan_type = WIFI_SCAN_TYPE_ACTIVE;
    sc.show_hidden = true;
    for (int i = 0; i < 25; ++i) {
        vTaskDelay(pdMS_TO_TICKS(250));
        if (s_wifi_scan_state == 1 || s_wifi_scan_state == 2) break;
        esp_err_t e = esp_wifi_scan_start(&sc, false);
        if (e == ESP_OK) { s_wifi_scan_state = 1; break; }
        if (e == ESP_ERR_WIFI_STATE && !board_has_wifi_ip()) esp_wifi_disconnect();
        snprintf(s_wifi_last_err, sizeof(s_wifi_last_err), "重试扫描中(%d)", i + 1);
    }
    s_wifi_scan_retry_busy = false;
    vTaskDelete(nullptr);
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
        if (e == ESP_ERR_WIFI_STATE && !s_wifi_scan_retry_busy) {
            s_wifi_scan_retry_busy = true;
            s_wifi_last_err[0] = '\0';
            if (xTaskCreate(wifi_scan_retry_task, "wf_scan_rt", 4096, nullptr, 5, nullptr) == pdPASS) {
                return true; // 后台自动断开后重试，UI 显示扫描中
            }
            s_wifi_scan_retry_busy = false;
        }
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

static const char WIFI_CFG_HTML[] = R"html(<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>副屏 WiFi 配网</title><style>body{background:#000;color:#f3f4ef;font:15px system-ui;margin:16px}.c{background:#12151c;border:1px solid #262c38;border-radius:12px;padding:14px;margin-bottom:12px}h1{font-size:18px;color:#38BDF8;margin:0 0 10px}button{background:#38BDF8;color:#000;border:0;border-radius:8px;padding:9px 16px;font-weight:700}input{background:#05070a;color:#fff;border:1px solid #262c38;border-radius:8px;padding:9px;width:calc(100% - 20px);margin:6px 0}.row{padding:9px 10px;border-bottom:1px solid #262c38;cursor:pointer}.row:hover{background:#1c2230}.m{color:#8b95a5;font-size:12px}</style></head><body><div class="c"><h1>副屏 WiFi 配网</h1><button onclick="scan()">扫描附近网络</button><div id="st" class="m">点扫描后等待结果</div><div id="list"></div></div><div class="c"><div>连接指定网络</div><input id="ssid" placeholder="WiFi 名称 (SSID)"><input id="pass" type="password" placeholder="密码（开放网络留空）"><button onclick="connect()">连接</button><div id="msg" class="m"></div></div><script>let aps=[];{let q=new URLSearchParams(location.search).get('ssid');if(q)document.getElementById('ssid').value=q;}async function scan(){document.getElementById('st').textContent='扫描中...';let r=await fetch('/api/wifi/scan').then(x=>x.json());if(r.scanning){setTimeout(scan,1800);return}aps=r.aps||[];document.getElementById('st').textContent='找到 '+aps.length+' 个网络';document.getElementById('list').innerHTML=aps.map((a,i)=>'<div class="row" onclick="pick('+i+')"><b>'+a.ssid+'</b> <span class="m">'+a.rssi+'dBm '+(a.saved?'[已保存]':(a.auth===0?'[开放]':'[加密]'))+'</span></div>').join('')}function pick(i){document.getElementById('ssid').value=aps[i].ssid;document.getElementById('pass').value='';document.getElementById('msg').textContent=aps[i].auth===0?'开放网络，点连接':(aps[i].saved?'已保存密码，点连接':'请输入密码后点连接')}async function connect(){let s=encodeURIComponent(document.getElementById('ssid').value),p=encodeURIComponent(document.getElementById('pass').value);let r=await fetch('/api/wifi/connect?ssid='+s+'&pass='+p).then(x=>x.json());document.getElementById('msg').textContent=r.ok?'已下发连接，请稍候':('连接失败: '+(r.err||'未知'))}</script></body></html>)html";

static void __attribute__((noinline)) handle_wifi_api(int fd, const char* req) {
    static char body[2048];
    static EXT_RAM_BSS_ATTR char r[2400];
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

extern volatile int g_tcp_created;
extern volatile int g_tcp_listen_ok;
extern volatile int g_tcp_sock_err;
extern volatile int g_tcp_bind_err;
extern volatile int g_tcp_bound_port;
extern volatile int g_nav_init_stage;
volatile uint32_t g_tcp_hwm = 0;
extern "C" {
volatile uint32_t g_xa_tx_pkts = 0;
volatile uint32_t g_xa_rx_pkts = 0;
volatile int g_xa_ach_open = 0;
}
RTC_NOINIT_ATTR uint32_t g_nav_rtc_magic;
RTC_NOINIT_ATTR uint32_t g_nav_rtc_boot_cnt;
RTC_NOINIT_ATTR uint32_t g_nav_rtc_reboot_tag;
RTC_NOINIT_ATTR uint32_t g_nav_rtc_reboot_ms;
RTC_NOINIT_ATTR uint32_t g_nav_rtc_reboot_pc;

extern "C" volatile int g_mqpub_why;
extern "C" volatile int g_mqpub_pubret;
extern "C" volatile int g_mqpub_errno;

extern "C" {
volatile int g_mqtt_diag_stage = 0;
volatile int g_mqtt_start_rc = 0;
volatile int g_mqtt_tls_err = 0;
volatile int g_mqtt_err_bits = 0;
char g_mqtt_ev_str[80] = {0};
volatile int g_ssl_mbed_err = 0;
volatile int g_ssl_esp_err = 0;
char g_ssl_err_str[80] = {0};
}

static uint32_t nav_get_boot_cnt(void) {
    static bool s_done = false;
    if (!s_done) {
        s_done = true;
        if (g_nav_rtc_magic != 0x4E563438u) {
            g_nav_rtc_magic = 0x4E563438u;
            g_nav_rtc_boot_cnt = 1;
            g_nav_rtc_reboot_tag = 0;
            g_nav_rtc_reboot_ms = 0;
            g_nav_rtc_reboot_pc = 0;
        } else {
            g_nav_rtc_boot_cnt = g_nav_rtc_boot_cnt + 1;
        }
    }
    return g_nav_rtc_boot_cnt;
}

static void http_routeopts_apply(const uint8_t* b, int len);
static int http_routeopts_count(void);
static void http_routeopts_status(int* cnt, int* sel, int* mode, char* req_s, size_t rsz, uint32_t* seq);
static void http_routeopts_pois_info(char* dest, size_t dsz, int* poi_cnt);
static void http_routeopts_status_text(char* st_s, size_t ssz);
static void http_poilist_apply(const uint8_t* b, int len);
static int http_poilist_count(void);
static void rp_set_status_remote(const char* s);
static void rp_trigger_poi_choice(int idx);
void nav_panel_set_call_banner(const char* txt, int len);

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
        const char ok[] = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n{\"ok\":true}";
        send_all_blocking(fd, ok, (int)strlen(ok));
        return;
    }

    if (strncmp(req, "GET /nettest", 12) == 0) {
        char ipbuf[24] = {0};
        uint32_t ip_net = 0;
        struct addrinfo hints;
        memset(&hints, 0, sizeof(hints));
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_STREAM;
        struct addrinfo* res = nullptr;
        int gr = getaddrinfo("api.tenclass.net", nullptr, &hints, &res);
        int d_err = gr;
        if (gr == 0 && res) {
            struct sockaddr_in* sa = (struct sockaddr_in*)res->ai_addr;
            unsigned char b4[4];
            memcpy(b4, &sa->sin_addr.s_addr, 4);
            snprintf(ipbuf, sizeof(ipbuf), "%u.%u.%u.%u", (unsigned)b4[0], (unsigned)b4[1], (unsigned)b4[2], (unsigned)b4[3]);
            memcpy(&ip_net, &sa->sin_addr.s_addr, 4);
            freeaddrinfo(res);
        }
        auto tcp_probe = [](uint32_t ipn, int port) -> int {
            if (!ipn) return -9999;
            int fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
            if (fd < 0) return -1000 - (int)errno;
            struct timeval tv;
            tv.tv_sec = 5; tv.tv_usec = 0;
            setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
            setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            struct sockaddr_in a;
            memset(&a, 0, sizeof(a));
            a.sin_family = AF_INET;
            a.sin_port = htons((uint16_t)port);
            memcpy(&a.sin_addr.s_addr, &ipn, 4);
            int rc = connect(fd, (struct sockaddr*)&a, sizeof(a));
            int e = (rc == 0) ? 0 : (int)errno;
            close(fd);
            return (rc == 0) ? 0 : -e;
        };
        int c443 = tcp_probe(ip_net, 443);
        int c8883 = tcp_probe(ip_net, 8883);
        int c53 = tcp_probe((uint32_t)ipaddr_addr("223.5.5.5"), 53);
        static char s443[40], s8883[40], s53[40];
        snprintf(s443, sizeof(s443), "%s", c443 == 0 ? "OK" : strerror(-c443));
        snprintf(s8883, sizeof(s8883), "%s", c8883 == 0 ? "OK" : strerror(-c8883));
        snprintf(s53, sizeof(s53), "%s", c53 == 0 ? "OK" : strerror(-c53));
        for (char* q = s443; *q; ++q) if (*q == '"' || *q == '\\' || *q < 32) *q = ' ';
        for (char* q = s8883; *q; ++q) if (*q == '"' || *q == '\\' || *q < 32) *q = ' ';
        for (char* q = s53; *q; ++q) if (*q == '"' || *q == '\\' || *q < 32) *q = ' ';
        uint16_t ikb = (uint16_t)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024);
        uint16_t iblk = (uint16_t)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024);
        char mstr[80], sstr[80];
        snprintf(mstr, sizeof(mstr), "%s", g_mqtt_ev_str);
        snprintf(sstr, sizeof(sstr), "%s", g_ssl_err_str);
        for (char* q = mstr; *q; ++q) if (*q == '"' || *q == '\\' || *q < 32) *q = ' ';
        for (char* q = sstr; *q; ++q) if (*q == '"' || *q == '\\' || *q < 32) *q = ' ';
        static char r[1400];
        int n = snprintf(r, sizeof(r),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n"
            "{\"ok\":true,\"dns_ret\":%d,\"ip\":\"%s\",\"c443\":%d,\"s443\":\"%s\",\"c8883\":%d,\"s8883\":\"%s\",\"c53\":%d,\"s53\":\"%s\","
            "\"ikb\":%u,\"iblk\":%u,\"thwm\":%u,\"ds\":%d,"
            "\"mstage\":%d,\"mstart\":%d,\"mtls\":%d,\"mbits\":%u,\"mstr\":\"%s\","
            "\"smbed\":%d,\"sesp\":%d,\"sstr\":\"%s\",\"rr\":%u,\"bc\":%u,\"minikb\":%u,\"rtag\":%u,\"rms\":%u,\"rpc\":%u,\"ach\":%d,\"atx\":%u,\"arx\":%u,\"mwhy\":%d,\"mret\":%d,\"merr\":%d}",
            CORS_HDR, d_err, ipbuf, c443, s443, c8883, s8883, c53, s53, (unsigned)ikb, (unsigned)iblk,
            (unsigned)g_tcp_hwm, (int)Application::GetInstance().GetDeviceState(),
            g_mqtt_diag_stage, g_mqtt_start_rc, g_mqtt_tls_err, (unsigned)g_mqtt_err_bits, mstr,
            g_ssl_mbed_err, g_ssl_esp_err, sstr,
            (unsigned)esp_reset_reason(), (unsigned)nav_get_boot_cnt(), (unsigned)(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL) / 1024),
            (unsigned)g_nav_rtc_reboot_tag, (unsigned)g_nav_rtc_reboot_ms, (unsigned)g_nav_rtc_reboot_pc,
            g_xa_ach_open, (unsigned)g_xa_tx_pkts, (unsigned)g_xa_rx_pkts,
            (int)g_mqpub_why, (int)g_mqpub_pubret, (int)g_mqpub_errno);
        if (n < 0 || n >= (int)sizeof(r)) n = (int)sizeof(r) - 1;
        send_all_blocking(fd, r, n);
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
        // nav_tcp_task 单任务串行处理，静态缓冲避免 -Werror=frame-larger-than=1536
        static EXT_RAM_BSS_ATTR char r[3072];
        static char tf_f[160];
        nav_tf_status_fields(tf_f, sizeof(tf_f));
        const char* xraw = nav_xiaozhi_real_status();
        if (!xraw || !xraw[0]) xraw = nav_xiaozhi_status_text();
        char xs[64], ac[16], ou[48], wcs[28];
        {
            portENTER_CRITICAL(&g_w_lock);
            int wi = 0;
            for (int k = 0; k < (int)sizeof(g_w.cond) - 1 && wi < (int)sizeof(wcs) - 1; k++) {
                char ch = g_w.cond[k];
                if (ch == '\0') break;
                wcs[wi++] = (ch < 32 || ch == '"' || ch == '\\') ? ' ' : ch;
            }
            wcs[wi] = '\0';
            portEXIT_CRITICAL(&g_w_lock);
        }
        char wlocs[32], wlms[36];
        {
            portENTER_CRITICAL(&g_w_lock);
            int li = 0;
            for (int k = 0; k < (int)sizeof(g_w.loc) - 1 && li < (int)sizeof(wlocs) - 1; k++) {
                char ch = g_w.loc[k]; if (!ch) break;
                wlocs[li++] = (ch < 32 || ch == '"' || ch == '\\') ? ' ' : ch;
            }
            wlocs[li] = '\0';
            int lj = 0;
            for (int k = 0; k < (int)sizeof(g_w.lmk) - 1 && lj < (int)sizeof(wlms) - 1; k++) {
                char ch = g_w.lmk[k]; if (!ch) break;
                wlms[lj++] = (ch < 32 || ch == '"' || ch == '\\') ? ' ' : ch;
            }
            wlms[lj] = '\0';
            portEXIT_CRITICAL(&g_w_lock);
        }
        char wls[8];
        {
            portENTER_CRITICAL(&g_w_lock);
            memcpy(wls, s_wloc_src, sizeof(wls)); wls[7] = '\0';
            portEXIT_CRITICAL(&g_w_lock);
        }
        int icdr = (g_lch_w_ic && g_lch_w_ic_buf && s_lch_w_lmk_drawn) ? 1 : 0;
        int xi = 0;
        for (const char* p = xraw; p && *p && xi < (int)sizeof(xs) - 1; ++p) {
            char ch = *p;
            xs[xi++] = (ch < 32 || ch == '"' || ch == '\\') ? ' ' : ch;
        }
        xs[xi] = '\0';
        snprintf(ac, sizeof(ac), "%s", nav_xiaozhi_act_code());
        int mqtt_cfg = 0, ws_cfg = 0;
        nav_read_proto_diag(&mqtt_cfg, &ws_cfg, ou, (int)sizeof(ou));
        time_t tn = time(nullptr);
        struct tm tti;
        int time_ok = (localtime_r(&tn, &tti) && tti.tm_year + 1900 >= 2024) ? 1 : 0;
        int n = snprintf(r, sizeof(r),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n"
            "{\"ok\":true,\"ver\":\"v41.72\",\"nav_portrait\":%d,\"roads\":%d,\"route_n\":%d,"
            "\"ble_conn\":%d,\"ble_mtu\":%d,\"ble_crc_err\":%lu,\"ble_msg_ok\":%lu,\"ble_rx_age_ms\":%lu,"
            "\"settings_open\":%d,\"vol\":%d,\"bri\":%d,\"t_ok\":%lu,\"t_err\":%lu,\"t_frames\":%lu,\"t_lx\":%d,\"t_ly\":%d,\"drag\":%d,\"music_open\":%d,\"music_manual\":%d,\"music_snooze\":%d,\"music_auto\":%d,\"lane_n\":%d,\"alt_now\":%d,\"wx_elev\":%d,\"north_up\":%d,\"m_rx\":%lu,\"m_len\":%d,"
            "\"lch_mode\":%d,\"ble_init_rc\":%d,\"ble_adv_rc\":%d,\"ble_sync\":%d,\"ble_mem\":%d,\"ble_blk\":%d,"
            "\"dev_state\":%d,\"map_th\":%d,\"ui_light\":%d,\"xiao_status\":\"%s\",\"heap\":%u,\"time_ok\":%d,\"mc\":%d,\"ml\":%d,"
            "\"ui_hb\":%lu,\"act_code\":\"%s\",\"mqtt_cfg\":%d,\"ws_cfg\":%d,\"flush_to\":%lu,\"ota_url\":\"%s\",\"areas\":%d,\"w_open\":%d,\"w_valid\":%d,\"w_page\":%d,\"wcond\":\"%s\",\"wloc\":\"%s\",\"wlmk\":\"%s\",\"wlsrc\":\"%s\",\"icdr\":%d,\"dash_open\":%d,\"tcp_l\":%d,\"tcp_c\":%d,\"tcp_serr\":%d,\"tcp_berr\":%d,\"m3d\":%d,\"ai_open\":%d,\"ai_task\":%d,\"ai_task_pct\":%d,\"ai_page\":%d,\"nst\":%d,\"opus_hwm\":%u,\"int_free\":%u%s}",
            CORS_HDR, (int)g_portrait_on, roads_n, route_pts,
            ble_conn, ble_mtu, (unsigned long)ble_crc_err, (unsigned long)ble_msg_ok, (unsigned long)ble_rx_age,
            (int)g_set_open, g_vol_target_ui, g_bri_target_ui,
            (unsigned long)t_ok, (unsigned long)t_err, (unsigned long)t_fr, t_lx, t_ly, (int)g_slider_drag_act, (int)g_music_open, (int)g_music_manual, (int)g_music_snooze, (int)g_music_auto, (int)s_lane_cnt, disp_alt_now(), (int)s_wx_elev_m, (int)g_north_up, (unsigned long)g_music_rx_cnt, (int)strlen(g_music_title), (int)g_home_lch_mode, g_nav_ble_init_rc, g_nav_ble_adv_rc, g_nav_ble_sync_cnt, g_nav_ble_int_free, g_nav_ble_int_blk,
            (int)Application::GetInstance().GetDeviceState(), g_map_preset_idx, (int)g_ui_light,
            xs, (unsigned)esp_get_free_heap_size(), (int)time_ok,
            (int)g_music_has_cover, (int)strlen(g_music_lyric),
            (unsigned long)g_ui_hb, ac, mqtt_cfg, ws_cfg, (unsigned long)nav_lcd_flush_timeouts(), ou,
            g_map ? (int)g_map->area_cnt : 0, (int)g_weather_open, (int)g_w.valid, g_weather_page, wcs, wlocs, wlms, wls, icdr, (int)g_dash_open, (int)g_tcp_listen_ok, (int)g_tcp_created, (int)g_tcp_sock_err, (int)g_tcp_bind_err, (int)g_map_3d, (int)g_ai_open, (int)s_ai_task_state, (int)s_ai_task_pct, g_ai_page_idx, (int)g_nav_init_stage, (unsigned)Application::GetInstance().GetAudioService().GetOpusStackHwmBytes(), (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), tf_f);
        if (n < 0 || n >= (int)sizeof(r)) n = (int)sizeof(r) - 1;
        send_all_blocking(fd, r, n);
        return;
    }

    if (strncmp(req, "GET /aistate", 12) == 0) {
        static EXT_RAM_BSS_ATTR char asb[6144];
        static EXT_RAM_BSS_ATTR char en[200];
        static EXT_RAM_BSS_ATTR char em[140];
        static EXT_RAM_BSS_ATTR char ed[1800];
        static EXT_RAM_BSS_ATTR char eo[2400];
        static EXT_RAM_BSS_ATTR char epm[600];
        char esig[80] = {0}, epick[200] = {0};
        json_escape_str(s_ai_task_name, en, sizeof(en));
        json_escape_str(s_ai_task_model, em, sizeof(em));
        json_escape_str(s_ai_task_detail, ed, sizeof(ed));
        json_escape_str(s_ai_opts, eo, sizeof(eo));
        json_escape_str(s_ai_optsig, esig, sizeof(esig));
        json_escape_str(s_ai_pick, epick, sizeof(epick));
        json_escape_str(s_ai_pick_pmsg, epm, sizeof(epm));
        int an = snprintf(asb, sizeof(asb),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n"
            "{\"ok\":true,\"seq\":%lu,\"state\":%d,\"pct\":%d,\"name\":\"%s\",\"model\":\"%s\",\"detail\":\"%s\""
            ",\"opts\":\"%s\",\"optsig\":\"%s\",\"pick\":\"%s\",\"pick_seq\":%lu,\"pmsg\":\"%s\",\"mqtop\":\"%s\"}",
            CORS_HDR, (unsigned long)s_ai_task_seq.load(), (int)s_ai_task_state, (int)s_ai_task_pct, en, em, ed,
            eo, esig, epick, (unsigned long)s_ai_pick_seq.load(), epm, nav_mirror_topic());
        if (an < 0 || an >= (int)sizeof(asb)) an = (int)sizeof(asb) - 1;
        send_all_blocking(fd, asb, an);
        return;
    }

    if (strncmp(req, "GET /aitask", 11) == 0 || strncmp(req, "POST /aitask", 12) == 0) {
        char ev[64] = {0}, nm[96] = {0}, md[64] = {0}, stb[16] = {0}, pcb[16] = {0};
        char pk[64] = {0}, sig[64] = {0}, pm[280] = {0};
        static EXT_RAM_BSS_ATTR char dt[1000];
        static EXT_RAM_BSS_ATTR char opts_q[1100];
        dt[0] = '\0';
        opts_q[0] = '\0';
        query_param(req, "event", ev, sizeof(ev));
        query_param(req, "state", stb, sizeof(stb));
        query_param(req, "pct", pcb, sizeof(pcb));
        query_param(req, "name", nm, sizeof(nm));
        query_param(req, "model", md, sizeof(md));
        query_param(req, "detail", dt, sizeof(dt));
        query_param(req, "opts", opts_q, sizeof(opts_q));
        query_param(req, "pick", pk, sizeof(pk));
        query_param(req, "optsig", sig, sizeof(sig));
        query_param(req, "pmsg", pm, sizeof(pm));
        if (!stb[0]) {
            // Pure phone pick or PC receipt: metadata only, NEVER reset task state via ai_task_apply_http
            if (pm[0]) {
                snprintf(s_ai_pick_pmsg, sizeof(s_ai_pick_pmsg), "%.240s", pm);
                utf8_trim_partial(s_ai_pick_pmsg);
                nav_mirror_ai_state(); // v41.71 PC 回执镜像上行
            }
            if (pk[0]) {
                snprintf(s_ai_pick, sizeof(s_ai_pick), "%.40s#%.10s", sig, pk);
                utf8_trim_partial(s_ai_pick);
                s_ai_pick_pmsg[0] = '\0';
                s_ai_pick_seq.fetch_add(1);
                nav_mirror_ai_state(); // v41.71 手机/PC 点选结果镜像上行
            }
            static EXT_RAM_BSS_ATTR char mpb[640];
            int mn = snprintf(mpb, sizeof(mpb),
                "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n"
                "{\"ok\":true,\"state\":%d,\"pct\":%d,\"pick_seq\":%lu}",
                CORS_HDR, (int)s_ai_task_state, (int)s_ai_task_pct, (unsigned long)s_ai_pick_seq.load());
            if (mn < 0 || mn >= (int)sizeof(mpb)) mn = (int)sizeof(mpb) - 1;
            send_all_blocking(fd, mpb, mn);
            return;
        }
        int state = atoi(stb);
        int pct = pcb[0] ? atoi(pcb) : -1;
        if (state == 3 && pct < 0) pct = 100;
        if (state == 2 && pct < 0) pct = 50;
        if (state == 1 && pct < 0) pct = s_ai_task_pct;
        if (state == 0) pct = 0;
        bool popup = (query_int(req, "popup", 0) != 0);
        ai_task_apply_http(state, pct, nm, md, popup);
        if (dt[0]) {
            snprintf(s_ai_task_detail, sizeof(s_ai_task_detail), "%.990s", dt);
            utf8_trim_partial(s_ai_task_detail);
        } else if (state != 1 && state != 3) {
            s_ai_task_detail[0] = '\0';
        }
        if (opts_q[0]) {
            snprintf(s_ai_opts, sizeof(s_ai_opts), "%.900s", opts_q);
            utf8_trim_partial(s_ai_opts);
        } else if (state != 1) {
            s_ai_opts[0] = '\0';
        }
        if (sig[0]) {
            snprintf(s_ai_optsig, sizeof(s_ai_optsig), "%.45s", sig);
            utf8_trim_partial(s_ai_optsig);
        } else if (state != 1) {
            s_ai_optsig[0] = '\0';
        }
        if (state != 1) s_ai_pick_pmsg[0] = '\0';
        static EXT_RAM_BSS_ATTR char atb[512];
        int n = snprintf(atb, sizeof(atb),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n"
            "{\"ok\":true,\"state\":%d,\"pct\":%d,\"ai_page\":%d,\"popup\":%d}",
            CORS_HDR, (int)s_ai_task_state, (int)s_ai_task_pct, g_ai_page_idx,
            (int)(s_ai_task_popup_pending ? 1 : 0));
        if (n < 0 || n >= (int)sizeof(atb)) n = (int)sizeof(atb) - 1;
        send_all_blocking(fd, atb, n);
        return;
    }

    if (strncmp(req, "GET /timesync", 13) == 0) {
        long long ts = (long long)query_int(req, "t", 0);
        time_t nowt = time(nullptr);
        bool ts_ok = (ts > 1700000000LL && ts < 2147000000LL);
        bool clock_ok = ((long long)nowt > 1700000000LL && (long long)nowt < 2147000000LL);
        long long diff = (long long)nowt - ts;
        if (diff < 0) diff = -diff;
        // v41.67：已对时的板子只接受与当前时间相差 ≤5 分钟的对时戳（时钟未对时则首包无条件接受）。
        // 旧逻辑任意 1700000000..2147000000 的戳都直接 settimeofday，外部误传「本地时间(+8h)」会让副屏时钟快进几个小时。
        bool applied = false;
        if (ts_ok && (!clock_ok || diff <= 300LL)) {
            struct timeval tv;
            tv.tv_sec = (time_t)ts;
            tv.tv_usec = 0;
            settimeofday(&tv, nullptr);
            applied = true;
        } else if (ts_ok) {
            ESP_LOGW(TAG, "timesync rejected: ts=%lld now=%lld diff=%lld", ts, (long long)nowt, diff);
        }
        static EXT_RAM_BSS_ATTR char tsb[512];
        int tn = snprintf(tsb, sizeof(tsb),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n"
            "{\"ok\":true,\"applied\":%d,\"now\":%lld}", CORS_HDR, (int)applied, (long long)time(nullptr));
        if (tn < 0 || tn >= (int)sizeof(tsb)) tn = (int)sizeof(tsb) - 1;
        send_all_blocking(fd, tsb, tn);
        return;
    }

    if (strncmp(req, "GET /wfix", 9) == 0) {
        s_force_self_wx = true;
        char r[512];
        int n = snprintf(r, sizeof(r),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"queued\":1}", CORS_HDR);
        if (n < 0 || n >= (int)sizeof(r)) n = (int)sizeof(r) - 1;
        send_all_blocking(fd, r, n);
        return;
    }

    if (strncmp(req, "GET /xtest", 10) == 0) {
        const char* q = strchr(req, '?');
        if (q && strstr(q, "cmd=toggle")) Application::GetInstance().ToggleChatState();
        else if (q && strstr(q, "cmd=stop")) Application::GetInstance().StopListening();
        else if (q && strstr(q, "cmd=start")) Application::GetInstance().StartListening();
        static char r[512];
        int n = snprintf(r, sizeof(r),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n"
            "{\"ok\":true,\"ds\":%d,\"ach\":%d,\"atx\":%u,\"arx\":%u}",
            CORS_HDR, (int)Application::GetInstance().GetDeviceState(), g_xa_ach_open,
            (unsigned)g_xa_tx_pkts, (unsigned)g_xa_rx_pkts);
        if (n < 0 || n >= (int)sizeof(r)) n = (int)sizeof(r) - 1;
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
    if (strncmp(req, "GET /weather", 12) == 0) {
        int c = query_int(req, "open", 1);
        g_req_w_cmd.store(c);
        char r[512];
        int n = snprintf(r, sizeof(r), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"cmd\":%d}", CORS_HDR, c);
        if (n < 0 || n >= (int)sizeof(r)) n = (int)sizeof(r) - 1;
        send_all_blocking(fd, r, n);
        return;
    }
    if (strncmp(req, "GET /nav3d", 10) == 0) {
        int on = query_int(req, "on", -1);
        if (on == 0 || on == 1) { g_map_3d = (on != 0); g_map_3d_dirty = true; }
        int pt = query_int(req, "pitch", -1);
        if (pt >= 20 && pt <= 80) g_map_3d_pitch = (float)pt;
        g_map_dirty = true;
        if (g_map_obj) lv_obj_invalidate(g_map_obj);
        char r[512];
        int n = snprintf(r, sizeof(r), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"m3d\":%d,\"pitch\":%d}",
                         CORS_HDR, (int)g_map_3d, (int)g_map_3d_pitch);
        if (n < 0 || n >= (int)sizeof(r)) n = (int)sizeof(r) - 1;
        send_all_blocking(fd, r, n);
        return;
    }
    if (strncmp(req, "GET /aiconfig", 13) == 0) {
        char u[160];
        if (query_param(req, "url", u, sizeof(u)) && u[0]) {
            if (strncmp(u, "http://", 7) == 0) {
                snprintf(g_ai_url, sizeof(g_ai_url), "%.159s", u);
                Settings st("nav_ui", true);
                st.SetString("ai_url", g_ai_url);
            }
        }
        int opn = query_int(req, "open", 0);
        if (opn == 1) g_req_lch_app.store(5);
        ai_request_fetch(true);
        char r[512];
        int n = snprintf(r, sizeof(r), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"open\":%d}",
                         CORS_HDR, opn);
        if (n < 0 || n >= (int)sizeof(r)) n = (int)sizeof(r) - 1;
        send_all_blocking(fd, r, n);
        return;
    }
    // ---------------- 本机网络收音机 / MP3 播客 HTTP 接口 ----------------
    if (strncmp(req, "GET /wakecfg", 12) == 0) {
        extern void custom_wake_set_threshold_percent(int pct);
        extern int custom_wake_get_threshold_percent();
        int th = query_int(req, "th", -1);
        if (th >= 15 && th <= 90) custom_wake_set_threshold_percent(th);
        char wj[512];
        int wn = snprintf(wj, sizeof(wj), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"th\":%d}", CORS_HDR, custom_wake_get_threshold_percent());
        if (wn < 0 || wn >= (int)sizeof(wj)) wn = (int)sizeof(wj) - 1;
        send_all_blocking(fd, wj, wn);
        return;
    }

    if (strncmp(req, "GET /radio", 10) == 0) {
        char cmd[24] = {0};
        query_param(req, "cmd", cmd, sizeof(cmd));
        if (cmd[0]) {
            if (strcmp(cmd, "play") == 0) { nav_radio_set_want_play(true); g_req_rad_open.store(true); }
            else if (strcmp(cmd, "pause") == 0) nav_radio_set_want_play(false);
            else if (strcmp(cmd, "toggle") == 0) { nav_radio_play_pause(); g_req_rad_open.store(true); }
            else if (strcmp(cmd, "next") == 0) { nav_radio_next(); g_req_rad_open.store(true); }
            else if (strcmp(cmd, "prev") == 0) { nav_radio_prev(); g_req_rad_open.store(true); }
            else if (strcmp(cmd, "open") == 0) g_req_rad_open.store(true);
            else if (strcmp(cmd, "close") == 0) g_req_lch_cmd.store(1);
            else if (strcmp(cmd, "idx") == 0) { int ix = query_int(req, "i", query_int(req, "idx", 0)); nav_radio_play_index(ix); g_req_rad_open.store(true); }
            else if (strcmp(cmd, "menu") == 0) { int cat = query_int(req, "cat", 0); if (cat < 0) cat = 0; if (cat > 4) cat = 4; g_req_rad_view.store(cat + 1); }
            else if (strcmp(cmd, "view") == 0) g_req_rad_view.store(0);
            else if (strcmp(cmd, "vol") == 0) { int v = query_int(req, "vol", -1); if (v >= 0 && v <= 100) g_req_rad_vol.store(v); }
            else if (strcmp(cmd, "volup") == 0) g_req_rad_vol_delta.fetch_add(10);
            else if (strcmp(cmd, "voldown") == 0) g_req_rad_vol_delta.fetch_add(-10);
        }
        char u[240] = {0}, nm[96] = {0};
        if (query_param(req, "url", u, sizeof(u)) && u[0] && strncmp(u, "http", 4) == 0) {
            query_param(req, "name", nm, sizeof(nm));
            int dur = query_int(req, "dur", 0);
            int pod = query_int(req, "pod", dur > 0 ? 1 : 0);
            nav_radio_play_custom(u, nm[0] ? nm : "自定义 MP3", dur, pod != 0);
            g_req_rad_open.store(true);
        }
        static EXT_RAM_BSS_ATTR char rr[2048];
        char en[160], et[24], es[200];
        strncpy(en, nav_radio_cur_name(), sizeof(en) - 1); en[sizeof(en) - 1] = '\0';
        for (char* p = en; *p; ++p) if (*p == '"' || *p == '\\') *p = '\'';
        strncpy(et, nav_radio_cur_tag(), sizeof(et) - 1); et[sizeof(et) - 1] = '\0';
        for (char* p = et; *p; ++p) if (*p == '"' || *p == '\\') *p = ' ';
        strncpy(es, nav_radio_status_text(), sizeof(es) - 1); es[sizeof(es) - 1] = '\0';
        for (char* p = es; *p; ++p) if (*p == '"' || *p == '\\') *p = ' ';
        AudioCodec* rc = Board::GetInstance().GetAudioCodec();
        int vol = g_vol_target_ui >= 0 ? g_vol_target_ui : (rc ? rc->output_volume() : -1);
        int n = snprintf(rr, sizeof(rr),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n"
            "{\"ok\":true,\"open\":%d,\"menu\":%d,\"cat\":%d,\"playing\":%d,\"busy\":%d,\"want\":%d,\"idx\":%d,"
            "\"name\":\"%s\",\"tag\":\"%s\",\"pod\":%d,\"pos_ms\":%lu,\"dur_ms\":%lu,\"kbps\":%d,\"vol\":%d,\"ds\":%d,\"status\":\"%s\",\"buf_ms\":%d}",
            CORS_HDR, (int)g_rad_open, (int)g_rad_menu, g_rad_cat, (int)nav_radio_is_playing(),
            (int)nav_radio_is_busy(), (int)nav_radio_wants_play(), nav_radio_cur_index(),
            en, et, (int)nav_radio_is_pod(), (unsigned long)nav_radio_pos_ms(),
            (unsigned long)nav_radio_dur_ms(), nav_radio_bitrate_kbps(), vol,
            (int)Application::GetInstance().GetDeviceState(), es, nav_radio_buf_ms());
        if (n < 0 || n >= (int)sizeof(rr)) n = (int)sizeof(rr) - 1;
        send_all_blocking(fd, rr, n);
        return;
    }

    if (strncmp(req, "POST /radio", 11) == 0) {
        static EXT_RAM_BSS_ATTR char body[49152];
        static EXT_RAM_BSS_ATTR NavRadioStation ep_items[16];
        int body_len = 0;
        const char* hdr_end = strstr(req, "\r\n\r\n");
        if (hdr_end) {
            int blen = req_len - (int)((hdr_end + 4) - req);
            const char* clp = strstr(req, "Content-Length:");
            if (!clp) clp = strstr(req, "content-length:");
            if (clp) { long cl = atol(clp + 15); if (cl >= 0 && cl < blen) blen = (int)cl; }
            body_len = blen;
            if (body_len < 0) body_len = 0;
            if (body_len > (int)sizeof(body) - 1) body_len = (int)sizeof(body) - 1;
            memcpy(body, hdr_end + 4, (size_t)body_len);
            body[body_len] = '\0';
        }
        char cmd[24] = {0};
        json_get_str(body, "cmd", cmd, sizeof(cmd));
        int has_cmd = cmd[0] ? 1 : 0;
        if (has_cmd) {
            if (strcmp(cmd, "open") == 0) g_req_rad_open.store(true);
            else if (strcmp(cmd, "close") == 0) g_req_lch_cmd.store(1);
            else if (strcmp(cmd, "play") == 0) { nav_radio_set_want_play(true); g_req_rad_open.store(true); }
            else if (strcmp(cmd, "pause") == 0) nav_radio_set_want_play(false);
            else if (strcmp(cmd, "toggle") == 0) { nav_radio_play_pause(); g_req_rad_open.store(true); }
            else if (strcmp(cmd, "next") == 0) { nav_radio_next(); g_req_rad_open.store(true); }
            else if (strcmp(cmd, "prev") == 0) { nav_radio_prev(); g_req_rad_open.store(true); }
            else if (strcmp(cmd, "volup") == 0) g_req_rad_vol_delta.fetch_add(10);
            else if (strcmp(cmd, "voldown") == 0) g_req_rad_vol_delta.fetch_add(-10);
            else if (strcmp(cmd, "menu") == 0) { int cat = json_get_int(body, "cat", 0); if (cat < 0) cat = 0; if (cat > 4) cat = 4; g_req_rad_view.store(cat + 1); }
        }
        int pods_set = -1;
        const char* eps = strstr(body, "\"episodes\"");
        if (eps) {
            const char* arr = strchr(eps, '[');
            const char* end_arr = arr ? strchr(arr, ']') : nullptr;
            int cnt = 0;
            const char* p = arr;
            while (p && end_arr && p < end_arr && cnt < 16) {
                const char* ob = strchr(p, '{');
                if (!ob || ob >= end_arr) break;
                const char* oe = strchr(ob, '}');
                if (!oe || oe > end_arr) break;
                char saved = *(char*)oe;
                *(char*)oe = '\0';
                char u[256] = {0}, nm[80] = {0};
                json_get_str(ob, "url", u, sizeof(u));
                if (!u[0]) json_get_str(ob, "mp3", u, sizeof(u));
                bool has_u = u[0] != '\0';
                json_get_str(ob, "name", nm, sizeof(nm));
                if (!nm[0]) json_get_str(ob, "title", nm, sizeof(nm));
                int dur = json_get_int(ob, "dur", json_get_int(ob, "duration", 0));
                *(char*)oe = saved;
                if (has_u && strncmp(u, "http", 4) == 0) {
                    NavRadioStation* it = &ep_items[cnt];
                    memset(it, 0, sizeof(*it));
                    strncpy(it->url, u, sizeof(it->url) - 1);
                    strncpy(it->name, nm[0] ? nm : "播客单集", sizeof(it->name) - 1);
                    strncpy(it->tag, "播客", sizeof(it->tag) - 1);
                    it->dur_s = dur > 0 ? dur : 0;
                    it->is_pod = true;
                    cnt++;
                }
                p = oe + 1;
            }
            nav_radio_set_podcasts(ep_items, cnt);
            pods_set = cnt;
            if (json_get_int(body, "podtab", 0) != 0 || json_get_int(body, "open", 0) != 0) {
                if (json_get_int(body, "podtab", 0) != 0) g_req_rad_view.store(5);
                else g_req_rad_open.store(true);
            }
        } else {
            char u[256] = {0}, nm[80] = {0};
            json_get_str(body, "url", u, sizeof(u));
            if (u[0] && strncmp(u, "http", 4) == 0) {
                json_get_str(body, "name", nm, sizeof(nm));
                int dur = json_get_int(body, "dur", 0);
                int pod = json_get_int(body, "pod", dur > 0 ? 1 : 0);
                const char* pb = strstr(body, "\"pod\"");
                if (pb && strstr(pb, "true") && strstr(pb, "true") < pb + 10) pod = 1;
                nav_radio_play_custom(u, nm[0] ? nm : "播客单集", dur, pod != 0);
                if (!has_cmd || strcmp(cmd, "play") == 0 || strcmp(cmd, "pod") == 0) g_req_rad_open.store(true);
            }
        }
        static EXT_RAM_BSS_ATTR char pr[1024];
        int n = snprintf(pr, sizeof(pr),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"pods\":%d}",
            CORS_HDR, pods_set);
        if (n < 0 || n >= (int)sizeof(pr)) n = (int)sizeof(pr) - 1;
        send_all_blocking(fd, pr, n);
        return;
    }

    if (strncmp(req, "GET /routeopts", 14) == 0) {
        char mb[112];
        if (query_param(req, "msg", mb, sizeof(mb)) && mb[0]) rp_set_status_remote(mb);
        int poi_test = query_int(req, "poi", -1);
        if (poi_test >= 0) rp_trigger_poi_choice(poi_test);
        // 副屏不做任何选路选择，也不因手机同步候选/查询状态而切换或退出当前页面
        (void)query_int(req, "open", -1);
        static EXT_RAM_BSS_ATTR char ro[2048];
        int cnt = 0, lsel = 0, lmode = 0; char req_s[64] = {0}; uint32_t rseq = 0;
        http_routeopts_status(&cnt, &lsel, &lmode, req_s, sizeof(req_s), &rseq);
        char dest_s[80] = {0}; int p_cnt = 0;
        http_routeopts_pois_info(dest_s, sizeof(dest_s), &p_cnt);
        char st_s[96] = {0};
        http_routeopts_status_text(st_s, sizeof(st_s));
        for (char* p = req_s; *p; ++p) if (*p == '"' || *p == '\\') *p = ' ';
        for (char* p = dest_s; *p; ++p) if (*p == '"' || *p == '\\') *p = ' ';
        for (char* p = st_s; *p; ++p) if (*p == '"' || *p == '\\') *p = ' ';
        int n = snprintf(ro, sizeof(ro),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n"
            "{\"ok\":true,\"open\":%d,\"count\":%d,\"sel\":%d,\"mode\":%d,\"req_seq\":%lu,\"req\":\"%s\",\"dest\":\"%s\",\"poicnt\":%d,\"status\":\"%s\"}",
            CORS_HDR, (int)g_rp_open, cnt, g_rp_sel, g_rp_mode, (unsigned long)rseq, req_s, dest_s, p_cnt, st_s);
        if (n < 0 || n >= (int)sizeof(ro)) n = (int)sizeof(ro) - 1;
        send_all_blocking(fd, ro, n);
        return;
    }

    if (strncmp(req, "POST /poilist", 13) == 0) {
        const char* hdr_end = strstr(req, "\r\n\r\n");
        int pc_cnt = 0;
        if (hdr_end) {
            int blen = req_len - (int)((hdr_end + 4) - req);
            const char* clp = strstr(req, "Content-Length:");
            if (!clp) clp = strstr(req, "content-length:");
            if (clp) { long cl = atol(clp + 15); if (cl >= 0 && cl < blen) blen = (int)cl; }
            if (blen >= 3 && blen <= 230) http_poilist_apply((const uint8_t*)(hdr_end + 4), blen);
        }
        pc_cnt = http_poilist_count();
        static EXT_RAM_BSS_ATTR char plo[512];
        int n = snprintf(plo, sizeof(plo),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"poicnt\":%d}",
            CORS_HDR, pc_cnt);
        if (n < 0 || n >= (int)sizeof(plo)) n = (int)sizeof(plo) - 1;
        send_all_blocking(fd, plo, n);
        return;
    }

    if (strncmp(req, "POST /routeopts", 15) == 0) {
        const char* hdr_end = strstr(req, "\r\n\r\n");
        int rc_cnt = -1;
        if (hdr_end) {
            int blen = req_len - (int)((hdr_end + 4) - req);
            const char* clp = strstr(req, "Content-Length:");
            if (!clp) clp = strstr(req, "content-length:");
            if (clp) { long cl = atol(clp + 15); if (cl >= 0 && cl < blen) blen = (int)cl; }
            if (blen >= 4 && blen <= 180) {
                http_routeopts_apply((const uint8_t*)(hdr_end + 4), blen);
                rc_cnt = http_routeopts_count();
            }
        }
        // routeopts POST 只同步候选路线到副屏显示，open 参数一律忽略不跳页（副屏不选路）
        static EXT_RAM_BSS_ATTR char rpo[1024];
        int n = snprintf(rpo, sizeof(rpo),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"count\":%d}",
            CORS_HDR, rc_cnt);
        if (n < 0 || n >= (int)sizeof(rpo)) n = (int)sizeof(rpo) - 1;
        send_all_blocking(fd, rpo, n);
        return;
    }

    if (strncmp(req, "GET /call", 9) == 0) {
        char tb[120] = {0};
        if (query_int(req, "clear", 0) == 1) nav_panel_set_call_banner("", 0);
        else if (query_param(req, "text", tb, sizeof(tb))) nav_panel_set_call_banner(tb, (int)strlen(tb));
        for (char* p = tb; *p; ++p) if (*p == '"' || *p == '\\') *p = ' ';
        static EXT_RAM_BSS_ATTR char cr[1024];
        int n = snprintf(cr, sizeof(cr), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"call\":\"%.100s\"}", CORS_HDR, tb);
        if (n < 0 || n >= (int)sizeof(cr)) n = (int)sizeof(cr) - 1;
        send_all_blocking(fd, cr, n);
        return;
    }
    if (strncmp(req, "POST /call", 10) == 0) {
        char cb[192] = {0};
        const char* hdr_end = strstr(req, "\r\n\r\n");
        if (hdr_end) {
            int blen = req_len - (int)((hdr_end + 4) - req);
            if (blen < 0) blen = 0;
            if (blen > 170) blen = 170;
            memcpy(cb, hdr_end + 4, (size_t)blen);
            cb[blen] = '\0';
        }
        if (cb[0] == '{') {
            char tx[128] = {0};
            json_get_str(cb, "text", tx, sizeof(tx));
            if (tx[0]) nav_panel_set_call_banner(tx, (int)strlen(tx));
            else if (json_get_int(cb, "clear", 0) == 1) nav_panel_set_call_banner("", 0);
        } else if (cb[0]) {
            nav_panel_set_call_banner(cb, (int)strlen(cb));
        }
        const char* ok = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\n\r\n{\"ok\":true}";
        send_all_blocking(fd, ok, (int)strlen(ok));
        return;
    }

    if (strncmp(req, "GET /music", 10) == 0) {
        char mt[64] = {0}, ma[64] = {0};
        query_param(req, "title", mt, sizeof(mt));
        query_param(req, "artist", ma, sizeof(ma));
        int mplay = query_int(req, "play", 1);
        int mopen_q = query_int(req, "open", 0);
        bool has_title_arg = (strstr(req, "title=") != nullptr);
        if (has_title_arg || mopen_q == 0) {
            nav_panel_ble_music(mt, ma, "", mplay != 0, nullptr);
        }
        if (mopen_q == 1) {
            // v41.70：明确 open=1（APP 手动强制唤醒按钮）统一走 LVGL 线程显式唤醒：
            // 解除回桌面锁存 + 关其它前台页 + 竖屏显示音乐页，与 BLE TYPE_UI cmd=7 完全一致
            g_req_w_cmd.store(7);
        }
        if (query_int(req, "close", 0) == 1) g_req_mu_close.store(true);
        char r[512];
        int n = snprintf(r, sizeof(r), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"mopen\":%d}", CORS_HDR, (int)g_music_open);
        if (n < 0 || n >= (int)sizeof(r)) n = (int)sizeof(r) - 1;
        send_all_blocking(fd, r, n);
        return;
    }

    if (strncmp(req, "GET /lanes", 10) == 0) {
        char vb[96] = {0};
        query_param(req, "v", vb, sizeof(vb));
        uint8_t pkt[7] = {0};
        int n = 0;
        char* cur = vb;
        while (*cur && n < 6) {
            while (*cur == ',' || *cur == ' ') ++cur;
            if (!*cur) break;
            char* endp = nullptr;
            long v = strtol(cur, &endp, 0);
            if (endp == cur) break;
            pkt[1 + n] = (uint8_t)(v & 0xFF);
            n++;
            cur = endp;
            while (*cur && *cur != ',') ++cur;
            if (*cur == ',') ++cur;
        }
        pkt[0] = (uint8_t)n;
        nav_panel_ble_lanes(pkt, n > 0 ? n + 1 : 1);
        if (n > 0 && !g_nav.phone_data) {
            NavData nd = g_nav;
            nd.phone_data = true; nd.fresh = true; nd.stop = false;
            nd.stamp_ms = now_ms();
            if (nd.dist < 10) nd.dist = 120;
            nav_set(nd);
        }
        char r[512];
        int rn = snprintf(r, sizeof(r), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"lane_n\":%d}", CORS_HDR, (int)s_lane_cnt);
        if (rn < 0 || rn >= (int)sizeof(r)) rn = (int)sizeof(r) - 1;
        send_all_blocking(fd, r, rn);
        return;
    }

    if (strncmp(req, "POST /music", 11) == 0) {
        const char* hdr_end = strstr(req, "\r\n\r\n");
        if (hdr_end) {
            int hdr_len = (int)(hdr_end - req) + 4;
            int blen = req_len - hdr_len;
            const char* clp = strstr(req, "Content-Length:");
            if (!clp) clp = strstr(req, "content-length:");
            if (clp) { long cl = atol(clp + 15); if (cl >= 0 && cl < blen) blen = (int)cl; }
            if (blen >= 8 && blen <= 45056) nav_ble_handle_music_payload((const uint8_t*)(req + hdr_len), blen);
        }
        char r[512];
        int n = snprintf(r, sizeof(r), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true}", CORS_HDR);
        if (n < 0 || n >= (int)sizeof(r)) n = (int)sizeof(r) - 1;
        send_all_blocking(fd, r, n);
        return;
    }
    if (strncmp(req, "GET /cfg", 8) == 0) {
        int cur_br = g_bri_target_ui >= 0 ? g_bri_target_ui : 80;
        BoardCfgPend pc;
        pc.th = query_int(req, "th", -1);
        if (pc.th < 0) pc.th = g_map_preset_idx;
        pc.br = query_int(req, "br", -1);
        if (pc.br < 0) pc.br = cur_br;
        pc.nu = query_int(req, "nu", -1);
        if (pc.nu < 0) pc.nu = g_north_up ? 1 : 0;
        pc.cl = query_int(req, "cl", -1);
        if (pc.cl < 0) pc.cl = g_cfg_clean_mode ? 1 : 0;
        pc.tm = query_int(req, "tm", -1);
        if (pc.tm < 0) pc.tm = g_cfg_trail_mode;
        pc.am = query_int(req, "am", -1);
        if (pc.am < 0) pc.am = g_cfg_area_mask;
        pc.m3d = query_int(req, "m3d", -1);
        pc.pitch = query_int(req, "pitch", -1);
        s_pend_cfg = pc;
        g_cfg_seq.fetch_add(1);
        char r[512];
        int n = snprintf(r, sizeof(r), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"th\":%d,\"br\":%d,\"nu\":%d,\"cl\":%d,\"tm\":%d,\"am\":%d}",
                         CORS_HDR, pc.th, pc.br, pc.nu, pc.cl, pc.tm, pc.am);
        if (n < 0 || n >= (int)sizeof(r)) n = (int)sizeof(r) - 1;
        send_all_blocking(fd, r, n);
        return;
    }
    if (strncmp(req, "GET /mcstate", 12) == 0) {
        int p = query_int(req, "p", 0);
        int d = query_int(req, "d", 0);
        int v = query_int(req, "v", -1);
        nav_panel_ble_media_state((uint32_t)(p > 0 ? p : 0), (uint32_t)(d > 0 ? d : 0), v);
        char r[512];
        int n = snprintf(r, sizeof(r), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"vol\":%d}", CORS_HDR, g_phone_vol_pct);
        if (n < 0 || n >= (int)sizeof(r)) n = (int)sizeof(r) - 1;
        send_all_blocking(fd, r, n);
        return;
    }
    if (strncmp(req, "GET /mc?", 8) == 0) {
        int cmd = query_int(req, "cmd", 0);
        int pct = query_int(req, "pct", -1);
        if (cmd == 7 && pct >= 0) music_set_vol_pct(pct, 1);
        else music_exec_cmd(cmd);
        char r[512];
        int n = snprintf(r, sizeof(r), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"vol\":%d}", CORS_HDR, g_phone_vol_pct);
        if (n < 0 || n >= (int)sizeof(r)) n = (int)sizeof(r) - 1;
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

    if (strncmp(req, "GET /arrowflip", 14) == 0) {
        // v41.67：北朝上车头箭头 180° 补偿开关，on=0 关 / on=1 开，实时生效
        if (strstr(req, "on=0") != nullptr) s_car_arrow_flip = false;
        else if (strstr(req, "on=1") != nullptr) s_car_arrow_flip = true;
        char r[384];
        int n = snprintf(r, sizeof(r), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"flip\":%d}", CORS_HDR, (int)s_car_arrow_flip);
        if (n < 0 || n >= (int)sizeof(r)) n = (int)sizeof(r) - 1;
        send_all_blocking(fd, r, n);
        return;
    }

    if (strncmp(req, "GET /nav/wake", 13) == 0) {
        // v41.67：手机显式唤醒导航页（第一优先级），无条件解除回桌面锁存
        nav_panel_ble_wake_nav();
        char r[384];
        int n = snprintf(r, sizeof(r), "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n{\"ok\":true,\"wake\":1}", CORS_HDR);
        if (n < 0 || n >= (int)sizeof(r)) n = (int)sizeof(r) - 1;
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
        s_nav_home_latch = false;
        s_nav_push_open = false;
        s_nav_manual_open = true;
        nav_set(d);
        if (d.stop) clear_map_scene();
        ESP_LOGI(TAG, "http GET /start turn=%s dist=%d", d.turn, d.dist);
    } else if (strncmp(req, "GET /stop", 9) == 0) {
        NavData d;
        memset(&d, 0, sizeof(d));
        s_nav_manual_open = false;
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
volatile int g_tcp_created = 0;
volatile int g_tcp_listen_ok = 0;
volatile int g_tcp_sock_err = 0;
volatile int g_tcp_bind_err = 0;
volatile int g_tcp_bound_port = 0;
volatile int g_nav_init_stage = 0;
volatile int g_nav_init_done = 0;
volatile int g_lvgl_timers_ok = 0;
volatile int g_app_main_after_init = 0;

void nav_panel_ble_diag_query(void) {
    uint8_t b[20];
    memset(b, 0, sizeof(b));
    b[0] = 0x45; // v40.6 诊断协议标识（20 字节）
    b[1] = (uint8_t)g_tcp_created;
    b[2] = (uint8_t)g_tcp_listen_ok;
    b[3] = (uint8_t)(g_tcp_sock_err & 0xff);
    b[4] = (uint8_t)(g_tcp_bind_err & 0xff);
    b[5] = (uint8_t)g_lvgl_timers_ok;
    b[6] = (uint8_t)g_nav_init_done;
    b[7] = (uint8_t)g_app_main_after_init;
    uint16_t hb16 = (uint16_t)(g_ui_hb & 0xffff);
    b[8] = (uint8_t)(hb16 & 0xff); b[9] = (uint8_t)(hb16 >> 8);
    uint16_t ikb = (uint16_t)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024);
    uint16_t pkb = (uint16_t)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024);
    b[10] = (uint8_t)(ikb & 0xff); b[11] = (uint8_t)(ikb >> 8);
    b[12] = (uint8_t)(pkb & 0xff); b[13] = (uint8_t)(pkb >> 8);
    uint16_t bport = (uint16_t)g_tcp_bound_port;
    b[14] = (uint8_t)(bport & 0xff); b[15] = (uint8_t)(bport >> 8);
    b[16] = (uint8_t)Application::GetInstance().GetDeviceState();
    b[17] = (uint8_t)g_nav_init_stage;
    uint16_t iblk = (uint16_t)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024);
    b[18] = (uint8_t)(iblk & 0xff); b[19] = (uint8_t)(iblk >> 8);
    nav_ble_send_diag_payload(b, 20);
}

extern "C" void nav_panel_ble_mem_query(void) {
    multi_heap_info_t info;
    memset(&info, 0, sizeof(info));
    heap_caps_get_info(&info, MALLOC_CAP_INTERNAL);
    size_t total_int = heap_caps_get_total_size(MALLOC_CAP_INTERNAL);

    static TaskStatus_t* s_ts = nullptr;
    if (!s_ts) s_ts = (TaskStatus_t*)heap_caps_calloc(48, sizeof(TaskStatus_t), MALLOC_CAP_SPIRAM);

    int ntasks = 0;
    TaskStatus_t* ts = s_ts;
#if configUSE_TRACE_FACILITY
    if (ts) ntasks = (int)uxTaskGetSystemState(ts, 48, nullptr);
#endif

    auto put16 = [](uint8_t* d, uint16_t v) { d[0] = (uint8_t)(v & 0xff); d[1] = (uint8_t)(v >> 8); };
    int internal_cnt = 0;
    for (int i = 0; i < ntasks; ++i) {
        uintptr_t ba = (uintptr_t)ts[i].pxStackBase;
        if (ba >= 0x3F800000u && ba < 0x40000000u) internal_cnt++;
    }
    int npkts = (ntasks + 2) / 3;
    uint8_t sb[24];
    memset(sb, 0, sizeof(sb));
    sb[0] = 0xF0; sb[1] = 0x06;
    put16(sb + 2, (uint16_t)(total_int / 1024));
    put16(sb + 4, (uint16_t)(info.total_free_bytes / 1024));
    put16(sb + 6, (uint16_t)(info.minimum_free_bytes / 1024));
    put16(sb + 8, (uint16_t)(info.largest_free_block / 1024));
    put16(sb + 10, (uint16_t)(info.total_allocated_bytes / 1024));
    put16(sb + 12, (uint16_t)(info.allocated_blocks & 0xffff));
    put16(sb + 14, (uint16_t)internal_cnt);
    sb[16] = (uint8_t)(ntasks & 0xff);
    sb[17] = (uint8_t)(npkts & 0xff);
    nav_ble_send_mem_payload(sb, sizeof(sb));
    vTaskDelay(pdMS_TO_TICKS(4));

    for (int p = 0; p < npkts; ++p) {
        uint8_t pb[50];
        memset(pb, 0, sizeof(pb));
        pb[0] = (uint8_t)(0x80 | (p & 0x7f));
        int base_i = p * 3;
        int cnt = (ntasks - base_i >= 3) ? 3 : (ntasks - base_i);
        if (cnt < 0) cnt = 0;
        pb[1] = (uint8_t)cnt;
        for (int k = 0; k < cnt; ++k) {
            const TaskStatus_t& t = ts[base_i + k];
            uint8_t* r = pb + 2 + k * 16;
            uintptr_t ba = (uintptr_t)t.pxStackBase;
            uint32_t b32 = (uint32_t)ba;
            r[0] = (uint8_t)(b32 & 0xff); r[1] = (uint8_t)((b32 >> 8) & 0xff);
            r[2] = (uint8_t)((b32 >> 16) & 0xff); r[3] = (uint8_t)((b32 >> 24) & 0xff);
            put16(r + 4, (uint16_t)(t.usStackHighWaterMark > 65535 ? 65535 : t.usStackHighWaterMark));
            bool is_int = (ba >= 0x3F800000u && ba < 0x40000000u);
            bool is_psram = (ba >= 0x3C000000u && ba < 0x3E000000u);
            r[6] = (uint8_t)((is_int ? 1 : 0) | (is_psram ? 2 : 0));
            r[7] = (uint8_t)(t.uxCurrentPriority & 0xff);
            bool ended = false;
            for (int j = 0; j < 8; ++j) {
                if (ended) { r[8 + j] = 0; continue; }
                char ch = t.pcTaskName ? t.pcTaskName[j] : 0;
                if (ch == 0) { ended = true; r[8 + j] = 0; }
                else if (ch < 32 || ch > 126) r[8 + j] = '?';
                else r[8 + j] = (uint8_t)ch;
            }
        }
        nav_ble_send_mem_payload(pb, (uint16_t)(2 + cnt * 16));
        vTaskDelay(pdMS_TO_TICKS(4));
    }
}

static void nav_tcp_task(void* /*arg*/) {
    const int MAX_CONN = 5; // v41.63：手机高频轮询下减少槽位满直接 close(fd) 丢请求
    const int BUF_CAP  = 280000;  // 支持 480x480 高清徽章 JPEG（最高 260KB）
    int sfd = -1;
    for (int attempt = 0; ; ++attempt) {
        sfd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (sfd < 0) {
            g_tcp_sock_err = (int)errno;
            ESP_LOGE(TAG, "socket failed errno=%d, retry in 2s", (int)errno);
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        int opt = 1;
        setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
        struct sockaddr_in addr;
        memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        addr.sin_port = htons(NAV_PORT);
        if (bind(sfd, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
            g_tcp_bind_err = (int)errno;
            close(sfd); sfd = -1;
            // 前 5 次死磕 8080，仍失败则同时尝试 8081 兜底（双 socket 共存）
            ESP_LOGE(TAG, "bind 8080 failed errno=%d attempt=%d", g_tcp_bind_err, attempt);
            vTaskDelay(pdMS_TO_TICKS(1500));
            if (attempt >= 5) {
                int s2 = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
                if (s2 >= 0) {
                    int o2 = 1;
                    setsockopt(s2, SOL_SOCKET, SO_REUSEADDR, &o2, sizeof(o2));
                    struct sockaddr_in a2;
                    memset(&a2, 0, sizeof(a2));
                    a2.sin_family = AF_INET; a2.sin_addr.s_addr = htonl(INADDR_ANY);
                    a2.sin_port = htons(8081);
                    if (bind(s2, (struct sockaddr*)&a2, sizeof(a2)) == 0 && listen(s2, 8) == 0) {
                        sfd = s2;
                        g_tcp_bound_port = 8081;
                        break;
                    }
                    close(s2);
                }
            }
            continue;
        }
        if (listen(sfd, 8) == 0) {
            g_tcp_bound_port = NAV_PORT;
            break;
        }
        g_tcp_bind_err = (int)errno;
        close(sfd); sfd = -1;
        vTaskDelay(pdMS_TO_TICKS(1500));
    }
    g_tcp_listen_ok = 1;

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
        if ((now % 2000u) < 20u) g_tcp_hwm = (uint32_t)uxTaskGetStackHighWaterMark(nullptr);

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
// v41.67 用户定稿原则：手机发起的任何唤醒都是第一优先级；屏幕回到桌面后板端绝不自主弹回，
// 必须等手机再次发起才解锁。本函数即手机显式唤醒导航页的唯一板端入口。
void nav_panel_ble_wake_nav(void) {
    bool need_close = s_nav_home_latch || s_home_latch_ms != 0 || g_ai_open || g_rad_open ||
                      g_set_open || g_weather_open || g_bd_open || g_rp_open || g_music_open;
    s_nav_home_latch = false;
    s_nav_push_open = true;
    s_nav_push_sess = true;
    s_nav_last_push_ms = now_ms();
    s_home_latch_ms = 0;
    if (need_close) s_phone_wake_close_others.store(true);
    ESP_LOGI(TAG, "phone wake nav: first priority, home latch cleared");
}

// v41.70：手机显式唤醒音乐页（BLE TYPE_UI cmd=7，LVGL 线程执行）。
// 与导航唤醒对称：无条件解除回桌面锁存、关闭其它前台页，但绝不随之打开导航页。
void nav_panel_ble_wake_music(void) {
    if (g_weather_open) close_weather_page();
    nav_settings_set(false);
    close_info_panel();
    close_ai_page();
    close_radio_page(true);
    close_route_picker_page();
    close_badge_page();
    if (g_dash_open) close_dash_page();
    s_nav_home_latch = false;
    s_nav_push_open = false;
    s_music_home_latch = false;
    s_music_push_open = true;
    s_music_push_sess = true;
    g_music_snooze = false;
    g_music_auto = false;
    s_home_latch_ms = 0;
    ESP_LOGI(TAG, "phone wake music: first priority, home latch cleared");
}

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
    if (stop) {
        clear_map_scene();
        s_nav_push_sess = false; s_nav_push_open = false; s_nav_home_latch = false;
        s_nav_last_push_ms = 0;
    } else {
        // v41.69：仅「新导航会话首包」解锁唤醒；同会话心跳绝不翻转用户退回桌面的操作
        s_nav_last_push_ms = d.stamp_ms;
        if (!s_nav_push_sess) {
            s_nav_push_sess = true;
            s_nav_home_latch = false;
            s_nav_push_open = true;
        }
    }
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
    if (nav_tf_is_source()) nav_tf_yield_to_phone();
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
    // v41.68：手机发起第一优先级——推送新歌（新会话）无条件解除回桌面锁存并唤醒音乐页；
    // 同一首歌的进度/心跳仍受 s_music_home_latch 约束，回桌面后不自主弹回。
    if (!title || title[0] == '\0') {
        s_music_push_sess = false;
        s_music_push_open = false;
        s_music_home_latch = false;
    } else if (!s_music_push_sess || !same_title) {
        s_music_push_sess = true;
        s_music_home_latch = false;
        s_music_push_open = true;
        s_home_latch_ms = 0;
    }
    g_music_auto = false;
    if (!(g_music_manual || s_music_push_open) && g_music_open) g_music_open = false;
    ESP_LOGI(TAG, "music: %s - %s playing=%d cover=%d",
             g_music_title, g_music_artist, (int)g_music_playing, (int)g_music_has_cover);
}

bool nav_music_toggle(void) {
    if (!g_ready || !g_music_layer) return false;
    g_music_manual = !g_music_manual;
        if (g_music_manual) {
            s_home_latch_ms = 0;
            s_music_home_latch = false;
            s_music_push_open = false;
            g_music_open = true;
        g_music_dirty = true;
        g_music_snooze = false;
        nav_tf_yield_to_phone();
    } else {
        g_music_snooze = true;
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

void nav_panel_ble_areas(const uint8_t* b, int len) {
    if (!b || len < 1 || !g_map || !g_map_mux) return;
    int cnt = b[0];
    if (cnt > MAP_MAX_AREAS) cnt = MAP_MAX_AREAS;
    int pos = 1;
    static EXT_RAM_BSS_ATTR MapArea tmp[MAP_MAX_AREAS];
    int good = 0;
    for (int i = 0; i < cnt && pos + 2 <= len; i++) {
        int kind = b[pos++];
        int n = b[pos++];
        if (n < 3 || n > MAP_MAX_APOLY || pos + n * 4 > len) break;
        if (kind < 1 || kind > 4) kind = 2;
        tmp[good].kind = (uint8_t)kind;
        tmp[good].n = (uint8_t)n;
        for (int j = 0; j < n; j++) {
            tmp[good].dx[j] = (int16_t)((uint16_t)b[pos] | ((uint16_t)b[pos + 1] << 8));
            tmp[good].dy[j] = (int16_t)((uint16_t)b[pos + 2] | ((uint16_t)b[pos + 3] << 8));
            pos += 4;
        }
        good++;
    }
    if (xSemaphoreTake(g_map_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
        for (int i = 0; i < good; i++) g_map->areas[i] = tmp[i];
        g_map->area_cnt = (uint8_t)good;
        g_map->has_data = (good > 0 || g_map->road_cnt > 0 || g_map->route_n >= 2);
        g_map->rev++;
        xSemaphoreGive(g_map_mux);
        g_map_dirty = true;
    }
}

void nav_panel_ble_weather(const uint8_t* b, int len) {
    weather_store_from_ble(b, len);
}

void nav_panel_ble_ui_cmd(uint8_t cmd) {
    g_req_w_cmd.store((int)cmd);
}

// v41.63：收音机控制走 BLE（手机无需与副屏同一 WiFi；与 GET /radio 语义一致）
// p[0]: 1=open 2=play 3=pause 4=close 5=next 6=prev 7=toggle 8=menu 9=idx 10=vol+ 11=vol-
extern "C" void nav_panel_ble_radio_cmd(const uint8_t* p, int len) {
    if (!p || len < 1) return;
    int cmd = p[0];
    int arg = len >= 2 ? p[1] : 0;
    switch (cmd) {
        case 1: g_req_rad_open.store(true); break;
        case 2: nav_radio_set_want_play(true); g_req_rad_open.store(true); break;
        case 3: nav_radio_set_want_play(false); break;
        case 4: g_req_lch_cmd.store(1); break;
        case 5: nav_radio_next(); g_req_rad_open.store(true); break;
        case 6: nav_radio_prev(); g_req_rad_open.store(true); break;
        case 7: nav_radio_play_pause(); g_req_rad_open.store(true); break;
        case 8: { int cat = arg; if (cat < 0) cat = 0; if (cat > 4) cat = 4; g_req_rad_view.store(cat + 1); break; }
        case 9: nav_radio_play_index(arg); g_req_rad_open.store(true); break;
        case 10: g_req_rad_vol_delta.fetch_add(10); break;
        case 11: g_req_rad_vol_delta.fetch_add(-10); break;
        default: break;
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

    // 顶栏地图主题切换钮：显示当前地图预设名，点击循环 8 套主题并写入 NVS（底色锁定曜石黑）
    g_set_theme_btn = make_rect(g_set_layer, W - 178, 11, 84, 32, MC_PANEL, 16);
    moto_style_obj(g_set_theme_btn, MC_PANEL,
                   kMapPresets[g_map_preset_idx].route, 1, 16);
    g_set_theme_lbl = moto_make_cjk(g_set_theme_btn, 0, 0, 84, 32,
                  kMapPresets[g_map_preset_idx].name,
                  MC_WHITE, MC_PANEL, true, true, nullptr, nullptr);
    lv_obj_add_flag(g_set_theme_btn, LV_OBJ_FLAG_HIDDEN); // 风格只在手机 APP 选
    g_set_imu_btn = nullptr;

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
    close_ai_page();
    if (g_ai_layer) { lv_obj_delete(g_ai_layer); g_ai_layer = nullptr; }
    if (g_ai_task_layer) { lv_obj_delete(g_ai_task_layer); g_ai_task_layer = nullptr; }
    g_ai_task_banner = g_ai_task_banner_lbl = g_ai_task_title = g_ai_task_name = g_ai_task_model = nullptr;
    g_ai_task_pct = g_ai_task_bar = g_ai_task_hint = nullptr;
    g_ai_task_to_usage_btn = g_ai_task_back_btn = g_ai_task_test_btn = nullptr;
    g_ai_dot = g_ai_upd_lbl = g_ai_hm_obj = nullptr;
    g_ai_back_btn = g_ai_refresh_btn = g_ai_test_btn = nullptr;
    g_lch_loc_pill = nullptr;
    for (int i = 0; i < 3; i++) { g_ai_card[i] = g_ai_name[i] = g_ai_sub[i] = nullptr; g_ai_l1[i] = g_ai_v1[i] = g_ai_l2[i] = g_ai_v2[i] = g_ai_b1[i] = g_ai_b2[i] = g_ai_tnum[i] = nullptr; }
    for (int i = 0; i < 5; i++) { g_ai_mname[i] = g_ai_mtok[i] = nullptr; }
    if (g_set_layer) { lv_obj_delete(g_set_layer); g_set_layer = nullptr; }
    g_set_built = false;
    g_set_close_btn = nullptr;
    g_set_theme_btn = nullptr;
    g_set_theme_lbl = nullptr;
    g_set_scan_btn = nullptr;
    if (g_lch_layer) { lv_obj_delete(g_lch_layer); g_lch_layer = nullptr; }
    if (g_music_layer) { lv_obj_delete(g_music_layer); g_music_layer = nullptr; }
    if (g_layer) { lv_obj_delete(g_layer); g_layer = nullptr; }
    if (g_weather_layer) { lv_obj_delete(g_weather_layer); g_weather_layer = nullptr; }
    if (g_dash_layer) { lv_obj_delete(g_dash_layer); g_dash_layer = nullptr; }
    g_weather_open = false; g_dash_open = false;
    for (int i = 0; i < 3; i++) { w_pg[i] = s_w_dots[i] = nullptr; }
    for (int i = 0; i < 5; i++) { w_h_time[i] = w_h_temp[i] = w_h_prob[i] = nullptr; }
    for (int i = 0; i < 4; i++) { w_p_bar[i] = w_p_val[i] = nullptr; }
    w_back_btn = w_page_hint = w_loc_lbl = w_icon_box = w_big_temp = w_cond_lbl = w_hilo_lbl = nullptr;
    w_hum_lbl = w_feel_lbl = w_wind_lbl = w_pres_lbl = w_upd_lbl = nullptr;
    w_p_desc = w_p_now = w_aqi_big = w_aqi_lvl = w_aqi_ptr = nullptr;
    w_pm25_lbl = w_pm10_lbl = w_aqi_tip = w_al_dot = w_al_title = w_al_text = nullptr;
    d_clk_lbl = d_w_lbl = d_hum_lbl = d_spd_lbl = d_kmh_lbl = d_turn_lbl = nullptr;
    d_rem_val = d_eta_val = d_alt_val = d_ring_obj = nullptr;
    g_sp_card_obj = g_lch_w_btn = g_lch_w_lbl = nullptr;
    g_lch_w_ic = g_lch_w_lmk_ic = g_lch_w_loc = nullptr; g_lch_w_alt = nullptr;
    g_lch_w_ic_buf = g_lch_w_lmk_buf = nullptr;
    s_lch_w_lmk_drawn = false;
    s_lch_w_icon_cur = -1;
    s_pending_push_target = 0;
    g_alt_val_c = g_temp_val_c = g_map_theme_btn = g_map_theme_lab = nullptr;
    g_map_3d_btn = g_map_3d_lab = nullptr;
    g_speed_bar_fill = g_lch_date_lbl = g_lch_dot = g_lch_imu_btn = nullptr;
    g_lch_clk = g_lch_stat_c = nullptr;
    g_lch_bat_body = g_lch_bat_cap = g_lch_bat_fill = g_lch_bat_lbl = nullptr;
    g_bat_ov = g_bat_ov_body = g_bat_ov_cap = g_bat_ov_fill = g_bat_ov_lbl = nullptr;
    s_bat_read_ms = 0;
    g_set_imu_btn = g_music_like_btn = nullptr;
    g_music_dur_lbl = g_music_vol_lbl = g_mu_vol_track = g_mu_vol_fill = nullptr;
    g_mu_vol_minus = g_mu_vol_plus = g_mu_cover_play_wrap = nullptr;
    g_vol_hud = g_vol_hud_pct_lbl = nullptr;
    g_alt_card_obj = g_temp_card_obj = nullptr;
    s_last_cover_sig = 0xFFFFFFFFu;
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
        if (!lv_anim_get(g_set_layer, (lv_anim_exec_xcb_t)lv_obj_set_x))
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
// 桌面顺序：AI监控、导航最重要排最前；小智AI 排最后（语义 ID 与图标编号保持不变）
static const uint8_t LCH_IDS[8] = {5, 3, 1, 2, 4, 6, 7, 0};
static const char* LCH_LABELS[8] = {
    "AI监控", "导航", "音乐", "徽章", "设置", "收音机", "天气", "小智AI"
};
static const char* LCH_EN[8] = {
    "AI MON", "NAV", "MUSIC", "BADGE", "SETTING", "RADIO", "WEATHER", "XIAOZHI"
};

static void ensure_xz_back_btn(lv_obj_t* scr) {
    if (!scr || g_xz_back_btn) return;
    // 置于横屏逻辑左下角：竖持（USB 朝上）时正好是物理左上角，避开左上角的 WiFi 状态图标
    // 小智界面「返回桌面」固定放在横屏逻辑右上角 (HOME_W-112, 10)，醒目且不挡左上角状态
    g_xz_back_btn = make_rect_simple(scr, HOME_W - 112, 30, 100, 34, 0x14233Au, 17); // 下移给右上角电量留空
    moto_style_obj(g_xz_back_btn, 0x14233Au, MC_ICE, 1, 17);
    moto_make_cjk(g_xz_back_btn, 4, 3, 92, 28, "返回桌面", MC_WHITE, 0x14233Au, true, true, nullptr, nullptr);
    lv_obj_add_flag(g_xz_back_btn, LV_OBJ_FLAG_HIDDEN);
}

// 右上角电量保留带：绝对 x>=386, y<=28 任何图案/文字不得进入（各功能页已计算留空）
static void build_bat_overlay(lv_obj_t* scr) {
    if (!scr || g_bat_ov) return;
    g_bat_ov = make_rect_simple(scr, 392, 2, 80, 24, 0x0B111Au, 8);
    glass_style(g_bat_ov, 0x0B111Au, 0x2A384Eu, 8, LV_OPA_70);
    lv_obj_remove_flag(g_bat_ov, LV_OBJ_FLAG_CLICKABLE);
    g_bat_ov_body = make_rect_simple(g_bat_ov, 4, 7, 20, 10, 0x14202Eu, 3);
    lv_obj_set_style_bg_opa(g_bat_ov_body, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_bat_ov_body, 2, 0);
    lv_obj_set_style_border_color(g_bat_ov_body, lv_color_hex(0xB8CBE0u), 0);
    lv_obj_remove_flag(g_bat_ov_body, LV_OBJ_FLAG_CLICKABLE);
    g_bat_ov_cap = make_rect_simple(g_bat_ov, 24, 10, 3, 4, 0x24374Bu, 1);
    lv_obj_remove_flag(g_bat_ov_cap, LV_OBJ_FLAG_CLICKABLE);
    g_bat_ov_fill = make_rect_simple(g_bat_ov, 5, 8, 18, 6, MC_GREEN, 2);
    lv_obj_remove_flag(g_bat_ov_fill, LV_OBJ_FLAG_CLICKABLE);
    g_bat_ov_lbl = moto_make_cjk(g_bat_ov, 28, 2, 52, 22, "--%", MC_WHITE, 0x0B111Au,
                                 false, true, nullptr, nullptr);
    set_label_font(g_bat_ov_lbl, &nav_smooth_16, 22);
    lv_label_set_long_mode(g_bat_ov_lbl, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_align(g_bat_ov_lbl, LV_TEXT_ALIGN_LEFT, 0);
    lv_obj_add_flag(g_bat_ov, LV_OBJ_FLAG_HIDDEN);
}

static void bat_ov_poll(uint32_t nowm) {
    if (s_bat_read_ms == 0 || nowm - s_bat_read_ms >= 2000) {
        s_bat_read_ms = nowm;
        int lvl = -1; bool chg = false, dis = false;
        if (Board::GetInstance().GetBatteryLevel(lvl, chg, dis) && lvl >= 0) {
            s_bat_pct = lvl > 100 ? 100 : lvl;
            s_bat_chg = chg;
        } else s_bat_pct = -1;
    }
    if (!g_bat_ov) return;
    bool lch_vis = (g_lch_layer && !lv_obj_has_flag(g_lch_layer, LV_OBJ_FLAG_HIDDEN));
    if (lch_vis) {
        if (!lv_obj_has_flag(g_bat_ov, LV_OBJ_FLAG_HIDDEN)) lv_obj_add_flag(g_bat_ov, LV_OBJ_FLAG_HIDDEN);
        return;
    }
    if (lv_obj_has_flag(g_bat_ov, LV_OBJ_FLAG_HIDDEN)) lv_obj_remove_flag(g_bat_ov, LV_OBJ_FLAG_HIDDEN);
    static uint32_t s_ov_top_ms = 0;
    if (nowm - s_ov_top_ms >= 500) { s_ov_top_ms = nowm; lv_obj_move_to_index(g_bat_ov, -1); }
    bool show = s_bat_pct >= 0;
    uint32_t bcol = s_bat_chg ? 0x43E1F0u : (s_bat_pct <= 20 ? MC_AMBER : MC_GREEN);
    if (g_bat_ov_lbl) {
        if (show) {
            char bb[12];
            snprintf(bb, sizeof(bb), "%d%%", s_bat_pct);
            set_label_if_changed(g_bat_ov_lbl, bb);
            lv_obj_remove_flag(g_bat_ov_lbl, LV_OBJ_FLAG_HIDDEN);
        } else lv_obj_add_flag(g_bat_ov_lbl, LV_OBJ_FLAG_HIDDEN);
    }
    if (g_bat_ov_body) lv_obj_set_style_border_color(g_bat_ov_body, lv_color_hex(show ? 0xB8CBE0u : 0x24374Bu), 0);
    if (g_bat_ov_cap)  show ? lv_obj_remove_flag(g_bat_ov_cap, LV_OBJ_FLAG_HIDDEN) : lv_obj_add_flag(g_bat_ov_cap, LV_OBJ_FLAG_HIDDEN);
    if (g_bat_ov_fill) {
        show ? lv_obj_remove_flag(g_bat_ov_fill, LV_OBJ_FLAG_HIDDEN) : lv_obj_add_flag(g_bat_ov_fill, LV_OBJ_FLAG_HIDDEN);
        if (show) {
            int fw = 18 * s_bat_pct / 100;
            if (fw < 2) fw = 2;
            lv_obj_set_width(g_bat_ov_fill, fw);
            lv_obj_set_style_bg_color(g_bat_ov_fill, lv_color_hex(bcol), 0);
        }
    }
}

static void build_launcher_layer(lv_obj_t* scr) {
    if (g_lch_layer || !scr) return;
    ensure_theme_loaded();
    g_lch_layer = make_rect_simple(scr, 0, 0, 480, 320, 0x070B12u, 0);
    moto_style_obj(g_lch_layer, 0x070B12u, 0x070B12u, 0, 0);
    lv_obj_add_event_cb(g_lch_layer, on_glow_bg_draw, LV_EVENT_DRAW_MAIN, nullptr);
    lv_obj_add_flag(g_lch_layer, LV_OBJ_FLAG_CLICKABLE);

    // 顶部主时钟卡 (12,16,456,102) r=24：时间与日期完整不裁切，右上角状态行独立
    lv_obj_t* sb_slab = make_rect_simple(g_lch_layer, 12, 21, 456, 102, 0x05080Eu, 24);
    moto_style_obj(sb_slab, 0x05080Eu, 0x1A3044u, 1, 24);
    lv_obj_remove_flag(sb_slab, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t* sb = make_rect_simple(g_lch_layer, 12, 16, 456, 102, 0x0B111Au, 24);
    glass_style(sb, 0x0B111Au, 0x2A384Eu, 24, LV_OPA_80);
    lv_obj_t* sb_hl = make_rect_simple(sb, 20, 2, 416, 2, 0x26364Cu, 1);
    lv_obj_remove_flag(sb_hl, LV_OBJ_FLAG_CLICKABLE);
    // 时间 54：最宽 "23:59" 实测 164px，给 172px；下移到卡片垂直中心
    g_lch_clk = moto_make_cjk(sb, 12, 26, 172, 66, "--:--", MC_WHITE, 0x0B111Au, false, false,
                              &g_lch_clk_buf, &g_lch_clk_stride);
    set_label_font(g_lch_clk, &nav_smooth_54, 66);
    // 圆顶由 nav_smooth_fonts.c 强圆弧收敛保证（顶行<=4px，门禁强制校验）；pad_top 仅作保守留白
    lv_obj_set_style_pad_top(g_lch_clk, 6, 0);
    lv_label_set_long_mode(g_lch_clk, LV_LABEL_LONG_CLIP);

    make_rect_simple(sb, 186, 38, 2, 44, 0x263244u, 1);
    // 日期 40 与 54 号时钟同基线(卡内 y=76)，标签上下留足 pad，墨水顶部绝不贴边裁切
    g_lch_date_lbl = moto_make_cjk(sb, 190, 37, 262, 52, "----/--/--", MC_WHITE, 0x0B111Au,
                                   false, false, nullptr, nullptr);
    set_label_font(g_lch_date_lbl, &nav_smooth_40, 52);
    lv_label_set_long_mode(g_lch_date_lbl, LV_LABEL_LONG_CLIP);

    // 右上角电量：电池图标 + 百分比紧凑组合，垂直中心与蓝牙圆心统一在 y=17，位于日期墨水(y=40)上方
    // 严格几何（nav_smooth_16 实测）：'%' adv=17px，'100%' 总 adv=51px，'94%'=40px，故宽 39px 必吃 '%'；
    // 图标右帽 x=360+3=363，标签左 x=366（间距 3px 紧凑不脱节）；标签左对齐 LV_TEXT_ALIGN_LEFT，不再右对齐漂移出 18px 空洞；
    // 标签 y=7, h=24 → pad_top=1，墨水中心 = 7 + pad_top(1) + (lh-bl)/2(8) = 7+1+8? 精确为 top=2..16 中心 9 → 7+1+9=17，与电池图标中心 17 完全对齐。
    g_lch_bat_body = make_rect_simple(sb, 336, 11, 24, 12, 0x14202Eu, 3);
    lv_obj_set_style_bg_opa(g_lch_bat_body, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_lch_bat_body, 2, 0);
    lv_obj_set_style_border_color(g_lch_bat_body, lv_color_hex(0xB8CBE0u), 0);
    lv_obj_remove_flag(g_lch_bat_body, LV_OBJ_FLAG_CLICKABLE);
    g_lch_bat_cap = make_rect_simple(sb, 360, 15, 3, 4, 0x24374Bu, 1);
    lv_obj_remove_flag(g_lch_bat_cap, LV_OBJ_FLAG_CLICKABLE);
    g_lch_bat_fill = make_rect_simple(sb, 338, 13, 20, 8, MC_GREEN, 2);
    lv_obj_remove_flag(g_lch_bat_fill, LV_OBJ_FLAG_CLICKABLE);
    g_lch_bat_lbl = moto_make_cjk(sb, 366, 7, 54, 24, "--%", MC_WHITE, 0x0B111Au,
                                  false, true, nullptr, nullptr);
    set_label_font(g_lch_bat_lbl, &nav_smooth_16, 24);
    lv_label_set_long_mode(g_lch_bat_lbl, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_align(g_lch_bat_lbl, LV_TEXT_ALIGN_LEFT, 0);

    // 蓝牙信号灯：提到右上角独立区域，与日期行垂直错开，不再被日期压住
    g_lch_dot_glow = make_rect_simple(sb, 426, 6, 22, 22, MC_GREEN, LV_RADIUS_CIRCLE);
    lv_obj_set_style_bg_opa(g_lch_dot_glow, LV_OPA_20, 0);
    lv_obj_remove_flag(g_lch_dot_glow, LV_OBJ_FLAG_CLICKABLE);
    g_lch_dot = make_rect_simple(sb, 431, 11, 12, 12, MC_GREEN, LV_RADIUS_CIRCLE);
    moto_style_obj(g_lch_dot, MC_GREEN, MC_GREEN, 0, LV_RADIUS_CIRCLE);
    g_lch_stat_c = nullptr;

    // 4x2 实色曜石黑功能卡 (109x74, r=20)：垂直居中于时钟卡与底部天气栏之间，图标+文字严格居中
    const int tile_w = 109, tile_h = 74, tile_gap = 6;
    const int grid_x = (HOME_W - (4 * tile_w + 3 * tile_gap)) / 2;
    const int tile_y0 = 126, tile_y1 = 208;
    for (int i = 0; i < 8; i++) {
        int col = i % 4, row = i / 4;
        int x = grid_x + col * (tile_w + tile_gap);
        int y = row == 0 ? tile_y0 : tile_y1;
        uint32_t accent = MC_ICE;
        uint32_t slab_bg = 0x0A1724u;
        uint32_t slab_bd = 0x1C3A52u;
        lv_obj_t* t_slab = make_rect_simple(g_lch_layer, x, y + 3, tile_w, tile_h, slab_bg, 20);
        moto_style_obj(t_slab, slab_bg, slab_bd, 1, 20);
        lv_obj_remove_flag(t_slab, LV_OBJ_FLAG_CLICKABLE);

        g_lch_tiles[i] = make_rect_simple(g_lch_layer, x, y, tile_w, tile_h, 0x0E1520u, 20);
        glass_style(g_lch_tiles[i], 0x0E1520u, UI_BTN_BD_HEX, 20, LV_OPA_80);

        lv_obj_t* ring_sh = make_rect_simple(g_lch_tiles[i], 34, 9, 40, 40, 0x090E16u, LV_RADIUS_CIRCLE);
        lv_obj_remove_flag(ring_sh, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_t* ring = make_rect_simple(g_lch_tiles[i], 34, 7, 40, 40, 0x162232u, LV_RADIUS_CIRCLE);
        moto_style_obj(ring, 0x162232u, accent, 1, LV_RADIUS_CIRCLE);
        lv_obj_remove_flag(ring, LV_OBJ_FLAG_CLICKABLE);

        int icon_id = 10 + LCH_IDS[i];
        make_vec_icon(ring, 6, 6, 28, 28, icon_id, (accent == MC_ICE) ? MC_ICE : 0xE8F0FFu);
        s_vec_cfg[s_vec_cfg_cnt - 1].bg_hex = 0x162232u;

        moto_make_cjk(g_lch_tiles[i], 0, 50, tile_w, 24, LCH_LABELS[i], MC_WHITE, 0x0E1520u,
                      true, true, nullptr, nullptr);
    }

    // 底部整排天气毛玻璃条 + 右侧独立 3D 定位/著名地标胶囊（消除右侧空白）
    g_lch_imu_btn = nullptr;
    lv_obj_t* w_slab = make_rect_simple(g_lch_layer, 14, 288, 452, 34, 0x05080Eu, 17);
    moto_style_obj(w_slab, 0x05080Eu, 0x183044u, 1, 17);
    lv_obj_remove_flag(w_slab, LV_OBJ_FLAG_CLICKABLE);
    g_lch_w_btn = make_rect_simple(g_lch_layer, 14, 284, 452, 34, 0x0E1520u, 17);
    glass_style(g_lch_w_btn, 0x0E1520u, MC_ICE, 17, LV_OPA_80);
    lv_obj_set_style_border_width(g_lch_w_btn, 1, 0);

    g_lch_bt_ic = nullptr; g_lch_bt_ic_buf = nullptr;  // 去掉左下角鱼骨蓝牙图标（右上已有蓝牙信号灯）
    g_lch_w_ic = moto_make_canvas(g_lch_w_btn, &g_lch_w_ic_buf, &g_lch_w_ic_stride, 12, 3, 28, 28);
    g_lch_w_lbl = moto_make_cjk(g_lch_w_btn, 44, 4, 128, 28, "天气 --°", MC_ICE, 0x0E1520u,
                                false, true, nullptr, nullptr);
    set_label_font(g_lch_w_lbl, &nav_smooth_16, 28);
    lv_label_set_long_mode(g_lch_w_lbl, LV_LABEL_LONG_DOT);

    make_rect_simple(g_lch_w_btn, 166, 6, 1, 22, 0x263244u, 0);
    g_lch_loc_pill = make_rect_simple(g_lch_w_btn, 172, 3, 274, 28, 0x141E2Du, 14);
    moto_style_obj(g_lch_loc_pill, 0x141E2Du, 0x2E405Au, 1, 14);
    lv_obj_remove_flag(g_lch_loc_pill, LV_OBJ_FLAG_CLICKABLE);

    g_lch_w_lmk_ic = moto_make_canvas(g_lch_loc_pill, &g_lch_w_lmk_buf, &g_lch_w_lmk_stride, 6, 0, 22, 28);
    g_lch_w_loc = moto_make_cjk(g_lch_loc_pill, 32, 2, 108, 24, "位置反查中…", MC_WHITE, 0x141E2Du,
                                false, true, nullptr, nullptr);
    set_label_font(g_lch_w_loc, &nav_smooth_16, 24);
    g_lch_w_alt = moto_make_cjk(g_lch_loc_pill, 142, 2, 126, 24, "海拔--", MC_ICE, 0x141E2Du, false, true, nullptr, nullptr);
    set_label_font(g_lch_w_alt, &nav_smooth_16, 24);
    lv_obj_set_style_text_align(g_lch_w_alt, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_align(g_lch_w_loc, LV_TEXT_ALIGN_LEFT, 0);
    lv_label_set_long_mode(g_lch_w_loc, LV_LABEL_LONG_DOT);
    s_lch_w_icon_cur = -1;
    s_lch_w_lmk_drawn = false;
    draw_lch_w_icons(3, true);

    lv_obj_add_flag(g_lch_layer, LV_OBJ_FLAG_HIDDEN);
    launcher_refresh_status();
}

static void launcher_refresh_status(void) {
    static uint32_t last_ms = 0;
    static bool s_first = true;
    uint32_t nowm = now_ms();
    if (!s_first && nowm - last_ms < 1000) return;
    s_first = false;
    if (nowm - last_ms >= 1000) last_ms = nowm;
    if (!g_lch_layer) return;

    time_t tnow = time(nullptr);
    struct tm ti;
    bool has_tm = (localtime_r(&tnow, &ti) && ti.tm_year + 1900 >= 2024);
    if (g_lch_clk) {
        char cb[16] = "--:--";
        if (has_tm) snprintf(cb, sizeof(cb), "%02d:%02d", ti.tm_hour, ti.tm_min);
        set_label_if_changed(g_lch_clk, cb);
        lv_obj_set_style_text_color(g_lch_clk, lv_color_hex(MC_WHITE), 0);
    }
    if (g_lch_date_lbl) {
        char db[32] = "--";
        if (has_tm) {
            unsigned yr = (unsigned)(ti.tm_year + 1900) % 10000u;
            unsigned mo = (unsigned)(ti.tm_mon + 1) % 100u;
            unsigned dy = (unsigned)ti.tm_mday % 100u;
            snprintf(db, sizeof(db), "%04u-%02u-%02u", yr, mo, dy);
        }
        set_label_if_changed(g_lch_date_lbl, db);
    }

    int bc = 0;
    nav_ble_get_info(&bc, nullptr, nullptr, nullptr, nullptr);
    uint32_t sig_col = bc ? MC_GREEN : MC_AMBER;
    if (g_lch_dot) {
        lv_obj_set_style_bg_color(g_lch_dot, lv_color_hex(sig_col), 0);
        lv_obj_set_style_bg_color(g_lch_dot, lv_color_hex(sig_col), LV_STATE_PRESSED);
    }
    if (g_lch_dot_glow) lv_obj_set_style_bg_color(g_lch_dot_glow, lv_color_hex(sig_col), 0);
    // 板载 AXP2101 电量：5s 刷新一次，避免高频 I2C；充电/低电量用青/琥珀区分
    {
        static uint32_t last_bat_ms = 0;
        if (g_lch_bat_lbl && (last_bat_ms == 0 || nowm - last_bat_ms >= 2000)) {
            last_bat_ms = nowm;
            if (s_bat_read_ms == 0 || nowm - s_bat_read_ms >= 2000) {
                s_bat_read_ms = nowm;
                int lvl0 = -1; bool chg0 = false, dis0 = false;
                if (Board::GetInstance().GetBatteryLevel(lvl0, chg0, dis0) && lvl0 >= 0) {
                    s_bat_pct = lvl0 > 100 ? 100 : lvl0;
                    s_bat_chg = chg0;
                } else s_bat_pct = -1;
            }
            int lvl = s_bat_pct; bool chg = s_bat_chg; bool ok = (lvl >= 0);
            if (ok) {
                lv_obj_remove_flag(g_lch_bat_body, LV_OBJ_FLAG_HIDDEN);
                lv_obj_remove_flag(g_lch_bat_cap, LV_OBJ_FLAG_HIDDEN);
                lv_obj_remove_flag(g_lch_bat_fill, LV_OBJ_FLAG_HIDDEN);
                lv_obj_remove_flag(g_lch_bat_lbl, LV_OBJ_FLAG_HIDDEN);
                char bb[12];
                snprintf(bb, sizeof(bb), "%d%%", lvl);
                set_label_if_changed(g_lch_bat_lbl, bb);
                uint32_t bcol = chg ? 0x43E1F0u : (lvl <= 20 ? MC_AMBER : MC_GREEN);
                if (g_lch_bat_fill) {
                    int fw = 20 * lvl / 100;
                    if (fw < 2) fw = 2;
                    lv_obj_set_width(g_lch_bat_fill, fw);
                    lv_obj_set_style_bg_color(g_lch_bat_fill, lv_color_hex(bcol), 0);
                }
            } else {
                if (g_lch_bat_body) lv_obj_add_flag(g_lch_bat_body, LV_OBJ_FLAG_HIDDEN);
                if (g_lch_bat_cap) lv_obj_add_flag(g_lch_bat_cap, LV_OBJ_FLAG_HIDDEN);
                if (g_lch_bat_fill) lv_obj_add_flag(g_lch_bat_fill, LV_OBJ_FLAG_HIDDEN);
                if (g_lch_bat_lbl) lv_obj_add_flag(g_lch_bat_lbl, LV_OBJ_FLAG_HIDDEN);
            }
        }
    }
    if (g_lch_bt_ic && g_lch_bt_ic_buf) {
        uint16_t* d = (uint16_t*)g_lch_bt_ic_buf;
        int st = g_lch_bt_ic_stride > 0 ? g_lch_bt_ic_stride : 20;
        uint16_t bg = mc565(0x0E1520u), fg = mc565(bc ? MC_ICE : MC_QUIET);
        for (int y = 0; y < 20; y++) {
            uint16_t* row = d + (size_t)y * st;
            for (int x = 0; x < 20; x++) row[x] = bg;
        }
        // 蓝牙符文：竖干 + 上下折线（绿色=已连接，灰色=待连接）
        for (int y = 2; y <= 17; y++) { d[10 * st + y] = fg; d[9 * st + y] = fg; }
        for (int k = 0; k <= 5; k++) {
            d[(9 - k) * st + (5 - k)] = fg; d[(9 - k) * st + (4 - k)] = fg;
            d[(9 - k) * st + (14 + k)] = fg; d[(9 - k) * st + (15 + k)] = fg;
            d[(11 + k) * st + (5 - k)] = fg; d[(11 + k) * st + (4 - k)] = fg;
            d[(11 + k) * st + (14 + k)] = fg; d[(11 + k) * st + (15 + k)] = fg;
        }
        lv_obj_invalidate(g_lch_bt_ic);
    }
    if (g_lch_w_lbl || g_lch_w_loc || g_lch_w_ic) {
        portENTER_CRITICAL(&g_w_lock);
        bool wok = g_w.valid;
        char cond[24]; memcpy(cond, g_w.cond, sizeof(cond)); cond[23] = '\0';
        char wloc[28]; memcpy(wloc, g_w.loc, sizeof(wloc)); wloc[27] = '\0';
        char wlmk[32]; memcpy(wlmk, g_w.lmk, sizeof(wlmk)); wlmk[31] = '\0';
        int t10 = g_w.temp_c10, wic = g_w.icon;
        portEXIT_CRITICAL(&g_w_lock);
        char wb[64];
        if (wok) {
            char tc[12]; snprintf(tc, sizeof(tc), "%d", c10_round_int(t10));
            snprintf(wb, sizeof(wb), "%.18s %s°", cond[0] ? cond : "天气", tc);
        } else {
            snprintf(wb, sizeof(wb), "天气同步中…");
        }
        utf8_trim_partial(wb);
        if (g_lch_w_lbl) set_label_if_changed(g_lch_w_lbl, wb);

        int show_ic = wok ? wic : 3;
        if (show_ic < 0 || show_ic > 7) show_ic = 3;
        draw_lch_w_icons(show_ic, false);

        if (g_lch_w_loc) {
            char lb[64];
            if (wloc[0]) snprintf(lb, sizeof(lb), "%.27s", wloc);
            else if (wlmk[0]) snprintf(lb, sizeof(lb), "%.27s", wlmk);
            else snprintf(lb, sizeof(lb), "位置反查中…");
            utf8_trim_partial(lb);
            set_label_if_changed(g_lch_w_loc, lb);
        }
        if (g_lch_w_alt) {
            int a = 0; bool approx = false;
            bool ok = get_display_alt(a, approx);
            char ab[24] = "海拔--";
            if (ok) snprintf(ab, sizeof(ab), "海拔%dm", a);
            set_label_if_changed(g_lch_w_alt, ab);
            lv_obj_set_style_text_color(g_lch_w_alt, lv_color_hex(ok ? MC_ICE : MC_QUIET), 0);
        }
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

// ---------------------------------------------------------------------------
// AI / Agent 用量监控页（横屏 480x320 曜石黑微光，局域网拉取 fast_server.cjs）
// ---------------------------------------------------------------------------
struct AiCardData {
    char name[24], sub[22], l1[20], v1[20], l2[20], v2[20];
    int p1, p2; bool alert;
};
struct AiModelData { char name[24], tok[16]; int pct; };
struct AiMonData {
    bool valid, alert_all, wb_conn;
    char stamp[12], status[44];
    AiCardData cards[3];
    AiModelData models[5];
    int model_n;
    char t_num[14], t_unit[8], d7_num[14], d7_unit[8], d30_num[14], d30_unit[8];
    int days[140];
    uint32_t rev;
};
static AiMonData s_ai;
static SemaphoreHandle_t g_ai_mux = nullptr;
static std::atomic<bool> s_ai_force_fetch{false};
static std::atomic<bool> s_ai_task_started{false};
static volatile bool s_ai_fetching = false;
static const uint32_t kAiAcc[3] = {0x38BDF8u, 0xFFB300u, 0xA78BFAu};

static void ensure_ai_mutex(void) {
    if (!g_ai_mux) g_ai_mux = xSemaphoreCreateMutex();
}

static void slice_object(const char* start, const char* end_limit, char* out, size_t cap) {
    out[0] = '\0';
    if (!start || start >= end_limit || *start != '{') return;
    // v41.67：按大括号深度配对（跳过字符串内括号），旧实现取第一个 '}' 会在嵌套对象/转义引号处截断
    int depth = 0;
    bool in_str = false, esc = false;
    const char* end = nullptr;
    for (const char* p = start; p < end_limit && *p; ++p) {
        char ch = *p;
        if (in_str) {
            if (esc) esc = false;
            else if (ch == '\\') esc = true;
            else if (ch == '"') in_str = false;
        } else if (ch == '"') {
            in_str = true;
        } else if (ch == '{') {
            depth++;
        } else if (ch == '}') {
            depth--;
            if (depth == 0) { end = p; break; }
        }
    }
    if (!end) return;
    size_t len = (size_t)(end - start + 1);
    if (len >= cap) len = cap - 1;
    memcpy(out, start, len);
    out[len] = '\0';
}

static bool ai_parse_summary(char* buf) {
    if (!buf) return false;
    bool warm = json_get_bool(buf, "warming_up");
    static AiMonData tmp; // static 避免大结构体占栈触发 -Werror=frame-larger-than
    memset(&tmp, 0, sizeof(tmp));
    tmp.alert_all = json_get_bool(buf, "alert_all");
    json_get_str(buf, "stamp", tmp.stamp, sizeof(tmp.stamp));
    tmp.stamp[11] = '\0';

    const char* wb = strstr(buf, "\"wb\"");
    if (wb) {
        const char* ws = strchr(wb, '{');
        static char wseg[256];
        slice_object(ws, buf + strlen(buf), wseg, sizeof(wseg));
        tmp.wb_conn = json_get_bool(wseg, "connected");
    }

    // v41.67：不再按「首个 [」兜底，只在 cards 键存在时解析卡片；总量解析不依赖 cards 是否存在
    const char* cp = strstr(buf, "\"cards\"");
    if (cp) cp = strchr(cp, '[');
    for (int i = 0; i < 3; i++) {
        if (cp) cp = strchr(cp, '{');
        if (!cp) break;
        static char cseg[512];
        slice_object(cp, buf + strlen(buf), cseg, sizeof(cseg));
        if (!cseg[0]) break;
        json_get_str(cseg, "name", tmp.cards[i].name, sizeof(tmp.cards[i].name));
        json_get_str(cseg, "sub", tmp.cards[i].sub, sizeof(tmp.cards[i].sub));
        json_get_str(cseg, "label1", tmp.cards[i].l1, sizeof(tmp.cards[i].l1));
        json_get_str(cseg, "val1", tmp.cards[i].v1, sizeof(tmp.cards[i].v1));
        json_get_str(cseg, "label2", tmp.cards[i].l2, sizeof(tmp.cards[i].l2));
        snprintf(tmp.cards[i].l1, sizeof(tmp.cards[i].l1), "今日");
        snprintf(tmp.cards[i].l2, sizeof(tmp.cards[i].l2), "近7天");
        json_get_str(cseg, "val2", tmp.cards[i].v2, sizeof(tmp.cards[i].v2));
        tmp.cards[i].p1 = json_get_int(cseg, "pct1", 0);
        tmp.cards[i].p2 = json_get_int(cseg, "pct2", 0);
        tmp.cards[i].alert = json_get_bool(cseg, "alert");
        cp = strchr(cp, '}');
        if (cp) cp++;
    }

    const char* up = strstr(buf, "\"usage\"");
    if (up) {
        const char* us = strchr(up, '{');
        const char* ue = us ? strchr(us, '}') : nullptr;
        if (us && ue) {
            static char useg[2048];
            size_t ulen = (size_t)(ue - us + 1);
            if (ulen >= sizeof(useg)) ulen = sizeof(useg) - 1;
            memcpy(useg, us, ulen); useg[ulen] = '\0';
            json_get_str(useg, "today_num", tmp.t_num, sizeof(tmp.t_num));
            json_get_str(useg, "today_unit", tmp.t_unit, sizeof(tmp.t_unit));
            json_get_str(useg, "d7_num", tmp.d7_num, sizeof(tmp.d7_num));
            json_get_str(useg, "d7_unit", tmp.d7_unit, sizeof(tmp.d7_unit));
            json_get_str(useg, "d30_num", tmp.d30_num, sizeof(tmp.d30_num));
            json_get_str(useg, "d30_unit", tmp.d30_unit, sizeof(tmp.d30_unit));
            const char* dp = strstr(us, "\"days\"");
            if (dp) {
                dp = strchr(dp, '[');
                if (dp) {
                    dp++;
                    for (int k = 0; k < 140 && *dp && *dp != ']'; k++) {
                        while (*dp == ' ' || *dp == ',') dp++;
                        if (*dp == ']' || !*dp) break;
                        char* endp = nullptr;
                        long dv = strtol(dp, &endp, 10);
                        if (!endp || endp == dp) break;
                        tmp.days[k] = (int)dv;
                        dp = endp;
                    }
                }
            }
        }
    }

    const char* mp = strstr(buf, "\"models\"");
    if (mp) mp = strchr(mp, '[');
    for (int i = 0; i < 5; i++) {
        if (!mp) break;
        mp = strchr(mp, '{');
        if (!mp) break;
        static char mseg[320];
        slice_object(mp, buf + strlen(buf), mseg, sizeof(mseg));
        if (!mseg[0]) break;
        json_get_str(mseg, "name", tmp.models[i].name, sizeof(tmp.models[i].name));
        json_get_str(mseg, "tok", tmp.models[i].tok, sizeof(tmp.models[i].tok));
        tmp.models[i].pct = json_get_int(mseg, "pct", 0);
        tmp.model_n = i + 1;
        mp = strchr(mp, '}');
        if (mp) mp++;
    }
    // v41.67：只要拿到总量(usage)或任一卡片就接受；预热包(warming_up)无数据才丢弃，避免整包被拒导致总量一直 "--"
    bool has_cards = (tmp.cards[0].name[0] != '\0');
    bool has_usage = (tmp.t_num[0] != '\0' || tmp.d7_num[0] != '\0' || tmp.d30_num[0] != '\0');
    if (!has_cards && !has_usage) return false;
    if (warm && !has_usage) return false;
    tmp.valid = true;
    snprintf(tmp.status, sizeof(tmp.status), "%s %s",
             warm ? "预热中" : "连接", tmp.stamp[0] ? tmp.stamp : "--:--");
    ensure_ai_mutex();
    if (g_ai_mux && xSemaphoreTake(g_ai_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
        uint32_t r = s_ai.rev + 1;
        s_ai = tmp;
        s_ai.rev = r;
        xSemaphoreGive(g_ai_mux);
    }
    return true;
}

static bool ai_has_wifi_ip(void) {
    esp_netif_t* sn = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!sn) return false;
    esp_netif_ip_info_t info;
    memset(&info, 0, sizeof(info));
    if (esp_netif_get_ip_info(sn, &info) != ESP_OK) return false;
    return info.ip.addr != 0;
}

static bool ai_http_fetch_once(void) {
    size_t total = 0;
    bool ok = false;
    bool warm_only = false;
    const size_t cap = 32768; // v41.67：24KB 在 usage.days/models 变长时会截断响应尾部（总量字段丢失），扩到 32KB
    char* buf = (char*)heap_caps_malloc(cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) return false;
    auto net = Board::GetInstance().GetNetwork();
    if (net) {
        auto http = net->CreateHttp(0);
        if (http) {
            http->SetTimeout(3500);
            http->SetKeepAlive(false);
            http->SetHeader("Connection", "close");
            http->SetHeader("Accept-Encoding", "identity");
            if (http->Open("GET", g_ai_url)) {
                auto sc = http->GetStatusCode();
                if (sc && *sc == 200) {
                    while (total + 1 < cap) {
                        auto r = http->Read(buf + total, cap - 1 - total);
                        if (!r || *r <= 0) break;
                        total += (size_t)(*r);
                    }
                    ok = (total > 20);
                }
            }
            http->Close();
        }
    }
    if (ok) {
        buf[total] = '\0';
        ok = ai_parse_summary(buf);
        if (!ok && (strstr(buf, "\"warming_up\"") != nullptr || strstr(buf, "\"cards\"") != nullptr)) {
            warm_only = true; // 200 且是预热/结构未就绪，不是断网
        }
    }
    heap_caps_free(buf);
    if (!ok) {
        ensure_ai_mutex();
        if (g_ai_mux && xSemaphoreTake(g_ai_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
            snprintf(s_ai.status, sizeof(s_ai.status), "%s", warm_only ? "预热中…" : "未连接");
            s_ai.rev++;
            xSemaphoreGive(g_ai_mux);
        }
    }
    return ok;
}

static void ai_fetch_task(void* /*arg*/) {
    uint32_t last_try = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(450));
        uint32_t now = now_ms();
        auto ds = Application::GetInstance().GetDeviceState();
        bool ds_ok = (ds == kDeviceStateIdle || ds == kDeviceStateListening);
        bool want_open = (g_ai_open && !g_portrait_on);
        bool force = s_ai_force_fetch.load();
        if (!want_open && !force) { vTaskDelay(pdMS_TO_TICKS(400)); continue; }
        if (now < 25000u) continue; // 启动前 25 秒留给配网/MQTT/OTA 稳定
        if (!ai_has_wifi_ip()) continue;
        if (!ds_ok) continue;
        if (last_try != 0 && now - last_try < (force ? 1200u : 4000u)) continue; // 手动刷新 1.2s 内可再次拉取
        if (!force && want_open && now - last_try < 12000u) continue;
        force = s_ai_force_fetch.exchange(false);
        last_try = now;
        s_ai_fetching = true;
        ai_http_fetch_once();
        s_ai_fetching = false;
    }
}

static void ai_request_fetch(bool force) {
    if (force) s_ai_force_fetch.store(true);
    if (!s_ai_task_started.load()) {
        BaseType_t ok = xTaskCreateWithCaps(ai_fetch_task, "ai_mon", 16384, nullptr, 3, nullptr, MALLOC_CAP_SPIRAM);
        if (ok == pdPASS) s_ai_task_started.store(true);
        else ESP_LOGW(TAG, "ai_mon task create failed");
    }
}

static const int kAiHmPal[5] = {0x243244, 0x134E3C, 0x187A56, 0x21B67A, 0x5EEA8D};

static void on_ai_heatmap_draw(lv_event_t* e) {
    if (lv_event_get_code(e) != LV_EVENT_DRAW_MAIN) return;
    lv_obj_t* obj = lv_event_get_target_obj(e);
    lv_layer_t* layer = lv_event_get_layer(e);
    if (!obj || !layer) return;
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    for (int col = 0; col < 20; col++) {
        for (int row = 0; row < 7; row++) {
            int idx = col * 7 + row;
            int v = s_ai.days[idx];
            if (v < 0) v = 0;
            if (v > 4) v = 4;
            map_fill_rect(layer, a.x1 + col * 11, a.y1 + row * 8, 9, 6, 2, (uint32_t)kAiHmPal[v], LV_OPA_COVER);
        }
    }
}

// 全站统一按钮外观规范：曜石蓝黑底 + 统一青蓝边框 + 圆角 10 + 白字居中（相同字数按钮由调用处给相同宽高）

static lv_obj_t* ai_make_btn(lv_obj_t* parent, int x, int y, int w, int h,
                             uint32_t border, const char* txt, uint32_t fg) {
    (void)border; (void)fg; // 忽略旧调用的青/黄/灰差异，统一按钮 UI
    lv_obj_t* b = make_rect_simple(parent, x, y, w, h, UI_BTN_BG_HEX, UI_BTN_RAD);
    glass_style(b, UI_BTN_BG_HEX, UI_BTN_BD_HEX, UI_BTN_RAD, LV_OPA_COVER);
    lv_obj_set_style_border_width(b, 1, 0);
    lv_obj_t* l = moto_make_cjk(b, 0, 0, w, h, txt, MC_WHITE, UI_BTN_BG_HEX, true, true, nullptr, nullptr);
    set_label_font(l, &nav_smooth_16, h);
    return b;
}

static void build_ai_layer(lv_obj_t* scr) {
    if (g_ai_layer || !scr) return;
    g_ai_layer = make_rect_simple(scr, 0, 0, 480, 320, 0x06090Fu, 0);
    lv_obj_add_event_cb(g_ai_layer, on_glow_bg_draw, LV_EVENT_DRAW_MAIN, nullptr);
    lv_obj_add_flag(g_ai_layer, LV_OBJ_FLAG_CLICKABLE);

    g_ai_dot = make_rect_simple(g_ai_layer, 14, 19, 10, 10, MC_AMBER, LV_RADIUS_CIRCLE);
    lv_obj_t* title = moto_make_cjk(g_ai_layer, 32, 9, 166, 30, "AI 用量 · Token", MC_WHITE, 0x06090Fu,
                                    false, true, nullptr, nullptr);
    set_label_font(title, &nav_smooth_16, 30);
    lv_label_set_long_mode(title, LV_LABEL_LONG_CLIP);

    g_ai_test_btn = ai_make_btn(g_ai_layer, 204, 10, 46, 32, UI_BTN_BD_HEX, "任务", MC_WHITE);
    g_ai_refresh_btn = ai_make_btn(g_ai_layer, 252, 10, 46, 32, UI_BTN_BD_HEX, "刷新", MC_WHITE);
    g_ai_back_btn = ai_make_btn(g_ai_layer, 300, 10, 46, 32, UI_BTN_BD_HEX, "返回", MC_WHITE);

    for (int i = 0; i < 3; i++) {
        int x = 10 + i * 156, y = 44;
        g_ai_card[i] = make_rect_simple(g_ai_layer, x, y, 148, 114, 0x0F1520u, 14);
        glass_style(g_ai_card[i], 0x0F1520u, kAiAcc[i], 14, LV_OPA_COVER);
        lv_obj_set_style_border_opa(g_ai_card[i], LV_OPA_80, 0);
        lv_obj_t* ab = make_rect_simple(g_ai_card[i], 10, 6, 28, 3, kAiAcc[i], 2);
        lv_obj_remove_flag(ab, LV_OBJ_FLAG_CLICKABLE);

        g_ai_name[i] = moto_make_cjk(g_ai_card[i], 10, 11, 130, 22, "--", MC_WHITE, 0x0F1520u, false, true, nullptr, nullptr);
        set_label_font(g_ai_name[i], &nav_smooth_16, 22);
        lv_label_set_long_mode(g_ai_name[i], LV_LABEL_LONG_CLIP);
        g_ai_sub[i] = moto_make_cjk(g_ai_card[i], 10, 31, 130, 20, "", MC_QUIET, 0x0F1520u, false, false, nullptr, nullptr);
        set_label_font(g_ai_sub[i], &nav_smooth_16, 20);
        lv_label_set_long_mode(g_ai_sub[i], LV_LABEL_LONG_CLIP);

        g_ai_l1[i] = moto_make_cjk(g_ai_card[i], 10, 50, 52, 20, "今日", MC_SOFT, 0x0F1520u, false, false, nullptr, nullptr);
        set_label_font(g_ai_l1[i], &nav_smooth_16, 20);
        lv_label_set_long_mode(g_ai_l1[i], LV_LABEL_LONG_CLIP);
        g_ai_v1[i] = moto_make_cjk(g_ai_card[i], 62, 49, 76, 22, "--", MC_WHITE, 0x0F1520u, false, true, nullptr, nullptr);
        set_label_font(g_ai_v1[i], &nav_smooth_16, 22);
        lv_obj_set_style_text_align(g_ai_v1[i], LV_TEXT_ALIGN_RIGHT, 0);
        lv_label_set_long_mode(g_ai_v1[i], LV_LABEL_LONG_CLIP);

        lv_obj_t* tr1 = make_rect_simple(g_ai_card[i], 10, 72, 128, 4, 0x202B3Bu, 2);
        lv_obj_remove_flag(tr1, LV_OBJ_FLAG_CLICKABLE);
        g_ai_b1[i] = make_rect_simple(g_ai_card[i], 10, 72, 1, 4, kAiAcc[i], 2);
        lv_obj_remove_flag(g_ai_b1[i], LV_OBJ_FLAG_CLICKABLE);

        g_ai_l2[i] = moto_make_cjk(g_ai_card[i], 10, 80, 52, 20, "近7天", MC_SOFT, 0x0F1520u, false, false, nullptr, nullptr);
        set_label_font(g_ai_l2[i], &nav_smooth_16, 20);
        lv_label_set_long_mode(g_ai_l2[i], LV_LABEL_LONG_CLIP);
        g_ai_v2[i] = moto_make_cjk(g_ai_card[i], 62, 79, 76, 22, "--", MC_WHITE, 0x0F1520u, false, true, nullptr, nullptr);
        set_label_font(g_ai_v2[i], &nav_smooth_16, 22);
        lv_obj_set_style_text_align(g_ai_v2[i], LV_TEXT_ALIGN_RIGHT, 0);
        lv_label_set_long_mode(g_ai_v2[i], LV_LABEL_LONG_CLIP);

        lv_obj_t* tr2 = make_rect_simple(g_ai_card[i], 10, 103, 128, 4, 0x202B3Bu, 2);
        lv_obj_remove_flag(tr2, LV_OBJ_FLAG_CLICKABLE);
        g_ai_b2[i] = make_rect_simple(g_ai_card[i], 10, 103, 1, 4, kAiAcc[i], 2);
        lv_obj_remove_flag(g_ai_b2[i], LV_OBJ_FLAG_CLICKABLE);
    }

    // 左下：今日/近7天/近30天汇总 + 20x7 热力图
    lv_obj_t* hmc = make_rect_simple(g_ai_layer, 10, 164, 238, 146, 0x0F1520u, 16);
    glass_style(hmc, 0x0F1520u, MC_GRAF, 16, LV_OPA_COVER);
    lv_obj_t* ht = moto_make_cjk(hmc, 12, 6, 112, 22, "Token 趋势", MC_WHITE, 0x0F1520u, false, true, nullptr, nullptr);
    set_label_font(ht, &nav_smooth_16, 22);
    g_ai_upd_lbl = moto_make_cjk(hmc, 114, 7, 114, 20, "加载中", MC_QUIET, 0x0F1520u, false, false, nullptr, nullptr);
    set_label_font(g_ai_upd_lbl, &nav_smooth_16, 20);
    lv_obj_set_style_text_align(g_ai_upd_lbl, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(g_ai_upd_lbl, LV_LABEL_LONG_CLIP);

    static const char* kCaps[3] = {"今日", "近7天", "近30天"};
    for (int j = 0; j < 3; j++) {
        lv_obj_t* cl = moto_make_cjk(hmc, 12 + j * 74, 30, 70, 20, kCaps[j], MC_QUIET, 0x0F1520u, false, false, nullptr, nullptr);
        set_label_font(cl, &nav_smooth_16, 20);
        g_ai_tnum[j] = moto_make_cjk(hmc, 12 + j * 74, 49, 72, 24, "--", j == 0 ? MC_ICE : MC_WHITE, 0x0F1520u, false, true, nullptr, nullptr);
        set_label_font(g_ai_tnum[j], &nav_smooth_16, 24);
        lv_label_set_long_mode(g_ai_tnum[j], LV_LABEL_LONG_CLIP);
    }
    g_ai_hm_obj = make_rect_simple(hmc, 12, 80, 218, 54, 0x0F1520u, 0);
    lv_obj_set_style_bg_opa(g_ai_hm_obj, LV_OPA_TRANSP, 0);
    lv_obj_remove_flag(g_ai_hm_obj, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(g_ai_hm_obj, on_ai_heatmap_draw, LV_EVENT_DRAW_MAIN, nullptr);

    // 右下：近7天 Top5 模型
    lv_obj_t* mc = make_rect_simple(g_ai_layer, 256, 164, 214, 146, 0x0F1520u, 16);
    glass_style(mc, 0x0F1520u, MC_GRAF, 16, LV_OPA_COVER);
    lv_obj_t* mt = moto_make_cjk(mc, 12, 6, 190, 22, "模型排行 · 近7天", MC_WHITE, 0x0F1520u, false, true, nullptr, nullptr);
    set_label_font(mt, &nav_smooth_16, 22);
    for (int j = 0; j < 5; j++) {
        int y = 32 + j * 22;
        lv_obj_t* rb = make_rect_simple(mc, 12, y + 5, 3, 12, kAiAcc[j % 3], 1);
        lv_obj_remove_flag(rb, LV_OBJ_FLAG_CLICKABLE);
        g_ai_mname[j] = moto_make_cjk(mc, 20, y, 116, 22, "", MC_SOFT, 0x0F1520u, false, false, nullptr, nullptr);
        set_label_font(g_ai_mname[j], &nav_smooth_16, 22);
        lv_label_set_long_mode(g_ai_mname[j], LV_LABEL_LONG_DOT);
        g_ai_mtok[j] = moto_make_cjk(mc, 138, y, 68, 22, "", MC_WHITE, 0x0F1520u, false, true, nullptr, nullptr);
        set_label_font(g_ai_mtok[j], &nav_smooth_16, 22);
        lv_obj_set_style_text_align(g_ai_mtok[j], LV_TEXT_ALIGN_RIGHT, 0);
        lv_label_set_long_mode(g_ai_mtok[j], LV_LABEL_LONG_CLIP);
    }
    lv_obj_add_flag(g_ai_layer, LV_OBJ_FLAG_HIDDEN);
}

// 任务进行页：任务名 / 所在模型 / 进度百分比 / 待确认橙闪 / 完成绿
static void build_ai_task_layer(lv_obj_t* scr) {
    if (g_ai_task_layer || !scr) return;
    g_ai_task_layer = make_rect_simple(scr, 0, 0, 480, 320, 0x06090Fu, 0);
    lv_obj_add_event_cb(g_ai_task_layer, on_glow_bg_draw, LV_EVENT_DRAW_MAIN, nullptr);
    lv_obj_add_flag(g_ai_task_layer, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t* dot = make_rect_simple(g_ai_task_layer, 14, 19, 10, 10, MC_AMBER, LV_RADIUS_CIRCLE);
    lv_obj_remove_flag(dot, LV_OBJ_FLAG_CLICKABLE);
    g_ai_task_title = moto_make_cjk(g_ai_task_layer, 32, 9, 166, 30, "AI 任务监控", MC_WHITE, 0x06090Fu,
                                    false, true, nullptr, nullptr);
    set_label_font(g_ai_task_title, &nav_smooth_16, 30);
    lv_label_set_long_mode(g_ai_task_title, LV_LABEL_LONG_CLIP);
    g_ai_task_to_usage_btn = ai_make_btn(g_ai_task_layer, 204, 10, 46, 32, UI_BTN_BD_HEX, "用量", MC_WHITE);
    g_ai_task_test_btn = ai_make_btn(g_ai_task_layer, 252, 10, 46, 32, UI_BTN_BD_HEX, "测试", MC_WHITE);
    g_ai_task_back_btn = ai_make_btn(g_ai_task_layer, 300, 10, 46, 32, UI_BTN_BD_HEX, "返回", MC_WHITE);

    // 状态横幅：待确认=橙色闪烁，完成=绿色
    g_ai_task_banner = make_rect_simple(g_ai_task_layer, 12, 50, 456, 54, 0x1B2433u, 14);
    glass_style(g_ai_task_banner, 0x1B2433u, MC_AMBER, 14, LV_OPA_COVER);
    lv_obj_remove_flag(g_ai_task_banner, LV_OBJ_FLAG_CLICKABLE);
    g_ai_task_banner_lbl = moto_make_cjk(g_ai_task_banner, 8, 4, 440, 46, "暂无待确认任务", MC_WHITE, 0x1B2433u,
                                         true, true, nullptr, nullptr);
    set_label_font(g_ai_task_banner_lbl, &nav_smooth_22, 46);
    lv_label_set_long_mode(g_ai_task_banner_lbl, LV_LABEL_LONG_DOT);

    // 任务名卡
    lv_obj_t* nc = make_rect_simple(g_ai_task_layer, 12, 114, 456, 56, 0x0F1520u, 14);
    glass_style(nc, 0x0F1520u, MC_ICE, 14, LV_OPA_COVER);
    lv_obj_set_style_border_opa(nc, LV_OPA_60, 0);
    lv_obj_remove_flag(nc, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t* nl = moto_make_cjk(nc, 12, 5, 92, 22, "任务名称", MC_QUIET, 0x0F1520u,
                                 false, false, nullptr, nullptr);
    set_label_font(nl, &nav_smooth_16, 22);
    g_ai_task_name = moto_make_cjk(nc, 12, 27, 430, 26, "暂无进行中的任务", MC_WHITE, 0x0F1520u,
                                   false, true, nullptr, nullptr);
    set_label_font(g_ai_task_name, &nav_smooth_22, 26);
    lv_label_set_long_mode(g_ai_task_name, LV_LABEL_LONG_DOT);

    // 模型卡 + 百分比大字
    lv_obj_t* mc = make_rect_simple(g_ai_task_layer, 12, 178, 456, 82, 0x0F1520u, 14);
    glass_style(mc, 0x0F1520u, 0xA78BFAu, 14, LV_OPA_COVER);
    lv_obj_set_style_border_opa(mc, LV_OPA_60, 0);
    lv_obj_remove_flag(mc, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t* ml = moto_make_cjk(mc, 12, 6, 92, 22, "所在模型", MC_QUIET, 0x0F1520u,
                                 false, false, nullptr, nullptr);
    set_label_font(ml, &nav_smooth_16, 22);
    g_ai_task_model = moto_make_cjk(mc, 12, 30, 268, 28, "WorkBuddy", MC_WHITE, 0x0F1520u,
                                    false, true, nullptr, nullptr);
    set_label_font(g_ai_task_model, &nav_smooth_22, 28);
    lv_label_set_long_mode(g_ai_task_model, LV_LABEL_LONG_DOT);
    // v41.67 修复百分比截断：nav_smooth_40 的 "100%" 约 120px，原 76px 框必裁；
    // 模型名让位到 268px（到 x=280），百分比框右对齐到卡片内右边界 x=444（宽 158px）
    g_ai_task_pct = moto_make_cjk(mc, 286, 10, 158, 44, "0%", MC_WHITE, 0x0F1520u,
                                  false, true, nullptr, nullptr);
    set_label_font(g_ai_task_pct, &nav_smooth_40, 44);
    lv_obj_set_style_text_align(g_ai_task_pct, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(g_ai_task_pct, LV_LABEL_LONG_CLIP);
    lv_obj_t* tr = make_rect_simple(mc, 12, 65, 432, 7, 0x202B3Bu, 3);
    lv_obj_remove_flag(tr, LV_OBJ_FLAG_CLICKABLE);
    g_ai_task_bar = make_rect_simple(mc, 12, 65, 1, 7, MC_ICE, 3);
    lv_obj_remove_flag(g_ai_task_bar, LV_OBJ_FLAG_CLICKABLE);

    g_ai_task_hint = moto_make_cjk(g_ai_task_layer, 12, 268, 456, 28,
                                   "左右滑动或点「用量」切换页面 · 待确认橙闪 / 完成绿", MC_QUIET, 0x06090Fu,
                                   true, false, nullptr, nullptr);
    set_label_font(g_ai_task_hint, &nav_smooth_16, 28);
    lv_label_set_long_mode(g_ai_task_hint, LV_LABEL_LONG_DOT);
    lv_obj_add_flag(g_ai_task_layer, LV_OBJ_FLAG_HIDDEN);
}

// v41.72 Glance 大字三态页：全屏一个词 + 任务名一行 + 选项提示（参考 Glance Box 三态）
static void build_ai_glance_layer(lv_obj_t* scr) {
    if (g_ai_glance_layer || !scr) return;
    g_ai_glance_layer = make_rect_simple(scr, 0, 0, 480, 320, 0x06090Fu, 0);
    lv_obj_add_event_cb(g_ai_glance_layer, on_glow_bg_draw, LV_EVENT_DRAW_MAIN, nullptr);
    lv_obj_add_flag(g_ai_glance_layer, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t* dot = make_rect_simple(g_ai_glance_layer, 14, 19, 10, 10, MC_AMBER, LV_RADIUS_CIRCLE);
    lv_obj_remove_flag(dot, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t* ti = moto_make_cjk(g_ai_glance_layer, 32, 9, 166, 30, "AI Glance", MC_WHITE, 0x06090Fu,
                                 false, true, nullptr, nullptr);
    set_label_font(ti, &nav_smooth_16, 30);
    lv_label_set_long_mode(ti, LV_LABEL_LONG_CLIP);
    g_ai_glance_task_btn = ai_make_btn(g_ai_glance_layer, 204, 10, 46, 32, UI_BTN_BD_HEX, "任务", MC_WHITE);
    g_ai_glance_back_btn = ai_make_btn(g_ai_glance_layer, 300, 10, 46, 32, UI_BTN_BD_HEX, "返回", MC_WHITE);

    g_ai_glance_word = moto_make_cjk(g_ai_glance_layer, 0, 84, 480, 110, "on it.", MC_WHITE, 0x06090Fu,
                                     true, true, nullptr, nullptr);
    set_label_font(g_ai_glance_word, &nav_smooth_40, 110);
    lv_obj_set_style_text_align(g_ai_glance_word, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(g_ai_glance_word, LV_LABEL_LONG_CLIP);
    g_ai_glance_sub = moto_make_cjk(g_ai_glance_layer, 0, 206, 480, 32, "AI 待机", MC_QUIET, 0x06090Fu,
                                    true, true, nullptr, nullptr);
    set_label_font(g_ai_glance_sub, &nav_smooth_22, 30);
    lv_obj_set_style_text_align(g_ai_glance_sub, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(g_ai_glance_sub, LV_LABEL_LONG_DOT);
    g_ai_glance_hint = moto_make_cjk(g_ai_glance_layer, 0, 282, 480, 26,
                                     "任务页左滑进 Glance · 右滑回任务页", MC_QUIET, 0x06090Fu,
                                     true, false, nullptr, nullptr);
    set_label_font(g_ai_glance_hint, &nav_smooth_16, 24);
    lv_obj_set_style_text_align(g_ai_glance_hint, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(g_ai_glance_hint, LV_LABEL_LONG_DOT);
    lv_obj_add_flag(g_ai_glance_layer, LV_OBJ_FLAG_HIDDEN);
}

// AI 监控页独立触摸采样：不依赖 LVGL 定时器帧率（全屏重绘慢时仍能 40Hz 采样滑动与轻点），只投递原子命令
static std::atomic<bool> s_ai_touch_task_on{false};
static void ai_touch_gesture_task(void*) {
    bool down = false, swiped = false;
    int sx = 0, sy = 0, lx = 0, ly = 0;
    for (;;) {
        if (!g_ai_open || g_portrait_on) {
            down = false;
            vTaskDelay(pdMS_TO_TICKS(80));
            continue;
        }
        int16_t tx[1] = {0}, ty[1] = {0};
        int n = waveshare_3_5b_touch_points(tx, ty, 1);
        if (n >= 1) {
            int px = (int)ty[0], py = 319 - (int)tx[0];
            if (!down) {
                down = true; swiped = false;
                sx = px; sy = py;
            }
            lx = px; ly = py;
            if (!swiped) {
                int dx = lx - sx, adx = dx < 0 ? -dx : dx;
                int dy = ly - sy, ady = dy < 0 ? -dy : dy;
                if (adx >= 50 && adx > ady * 2) {
                    // v41.72 翻页环：任务页(1) 左滑进 Glance(6)；Glance 页(2) 左滑到用量页(1)、右滑回任务页(2)；其余保持原语义
                    g_ai_nav_cmd.store(dx < 0 ? (g_ai_page_idx == 1 ? 6 : 1) : 2);
                    swiped = true;
                }
            }
        } else if (down) {
            down = false;
            if (!swiped) {
                int dx = lx - sx, adx = dx < 0 ? -dx : dx;
                int dy = ly - sy, ady = dy < 0 ? -dy : dy;
                if (ady > 64 && ady > adx && ly > sy) {
                    g_ai_nav_cmd.store(3);
                } else if (ady <= 28) {
                    int x = lx, y = ly;
                    if (y < 0 || y > 56) { x = sx; y = sy; }
                    if (y >= 0 && y <= 56) {
                        // v41.65 修复 AI 页按钮错位：按当前页真实按钮矩形判定（任务/用量 204..250、刷新/测试 252..298、返回 300..346，留 2px 容差）
                        // v41.72：Glance 页(2) 头部只有「任务」204..250 与「返回」299..348
                        if (g_ai_page_idx == 2 && x >= 201 && x < 251) g_ai_nav_cmd.store(2);
                        else if (g_ai_page_idx == 2 && x >= 299 && x < 349) g_ai_nav_cmd.store(3);
                        else if (x >= 201 && x < 251) g_ai_nav_cmd.store(g_ai_page_idx == 0 ? 2 : 1);        // 用量页「任务」/ 任务页「用量」
                        else if (x >= 251 && x < 299) g_ai_nav_cmd.store(g_ai_page_idx == 0 ? 4 : 5);   // 用量页「刷新」/ 任务页「测试」
                        else if (x >= 299 && x < 349) g_ai_nav_cmd.store(3);                            // 「返回」
                    }
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

static void ai_task_show_page(int idx) {
    if (idx < 0 || idx > 2) return; // v41.72：2=Glance 大字页
    g_ai_page_idx = idx;
    if (g_ai_layer) {
        if (idx == 0) { lv_obj_remove_flag(g_ai_layer, LV_OBJ_FLAG_HIDDEN); lv_obj_move_to_index(g_ai_layer, -1); }
        else lv_obj_add_flag(g_ai_layer, LV_OBJ_FLAG_HIDDEN);
    }
    if (g_ai_task_layer) {
        if (idx == 1) {
            lv_obj_remove_flag(g_ai_task_layer, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_to_index(g_ai_task_layer, -1);
        } else {
            lv_obj_add_flag(g_ai_task_layer, LV_OBJ_FLAG_HIDDEN);
        }
        ai_task_ui_tick(now_ms());
    }
    if (g_ai_glance_layer) { // v41.72 Glance 页显隐
        if (idx == 2) {
            lv_obj_remove_flag(g_ai_glance_layer, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_to_index(g_ai_glance_layer, -1);
        } else {
            lv_obj_add_flag(g_ai_glance_layer, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static void open_ai_page(void) {
    nav_settings_set(false);
    close_info_panel();
    close_dash_page();
    close_music_now();
    close_radio_page(true);
    close_route_picker_page();
    nav_tf_close_gallery();
    if (g_weather_open) close_weather_page();
    if (g_portrait_on) leave_portrait();
    g_home_lch_mode = true;
    lv_obj_t* scr = lv_screen_active();
    apply_home_wallpaper(scr);
    build_ai_layer(scr);
    build_ai_task_layer(scr);
    build_ai_glance_layer(scr); // v41.72
    if (!g_ai_layer) return;
    if (lv_obj_get_parent(g_ai_layer) != scr) lv_obj_set_parent(g_ai_layer, scr);
    lv_obj_set_size(g_ai_layer, 480, 320);
    lv_obj_set_pos(g_ai_layer, 0, 0);
    g_ai_open = true;
    if (!s_ai_touch_task_on.load()) {
        s_ai_touch_task_on.store(true);
        if (xTaskCreate(ai_touch_gesture_task, "ai_touch", 3072, nullptr, 4, nullptr) != pdPASS) {
            s_ai_touch_task_on.store(false);
        }
    }
    lv_obj_remove_flag(g_ai_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_ai_layer, -1);
    lv_obj_invalidate(g_ai_layer);
    ai_task_show_page(g_ai_page_idx);
    ai_request_fetch(!s_ai.valid);
}

static void close_ai_page(void) {
    g_ai_open = false;
    if (g_ai_layer) lv_obj_add_flag(g_ai_layer, LV_OBJ_FLAG_HIDDEN);
    if (g_ai_task_layer) lv_obj_add_flag(g_ai_task_layer, LV_OBJ_FLAG_HIDDEN);
    if (g_ai_glance_layer) lv_obj_add_flag(g_ai_glance_layer, LV_OBJ_FLAG_HIDDEN);
}

static void ai_task_ui_tick(uint32_t now) {
    if (!g_ai_task_layer) return;
    int st = s_ai_task_state;
    int pct = s_ai_task_pct;
    if (st < 0) st = 0;
    if (st > 3) st = 3;
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    bool test_alert = (now < g_ai_test_until_ms);
    bool flash = (st == 1 || test_alert) && ((now / 550u) % 2u == 0u);
    uint32_t bg = (st == 1 || test_alert) ? (flash ? 0xFF9F1Cu : 0x3A2408u)
               : (st == 3 ? 0x16803Cu : (st == 2 ? 0x122B44u : 0x1B2433u));
    uint32_t bd = (st == 1 || test_alert) ? 0xFFB300u : (st == 3 ? 0x22C55Eu : (st == 2 ? MC_ICE : MC_AMBER));
    if (g_ai_task_banner) {
        lv_obj_set_style_bg_color(g_ai_task_banner, lv_color_hex(bg), 0);
        lv_obj_set_style_border_color(g_ai_task_banner, lv_color_hex(bd), 0);
        lv_obj_set_style_border_width(g_ai_task_banner, (st == 1 || test_alert || st == 3) ? 2 : 1, 0);
    }
    char bbuf[112];
    if (st == 1 || test_alert) snprintf(bbuf, sizeof(bbuf), "有任务需要我来确认");
    else if (st == 3) snprintf(bbuf, sizeof(bbuf), "任务已完成");
    else if (st == 2) snprintf(bbuf, sizeof(bbuf), "监测中：%s", s_ai_task_name);
    else snprintf(bbuf, sizeof(bbuf), "暂无待确认任务");
    set_label_if_changed(g_ai_task_banner_lbl, bbuf);
    if (g_ai_task_title) {
        const char* tt = (st == 1 || test_alert) ? "AI 任务监控 · 待确认"
                       : (st == 3 ? "AI 任务监控 · 已完成"
                       : (st == 2 ? "AI 任务监控 · 监测中" : "AI 任务监控"));
        set_label_if_changed(g_ai_task_title, tt);
    }
    set_label_if_changed(g_ai_task_name, s_ai_task_name);
    if (g_ai_task_hint) {
        if ((st == 1) && (s_ai_opts[0] || s_ai_task_detail[0])) {
            char hb[460];
            if (s_ai_opts[0]) {
                char obuf[400];
                snprintf(obuf, sizeof(obuf), "%.390s", s_ai_opts);
                for (char* p = obuf; *p; ++p) { if (*p == '|') *p = ' '; }
                snprintf(hb, sizeof(hb), "可选: %s", obuf);
            } else {
                snprintf(hb, sizeof(hb), "详情: %.60s", s_ai_task_detail);
            }
            set_label_if_changed(g_ai_task_hint, hb);
        } else {
            set_label_if_changed(g_ai_task_hint, "左右滑动或点「用量」切换页面 · 待确认橙闪 / 完成绿");
        }
    }
    set_label_if_changed(g_ai_task_model, s_ai_task_model);
    char pb[16];
    snprintf(pb, sizeof(pb), "%d%%", pct);
    set_label_if_changed(g_ai_task_pct, pb);
    if (g_ai_task_bar) {
        int w = pct * 432 / 100;
        lv_obj_set_width(g_ai_task_bar, w > 0 ? w : 1);
        lv_obj_set_style_bg_color(g_ai_task_bar,
            lv_color_hex(st == 1 || test_alert ? 0xFFB300u : (st == 3 ? 0x22C55Eu : MC_ICE)), 0);
        lv_obj_set_style_bg_opa(g_ai_task_bar, w > 0 ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
    }
    // v41.72 Glance 大字页跟随状态（仅 Glance 页可见时刷，省电）
    if (g_ai_glance_word && g_ai_glance_layer && !lv_obj_has_flag(g_ai_glance_layer, LV_OBJ_FLAG_HIDDEN)) {
        const char* gw; uint32_t gwc;
        if (st == 1 || test_alert) { gw = "your turn."; gwc = 0xFFB300u; }
        else if (st == 3) { gw = "all set."; gwc = 0x3B82F6u; }
        else if (st == 2) { gw = "on it."; gwc = 0x22C55Eu; }
        else { gw = "idle."; gwc = 0x64748Bu; }
        set_label_if_changed(g_ai_glance_word, gw);
        lv_obj_set_style_text_color(g_ai_glance_word, lv_color_hex(gwc), 0);
        lv_obj_set_style_text_opa(g_ai_glance_word,
            (st == 1 || test_alert) ? (flash ? LV_OPA_COVER : (lv_opa_t)LV_OPA_30) : LV_OPA_COVER, 0);
        char sb[128];
        if (st == 2) snprintf(sb, sizeof(sb), "%s · %d%% · %s", s_ai_task_name, pct, s_ai_task_model);
        else if (st == 1) snprintf(sb, sizeof(sb), "%s 等你确认", s_ai_task_name);
        else if (st == 3) snprintf(sb, sizeof(sb), "完成 · %s", s_ai_task_name);
        else snprintf(sb, sizeof(sb), "AI 待机 · 无进行中任务");
        set_label_if_changed(g_ai_glance_sub, sb);
        if (g_ai_glance_hint) {
            if ((st == 1) && s_ai_opts[0]) {
                char obuf[400]; char hb[460];
                snprintf(obuf, sizeof(obuf), "%.390s", s_ai_opts);
                for (char* p = obuf; *p; ++p) { if (*p == '|') *p = ' '; }
                snprintf(hb, sizeof(hb), "选项: %s · 手机 APP 同步可点", obuf);
                set_label_if_changed(g_ai_glance_hint, hb);
            } else {
                set_label_if_changed(g_ai_glance_hint, "任务页左滑进 Glance · 右滑回任务页");
            }
        }
    }
}

static void ai_task_apply_http(int state, int pct, const char* name, const char* model, bool popup) {
    if (state < 0) state = 0;
    if (state > 3) state = 3;
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    if (state == 3 && pct < 100) pct = 100;
    int prev_state = s_ai_task_state;
    bool changed = (s_ai_task_state != state) || (s_ai_task_pct != pct) ||
                   (name && name[0] && strncmp(name, s_ai_task_name, 60) != 0);
    if (popup && (state == 1 || state == 3)) changed = true;
    if (changed) s_ai_task_seq.fetch_add(1);
    s_ai_task_state = state;
    s_ai_task_pct = pct;
    if (name && name[0]) { snprintf(s_ai_task_name, sizeof(s_ai_task_name), "%.60s", name); utf8_trim_partial(s_ai_task_name); }
    if (model && model[0]) { snprintf(s_ai_task_model, sizeof(s_ai_task_model), "%.44s", model); utf8_trim_partial(s_ai_task_model); }
    if (changed || state == 1 || state == 2) s_ai_task_stamp_ms = now_ms();
    // 用户已确认回到进行中(2)/空闲(0)：立刻清掉待确认弹窗挂起，绝不再偷袭弹确认页
    if (state == 2 || state == 0) s_ai_task_popup_pending = false;
    // AI 待确认(1)/完成(3) 均为最高优先事件，首次推送即立刻唤醒 AI 任务页，不因前台页或设备状态被吞掉
    if (popup && (state == 1 || state == 3) && prev_state != state) {
        g_ai_page_idx = 1;
        s_ai_task_popup_pending = true;
    }
    // v41.65 省电事件通道：进入待确认(1)/完成(3) 即 BLE 主动通知手机，手机收到才拉 /aistate（不再 2 秒常驻轮询）
    if ((state == 1 || state == 3) && (popup || prev_state != state)) {
        nav_ble_send_ai_alert((uint8_t)state, (uint32_t)s_ai_task_seq.load(), (uint8_t)pct);
    }
    // v41.71 状态/选项变更 → 镜像到手机（MQTT 上行，远程可见）
    if (changed) nav_mirror_ai_state();
    // LVGL 只在 UI 线程 ai_ui_tick 中刷新，禁止跨线程直接改控件
}

// v41.71 AI 任务状态+选项 JSON 组装 → MQTT 上行（远程 APP 查看；与 /aistate 字段一致，外加 t:"aistate"）
void nav_mirror_ai_state(void) {
    char* en = (char*)malloc(200);
    char* em = (char*)malloc(140);
    char* ed = (char*)malloc(1800);
    char* eo = (char*)malloc(2400);
    char* es = (char*)malloc(80);
    char* jb = (char*)malloc(6400); // 与 /aistate 同量级，防长选项/长详情截断
    if (!en || !em || !ed || !eo || !es || !jb) goto done;
    json_escape_str(s_ai_task_name, en, 200);
    json_escape_str(s_ai_task_model, em, 140);
    json_escape_str(s_ai_task_detail, ed, 1800);
    json_escape_str(s_ai_opts, eo, 2400);
    json_escape_str(s_ai_optsig, es, 80);
    snprintf(jb, 6400,
        "{\"t\":\"aistate\",\"seq\":%lu,\"state\":%d,\"pct\":%d,\"name\":\"%s\",\"model\":\"%s\",\"detail\":\"%s\""
        ",\"opts\":\"%s\",\"optsig\":\"%s\",\"pick\":\"\",\"pick_seq\":%lu}",
        (unsigned long)s_ai_task_seq.load(), (int)s_ai_task_state, (int)s_ai_task_pct, en, em, ed,
        eo, es, (unsigned long)s_ai_pick_seq.load());
    nav_mirror_publish_raw(jb);
done:
    free(en); free(em); free(ed); free(eo); free(es); free(jb);
}

// v41.71 MQTT 下行：手机远程点选确认（与 HTTP /aitask?pick= 完全同语义，供 nav_ble.cc MQTT 订阅回调调用）
extern "C" void nav_panel_ai_pick_apply(int idx, const char* sig) {
    if (idx < 0) return;
    char ik[12];
    snprintf(ik, sizeof(ik), "%d", idx);
    snprintf(s_ai_pick, sizeof(s_ai_pick), "%.40s#%.10s", sig ? sig : "", ik);
    utf8_trim_partial(s_ai_pick);
    s_ai_pick_pmsg[0] = '\0';
    s_ai_pick_seq.fetch_add(1);
    nav_mirror_ai_state();
    ESP_LOGI(TAG, "ai pick applied via mirror: idx=%d", idx);
}

// v41.71 MQTT 下行：电脑端（任意网络）远程推 AI 任务事件（与 HTTP POST /aitask 同语义）
extern "C" void nav_panel_ai_state_apply(int state, int pct, const char* name, const char* model,
                                         const char* detail, const char* opts, const char* sig, const char* pmsg) {
    // 低频路径：全部堆分配，避免 ~2.3KB 栈帧（-Werror=frame-larger-than）
    char* nmb = (char*)malloc(64); char* mdb = (char*)malloc(48); char* dtb = (char*)malloc(1000);
    char* opb = (char*)malloc(900); char* sgb = (char*)malloc(48); char* pmb = (char*)malloc(244);
    if (!nmb || !mdb || !dtb || !opb || !sgb || !pmb) {
        free(nmb); free(mdb); free(dtb); free(opb); free(sgb); free(pmb);
        return;
    }
    nmb[0] = mdb[0] = dtb[0] = opb[0] = sgb[0] = pmb[0] = '\0';
    if (name) snprintf(nmb, 64, "%.60s", name);
    if (model) snprintf(mdb, 48, "%.44s", model);
    if (detail) snprintf(dtb, 1000, "%.990s", detail);
    if (opts) snprintf(opb, 900, "%.890s", opts);
    if (sig) snprintf(sgb, 48, "%.45s", sig);
    if (pmsg) snprintf(pmb, 244, "%.240s", pmsg);
    utf8_trim_partial(nmb); utf8_trim_partial(mdb); utf8_trim_partial(dtb);
    utf8_trim_partial(opb); utf8_trim_partial(sgb); utf8_trim_partial(pmb);
    bool popup = true; // 远程事件默认弹窗（AI 待确认/完成是第一优先级）
    ai_task_apply_http(state, pct, nmb, mdb, popup);
    if (dtb[0]) snprintf(s_ai_task_detail, sizeof(s_ai_task_detail), "%s", dtb);
    else if (state != 1 && state != 3) s_ai_task_detail[0] = '\0';
    if (opb[0]) snprintf(s_ai_opts, sizeof(s_ai_opts), "%s", opb);
    else if (state != 1) s_ai_opts[0] = '\0';
    if (sgb[0]) snprintf(s_ai_optsig, sizeof(s_ai_optsig), "%s", sgb);
    else if (state != 1) s_ai_optsig[0] = '\0';
    if (state != 1) s_ai_pick_pmsg[0] = '\0';
    if (pmb[0]) { snprintf(s_ai_pick_pmsg, sizeof(s_ai_pick_pmsg), "%.240s", pmb); utf8_trim_partial(s_ai_pick_pmsg); }
    nav_mirror_ai_state();
    ESP_LOGI(TAG, "ai state applied via mirror: state=%d", state);
    free(nmb); free(mdb); free(dtb); free(opb); free(sgb); free(pmb);
}

// v41.65 手机 BLE 重新订阅/重连后补发当前未处理事件，避免断线期间漏掉待确认/完成
extern "C" void nav_panel_ble_ai_query(void) {
    int st = s_ai_task_state;
    if (st == 1 || st == 3) {
        nav_ble_send_ai_alert((uint8_t)st, (uint32_t)s_ai_task_seq.load(), (uint8_t)s_ai_task_pct);
    }
}

static void ai_ui_tick(void) {
    // 第一优先：AI 待确认 / 完成事件无条件立刻唤醒 AI 任务页（关闭天气/音乐/收音机/设置等前台页并置顶），绝不吞掉
    if (s_ai_task_popup_pending) {
        s_ai_task_popup_pending = false;
        s_home_latch_ms = 0; // AI 检测为第一优先级，可随时从桌面/免打扰中唤醒
        g_ai_page_idx = 1;
        if (g_ai_open && g_ai_layer) {
            if (lv_obj_get_parent(g_ai_layer) != lv_screen_active()) lv_obj_set_parent(g_ai_layer, lv_screen_active());
            lv_obj_remove_flag(g_ai_layer, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_to_index(g_ai_layer, -1);
            ai_task_show_page(1);
        } else {
            open_ai_page();
        }
    }
    if (!g_ai_open || !g_ai_layer) return;
    if (g_portrait_on || g_set_open || g_music_open || g_weather_open) {
        close_ai_page();
        return;
    }
    uint32_t now = now_ms();
    // 按钮颜色保持全局统一，不在运行时改边框/底色（避免按钮色彩体系混乱）
    if (g_ai_page_idx == 2) { // v41.72 Glance 页周期刷新（闪烁/状态跟随）
        ai_task_ui_tick(now);
        static uint32_t s_last_gl_top_ms = 0;
        if (now - s_last_gl_top_ms > 200u) {
            s_last_gl_top_ms = now;
            if (g_ai_glance_layer && lv_obj_get_parent(g_ai_glance_layer) == lv_screen_active())
                lv_obj_move_to_index(g_ai_glance_layer, -1);
        }
        return;
    }
    if (g_ai_page_idx == 1) {
        ai_task_ui_tick(now);
        static uint32_t s_last_task_top_ms = 0;
        if (now - s_last_task_top_ms > 200u) {
            s_last_task_top_ms = now;
            if (g_ai_task_layer && lv_obj_get_parent(g_ai_task_layer) == lv_screen_active())
                lv_obj_move_to_index(g_ai_task_layer, -1);
        }
        return;
    }
    static uint32_t s_last_top_ms = 0, s_last_lbl_ms = 0;
    static int s_last_blink_key = -1;

    // 告警红闪（550ms 非阻塞闪烁，告警消失立即恢复曜石黑卡片）
    bool test_alert = (now < g_ai_test_until_ms);
    int bkey = 0;
    for (int i = 0; i < 3; i++) {
        bool al = test_alert || s_ai.cards[i].alert || s_ai.alert_all;
        if (al && ((now / 550u) % 2u == 0u)) bkey |= (1 << i);
    }
    if (bkey != s_last_blink_key) {
        s_last_blink_key = bkey;
        for (int i = 0; i < 3; i++) {
            if (!g_ai_card[i]) continue;
            if ((bkey >> i) & 1) {
                lv_obj_set_style_bg_color(g_ai_card[i], lv_color_hex(0x5B1622u), 0);
                lv_obj_set_style_border_color(g_ai_card[i], lv_color_hex(0xEF4444u), 0);
                lv_obj_set_style_border_width(g_ai_card[i], 2, 0);
                lv_obj_set_style_border_opa(g_ai_card[i], LV_OPA_COVER, 0);
            } else {
                lv_obj_set_style_bg_color(g_ai_card[i], lv_color_hex(0x0F1520u), 0);
                lv_obj_set_style_border_color(g_ai_card[i], lv_color_hex(kAiAcc[i]), 0);
                lv_obj_set_style_border_width(g_ai_card[i], 1, 0);
                lv_obj_set_style_border_opa(g_ai_card[i], LV_OPA_80, 0);
            }
        }
    }
    if (g_ai_dot) {
        uint32_t dc = (test_alert || s_ai.alert_all) ? 0xEF4444u : (s_ai.valid ? MC_GREEN : MC_AMBER);
        lv_obj_set_style_bg_color(g_ai_dot, lv_color_hex(dc), 0);
    }

    if (now - s_last_top_ms > 450u) {
        s_last_top_ms = now;
        if (lv_obj_get_parent(g_ai_layer) == lv_screen_active()) {
            lv_obj_move_to_index(g_ai_layer, -1);
        }
    }
    if (now - s_last_lbl_ms < 420u) return;
    s_last_lbl_ms = now;

    static AiMonData snap;
    bool got_snap = false;
    ensure_ai_mutex();
    if (g_ai_mux && xSemaphoreTake(g_ai_mux, 0) == pdTRUE) {
        memcpy(&snap, &s_ai, sizeof(snap));
        got_snap = true;
        xSemaphoreGive(g_ai_mux);
    }
    if (!got_snap) return;

    for (int i = 0; i < 3; i++) {
        const AiCardData& c = snap.cards[i];
        if (c.name[0]) {
            set_label_if_changed(g_ai_name[i], c.name);
            set_label_if_changed(g_ai_sub[i], c.sub);
            set_label_if_changed(g_ai_l1[i], c.l1);
            set_label_if_changed(g_ai_v1[i], c.v1);
            set_label_if_changed(g_ai_l2[i], c.l2);
            set_label_if_changed(g_ai_v2[i], c.v2);
            int w1 = c.p1 < 0 ? 0 : (c.p1 > 100 ? 100 : c.p1) * 128 / 100;
            int w2 = c.p2 < 0 ? 0 : (c.p2 > 100 ? 100 : c.p2) * 128 / 100;
            if (g_ai_b1[i]) {
                lv_obj_set_width(g_ai_b1[i], w1 > 0 ? w1 : 1);
                lv_obj_set_style_bg_opa(g_ai_b1[i], w1 > 0 ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
            }
            if (g_ai_b2[i]) {
                lv_obj_set_width(g_ai_b2[i], w2 > 0 ? w2 : 1);
                lv_obj_set_style_bg_opa(g_ai_b2[i], w2 > 0 ? LV_OPA_COVER : LV_OPA_TRANSP, 0);
            }
        }
    }
    if (snap.valid) {
        char b[32];
        snprintf(b, sizeof(b), "%.10s%.4s", snap.t_num, snap.t_unit); set_label_if_changed(g_ai_tnum[0], b);
        snprintf(b, sizeof(b), "%.10s%.4s", snap.d7_num, snap.d7_unit); set_label_if_changed(g_ai_tnum[1], b);
        snprintf(b, sizeof(b), "%.10s%.4s", snap.d30_num, snap.d30_unit); set_label_if_changed(g_ai_tnum[2], b);
        for (int j = 0; j < 5; j++) {
            set_label_if_changed(g_ai_mname[j], j < snap.model_n ? snap.models[j].name : "");
            set_label_if_changed(g_ai_mtok[j], j < snap.model_n ? snap.models[j].tok : "");
        }
        if (g_ai_hm_obj) lv_obj_invalidate(g_ai_hm_obj);
    }
    if (s_ai_fetching) set_label_if_changed(g_ai_upd_lbl, "刷新中…");
    else set_label_if_changed(g_ai_upd_lbl, snap.status[0] ? snap.status : "加载中…");
}

// ---------------------------------------------------------------------------
// 本机 Wi-Fi 网络收音机（UI 按用户指定 MicroMkr 海报布局：日期+WiFi / 冰青大时钟 / 台名 / 副行 / 五个蓝圆角键）
// Menu 打开台单与播客列表（非收藏，仅可播列表；退出收音机页自动停音，语音交互立即让出声卡）
// ---------------------------------------------------------------------------
static lv_obj_t* g_rad_main_box = nullptr;
static lv_obj_t* g_rad_menu_box = nullptr;
static lv_obj_t* g_rad_back_btn = nullptr;
static lv_obj_t* g_rad_date_lbl = nullptr;
static lv_obj_t* g_rad_clk_lbl = nullptr;
static lv_obj_t* g_rad_name_lbl = nullptr;
static lv_obj_t* g_rad_sub_lbl = nullptr;
static lv_obj_t* g_rad_hint_lbl = nullptr;
static lv_obj_t* g_rad_state_lbl = nullptr;
static lv_obj_t* g_rad_dot = nullptr;
static lv_obj_t* g_rad_prog_bg = nullptr;
static lv_obj_t* g_rad_prog_fill = nullptr;
static lv_obj_t* g_rad_btn[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* g_rad_mback_btn = nullptr;
static lv_obj_t* g_rad_mclose_btn = nullptr;
static lv_obj_t* g_rad_cat_btn[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* g_rad_cat_lbl[5] = {nullptr, nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* g_rad_st_card[6] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* g_rad_st_name[6] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* g_rad_st_sub[6] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* g_rad_prev_btn = nullptr;
static lv_obj_t* g_rad_next_btn = nullptr;
static lv_obj_t* g_rad_pg_lbl = nullptr;
static lv_obj_t* g_rad_cnt_lbl = nullptr;
static int g_rad_cat_idxs[64];
static int g_rad_cat_cnt = 0;
static uint32_t g_rad_vol_show_until = 0;
static int g_rad_last_cat_key = -1;

static const char* RAD_CAT_NAMES[5] = {"全部", "国内", "国际", "音乐", "播客"};
static const uint32_t RAD_BLUE = 0x1684E8u;

static void radio_rebuild_cat(void) {
    int n = nav_radio_station_count();
    g_rad_cat_cnt = 0;
    if (g_rad_cat == 0) {
        for (int i = 0; i < n && g_rad_cat_cnt < 64; i++) g_rad_cat_idxs[g_rad_cat_cnt++] = i;
    } else if (g_rad_cat == 4) {
        for (int i = NAV_RADIO_BUILTIN_COUNT; i < n && g_rad_cat_cnt < 64; i++) g_rad_cat_idxs[g_rad_cat_cnt++] = i;
    } else {
        for (int i = 0; i < n && g_rad_cat_cnt < 64; i++) {
            const NavRadioStation* st = nav_radio_station(i);
            if (!st) continue;
            bool ok = false;
            if (g_rad_cat == 1) ok = (strcmp(st->tag, "国内") == 0);
            else if (g_rad_cat == 2) ok = (strcmp(st->tag, "国际") == 0);
            else if (g_rad_cat == 3) ok = (strcmp(st->tag, "音乐") == 0);
            if (ok) g_rad_cat_idxs[g_rad_cat_cnt++] = i;
        }
    }
    int pages = (g_rad_cat_cnt + 5) / 6;
    if (pages < 1) pages = 1;
    if (g_rad_page < 0) g_rad_page = pages - 1;
    if (g_rad_page >= pages) g_rad_page = 0;
}

static void radio_refresh_menu_cards(void) {
    radio_rebuild_cat();
    for (int c = 0; c < 5; c++) {
        bool sel = (c == g_rad_cat);
        uint32_t bg = sel ? RAD_BLUE : 0x141E2Cu;
        uint32_t bd = sel ? 0x4CC3FFu : 0x26344Au;
        if (g_rad_cat_btn[c]) moto_style_obj(g_rad_cat_btn[c], bg, bd, 1, 15);
        if (g_rad_cat_lbl[c]) lv_obj_set_style_text_color(g_rad_cat_lbl[c], lv_color_hex(0xFFFFFFu), 0);
        (void)bd;
    }
    int cur_idx = nav_radio_cur_index();
    int pages = (g_rad_cat_cnt + 5) / 6;
    if (pages < 1) pages = 1;
    char pb[24];
    snprintf(pb, sizeof(pb), "%d/%d", g_rad_page + 1, pages);
    if (g_rad_pg_lbl) set_label_if_changed(g_rad_pg_lbl, pb);
    char cb[64];
    if (g_rad_cat == 4 && g_rad_cat_cnt == 0) strncpy(cb, "暂无播客：在手机APP推送", sizeof(cb) - 1);
    else snprintf(cb, sizeof(cb), "共%d项 · 点卡片播放", g_rad_cat_cnt);
    cb[sizeof(cb) - 1] = '\0';
    if (g_rad_cnt_lbl) set_label_if_changed(g_rad_cnt_lbl, cb);

    for (int s = 0; s < 6; s++) {
        int pos = g_rad_page * 6 + s;
        bool has = (pos < g_rad_cat_cnt);
        if (!g_rad_st_card[s]) continue;
        if (!has) {
            lv_obj_add_flag(g_rad_st_card[s], LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        lv_obj_remove_flag(g_rad_st_card[s], LV_OBJ_FLAG_HIDDEN);
        int idx = g_rad_cat_idxs[pos];
        const NavRadioStation* st = nav_radio_station(idx);
        if (!st) continue;
        bool cur = (idx == cur_idx);
        uint32_t bg = cur ? 0x102A3Cu : MC_CARD;
        uint32_t bd = cur ? MC_ICE : 0x26344Au;
        moto_style_obj(g_rad_st_card[s], bg, bd, cur ? 2 : 1, 12);
        set_label_if_changed(g_rad_st_name[s], st->name);
        lv_obj_set_style_text_color(g_rad_st_name[s], lv_color_hex(cur ? MC_ICE : 0xFFFFFFu), 0);
        char sub[64];
        if (idx >= NAV_RADIO_BUILTIN_COUNT) {
            int dm = st->dur_s / 60;
            if (dm > 0) snprintf(sub, sizeof(sub), "播客 · 约%d分钟", dm);
            else strncpy(sub, "播客 · MP3", sizeof(sub) - 1);
        } else {
            snprintf(sub, sizeof(sub), "%.10s · 直播", st->tag[0] ? st->tag : "电台");
        }
        sub[sizeof(sub) - 1] = '\0';
        set_label_if_changed(g_rad_st_sub[s], sub);
    }
    g_rad_last_cat_key = g_rad_cat * 10000 + g_rad_page * 100 + g_rad_cat_cnt + (g_rad_cat_cnt ? g_rad_cat_idxs[0] : 0);
}

static void build_radio_layer(lv_obj_t* scr) {
    if (g_rad_layer || !scr) return;
    g_rad_layer = make_rect_simple(scr, 0, 0, 480, 320, 0x0B1018u, 0);
    moto_style_obj(g_rad_layer, 0x0B1018u, 0x0B1018u, 0, 0);
    lv_obj_add_event_cb(g_rad_layer, on_glow_bg_draw, LV_EVENT_DRAW_MAIN, nullptr);
    lv_obj_remove_flag(g_rad_layer, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));

    // ===== 主时钟播放页（MicroMkr 海报布局） =====
    g_rad_main_box = make_rect_simple(g_rad_layer, 0, 0, 480, 320, 0x0B1018u, 0);
    lv_obj_set_style_bg_opa(g_rad_main_box, LV_OPA_TRANSP, 0);
    lv_obj_remove_flag(g_rad_main_box, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));

    g_rad_back_btn = make_rect_simple(g_rad_main_box, 12, 18, 40, 30, 0x162230u, 15);
    moto_style_obj(g_rad_back_btn, 0x162230u, 0x28364Au, 1, 15);
    moto_make_cjk(g_rad_back_btn, 0, 0, 40, 30, "<", 0xE8F0FFu, 0x162230u, true, true, nullptr, nullptr);

    // 顶部只留中文日期（22 号平滑数字，接近时钟视觉量级）与右上蓝牙信号灯圆点，不放任何英文状态字母
    g_rad_date_lbl = moto_make_cjk(g_rad_main_box, 64, 18, 316, 34, "--.--", 0xE8F0FFu, 0x0B1018u, false, true, nullptr, nullptr);
    set_label_font(g_rad_date_lbl, &nav_smooth_22, 34);
    lv_label_set_long_mode(g_rad_date_lbl, LV_LABEL_LONG_CLIP);

    g_rad_dot = make_rect_simple(g_rad_main_box, 368, 25, 14, 14, MC_QUIET, LV_RADIUS_CIRCLE);
    moto_style_obj(g_rad_dot, MC_QUIET, MC_QUIET, 0, LV_RADIUS_CIRCLE);
    g_rad_state_lbl = moto_make_cjk(g_rad_main_box, 290, 10, 74, 30, "", MC_SOFT, 0x0B1018u, false, true, nullptr, nullptr);
    set_label_font(g_rad_state_lbl, &nav_smooth_16, 30);
    lv_obj_add_flag(g_rad_state_lbl, LV_OBJ_FLAG_HIDDEN);
    make_vec_icon(g_rad_main_box, 444, 157, 22, 22, 1, MC_ICE);

    g_rad_clk_lbl = moto_make_cjk(g_rad_main_box, 20, 48, 440, 96, "--:--", MC_ICE, 0x0B1018u, true, true, nullptr, nullptr);
    set_label_font(g_rad_clk_lbl, &nav_smooth_54, 96);
    lv_obj_set_style_pad_top(g_rad_clk_lbl, 21, 0); // 同首页时钟：补偿字顶 t0=-1，杜绝裁剪框削掉圆顶第一行
    lv_label_set_long_mode(g_rad_clk_lbl, LV_LABEL_LONG_CLIP);

    g_rad_prog_bg = make_rect_simple(g_rad_main_box, 90, 138, 300, 4, 0x1E2C3Eu, 2);
    g_rad_prog_fill = make_rect_simple(g_rad_prog_bg, 0, 0, 1, 4, MC_ICE, 2);
    lv_obj_add_flag(g_rad_prog_bg, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t* name_card = make_rect_simple(g_rad_main_box, 50, 148, 380, 40, 0x121D2Bu, 20);
    moto_style_obj(name_card, 0x121D2Bu, 0x283A50u, 1, 20);
    g_rad_name_lbl = moto_make_cjk(name_card, 8, 2, 364, 36, "北京交通 FM103.9", 0xFFFFFFu, 0x121D2Bu, true, true, nullptr, nullptr);
    set_label_font(g_rad_name_lbl, &nav_smooth_16, 36);
    lv_label_set_long_mode(g_rad_name_lbl, LV_LABEL_LONG_DOT);

    g_rad_sub_lbl = moto_make_cjk(g_rad_main_box, 20, 194, 440, 28, "点播放收听网络电台", MC_SOFT, 0x0B1018u, true, false, nullptr, nullptr);
    set_label_font(g_rad_sub_lbl, &nav_smooth_16, 28);
    lv_label_set_long_mode(g_rad_sub_lbl, LV_LABEL_LONG_DOT);

    g_rad_hint_lbl = moto_make_cjk(g_rad_main_box, 20, 226, 440, 24, "蓝牙连接状态", MC_QUIET, 0x0B1018u, true, false, nullptr, nullptr);
    set_label_font(g_rad_hint_lbl, &nav_smooth_16, 24);

    const char* btn_txt[5] = {"上一台", "-", "菜单", "+", "下一台"};
    for (int i = 0; i < 5; i++) {
        int x = 12 + i * 93;
        lv_obj_t* slab = make_rect_simple(g_rad_main_box, x, 262, 84, 50, 0x0B2C4Eu, 16);
        moto_style_obj(slab, 0x0B2C4Eu, 0x0B2C4Eu, 0, 16);
        lv_obj_remove_flag(slab, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
        g_rad_btn[i] = make_rect_simple(g_rad_main_box, x, 257, 84, 50, RAD_BLUE, 16);
        moto_style_obj(g_rad_btn[i], RAD_BLUE, 0x38BDF8u, 1, 16);
        lv_obj_remove_flag(g_rad_btn[i], (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
        lv_obj_t* l = moto_make_cjk(g_rad_btn[i], 0, 5, 84, 42, btn_txt[i], 0xFFFFFFu, RAD_BLUE, true, true, nullptr, nullptr);
        if (i == 1 || i == 3) set_label_font(l, &nav_smooth_22, 42);
        lv_obj_set_y(l, 5);  // 统一墨水中心落在 50px 高按钮的 y=25 中心（CJK 24.5~25.0、加减号 25.5）
    }

    // ===== Menu 台单/播客列表页 =====
    g_rad_menu_box = make_rect_simple(g_rad_layer, 0, 0, 480, 320, 0x0B1018u, 0);
    moto_style_obj(g_rad_menu_box, 0x0B1018u, 0x0B1018u, 0, 0);
    lv_obj_remove_flag(g_rad_menu_box, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));

    g_rad_mback_btn = make_rect_simple(g_rad_menu_box, 10, 10, 98, 32, UI_BTN_BG_HEX, UI_BTN_RAD);
    moto_style_obj(g_rad_mback_btn, UI_BTN_BG_HEX, UI_BTN_BD_HEX, 1, UI_BTN_RAD);
    moto_make_cjk(g_rad_mback_btn, 0, 0, 98, 30, "< 时钟", 0xE8F0FFu, 0x17242Fu, true, true, nullptr, nullptr);
    moto_make_cjk(g_rad_menu_box, 118, 10, 240, 30, "选择电台 · 播客", 0xFFFFFFu, 0x0B1018u, false, true, nullptr, nullptr);
    g_rad_mclose_btn = make_rect_simple(g_rad_menu_box, 270, 10, 98, 32, UI_BTN_BG_HEX, UI_BTN_RAD);
    moto_style_obj(g_rad_mclose_btn, UI_BTN_BG_HEX, UI_BTN_BD_HEX, 1, UI_BTN_RAD);
    moto_make_cjk(g_rad_mclose_btn, 0, 0, 90, 30, "退出停音", 0xFFB4C0u, 0x2A1A22u, true, true, nullptr, nullptr);

    for (int c = 0; c < 5; c++) {
        int x = 9 + c * 94;
        g_rad_cat_btn[c] = make_rect_simple(g_rad_menu_box, x, 48, 86, 32, UI_BTN_BG_HEX, UI_BTN_RAD);
        moto_style_obj(g_rad_cat_btn[c], UI_BTN_BG_HEX, UI_BTN_BD_HEX, 1, UI_BTN_RAD);
        g_rad_cat_lbl[c] = moto_make_cjk(g_rad_cat_btn[c], 0, 0, 86, 30, RAD_CAT_NAMES[c], 0xFFFFFFu, 0x141E2Cu, true, true, nullptr, nullptr);
        lv_obj_remove_flag(g_rad_cat_btn[c], (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
    }

    for (int s = 0; s < 6; s++) {
        int col = s % 3, row = s / 3;
        int x = 8 + col * 158, y = 88 + row * 94;
        g_rad_st_card[s] = make_rect_simple(g_rad_menu_box, x, y, 148, 84, MC_CARD, 12);
        moto_style_obj(g_rad_st_card[s], MC_CARD, 0x26344Au, 1, 12);
        lv_obj_remove_flag(g_rad_st_card[s], (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
        g_rad_st_name[s] = moto_make_cjk(g_rad_st_card[s], 10, 10, 128, 44, "", 0xFFFFFFu, MC_CARD, false, true, nullptr, nullptr);
        lv_label_set_long_mode(g_rad_st_name[s], LV_LABEL_LONG_DOT);
        lv_obj_set_style_text_align(g_rad_st_name[s], LV_TEXT_ALIGN_LEFT, 0);
        g_rad_st_sub[s] = moto_make_cjk(g_rad_st_card[s], 10, 54, 128, 24, "", MC_QUIET, MC_CARD, false, false, nullptr, nullptr);
        lv_label_set_long_mode(g_rad_st_sub[s], LV_LABEL_LONG_DOT);
        lv_obj_set_style_text_align(g_rad_st_sub[s], LV_TEXT_ALIGN_LEFT, 0);
    }

    g_rad_prev_btn = make_rect_simple(g_rad_menu_box, 14, 278, 86, 32, 0x17242Fu, 16);
    moto_style_obj(g_rad_prev_btn, 0x17242Fu, 0x2A3A4Eu, 1, 16);
    moto_make_cjk(g_rad_prev_btn, 0, 0, 86, 32, "上页", 0xFFFFFFu, 0x17242Fu, true, true, nullptr, nullptr);
    g_rad_pg_lbl = moto_make_cjk(g_rad_menu_box, 106, 278, 60, 32, "1/1", MC_ICE, 0x0B1018u, true, true, nullptr, nullptr);
    g_rad_cnt_lbl = moto_make_cjk(g_rad_menu_box, 168, 278, 200, 32, "点卡片播放", MC_QUIET, 0x0B1018u, true, false, nullptr, nullptr);
    g_rad_next_btn = make_rect_simple(g_rad_menu_box, 380, 278, 86, 32, 0x17242Fu, 16);
    moto_style_obj(g_rad_next_btn, 0x17242Fu, 0x2A3A4Eu, 1, 16);
    moto_make_cjk(g_rad_next_btn, 0, 0, 86, 32, "下页", 0xFFFFFFu, 0x17242Fu, true, true, nullptr, nullptr);

    lv_obj_add_flag(g_rad_menu_box, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(g_rad_layer, LV_OBJ_FLAG_HIDDEN);
}

static void open_radio_page(void) {
    nav_settings_set(false);
    close_info_panel();
    close_dash_page();
    close_music_now();
    nav_tf_close_gallery();
    if (g_weather_open) close_weather_page();
    if (g_ai_open) close_ai_page();
    close_route_picker_page();
    if (g_portrait_on) leave_portrait();
    g_home_lch_mode = true;
    lv_obj_t* scr = lv_screen_active();
    apply_home_wallpaper(scr);
    build_radio_layer(scr);
    if (!g_rad_layer) return;
    if (lv_obj_get_parent(g_rad_layer) != scr) lv_obj_set_parent(g_rad_layer, scr);
    lv_obj_set_size(g_rad_layer, 480, 320);
    lv_obj_set_pos(g_rad_layer, 0, 0);
    g_rad_open = true;
    lv_obj_remove_flag(g_rad_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_rad_layer, -1);
    g_rad_last_cat_key = -1;
    radio_refresh_menu_cards();
}

static void close_radio_page(bool stop_audio) {
    g_rad_open = false;
    g_rad_menu = false;
    if (stop_audio) nav_radio_set_want_play(false);
    if (g_rad_layer) lv_obj_add_flag(g_rad_layer, LV_OBJ_FLAG_HIDDEN);
}

static void radio_handle_tap(int x, int y) {
    if (!g_rad_layer) return;
    if (!g_rad_menu) {
        if (obj_hit(g_rad_back_btn, x, y, 8)) {
            close_radio_page(true);
            go_launcher_home();
            return;
        }
        for (int i = 0; i < 5; i++) {
            if (obj_hit(g_rad_btn[i], x, y, 6)) {
                if (i == 0) nav_radio_prev();
                else if (i == 1 || i == 3) {
                    int cur = g_vol_target_ui;
                    if (cur < 0) { AudioCodec* c = Board::GetInstance().GetAudioCodec(); cur = c ? c->output_volume() : 60; }
                    cur += (i == 3 ? 10 : -10);
                    if (cur < 0) cur = 0;
                    if (cur > 100) cur = 100;
                    settings_set_vol_pct(cur);
                    g_rad_vol_show_until = now_ms() + 2200;
                } else if (i == 2) {
                    g_rad_menu = true;
                    lv_obj_add_flag(g_rad_main_box, LV_OBJ_FLAG_HIDDEN);
                    lv_obj_remove_flag(g_rad_menu_box, LV_OBJ_FLAG_HIDDEN);
                    g_rad_last_cat_key = -1;
                    radio_refresh_menu_cards();
                } else if (i == 4) nav_radio_next();
                return;
            }
        }
        if (y >= 40 && y <= 248 && x >= 20 && x <= 460) {
            nav_radio_play_pause();
        }
    } else {
        if (obj_hit(g_rad_mback_btn, x, y, 8)) {
            g_rad_menu = false;
            lv_obj_add_flag(g_rad_menu_box, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(g_rad_main_box, LV_OBJ_FLAG_HIDDEN);
            return;
        }
        if (obj_hit(g_rad_mclose_btn, x, y, 8)) {
            close_radio_page(true);
            go_launcher_home();
            return;
        }
        for (int c = 0; c < 5; c++) {
            if (obj_hit(g_rad_cat_btn[c], x, y, 6)) {
                if (g_rad_cat != c) { g_rad_cat = c; g_rad_page = 0; g_rad_last_cat_key = -1; radio_refresh_menu_cards(); }
                return;
            }
        }
        if (obj_hit(g_rad_prev_btn, x, y, 8)) {
            int pages = (g_rad_cat_cnt + 5) / 6;
            if (pages < 1) pages = 1;
            g_rad_page = (g_rad_page + pages - 1) % pages;
            radio_refresh_menu_cards();
            return;
        }
        if (obj_hit(g_rad_next_btn, x, y, 8)) {
            int pages = (g_rad_cat_cnt + 5) / 6;
            if (pages < 1) pages = 1;
            g_rad_page = (g_rad_page + 1) % pages;
            radio_refresh_menu_cards();
            return;
        }
        for (int s = 0; s < 6; s++) {
            if (g_rad_st_card[s] && !lv_obj_has_flag(g_rad_st_card[s], LV_OBJ_FLAG_HIDDEN) && obj_hit(g_rad_st_card[s], x, y, 4)) {
                int pos = g_rad_page * 6 + s;
                if (pos < g_rad_cat_cnt) {
                    int idx = g_rad_cat_idxs[pos];
                    // 菜单里直接点卡片：立即播放并切回大时钟页看效果（也可按 Menu 再回来）
                    nav_radio_play_index(idx);
                    g_rad_menu = false;
                    lv_obj_add_flag(g_rad_menu_box, LV_OBJ_FLAG_HIDDEN);
                    lv_obj_remove_flag(g_rad_main_box, LV_OBJ_FLAG_HIDDEN);
                }
                return;
            }
        }
    }
}

static void radio_ui_tick(void) {
    int rv = g_req_rad_vol.exchange(-1);
    if (rv >= 0) settings_set_vol_pct(rv);
    int dv = g_req_rad_vol_delta.exchange(0);
    if (dv != 0) {
        int cur = g_vol_target_ui;
        if (cur < 0) { AudioCodec* rc = Board::GetInstance().GetAudioCodec(); cur = rc ? rc->output_volume() : 60; }
        cur += dv;
        if (cur < 0) cur = 0;
        if (cur > 100) cur = 100;
        settings_set_vol_pct(cur);
        g_rad_vol_show_until = now_ms() + 2200u;
    }
    // 语音/OTA 期间无论如何都不允许外放（即便收音机页在后台或被覆盖也守住铁律）
    if (Application::GetInstance().GetDeviceState() != kDeviceStateIdle && nav_radio_wants_play()) {
        nav_radio_stop_for_voice();
    }
    if (g_req_rad_open.exchange(false)) {
        s_rad_home_latch = false; // 显式点击收音机：解除回桌面锁存并唤醒副屏收音机页
        open_radio_page();
    }
    int want_view = g_req_rad_view.exchange(-1);
    if (want_view == 0) {
        if (g_rad_open && g_rad_menu) {
            g_rad_menu = false;
            lv_obj_add_flag(g_rad_menu_box, LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(g_rad_main_box, LV_OBJ_FLAG_HIDDEN);
        }
    } else if (want_view >= 1 && want_view <= 5) {
        s_rad_home_latch = false;
        if (!g_rad_open) open_radio_page();
        g_rad_cat = want_view - 1;
        g_rad_page = 0;
        g_rad_menu = true;
        if (g_rad_main_box) lv_obj_add_flag(g_rad_main_box, LV_OBJ_FLAG_HIDDEN);
        if (g_rad_menu_box) lv_obj_remove_flag(g_rad_menu_box, LV_OBJ_FLAG_HIDDEN);
        g_rad_last_cat_key = -1;
        if (g_rad_menu_box) radio_refresh_menu_cards();
    }

    if (s_rad_home_latch && g_rad_open) { close_radio_page(false); return; }
    if (!g_rad_open || !g_rad_layer) return;
    if (g_portrait_on || g_set_open || g_music_open) { close_radio_page(true); return; }
    uint32_t now = now_ms();
    static uint32_t s_rad_lbl_ms = 0;
    if (g_rad_layer && lv_obj_get_parent(g_rad_layer) == lv_screen_active()) {
        lv_obj_move_to_index(g_rad_layer, -1);
    }
    if (now - s_rad_lbl_ms < 400u) return;
    s_rad_lbl_ms = now;

    time_t t = time(nullptr);
    struct tm ti;
    if (localtime_r(&t, &ti) && ti.tm_year + 1900 >= 2024) {
        char db[40], cb[16];
        int w = ti.tm_wday % 7;
        snprintf(db, sizeof(db), "%02d.%02d 周%d", ti.tm_mon + 1, ti.tm_mday, w == 0 ? 7 : w);
        snprintf(cb, sizeof(cb), "%02d:%02d", ti.tm_hour, ti.tm_min);
        set_label_if_changed(g_rad_date_lbl, db);
        set_label_if_changed(g_rad_clk_lbl, cb);
    } else {
        set_label_if_changed(g_rad_date_lbl, "--.--");
        set_label_if_changed(g_rad_clk_lbl, "--:--");
    }

    bool playing = nav_radio_is_playing();
    bool want = nav_radio_wants_play();
    // 顶部圆点作为蓝牙信号灯（绿=蓝牙已连，琥珀=未连），下方文字同步显示中文蓝牙连接状态
    int rad_bc = 0;
    nav_ble_get_info(&rad_bc, nullptr, nullptr, nullptr, nullptr);
    if (g_rad_dot) lv_obj_set_style_bg_color(g_rad_dot, lv_color_hex(rad_bc ? MC_GREEN : MC_AMBER), 0);
    static int s_last_rad_bc = -1;
    if (rad_bc != s_last_rad_bc) {
        s_last_rad_bc = rad_bc;
        set_label_if_changed(g_rad_hint_lbl, rad_bc ? "蓝牙已连接" : "蓝牙未连接");
        if (g_rad_hint_lbl) lv_obj_set_style_text_color(g_rad_hint_lbl, lv_color_hex(rad_bc ? MC_GREEN : MC_QUIET), 0);
    }

    const char* nm = nav_radio_cur_name();
    set_label_if_changed(g_rad_name_lbl, (nm && nm[0]) ? nm : "未选择电台");

    uint32_t pms = nav_radio_pos_ms(), dms = nav_radio_dur_ms();
    bool is_pod = nav_radio_is_pod();
    char sub[96];
    if (g_rad_vol_show_until > now) {
        int v = g_vol_target_ui >= 0 ? g_vol_target_ui : 60;
        snprintf(sub, sizeof(sub), "音量 %d%%", v);
    } else if (is_pod && (dms > 0 || pms > 0)) {
        uint32_t ps = pms / 1000, ds = dms / 1000;
        if (dms > 0) snprintf(sub, sizeof(sub), "播客  %02u:%02u / %02u:%02u", (unsigned)(ps / 60), (unsigned)(ps % 60), (unsigned)(ds / 60), (unsigned)(ds % 60));
        else snprintf(sub, sizeof(sub), "播客  已播 %02u:%02u · %.40s", (unsigned)(ps / 60), (unsigned)(ps % 60), nav_radio_status_text());
    } else {
        int kb = nav_radio_bitrate_kbps();
        if (kb > 0 && (playing || want)) snprintf(sub, sizeof(sub), "%.40s · %d kbps MP3", nav_radio_status_text(), kb);
        else strncpy(sub, nav_radio_status_text(), sizeof(sub) - 1);
    }
    sub[sizeof(sub) - 1] = '\0';
    set_label_if_changed(g_rad_sub_lbl, sub);

    if (g_rad_prog_bg) {
        if (is_pod && dms > 0) {
            lv_obj_remove_flag(g_rad_prog_bg, LV_OBJ_FLAG_HIDDEN);
            int fw = (int)((uint64_t)pms * 300U / dms);
            if (fw < 1) fw = 1;
            if (fw > 300) fw = 300;
            lv_obj_set_width(g_rad_prog_fill, fw);
        } else {
            lv_obj_add_flag(g_rad_prog_bg, LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (g_rad_menu) {
        int cat_key = g_rad_cat * 10000 + g_rad_page * 100 + g_rad_cat_cnt + (g_rad_cat_cnt ? g_rad_cat_idxs[0] : 0);
        static int s_last_cur_play = -2;
        int cur_k = nav_radio_cur_index() + (playing ? 1000 : 0);
        if (cat_key != g_rad_last_cat_key || cur_k != s_last_cur_play) {
            s_last_cur_play = cur_k;
            radio_refresh_menu_cards();
        }
    }
}

// ---------------------------------------------------------------------------
// 选路线面板（借鉴 StopWatch RoutePicker 与周边快捷服务：无收藏、默认驾车 mode=car）
// 候选包格式（BLE 0x21 与 HTTP POST /routeopts 共用，二进制小端）：
//   [ver=1, count(0..3), sel, mode(0车/1骑/2步)] + count * 18B [+ 可选 dest_len u8 + dest_utf8<=63B]
// 目的地候选列表（BLE 0x23 / HTTP POST /poilist）：
//   [ver=1, sel, cnt(1..4)] + 每项 [dist_100m u16, name_len u8, name_utf8<=44B]
// 手机状态回传：GET /routeopts?msg=<urlencoded>；模拟点选目的地：GET /routeopts?poi=<idx>
// ---------------------------------------------------------------------------
struct RpItem {
    int time_min;
    int dist_m;
    int lights;
    uint8_t n;
    uint8_t xy[12];
    char label[24];
};

struct RpPoiItem {
    int dist_m;
    char name[52];
};

static portMUX_TYPE g_rp_mux = portMUX_INITIALIZER_UNLOCKED;
static RpItem g_rp_items[3];
static int g_rp_count = 0;
static uint8_t g_rp_rx[192];
static int g_rp_rx_len = 0;
static std::atomic<bool> g_rp_rx_pending{false};
static uint8_t g_rp_poi_rx[240];
static int g_rp_poi_rx_len = 0;
static std::atomic<bool> g_rp_poi_rx_pending{false};
static std::atomic<int> g_rp_popup_req{0}; // UI 线程消费：1=弹出目的地选择层，2=收起
static RpPoiItem g_rp_pois[4];
static int g_rp_poi_cnt = 0;
static int g_rp_poi_sel = 0;
static char g_rp_dest_name[72] = "未设置";
static char g_rp_req_last[64] = "";
static uint32_t g_rp_req_seq = 0;
static uint32_t g_rp_ver = 1;
static uint32_t s_rp_wait_ms = 0;
static char g_rp_status[96] = "点分类找周边，或在手机APP搜目的地";

static lv_obj_t* g_rp_back_btn = nullptr;
static lv_obj_t* g_rp_amap_btn = nullptr;
static lv_obj_t* g_rp_mode_btn[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_rp_mode_lbl[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_rp_poi_btn[6] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* g_rp_preview = nullptr;
static lv_obj_t* g_rp_dest_lbl = nullptr;
static lv_obj_t* g_rp_change_btn = nullptr;
static lv_obj_t* g_rp_card[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_rp_l1[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_rp_l2[3] = {nullptr, nullptr, nullptr};
static lv_obj_t* g_rp_start_btn = nullptr;
static lv_obj_t* g_rp_status_lbl = nullptr;
static lv_obj_t* g_rp_poi_popup = nullptr;
static lv_obj_t* g_rp_poi_item_btn[4] = {nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* g_rp_poi_item_lbl[4] = {nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* g_rp_poi_close_btn = nullptr;
static bool s_rp_popup_visible = false;

// 仅在临界区内调用：按 UTF-8 完整码点截断写入，避免半个汉字造成乱码
static void rp_strlcpy_utf8(char* dst, int cap, const char* src) {
    if (!dst || cap <= 0) return;
    int o = 0;
    if (src) {
        while (*src) {
            uint8_t c = (uint8_t)*src;
            int l = 1;
            if ((c & 0xE0) == 0xC0) l = 2;
            else if ((c & 0xF0) == 0xE0) l = 3;
            else if ((c & 0xF8) == 0xF0) l = 4;
            if (o + l >= cap) break;
            for (int k = 0; k < l && src[k]; k++) dst[o++] = src[k];
            src += l;
        }
    }
    dst[o] = '\0';
}

static void rp_set_status_local(const char* s) {
    portENTER_CRITICAL(&g_rp_mux);
    rp_strlcpy_utf8(g_rp_status, (int)sizeof(g_rp_status), s);
    g_rp_ver++;
    portEXIT_CRITICAL(&g_rp_mux);
}

static void rp_set_status_remote(const char* s) {
    portENTER_CRITICAL(&g_rp_mux);
    rp_strlcpy_utf8(g_rp_status, (int)sizeof(g_rp_status), s);
    s_rp_wait_ms = 0; // 手机已回话，取消等待超时
    g_rp_ver++;
    portEXIT_CRITICAL(&g_rp_mux);
}

static void rp_send_req(const char* s) {
    if (!s || !s[0]) return;
    portENTER_CRITICAL(&g_rp_mux);
    rp_strlcpy_utf8(g_rp_req_last, (int)sizeof(g_rp_req_last), s);
    g_rp_req_seq++;
    s_rp_wait_ms = now_ms();
    portEXIT_CRITICAL(&g_rp_mux);
    nav_ble_send_panel_req(s);
}

static void rp_apply_rx_bytes(const uint8_t* b, int len) {
    if (!b || len < 4 || b[0] != 1) return;
    int cnt = b[1];
    if (cnt > 3) cnt = 3;
    int sel = b[2];
    int mode = b[3];
    if (mode < 0 || mode > 2) mode = 0;
    if (len < 4 + cnt * 18) return;
    char new_dest[72];
    bool has_dest = false;
    int doff = 4 + cnt * 18;
    if (doff + 1 <= len) {
        int dl = b[doff];
        if (dl >= 0 && dl <= 63 && doff + 1 + dl <= len) {
            new_dest[0] = '\0';
            if (dl > 0) {
                memcpy(new_dest, b + doff + 1, dl);
                new_dest[dl] = '\0';
            }
            if (dl > 0) has_dest = true;
        }
    }
    portENTER_CRITICAL(&g_rp_mux);
    for (int i = 0; i < cnt; i++) {
        const uint8_t* q = b + 4 + i * 18;
        RpItem* it = &g_rp_items[i];
        it->time_min = (int)(q[0] | (q[1] << 8));
        it->dist_m = (int)(q[2] | (q[3] << 8)) * 100;
        it->lights = q[4];
        int np = q[5];
        if (np < 2) np = 2;
        if (np > 6) np = 6;
        it->n = (uint8_t)np;
        memcpy(it->xy, q + 6, 12);
        const char* def_lbl[3] = {"智能推荐", "备选方案 2", "备选方案 3"};
        rp_strlcpy_utf8(it->label, (int)sizeof(it->label), def_lbl[i]);
    }
    for (int i = cnt; i < 3; i++) memset(&g_rp_items[i], 0, sizeof(g_rp_items[i]));
    g_rp_count = cnt;
    if (sel < 0) sel = 0;
    if (sel >= cnt && cnt > 0) sel = 0;
    g_rp_sel = sel;
    g_rp_mode = mode;
    if (has_dest) rp_strlcpy_utf8(g_rp_dest_name, (int)sizeof(g_rp_dest_name), new_dest);
    else if (cnt == 0) rp_strlcpy_utf8(g_rp_dest_name, (int)sizeof(g_rp_dest_name), "未设置");
    rp_strlcpy_utf8(g_rp_status, (int)sizeof(g_rp_status),
                    cnt > 0 ? "路线已更新，点右侧卡片选方案" : "手机暂无候选路线");
    s_rp_wait_ms = 0;
    g_rp_ver++;
    portEXIT_CRITICAL(&g_rp_mux);
}

static void poi_list_apply_bytes(const uint8_t* b, int len) {
    if (!b || len < 3 || b[0] != 1) return;
    int cnt = b[2];
    if (cnt > 4) cnt = 4;
    RpPoiItem tmp[4];
    memset(tmp, 0, sizeof(tmp));
    int off = 3;
    int got = 0;
    for (int i = 0; i < cnt; i++) {
        if (off + 3 > len) break;
        int d100 = (int)(b[off] | (b[off + 1] << 8));
        int nl = b[off + 2];
        if (nl > 48 || off + 3 + nl > len) break;
        tmp[got].dist_m = d100 * 100;
        memcpy(tmp[got].name, b + off + 3, nl);
        tmp[got].name[nl] = '\0';
        got++;
        off += 3 + nl;
    }
    portENTER_CRITICAL(&g_rp_mux);
    memcpy(g_rp_pois, tmp, sizeof(tmp));
    g_rp_poi_cnt = got;
    g_rp_poi_sel = b[1] < got ? b[1] : 0;
    s_rp_wait_ms = 0;
    g_rp_ver++;
    portEXIT_CRITICAL(&g_rp_mux);
    if (got > 0) g_rp_popup_req.store(1);
}

void nav_panel_ble_route_opts(const uint8_t* p, int len) {
    if (!p || len < 4 || len > 180) return;
    portENTER_CRITICAL(&g_rp_mux);
    memcpy(g_rp_rx, p, len);
    g_rp_rx_len = len;
    portEXIT_CRITICAL(&g_rp_mux);
    g_rp_rx_pending.store(true);
}

void nav_panel_ble_rp_status(const uint8_t* p, int len) {
    if (!p || len <= 0) return;
    char buf[96];
    int n = len < (int)sizeof(buf) - 1 ? len : (int)sizeof(buf) - 1;
    memcpy(buf, p, (size_t)n);
    buf[n] = '\0';
    // 去掉末尾可能截断的多字节 UTF-8 残字节，防止 LVGL 字体绘制乱码
    while (n > 0) {
        unsigned char c = (unsigned char)buf[n - 1];
        if ((c & 0x80) == 0) break;
        if ((c & 0xC0) == 0xC0) {
            // 主字节：检查它的期望长度是否超出末尾
            int need = (c & 0xE0) == 0xC0 ? 2 : ((c & 0xF0) == 0xE0 ? 3 : ((c & 0xF8) == 0xF0 ? 4 : 1));
            int back = 1;
            int k = n - 2;
            while (k >= 0 && (buf[k] & 0xC0) == 0x80 && back < 4) { back++; k--; }
            if (back != need || k != n - back - 1) { n = n - back; buf[n] = '\0'; }
            break;
        }
        n--;
        buf[n] = '\0';
    }
    if (buf[0]) rp_set_status_remote(buf);
}

void nav_panel_ble_poi_list(const uint8_t* p, int len) {
    if (!p || len < 3 || len > 230) return;
    portENTER_CRITICAL(&g_rp_mux);
    memcpy(g_rp_poi_rx, p, len);
    g_rp_poi_rx_len = len;
    portEXIT_CRITICAL(&g_rp_mux);
    g_rp_poi_rx_pending.store(true);
}

// 点选某个目的地候选（UI 触摸与 HTTP ?poi= 测试共用）：立即上行 POI_SEL|i 给手机并本地预显目的地名
static void rp_trigger_poi_choice(int idx) {
    char chosen[52] = {0};
    portENTER_CRITICAL(&g_rp_mux);
    if (idx < 0 || idx >= g_rp_poi_cnt) { portEXIT_CRITICAL(&g_rp_mux); return; }
    memcpy(chosen, g_rp_pois[idx].name, sizeof(chosen));
    chosen[sizeof(chosen) - 1] = '\0';
    g_rp_poi_sel = idx;
    rp_strlcpy_utf8(g_rp_dest_name, (int)sizeof(g_rp_dest_name), chosen);
    portEXIT_CRITICAL(&g_rp_mux);
    rp_set_status_local("已选该目的地，手机算路中…");
    char cmd[24];
    snprintf(cmd, sizeof(cmd), "POI_SEL|%d", idx);
    rp_send_req(cmd);
}

static void http_routeopts_apply(const uint8_t* b, int len) { rp_apply_rx_bytes(b, len); }
static void http_poilist_apply(const uint8_t* b, int len) { poi_list_apply_bytes(b, len); }

static int http_routeopts_count(void) {
    portENTER_CRITICAL(&g_rp_mux);
    int c = g_rp_count;
    portEXIT_CRITICAL(&g_rp_mux);
    return c;
}

static int http_poilist_count(void) {
    portENTER_CRITICAL(&g_rp_mux);
    int c = g_rp_poi_cnt;
    portEXIT_CRITICAL(&g_rp_mux);
    return c;
}

static void http_routeopts_status(int* cnt, int* sel, int* mode, char* req_s, size_t rsz, uint32_t* seq) {
    portENTER_CRITICAL(&g_rp_mux);
    if (cnt) *cnt = g_rp_count;
    if (sel) *sel = g_rp_sel;
    if (mode) *mode = g_rp_mode;
    if (seq) *seq = g_rp_req_seq;
    if (req_s && rsz > 0) rp_strlcpy_utf8(req_s, (int)rsz, g_rp_req_last);
    portEXIT_CRITICAL(&g_rp_mux);
}

static void http_routeopts_pois_info(char* dest, size_t dsz, int* poi_cnt) {
    portENTER_CRITICAL(&g_rp_mux);
    if (dest && dsz > 0) rp_strlcpy_utf8(dest, (int)dsz, g_rp_dest_name);
    if (poi_cnt) *poi_cnt = g_rp_poi_cnt;
    portEXIT_CRITICAL(&g_rp_mux);
}

static void http_routeopts_status_text(char* st_s, size_t ssz) {
    if (!st_s || ssz == 0) return;
    st_s[0] = '\0';
    portENTER_CRITICAL(&g_rp_mux);
    rp_strlcpy_utf8(st_s, (int)ssz, g_rp_status);
    portEXIT_CRITICAL(&g_rp_mux);
}

static void rp_draw_seg(lv_layer_t* layer, lv_color_t col, int width, float x1, float y1, float x2, float y2) {
    lv_draw_line_dsc_t ln;
    lv_draw_line_dsc_init(&ln);
    ln.color = col;
    ln.width = width;
    ln.opa = LV_OPA_COVER;
    ln.round_start = 1;
    ln.round_end = 1;
    ln.p1.x = (lv_value_precise_t)x1; ln.p1.y = (lv_value_precise_t)y1;
    ln.p2.x = (lv_value_precise_t)x2; ln.p2.y = (lv_value_precise_t)y2;
    lv_draw_line(layer, &ln);
}

static void on_rp_preview_draw(lv_event_t* e) {
    if (lv_event_get_code(e) != LV_EVENT_DRAW_MAIN) return;
    lv_layer_t* layer = lv_event_get_layer(e);
    lv_obj_t* obj = lv_event_get_target_obj(e);
    if (!layer || !obj) return;
    lv_area_t a;
    lv_obj_get_coords(obj, &a);
    int bx = a.x1 + 14, by = a.y1 + 36;
    int bw = lv_area_get_width(&a) - 28, bh = lv_area_get_height(&a) - 50;

    RpItem items[3];
    int cnt, sel;
    portENTER_CRITICAL(&g_rp_mux);
    memcpy(items, g_rp_items, sizeof(items));
    cnt = g_rp_count;
    sel = g_rp_sel;
    portEXIT_CRITICAL(&g_rp_mux);

    // 背景网格十字线
    lv_color_t gc = lv_color_hex(0x182536u);
    for (int k = 1; k < 4; k++) {
        float gx = (float)(bx + bw * k / 4);
        rp_draw_seg(layer, gc, 1, gx, (float)by, gx, (float)(by + bh));
    }
    for (int k = 1; k < 3; k++) {
        float gy = (float)(by + bh * k / 3);
        rp_draw_seg(layer, gc, 1, (float)bx, gy, (float)(bx + bw), gy);
    }
    if (cnt <= 0) return;

    // 统一缩放到整体外接框（各点已是 0..255 归一化，直接映射到画布区域）
    for (int pass = 0; pass < 2; pass++) {
        for (int i = 0; i < cnt; i++) {
            bool is_sel = (i == sel);
            if ((pass == 1) != is_sel) continue;
            uint32_t hx = is_sel ? 0x38BDF8u : (i == 0 ? 0x64748Bu : 0x475569u);
            lv_color_t col = lv_color_hex(hx);
            int np = items[i].n;
            if (np > 6) np = 6;
            for (int k = 0; k + 1 < np; k++) {
                float x1 = bx + (float)items[i].xy[2 * k] * bw / 255.0f;
                float y1 = by + (float)items[i].xy[2 * k + 1] * bh / 255.0f;
                float x2 = bx + (float)items[i].xy[2 * k + 2] * bw / 255.0f;
                float y2 = by + (float)items[i].xy[2 * k + 3] * bh / 255.0f;
                rp_draw_seg(layer, col, is_sel ? 5 : 3, x1, y1, x2, y2);
            }
            if (np >= 2) {
                float sx = bx + (float)items[i].xy[0] * bw / 255.0f;
                float sy = by + (float)items[i].xy[1] * bh / 255.0f;
                float ex = bx + (float)items[i].xy[2 * (np - 1)] * bw / 255.0f;
                float ey = by + (float)items[i].xy[2 * (np - 1) + 1] * bh / 255.0f;
                lv_draw_rect_dsc_t rd;
                lv_draw_rect_dsc_init(&rd);
                rd.bg_color = lv_color_hex(is_sel ? 0x00E676u : 0x475569u);
                rd.bg_opa = LV_OPA_COVER; rd.radius = LV_RADIUS_CIRCLE;
                int r = is_sel ? 5 : 3;
                lv_area_t sa = {(int)(sx - r), (int)(sy - r), (int)(sx + r), (int)(sy + r)};
                lv_draw_rect(layer, &rd, &sa);
                rd.bg_color = lv_color_hex(is_sel ? 0xF43F5Eu : 0x475569u);
                lv_area_t ea = {(int)(ex - r), (int)(ey - r), (int)(ex + r), (int)(ey + r)};
                lv_draw_rect(layer, &rd, &ea);
            }
        }
    }
}

static void rp_set_popup_vis(bool show) {
    s_rp_popup_visible = show;
    if (g_rp_poi_popup) {
        if (show) {
            lv_obj_remove_flag(g_rp_poi_popup, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_to_index(g_rp_poi_popup, -1);
        } else {
            lv_obj_add_flag(g_rp_poi_popup, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static void build_route_picker_layer(lv_obj_t* scr) {
    if (g_rp_layer || !scr) return;
    g_rp_layer = make_rect_simple(scr, 0, 0, 480, 320, 0x0B1018u, 0);
    moto_style_obj(g_rp_layer, 0x0B1018u, 0x0B1018u, 0, 0);
    lv_obj_add_event_cb(g_rp_layer, on_glow_bg_draw, LV_EVENT_DRAW_MAIN, nullptr);
    lv_obj_remove_flag(g_rp_layer, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));

    g_rp_back_btn = make_rect_simple(g_rp_layer, 10, 8, 92, 36, 0x1B2A38u, 18);
    moto_style_obj(g_rp_back_btn, 0x1B2A38u, MC_ICE, 2, 18);
    moto_make_cjk(g_rp_back_btn, 0, 0, 92, 36, "返回桌面", 0xFFFFFFu, 0x1B2A38u, true, true, nullptr, nullptr);
    moto_make_cjk(g_rp_layer, 96, 10, 88, 32, "选路线", MC_ICE, 0x0B1018u, false, true, nullptr, nullptr);

    const char* mnames[3] = {"驾车", "骑行", "步行"};
    for (int m = 0; m < 3; m++) {
        int x = 196 + m * 92;
        g_rp_mode_btn[m] = make_rect_simple(g_rp_layer, x, 11, 84, 30, MC_CARD, 15);
        moto_style_obj(g_rp_mode_btn[m], MC_CARD, MC_GRAF, 1, 15);
        g_rp_mode_lbl[m] = moto_make_cjk(g_rp_mode_btn[m], 0, 0, 84, 30, mnames[m], MC_SOFT, MC_CARD, true, true, nullptr, nullptr);
    }

    // 周边快捷分类（非收藏）：加油站 / 充电站 / 停车场 / 服务区 / 美食 / 洗手间
    const char* pnames[6] = {"加油站", "充电站", "停车场", "服务区", "美食", "洗手间"};
    for (int i = 0; i < 6; i++) {
        int x = 12 + i * 76;
        g_rp_poi_btn[i] = make_rect_simple(g_rp_layer, x, 52, 72, 30, 0x13202Eu, 10);
        moto_style_obj(g_rp_poi_btn[i], 0x13202Eu, 0x2A3E55u, 1, 10);
        moto_make_cjk(g_rp_poi_btn[i], 0, 0, 72, 30, pnames[i], MC_SOFT, 0x13202Eu, true, true, nullptr, nullptr);
    }

    g_rp_preview = make_rect_simple(g_rp_layer, 12, 90, 248, 162, 0x0C1420u, 14);
    moto_style_obj(g_rp_preview, 0x0C1420u, 0x25364Au, 1, 14);
    lv_obj_add_event_cb(g_rp_preview, on_rp_preview_draw, LV_EVENT_DRAW_MAIN, nullptr);
    g_rp_dest_lbl = moto_make_cjk(g_rp_preview, 8, 5, 232, 25, "目的地：未设置", MC_ICE, 0x0C1420u, false, true, nullptr, nullptr);

    g_rp_change_btn = make_rect_simple(g_rp_layer, 12, 257, 120, 28, 0x17242Fu, 14);
    moto_style_obj(g_rp_change_btn, 0x17242Fu, 0x2A3A4Eu, 1, 14);
    moto_make_cjk(g_rp_change_btn, 0, 0, 120, 28, "搜/换目的地", MC_ICE, 0x17242Fu, true, true, nullptr, nullptr);
    g_rp_amap_btn = make_rect_simple(g_rp_layer, 138, 257, 122, 28, 0x123C2Au, 14);
    moto_style_obj(g_rp_amap_btn, 0x123C2Au, MC_GREEN, 1, 14);
    moto_make_cjk(g_rp_amap_btn, 0, 0, 122, 28, "拉起高德导航", MC_GREEN, 0x123C2Au, true, true, nullptr, nullptr);

    for (int i = 0; i < 3; i++) {
        int y = 90 + i * 58;
        g_rp_card[i] = make_rect_simple(g_rp_layer, 270, y, 198, 52, MC_CARD, 12);
        moto_style_obj(g_rp_card[i], MC_CARD, 0x26344Au, 1, 12);
        g_rp_l1[i] = moto_make_cjk(g_rp_card[i], 10, 4, 180, 24, "暂无候选", 0xFFFFFFu, MC_CARD, false, true, nullptr, nullptr);
        g_rp_l2[i] = moto_make_cjk(g_rp_card[i], 10, 27, 180, 22, "点上方分类或在APP搜", MC_QUIET, MC_CARD, false, false, nullptr, nullptr);
    }

    g_rp_status_lbl = moto_make_cjk(g_rp_layer, 12, 289, 248, 26, "点分类找周边，或在手机APP搜目的地", MC_SOFT, 0x0B1018u, false, false, nullptr, nullptr);

    g_rp_start_btn = make_rect_simple(g_rp_layer, 270, 268, 198, 42, RAD_BLUE, 16);
    moto_style_obj(g_rp_start_btn, RAD_BLUE, 0x4CC3FFu, 1, 16);
    moto_make_cjk(g_rp_start_btn, 0, 0, 198, 42, "开始导航", 0xFFFFFFu, RAD_BLUE, true, true, nullptr, nullptr);

    // 目的地选择弹层（手机搜到多个具体地点时弹出，随时点「换目的地」再次打开）
    g_rp_poi_popup = make_rect_simple(g_rp_layer, 40, 26, 400, 272, 0x101B28u, 16);
    moto_style_obj(g_rp_poi_popup, 0x101B28u, MC_ICE, 2, 16);
    moto_make_cjk(g_rp_poi_popup, 16, 8, 368, 28, "选择具体目的地（点一个立即重算）", MC_ICE, 0x101B28u, true, true, nullptr, nullptr);
    for (int i = 0; i < 4; i++) {
        int y = 40 + i * 44;
        g_rp_poi_item_btn[i] = make_rect_simple(g_rp_poi_popup, 16, y, 368, 38, MC_CARD, 10);
        moto_style_obj(g_rp_poi_item_btn[i], MC_CARD, 0x2A3A4Eu, 1, 10);
        g_rp_poi_item_lbl[i] = moto_make_cjk(g_rp_poi_item_btn[i], 10, 4, 348, 30, "--", 0xFFFFFFu, MC_CARD, false, false, nullptr, nullptr);
    }
    g_rp_poi_close_btn = make_rect_simple(g_rp_poi_popup, 130, 228, 140, 32, 0x2A1A22u, 16);
    moto_style_obj(g_rp_poi_close_btn, 0x2A1A22u, 0x5A2A3Au, 1, 16);
    moto_make_cjk(g_rp_poi_close_btn, 0, 0, 140, 32, "关闭", 0xFFFFFFu, 0x2A1A22u, true, true, nullptr, nullptr);
    lv_obj_add_flag(g_rp_poi_popup, LV_OBJ_FLAG_HIDDEN);

    lv_obj_add_flag(g_rp_layer, LV_OBJ_FLAG_HIDDEN);
}

static void route_picker_refresh_view(void) {
    RpItem items[3];
    RpPoiItem pois[4];
    int cnt, sel, mode, p_cnt;
    char st_buf[96];
    char dest_buf[72];
    portENTER_CRITICAL(&g_rp_mux);
    memcpy(items, g_rp_items, sizeof(items));
    memcpy(pois, g_rp_pois, sizeof(pois));
    cnt = g_rp_count; sel = g_rp_sel; mode = g_rp_mode;
    p_cnt = g_rp_poi_cnt;
    rp_strlcpy_utf8(st_buf, (int)sizeof(st_buf), g_rp_status);
    rp_strlcpy_utf8(dest_buf, (int)sizeof(dest_buf), g_rp_dest_name);
    portEXIT_CRITICAL(&g_rp_mux);

    for (int m = 0; m < 3; m++) {
        bool on = (m == mode);
        uint32_t bg = on ? RAD_BLUE : MC_CARD;
        moto_style_obj(g_rp_mode_btn[m], bg, on ? 0x4CC3FFu : MC_GRAF, 1, 15);
        lv_obj_set_style_text_color(g_rp_mode_lbl[m], lv_color_hex(0xFFFFFFu), 0);
    }
    if (g_rp_dest_lbl) {
        char dtxt[112];
        snprintf(dtxt, sizeof(dtxt), "目的地：%s", dest_buf);
        set_label_if_changed(g_rp_dest_lbl, dtxt);
    }
    for (int i = 0; i < 4; i++) {
        if (!g_rp_poi_item_lbl[i]) continue;
        if (i < p_cnt) {
            char itxt[112];
            if (pois[i].dist_m > 0) {
                double km = pois[i].dist_m / 1000.0;
                snprintf(itxt, sizeof(itxt), "%d. %s (%.1fkm)", i + 1, pois[i].name, km);
            } else {
                snprintf(itxt, sizeof(itxt), "%d. %s", i + 1, pois[i].name);
            }
            set_label_if_changed(g_rp_poi_item_lbl[i], itxt);
        } else {
            set_label_if_changed(g_rp_poi_item_lbl[i], "--");
        }
    }
    for (int i = 0; i < 3; i++) {
        bool on = (cnt > i && i == sel);
        uint32_t bg = on ? 0x102A3Cu : MC_CARD;
        moto_style_obj(g_rp_card[i], bg, on ? MC_ICE : 0x26344Au, on ? 2 : 1, 12);
        if (i < cnt) {
            char b1[64], b2[64];
            double km = items[i].dist_m / 1000.0;
            snprintf(b1, sizeof(b1), "%d分钟 · %.1fkm", items[i].time_min, km);
            snprintf(b2, sizeof(b2), "灯%d · %s", items[i].lights, items[i].label);
            set_label_if_changed(g_rp_l1[i], b1);
            set_label_if_changed(g_rp_l2[i], b2);
        } else {
            set_label_if_changed(g_rp_l1[i], i == 0 ? "等待候选路线" : "--");
            set_label_if_changed(g_rp_l2[i], i == 0 ? "点上方分类或在APP选点" : "");
        }
        lv_obj_set_style_text_color(g_rp_l1[i], lv_color_hex(on ? MC_ICE : 0xFFFFFFu), 0);
    }
    set_label_if_changed(g_rp_status_lbl, st_buf);
    lv_obj_invalidate(g_rp_preview);
}

static void open_route_picker_page(void) {
    // 选路线/选方案全部在手机 APP 完成，副屏不再呈现路线选择页
    // 开发板彻底取消选路入口（选路只在手机 APP 完成），函数保留仅为旧引用兼容，空操作
    return;
    return;
    nav_settings_set(false);
    close_info_panel();
    close_dash_page();
    close_music_now();
    nav_tf_close_gallery();
    if (g_weather_open) close_weather_page();
    if (g_ai_open) close_ai_page();
    close_radio_page(true);
    if (g_portrait_on) leave_portrait();
    g_home_lch_mode = true;
    lv_obj_t* scr = lv_screen_active();
    apply_home_wallpaper(scr);
    build_route_picker_layer(scr);
    if (!g_rp_layer) return;
    if (lv_obj_get_parent(g_rp_layer) != scr) lv_obj_set_parent(g_rp_layer, scr);
    lv_obj_set_size(g_rp_layer, 480, 320);
    lv_obj_set_pos(g_rp_layer, 0, 0);
    g_rp_open = true;
    lv_obj_remove_flag(g_rp_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_rp_layer, -1);
    g_rp_popup_req.store(0);
    rp_set_popup_vis(false);
    route_picker_refresh_view();
    if (g_rp_count == 0) {
        rp_send_req("HELLO");
        rp_set_status_local("正在同步手机当前目的地…");
        route_picker_refresh_view();
    }
}

static void close_route_picker_page(void) {
    g_rp_open = false;
    s_rp_wait_ms = 0;
    g_rp_popup_req.store(0);
    if (g_rp_poi_popup) rp_set_popup_vis(false);
    if (g_rp_layer) lv_obj_add_flag(g_rp_layer, LV_OBJ_FLAG_HIDDEN);
    if (g_lch_layer) lv_obj_move_to_index(g_lch_layer, -1);
}

static void route_picker_handle_tap(int x, int y) {
    if (s_rp_popup_visible) {
        for (int i = 0; i < 4; i++) {
            if (obj_hit(g_rp_poi_item_btn[i], x, y, 2)) {
                rp_trigger_poi_choice(i);
                rp_set_popup_vis(false);
                route_picker_refresh_view();
                return;
            }
        }
        if (obj_hit(g_rp_poi_close_btn, x, y, 6) || x < 40 || x > 440 || y < 26 || y > 298) {
            rp_set_popup_vis(false);
            return;
        }
        return; // 弹层打开期间屏蔽底层按钮误触
    }
    if (obj_hit(g_rp_back_btn, x, y, 8)) {
        close_route_picker_page();
        go_launcher_home();
        return;
    }
    for (int m = 0; m < 3; m++) {
        if (obj_hit(g_rp_mode_btn[m], x, y, 6)) {
            if (g_rp_mode != m) {
                g_rp_mode = m;
                char b[20];
                snprintf(b, sizeof(b), "MODE|%d", m);
                rp_send_req(b);
                rp_set_status_local("已切换模式，等待手机重算…");
                route_picker_refresh_view();
            }
            return;
        }
    }
    const char* poi_kw[6] = {"加油站", "充电站", "停车场", "服务区", "美食", "洗手间"};
    for (int i = 0; i < 6; i++) {
        if (obj_hit(g_rp_poi_btn[i], x, y, 4)) {
            char b[64];
            snprintf(b, sizeof(b), "POI|%s", poi_kw[i]);
            rp_send_req(b);
            rp_set_status_local("已请求手机搜周边，请稍候…");
            route_picker_refresh_view();
            return;
        }
    }
    if (obj_hit(g_rp_change_btn, x, y, 4)) {
        int pc = 0;
        portENTER_CRITICAL(&g_rp_mux);
        pc = g_rp_poi_cnt;
        portEXIT_CRITICAL(&g_rp_mux);
        if (pc > 0) {
            rp_set_popup_vis(true);
            route_picker_refresh_view();
        } else {
            rp_send_req("SEARCH|");
            rp_set_status_local("已让手机打开搜索，请输入目的地");
            route_picker_refresh_view();
        }
        return;
    }
    if (obj_hit(g_rp_amap_btn, x, y, 4)) {
        rp_send_req("AMAP|");
        rp_set_status_local("已请求手机拉起高德地图…");
        route_picker_refresh_view();
        return;
    }
    for (int i = 0; i < 3; i++) {
        if (obj_hit(g_rp_card[i], x, y, 6)) {
            if (i < g_rp_count) {
                g_rp_sel = i;
                char b[24];
                snprintf(b, sizeof(b), "SEL|%d", i);
                rp_send_req(b);
                rp_set_status_local("已切换选中路线");
                route_picker_refresh_view();
            }
            return;
        }
    }
    if (obj_hit(g_rp_start_btn, x, y, 8)) {
        char b[32];
        snprintf(b, sizeof(b), "START|%d|%d", g_rp_sel, g_rp_mode);
        rp_send_req(b);
        rp_set_status_local("已通知手机开始导航…");
        route_picker_refresh_view();
    }
}

static void route_picker_tick(void) {
    if (g_rp_rx_pending.load()) {
        uint8_t tmp[192];
        int len = 0;
        portENTER_CRITICAL(&g_rp_mux);
        len = g_rp_rx_len;
        if (len > (int)sizeof(tmp)) len = sizeof(tmp);
        if (len > 0) memcpy(tmp, g_rp_rx, len);
        g_rp_rx_pending.store(false);
        portEXIT_CRITICAL(&g_rp_mux);
        if (len > 0) {
            rp_apply_rx_bytes(tmp, len);
            if (g_rp_open) route_picker_refresh_view();
        }
    }
    if (g_rp_poi_rx_pending.load()) {
        uint8_t ptmp[240];
        int plen = 0;
        portENTER_CRITICAL(&g_rp_mux);
        plen = g_rp_poi_rx_len;
        if (plen > (int)sizeof(ptmp)) plen = sizeof(ptmp);
        if (plen > 0) memcpy(ptmp, g_rp_poi_rx, plen);
        g_rp_poi_rx_pending.store(false);
        portEXIT_CRITICAL(&g_rp_mux);
        if (plen > 0) {
            poi_list_apply_bytes(ptmp, plen);
            if (g_rp_open) route_picker_refresh_view();
        }
    }
    int pop_req = g_rp_popup_req.exchange(0);
    if (pop_req != 0) {
        if (g_rp_open) rp_set_popup_vis(pop_req == 1);
        if (g_rp_open) route_picker_refresh_view();
    }
    if (!g_rp_open || !g_rp_layer) return;
    close_route_picker_page();
    return;

    // 10 秒未收到手机任何回包/状态则明确提示，不再永远卡在「已请求手机搜」
    portENTER_CRITICAL(&g_rp_mux);
    if (s_rp_wait_ms != 0 && now_ms() - s_rp_wait_ms > 10000u) {
        s_rp_wait_ms = 0;
        rp_strlcpy_utf8(g_rp_status, (int)sizeof(g_rp_status), "手机未回执：请查APP蓝牙连接");
        g_rp_ver++;
    }
    portEXIT_CRITICAL(&g_rp_mux);

    static uint32_t s_rp_lbl_ms = 0;
    static uint32_t s_last_ver = 0;
    if (now_ms() - s_rp_lbl_ms > 400) {
        s_rp_lbl_ms = now_ms();
        if (g_rp_ver != s_last_ver) { s_last_ver = g_rp_ver; route_picker_refresh_view(); }
    }
}

// ===================== 电子徽章 UI（480x320 横屏，曜石黑微光） =====================
extern "C" bool nav_badge_ui_open_state(void) { return g_bd_open; }

static lv_obj_t* s_bd_main_box = nullptr;
static lv_obj_t* s_bd_fs_box = nullptr;
static lv_obj_t* s_bd_cv = nullptr;
static lv_obj_t* s_bd_fs_cv = nullptr;
static uint8_t*  s_bd_cv_buf = nullptr;
static uint8_t*  s_bd_fs_cv_buf = nullptr;
static int       s_bd_cv_stride = 240;
static int       s_bd_fs_stride = 320;
static lv_obj_t* s_bd_frame = nullptr;
static lv_obj_t* s_bd_clk_lbl = nullptr;
static lv_obj_t* s_bd_hint_lbl = nullptr;
static lv_obj_t* s_bd_empty_lbl = nullptr;
static lv_obj_t* s_bd_fs_hint = nullptr;
static lv_obj_t* s_bd_back_btn = nullptr;
static lv_obj_t* s_bd_prev_btn = nullptr;
static lv_obj_t* s_bd_next_btn = nullptr;
static lv_obj_t* s_bd_fs_btn = nullptr;
static lv_obj_t* s_bd_slide_btn = nullptr;
static lv_obj_t* s_bd_del_btn = nullptr;
static lv_obj_t* s_bd_slide_lbl = nullptr;
static lv_obj_t* s_bd_slot_btn[8] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* s_bd_slot_lbl[8] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
static bool      s_bd_full = false;
static uint32_t  s_bd_fs_hint_until = 0;
static uint32_t  s_bd_last_rev = 0xFFFFFFFFu;
static int       s_bd_last_active = -1;
static int       s_bd_last_slide = -1;

static lv_obj_t* bd_btn(lv_obj_t* p, int x, int y, int w, int h, const char* t, lv_obj_t** lbl_out) {
    lv_obj_t* b = make_rect_simple(p, x, y, w, h, 0x162230u, 12);
    moto_style_obj(b, 0x162230u, 0x2A3A4Eu, 1, 12);
    lv_obj_t* l = moto_make_cjk(b, 0, 0, w, h, t, MC_WHITE, 0x162230u, true, true, nullptr, nullptr);
    if (lbl_out) *lbl_out = l;
    return b;
}

static void build_badge_layer(lv_obj_t* scr) {
    if (g_bd_layer || !scr) return;
    g_bd_layer = make_rect_simple(scr, 0, 0, 480, 320, 0x070B12u, 0);
    lv_obj_add_event_cb(g_bd_layer, on_glow_bg_draw, LV_EVENT_DRAW_MAIN, nullptr);
    lv_obj_add_flag(g_bd_layer, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(g_bd_layer, LV_OBJ_FLAG_SCROLLABLE);

    s_bd_main_box = make_rect_simple(g_bd_layer, 0, 0, 480, 320, 0x070B12u, 0);
    lv_obj_set_style_bg_opa(s_bd_main_box, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_bd_main_box, 0, 0);
    lv_obj_remove_flag(s_bd_main_box, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));

    s_bd_back_btn = bd_btn(s_bd_main_box, 10, 8, 76, 32, "< 桌面", nullptr);
    moto_make_cjk(s_bd_main_box, 96, 8, 130, 32, "电子徽章", MC_ICE, 0x070B12u, false, true, nullptr, nullptr);
    s_bd_clk_lbl = moto_make_cjk(s_bd_main_box, 226, 6, 120, 34, "--:--", MC_WHITE, 0x070B12u, false, false, nullptr, nullptr);
    set_label_font(s_bd_clk_lbl, &nav_smooth_22, 34);
    lv_obj_set_style_text_align(s_bd_clk_lbl, LV_TEXT_ALIGN_RIGHT, 0);

    s_bd_prev_btn = bd_btn(s_bd_main_box, 12, 88, 96, 44, "上一槽", nullptr);
    s_bd_next_btn = bd_btn(s_bd_main_box, 12, 142, 96, 44, "下一槽", nullptr);
    s_bd_fs_btn   = bd_btn(s_bd_main_box, 12, 196, 96, 40, "全屏", nullptr);

    s_bd_frame = make_rect_simple(s_bd_main_box, 117, 43, 246, 246, 0x0B1018u, 14);
    moto_style_obj(s_bd_frame, 0x0B1018u, MC_GRAF, 2, 14);
    s_bd_cv = moto_make_canvas(s_bd_main_box, &s_bd_cv_buf, &s_bd_cv_stride, 120, 46, 240, 240);

    s_bd_empty_lbl = moto_make_cjk(s_bd_main_box, 120, 114, 240, 104, "空槽位\nAPP选图上传到本槽", MC_QUIET,
                                   0x0B1018u, true, false, nullptr, nullptr);

    for (int i = 0; i < 8; i++) {
        int bx = 372 + (i % 2) * 50;
        int by = 44 + (i / 2) * 44;
        char nb[4] = {0};
        snprintf(nb, sizeof(nb), "%d", i + 1);
        s_bd_slot_btn[i] = bd_btn(s_bd_main_box, bx, by, 46, 40, nb, &s_bd_slot_lbl[i]);
    }
    s_bd_slide_btn = bd_btn(s_bd_main_box, 372, 194, 96, 38, "轮播:关", &s_bd_slide_lbl);
    s_bd_del_btn   = bd_btn(s_bd_main_box, 372, 238, 96, 34, "删本槽", nullptr);
    s_bd_hint_lbl  = moto_make_cjk(s_bd_main_box, 108, 292, 264, 24, "纯展示 · 槽位/轮播由手机控制", MC_SOFT, 0x070B12u,
                                   true, false, nullptr, nullptr);

    s_bd_fs_box = make_rect_simple(g_bd_layer, 0, 0, 480, 320, 0x000000u, 0);
    lv_obj_set_style_border_width(s_bd_fs_box, 0, 0);
    lv_obj_remove_flag(s_bd_fs_box, LV_OBJ_FLAG_SCROLLABLE);
    s_bd_fs_cv = moto_make_canvas(s_bd_fs_box, &s_bd_fs_cv_buf, &s_bd_fs_stride, 80, 0, 320, 320);
    s_bd_fs_hint = moto_make_cjk(s_bd_fs_box, 120, 292, 240, 26, "点屏幕任意处退出全屏", MC_QUIET, 0x000000u,
                                 true, false, nullptr, nullptr);
    // v41.64 用户定稿：副屏徽章页显示「全屏」切换与 1~8 槽位按钮；轮播/删除仍由手机 APP 控制
    {
        lv_obj_t* hide_ops[] = { s_bd_prev_btn, s_bd_next_btn, s_bd_slide_btn, s_bd_del_btn };
        for (int i = 0; i < 4; i++) if (hide_ops[i]) {
            lv_obj_add_flag(hide_ops[i], LV_OBJ_FLAG_HIDDEN);
            lv_obj_remove_flag(hide_ops[i], LV_OBJ_FLAG_CLICKABLE);
        }
    }
    lv_obj_add_flag(s_bd_fs_box, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(g_bd_layer, LV_OBJ_FLAG_HIDDEN);
}

static void bd_draw_fullscreen(int cur) {
    if (!s_bd_fs_cv_buf) return;
    uint16_t* dst = (uint16_t*)s_bd_fs_cv_buf;
    int dst_st = s_bd_fs_stride > 0 ? s_bd_fs_stride : 320;
    // 320x320 源 1:1 直出全屏画布，彻底消除 240->320 放大模糊
    if (!nav_badge_copy_px(cur, dst, dst_st, 320, 320)) return;
    if (s_bd_fs_cv) lv_obj_invalidate(s_bd_fs_cv);
}

static void bd_set_fullscreen(bool on) {
    s_bd_full = on;
    if (on) {
        if (s_bd_main_box) lv_obj_add_flag(s_bd_main_box, LV_OBJ_FLAG_HIDDEN);
        if (s_bd_fs_box) lv_obj_remove_flag(s_bd_fs_box, LV_OBJ_FLAG_HIDDEN);
        s_bd_fs_hint_until = now_ms() + 2500u;
        bd_draw_fullscreen(nav_badge_active_slot());
        if (s_bd_fs_hint) lv_obj_remove_flag(s_bd_fs_hint, LV_OBJ_FLAG_HIDDEN);
    } else {
        if (s_bd_fs_box) lv_obj_add_flag(s_bd_fs_box, LV_OBJ_FLAG_HIDDEN);
        if (s_bd_main_box) lv_obj_remove_flag(s_bd_main_box, LV_OBJ_FLAG_HIDDEN);
        badge_refresh_view();
    }
}

static void badge_refresh_view(void) {
    if (!g_bd_layer) return;
    int cur = nav_badge_active_slot();
    uint32_t rev = nav_badge_rev();
    uint32_t now = now_ms();
    if (rev != s_bd_last_rev || cur != s_bd_last_active) {
        s_bd_last_rev = rev;
        s_bd_last_active = cur;
        bool has_cur = nav_badge_has_slot(cur);
        if (s_bd_cv_buf) {
            uint16_t c_bg = mc565(0x0B1018u);
            uint16_t* d = (uint16_t*)s_bd_cv_buf;
            int st = s_bd_cv_stride > 0 ? s_bd_cv_stride : 240;
            for (int y = 0; y < 240; y++) {
                uint16_t* row = d + (size_t)y * st;
                for (int x = 0; x < 240; x++) row[x] = c_bg;
            }
            if (has_cur) nav_badge_copy_px(cur, d, st, 240, 240);
            if (s_bd_cv) lv_obj_invalidate(s_bd_cv);
        }
        if (s_bd_empty_lbl) {
            if (has_cur) lv_obj_add_flag(s_bd_empty_lbl, LV_OBJ_FLAG_HIDDEN);
            else lv_obj_remove_flag(s_bd_empty_lbl, LV_OBJ_FLAG_HIDDEN);
        }
        if (s_bd_frame) moto_style_obj(s_bd_frame, 0x0B1018u, 0x0B1018u, 0, 14); // v41.64 去掉徽章边框
        for (int i = 0; i < 8; i++) {
            bool hi = nav_badge_has_slot(i);
            if (s_bd_slot_btn[i]) {
                uint32_t bg = (i == cur) ? 0x14304Au : 0x162230u;
                uint32_t bd = (i == cur) ? MC_ICE : (hi ? 0x3A4C64u : 0x243040u);
                moto_style_obj(s_bd_slot_btn[i], bg, bd, i == cur ? 2 : 1, 10);
            }
            if (s_bd_slot_lbl[i]) {
                lv_obj_set_style_text_color(s_bd_slot_lbl[i], lv_color_hex(i == cur ? MC_ICE : (hi ? MC_WHITE : MC_QUIET)), 0);
            }
        }
        if (s_bd_hint_lbl) {
            char hb[64];
            snprintf(hb, sizeof(hb), "槽位 %d/8 · %s", cur + 1, nav_badge_sd_mode() ? "TF卡自动保存" : "内存断电清空");
            set_label_if_changed(s_bd_hint_lbl, hb);
        }
        if (s_bd_full) bd_draw_fullscreen(cur);
    }
    int sl = (int)nav_badge_slide_enabled();
    if (sl != s_bd_last_slide) {
        s_bd_last_slide = sl;
        if (s_bd_slide_lbl) set_label_if_changed(s_bd_slide_lbl, sl ? "轮播:开" : "轮播:关");
    }
    static uint32_t s_clk_ms = 0;
    if (s_bd_clk_lbl && now - s_clk_ms > 500u) {
        s_clk_ms = now;
        time_t tnow = time(nullptr);
        struct tm ti;
        if (localtime_r(&tnow, &ti) && ti.tm_year + 1900 >= 2024) {
            unsigned hh = (unsigned)ti.tm_hour % 24u, mm = (unsigned)ti.tm_min % 60u;
            char cb[16];
            snprintf(cb, sizeof(cb), "%02u:%02u", hh, mm);
            set_label_if_changed(s_bd_clk_lbl, cb);
        } else {
            set_label_if_changed(s_bd_clk_lbl, "--:--");
        }
    }
    if (s_bd_full && s_bd_fs_hint) {
        if (s_bd_fs_hint_until != 0 && (int32_t)(now - s_bd_fs_hint_until) > 0) {
            lv_obj_add_flag(s_bd_fs_hint, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_remove_flag(s_bd_fs_hint, LV_OBJ_FLAG_HIDDEN);
        }
    }
}

static void close_badge_page(void) {
    g_bd_open = false;
    s_bd_full = false;
    if (s_bd_fs_box) lv_obj_add_flag(s_bd_fs_box, LV_OBJ_FLAG_HIDDEN);
    if (s_bd_main_box) lv_obj_remove_flag(s_bd_main_box, LV_OBJ_FLAG_HIDDEN);
    if (g_bd_layer) lv_obj_add_flag(g_bd_layer, LV_OBJ_FLAG_HIDDEN);
}

static void open_badge_page(void) {
    nav_settings_set(false);
    close_info_panel();
    close_dash_page();
    close_music_now();
    nav_tf_close_gallery();
    if (g_weather_open) close_weather_page();
    if (g_ai_open) close_ai_page();
    if (g_rp_open) close_route_picker_page();
    close_radio_page(true);
    if (g_portrait_on) leave_portrait();
    g_home_lch_mode = true;
    lv_obj_t* scr = lv_screen_active();
    apply_home_wallpaper(scr);
    build_badge_layer(scr);
    if (!g_bd_layer) return;
    if (lv_obj_get_parent(g_bd_layer) != scr) lv_obj_set_parent(g_bd_layer, scr);
    lv_obj_set_size(g_bd_layer, 480, 320);
    lv_obj_set_pos(g_bd_layer, 0, 0);
    g_bd_open = true;
    s_bd_full = false;
    if (s_bd_fs_box) lv_obj_add_flag(s_bd_fs_box, LV_OBJ_FLAG_HIDDEN);
    if (s_bd_main_box) lv_obj_remove_flag(s_bd_main_box, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(g_bd_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_bd_layer, -1);
    s_bd_last_rev = 0xFFFFFFFFu;
    s_bd_last_active = -1;
    s_bd_last_slide = -1;
    s_bd_slide_ms = now_ms();
    badge_refresh_view();
}

static void badge_tick(void) {
    if (nav_badge_take_close_req()) {
        close_badge_page();
        go_launcher_home();
        return;
    }
    if (nav_badge_take_open_req()) {
        open_badge_page();
    }
    nav_badge_tick_poll();
    if (!g_bd_open) return;
    uint32_t now = now_ms();
    if (g_portrait_on || g_set_open || g_music_open) {
        close_badge_page();
        return;
    }
    if (nav_badge_slide_enabled() && now - s_bd_slide_ms > 8000u) {
        s_bd_slide_ms = now;
        int nx = nav_badge_next_filled(nav_badge_active_slot(), 1);
        if (nx >= 0) nav_badge_set_active(nx);
    }
    static uint32_t s_b_raise = 0;
    if (now - s_b_raise > 500u) {
        s_b_raise = now;
        if (g_bd_layer) lv_obj_move_to_index(g_bd_layer, -1);
        if (s_bd_full && s_bd_fs_box) lv_obj_move_to_index(s_bd_fs_box, -1);
    }
    static uint32_t s_b_ui = 0;
    if (now - s_b_ui > 120u) {
        s_b_ui = now;
        badge_refresh_view();
    }
}

static void badge_handle_tap(int x, int y) {
    if (!g_bd_open) return;
    if (s_bd_full) {
        bd_set_fullscreen(false);
        return;
    }
    if (obj_hit(s_bd_back_btn, x, y, 8)) {
        close_badge_page();
        go_launcher_home();
        return;
    }
    if (obj_hit(s_bd_fs_btn, x, y, 8)) {
        bd_set_fullscreen(true);
        return;
    }
    for (int i = 0; i < 8; i++) {
        if (s_bd_slot_btn[i] && obj_hit(s_bd_slot_btn[i], x, y, 4)) {
            nav_badge_set_active(i);
            s_bd_slide_ms = now_ms();
            badge_refresh_view();
            return;
        }
    }
}

static void go_xiaozhi_chat_now(void) {
    close_ai_page();
    close_radio_page(true);
    close_route_picker_page();
    close_badge_page();
    if (g_weather_open) close_weather_page();
    reset_manual_nav_for_home();
    nav_settings_set(false);
    close_info_panel();
    nav_tf_close_gallery();
    g_music_snooze = true; g_music_manual = false; g_music_auto = false; g_music_open = false;
    nav_tf_dismiss_ui();
    if (g_portrait_on) leave_portrait();
    g_home_lch_mode = false;
    apply_home_wallpaper(lv_screen_active());
}

static void go_launcher_home(void) {
    s_home_latch_ms = now_ms();
    s_nav_home_latch = true; s_nav_push_open = false;
    s_music_home_latch = true; s_music_push_open = false;
    s_rad_home_latch = true;
    close_ai_page();
    close_radio_page(true);
    close_route_picker_page();
    close_badge_page();
    if (g_weather_open) close_weather_page();
    reset_manual_nav_for_home();
    nav_settings_set(false);
    close_info_panel();
    nav_tf_close_gallery();
    g_music_snooze = true; g_music_manual = false; g_music_auto = false; g_music_open = false;
    nav_tf_dismiss_ui();
    g_home_lch_mode = true;
    if (g_portrait_on) leave_portrait();
    if (g_music_layer) lv_obj_add_flag(g_music_layer, LV_OBJ_FLAG_HIDDEN);
    apply_home_wallpaper(lv_screen_active());
}

static void launch_app_by_index(int slot) {
    if (slot < 0 || slot > 7) return;
    int id = LCH_IDS[slot]; // 桌面显示排序 → 功能语义 ID
    s_home_latch_ms = 0; // 用户主动点击桌面图标，解除回桌面锁存
    close_info_panel();
    if (id != 5) close_ai_page();
    if (id != 6) close_radio_page(true);
    if (id != 7) close_route_picker_page();
    if (id != 2) close_badge_page();
    if (id != 4) nav_settings_set(false);
    if (id != 7 && g_weather_open) close_weather_page();
    switch (id) {
    case 0: // 小智 AI
        go_xiaozhi_chat_now();
        break;
    case 1: // 音乐：纯手机/车机遥控显示（副屏喇叭不放歌）
        nav_tf_close_gallery();
        nav_tf_yield_to_phone();
        g_home_lch_mode = true;
        s_music_home_latch = false; s_music_push_open = false;
        g_music_snooze = false; g_music_manual = true; g_music_open = true; g_music_dirty = true;
        if (!g_portrait_on) enter_portrait();
        break;
    case 2: // 电子徽章（StopWatch 风格 6 槽位）
        open_badge_page();
        break;
    case 3: { // 导航
        close_music_now();
        g_home_lch_mode = true;
        s_nav_home_latch = false; s_nav_push_open = false;
        s_nav_manual_open = true;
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
    case 5: // AI / Agent 用量监控（替代传图传歌，上传网页仍保留在 :8080/upload）
        open_ai_page();
        break;
    case 6: // 本机 Wi-Fi 网络收音机（MicroMkr 布局）
        s_rad_home_latch = false;
        open_radio_page();
        break;
    case 7: // 天气详情页（实况/逐小时/降水/AQI/预警），与导航、选路彻底分离
        open_weather_page();
        break;
    }
}

static portMUX_TYPE s_call_mux = portMUX_INITIALIZER_UNLOCKED;
static char s_call_txt[96] = "";
static volatile bool s_call_dirty = false;
static uint32_t s_call_expire_ms = 0;

void nav_panel_set_call_banner(const char* txt, int len) {
    char tmp[96] = {0};
    if (txt && len > 0) {
        int n = len < 88 ? len : 88;
        while (n > 0 && ((uint8_t)txt[n - 1] & 0xC0) == 0x80) n--;
        memcpy(tmp, txt, (size_t)n);
        tmp[n] = '\0';
    }
    portENTER_CRITICAL(&s_call_mux);
    strncpy(s_call_txt, tmp, sizeof(s_call_txt) - 1);
    s_call_txt[sizeof(s_call_txt) - 1] = '\0';
    s_call_expire_ms = (tmp[0] && now_ms() != 0) ? (now_ms() + 60000u) : 0;
    portEXIT_CRITICAL(&s_call_mux);
    s_call_dirty = true;
}

static lv_obj_t* g_call_bar = nullptr;
static lv_obj_t* g_call_lbl = nullptr;
static void call_banner_tick(void) {
    uint32_t now = now_ms();
    char cur[96];
    portENTER_CRITICAL(&s_call_mux);
    strncpy(cur, s_call_txt, sizeof(cur) - 1); cur[sizeof(cur) - 1] = '\0';
    if (cur[0] && s_call_expire_ms != 0 && (int32_t)(now - s_call_expire_ms) > 0) {
        s_call_txt[0] = '\0';
        s_call_expire_ms = 0;
        cur[0] = '\0';
    }
    portEXIT_CRITICAL(&s_call_mux);

    static char s_shown[96] = "";
    if (strcmp(cur, s_shown) != 0) {
        strncpy(s_shown, cur, sizeof(s_shown) - 1); s_shown[sizeof(s_shown) - 1] = '\0';
        if (cur[0]) {
            lv_obj_t* scr = lv_screen_active();
            if (!g_call_bar) {
                g_call_bar = make_rect_simple(scr, 60, 6, 360, 34, 0xB91C1Cu, 17);
                moto_style_obj(g_call_bar, 0xB91C1Cu, 0xFFD23Fu, 2, 17);
                g_call_lbl = moto_make_cjk(g_call_bar, 6, 1, 348, 32, cur, 0xFFFFFFu, 0xB91C1Cu, true, true, nullptr, nullptr);
                lv_obj_remove_flag(g_call_bar, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
            } else {
                if (lv_obj_get_parent(g_call_bar) != scr) lv_obj_set_parent(g_call_bar, scr);
                lv_obj_set_pos(g_call_bar, 60, 6);
                lv_obj_set_size(g_call_bar, 360, 34);
            }
            set_label_if_changed(g_call_lbl, cur);
            lv_obj_remove_flag(g_call_bar, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_to_index(g_call_bar, -1);
        } else if (g_call_bar) {
            lv_obj_add_flag(g_call_bar, LV_OBJ_FLAG_HIDDEN);
        }
    } else if (g_call_bar && cur[0]) {
        static uint32_t s_cb_raise = 0;
        if (now - s_cb_raise > 500u) {
            s_cb_raise = now;
            if (lv_obj_get_parent(g_call_bar) == lv_screen_active()) lv_obj_move_to_index(g_call_bar, -1);
        }
    }
}

static void lch_poll_body(void) {
    int cmd = g_req_lch_cmd.exchange(0);
    if (cmd == 1) go_launcher_home();
    else if (cmd == 2) go_xiaozhi_chat_now();

    int app = g_req_lch_app.exchange(-1);
    if (app >= 0) {
        int slot = -1;
        for (int s = 0; s < 8; ++s) { if (LCH_IDS[s] == app) { slot = s; break; } }
        if (slot >= 0) launch_app_by_index(slot);
    }
    ai_ui_tick();
    radio_ui_tick();
    route_picker_tick();
    badge_tick();
    call_banner_tick();

    bool ev = g_req_chat_ev.exchange(false);
    if (ev && !g_portrait_on && !g_set_open && !g_music_open && !g_music_manual && !nav_tf_gallery_open() &&
        !g_rad_open && !g_rp_open && !g_bd_open && !g_weather_open && !g_weather_open &&
        !(g_info_layer && !lv_obj_has_flag(g_info_layer, LV_OBJ_FLAG_HIDDEN))) {
        go_xiaozhi_chat_now();
    }

    if (!g_portrait_on && g_xz_back_btn) {
        bool want_b = !g_home_lch_mode && !g_set_open && !g_rad_open && !g_rp_open && !g_bd_open &&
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
    s_home_latch_ms = 0;
    s_music_home_latch = false;
    s_music_push_open = false;
    g_music_snooze = false; g_music_manual = true; g_music_open = true; g_music_dirty = true;
}
void nav_music_close_all_bridge(void) {
    g_music_snooze = true; g_music_manual = false; g_music_auto = false; g_music_open = false; g_music_dirty = true;
}
void nav_music_send_phone_cmd_bridge(int cmd) {
    if (cmd >= 1 && cmd <= 4) nav_ble_send_music_cmd((uint8_t)cmd);
}
bool nav_music_phone_connected_bridge(void) {
    int c = 0;
    nav_ble_get_info(&c, nullptr, nullptr, nullptr, nullptr);
    return c != 0;
}


// 独立于 LVGL 任务的 UI 活性看门狗：一旦 UI 定时器线程因任何原因卡死超过 18 秒，自动软重启恢复
static void nav_ui_watchdog_task(void* arg) {
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(60000)); // 启动/网络激活/首次编译后给足 60s 宽限
    uint32_t last_hb = g_ui_hb;
    uint32_t still_ms = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(2000));
        uint32_t hb = g_ui_hb;
        if (hb != last_hb) {
            last_hb = hb;
            still_ms = 0;
        } else {
            still_ms += 2000;
        }
        if (still_ms >= 18000) {
            ESP_LOGE(TAG, "UI heartbeat stalled %u ms -> auto esp_restart()", (unsigned)still_ms);
            g_nav_rtc_reboot_tag = 1; g_nav_rtc_reboot_ms = (uint32_t)(esp_timer_get_time() / 1000); g_nav_rtc_reboot_pc = 0;
            vTaskDelay(pdMS_TO_TICKS(400));
            esp_restart();
        }
    }
}

static void nav_tcp_init_check_task(void* /*arg*/) {
    for (int i = 0; i < 30; ++i) {
        if (g_tcp_created) break;
        if (xTaskCreate(nav_tcp_task, "nav_tcp", 8192, nullptr, 5, nullptr) == pdPASS) {
            g_tcp_created = 2;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    vTaskDelete(nullptr);
}

static bool board_has_wifi_ip(void) {
    esp_netif_t* sn = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!sn) return false;
    esp_netif_ip_info_t info;
    memset(&info, 0, sizeof(info));
    if (esp_netif_get_ip_info(sn, &info) != ESP_OK) return false;
    return info.ip.addr != 0;
}

static void start_nav_tcp_once(void) {
    if (g_tcp_created > 0) return;
    BaseType_t ok = xTaskCreate(nav_tcp_task, "nav_tcp", 8192, nullptr, 5, nullptr);
    if (ok == pdPASS) g_tcp_created = 3;
    else {
        ok = xTaskCreate(nav_tcp_task, "nav_tcp", 8192, nullptr, 5, nullptr);
        if (ok == pdPASS) g_tcp_created = 1;
        else g_tcp_created = -1;
    }
}

// ---- v41.55 局域网服务自动发现（换 WiFi / 换电脑无需改固件）----
// UDP 8769：板子应答电脑/APP 的 "NAV_DISCOVER" -> "NAV_BOARD=http://<板IP>:8080"
// UDP 8768：板子每 20s 广播 "NAV_DISCOVER"，电脑端回 "NAV_SERVICE=http://<电脑IP>:8767/api/summary"
static void nav_lan_discover_task(void* /*arg*/) {
    while (!board_has_wifi_ip()) vTaskDelay(pdMS_TO_TICKS(1500));
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) { vTaskDelete(nullptr); return; }
    int on = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
    setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on));
    struct timeval tv = {0, 500000};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    struct sockaddr_in me;
    memset(&me, 0, sizeof(me));
    me.sin_family = AF_INET;
    me.sin_addr.s_addr = htonl(INADDR_ANY);
    me.sin_port = htons(8769);
    if (bind(fd, (struct sockaddr*)&me, sizeof(me)) != 0) { close(fd); vTaskDelete(nullptr); return; }

    struct sockaddr_in bcast;
    memset(&bcast, 0, sizeof(bcast));
    bcast.sin_family = AF_INET;
    bcast.sin_addr.s_addr = htonl(INADDR_BROADCAST);
    bcast.sin_port = htons(8768);

    uint32_t last_send = 0;
    while (true) {
        uint32_t now = now_ms();
        if (last_send == 0 || now - last_send >= 20000u) {
            last_send = now;
            const char* q = "NAV_DISCOVER";
            ssize_t sr = sendto(fd, q, strlen(q), 0, (struct sockaddr*)&bcast, sizeof(bcast));
            (void)sr;
        }
        struct sockaddr_in from;
        socklen_t flen = sizeof(from);
        char buf[256];
        int len = recvfrom(fd, buf, sizeof(buf) - 1, 0, (struct sockaddr*)&from, &flen);
        if (len <= 0) continue;
        buf[len] = '\0';
        if (strncmp(buf, "NAV_DISCOVER", 12) == 0) {
            esp_netif_t* netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
            esp_netif_ip_info_t ipinfo;
            if (netif && esp_netif_get_ip_info(netif, &ipinfo) == ESP_OK && ipinfo.ip.addr != 0) {
                char rep[160];
                uint32_t a = (uint32_t)ipinfo.ip.addr;
                int n = snprintf(rep, sizeof(rep), "NAV_BOARD=http://%u.%u.%u.%u:8080",
                                 (unsigned)(a & 0xFF), (unsigned)((a >> 8) & 0xFF),
                                 (unsigned)((a >> 16) & 0xFF), (unsigned)((a >> 24) & 0xFF));
                if (n > 0 && n < (int)sizeof(rep)) {
                    ssize_t rr = sendto(fd, rep, n, 0, (struct sockaddr*)&from, sizeof(from));
                    (void)rr;
                }
            }
        } else if (strncmp(buf, "NAV_SERVICE=", 12) == 0) {
            char u[160];
            int n = snprintf(u, sizeof(u), "%.159s", buf + 12);
            while (n > 0 && (u[n - 1] == '\n' || u[n - 1] == '\r' || u[n - 1] == ' ' || u[n - 1] == '\t')) u[--n] = '\0';
            if (n > 10 && strncmp(u, "http://", 7) == 0 && strcmp(g_ai_url, u) != 0) {
                snprintf(g_ai_url, sizeof(g_ai_url), "%s", u);
                Settings st("nav_ui", true);
                st.SetString("ai_url", g_ai_url);
                ESP_LOGI(TAG, "lan discover: ai_url -> %s", g_ai_url);
            }
            last_send = now_ms() - 19000u;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static wifi_ap_record_t s_rescue_aps[32];
static wifi_config_t s_rescue_cfg;

// ---------------------------------------------------------------------------
// 一劳永逸定位与天气自更新守护：
//  - 普通 WiFi：板子自己通过 ipwho.is(lang=zh-CN) 拿中文城市+经纬度，Open-Meteo 拉天气，不依赖手机。
//  - 手机热点：优先信手机 APP 用 GPS/北斗反查后通过 BLE/WiFi 推来的中文 loc（10 分钟保护窗口）；
//    若切了热点且手机 10 分钟未推位置，板子用热点公网 IP 反查中文城市兜底。
//  - SSID 变化（家 WiFi <-> 热点）立即触发重新定位；外部天气 10 分钟内未推则板子自动拉 Open-Meteo。
//  - 严格简体中文（拒绝纯拼音/英文 loc），全在 PSRAM 栈上跑，只在待命(idle)态发 HTTPS，不写 NVS。
// ---------------------------------------------------------------------------
static char* https_get_psram(const char* url, int timeout_ms, size_t* out_len) {
    if (out_len) *out_len = 0;
    const size_t cap = 16384;
    char* buf = (char*)heap_caps_malloc(cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) return nullptr;
    auto net = Board::GetInstance().GetNetwork();
    if (!net) { heap_caps_free(buf); return nullptr; }
    auto http = net->CreateHttp(0);
    if (!http) { heap_caps_free(buf); return nullptr; }
    http->SetTimeout(timeout_ms);
    http->SetKeepAlive(false);
    http->SetHeader("User-Agent", "Nav35B-FW/1.0");
    http->SetHeader("Accept-Encoding", "identity");
    http->SetHeader("Connection", "close");
    bool ok = false;
    size_t total = 0;
    if (http->Open("GET", url)) {
        auto sc = http->GetStatusCode();
        if (sc && *sc == 200) {
            while (total + 1 < cap) {
                auto r = http->Read(buf + total, cap - 1 - total);
                if (!r || *r <= 0) break;
                total += (size_t)(*r);
            }
            ok = total > 0;
        } else {
            ESP_LOGW(TAG, "loc/wx http status fail: %s", url);
        }
    } else {
        ESP_LOGW(TAG, "loc/wx http open fail: %s", url);
    }
    http->Close();
    if (!ok) { heap_caps_free(buf); return nullptr; }
    buf[total] = '\0';
    if (out_len) *out_len = total;
    return buf;
}

static void board_ip_district_fetch(float lat, float lon) {
    if (lat == 0.0f && lon == 0.0f) return;
    char url[320];
    snprintf(url, sizeof(url),
             "https://api.bigdatacloud.net/data/reverse-geocode-client?latitude=%.5f&longitude=%.5f&localityLanguage=zh-Hans",
             lat, lon);
    char* body = https_get_psram(url, 8000, nullptr);
    if (!body) return;
    char city[32] = {0}, loc[32] = {0}, prov[32] = {0};
    json_get_str(body, "city", city, sizeof(city));
    json_get_str(body, "locality", loc, sizeof(loc));
    json_get_str(body, "principalSubdivision", prov, sizeof(prov));
    heap_caps_free(body);
    utf8_trim_partial(city); utf8_trim_partial(loc); utf8_trim_partial(prov);
    if (!str_has_cjk(city) && !str_has_cjk(loc)) return;
    char full[48] = {0};
    if (str_has_cjk(city) && str_has_cjk(loc) && strcmp(city, loc) != 0) {
        if (strstr(city, loc) != nullptr) snprintf(full, sizeof(full), "%.24s", city);
        else snprintf(full, sizeof(full), "%.15s%.15s", city, loc); // 各限15字节，避免 -Wformat-truncation
    } else {
        snprintf(full, sizeof(full), "%.24s", str_has_cjk(city) ? city : loc);
    }
    if (!str_has_cjk(full)) return;
    portENTER_CRITICAL(&g_w_lock);
    snprintf(g_w.loc, sizeof(g_w.loc), "%.24s", full);
    utf8_trim_partial(g_w.loc);
    g_w.lmk[0] = '\0';
    memcpy(s_wloc_src, "ip", 3);
    portEXIT_CRITICAL(&g_w_lock);
    ESP_LOGI(TAG, "ip district ok: %s", g_w.loc);
}

static float json_arr_float_at(const char* arr, int idx, float def) {
    if (!arr || *arr != '[') return def;
    const char* p = arr + 1;
    for (int i = 0; i <= idx; ++i) {
        while (*p == ' ' || *p == ',' || *p == '\n' || *p == '\r' || *p == '\t') ++p;
        if (*p == ']' || *p == '\0' || *p == '"') return def;
        char* e = nullptr;
        float v = strtof(p, &e);
        if (e == p) return def;
        if (i == idx) return v;
        p = e;
    }
    return def;
}

static bool board_ip_geolocate(bool apply_loc, char* city_out, size_t city_cap) {
    size_t blen = 0;
    char* body = https_get_psram("https://ipwho.is/?lang=zh-CN", 10000, &blen);
    if (!body) return false;
    float lat = json_get_float(body, "latitude", 0.0f);
    float lon = json_get_float(body, "longitude", 0.0f);
    char city[32] = {0};
    json_get_str(body, "city", city, sizeof(city));
    utf8_trim_partial(city);
    heap_caps_free(body);
    if (!str_has_cjk(city) || (lat == 0.0f && lon == 0.0f)) {
        ESP_LOGW(TAG, "ip geo non-cjk or zero coord: %s", city);
        return false;
    }
    size_t L = strlen(city);
    if (L > 6 && L >= 3 && strcmp(city + L - 3, "市") == 0) city[L - 3] = '\0'; // 成都市->成都
    // apply=false（手机 APP 地名权威）时绝不覆盖 s_self_lat/lon，防止地名取手机、坐标/海拔却取 IP 的两地拼接
    if (apply_loc || (s_self_lat == 0.0f && s_self_lon == 0.0f)) {
        s_self_lat = lat;
        s_self_lon = lon;
    }
    if (city_out && city_cap > 0) { snprintf(city_out, city_cap, "%s", city); }
    if (apply_loc) {
        portENTER_CRITICAL(&g_w_lock);
        snprintf(g_w.loc, sizeof(g_w.loc), "%.21s", city);
        utf8_trim_partial(g_w.loc);
        g_w.lmk[0] = '\0';
        memcpy(s_wloc_src, "ip", 3);
        portEXIT_CRITICAL(&g_w_lock);
        board_ip_district_fetch(lat, lon); // 补「地级市+区/县」，不覆盖手机 APP 推送地名
    }
    ESP_LOGI(TAG, "ip geo ok: %s (%.4f,%.4f) apply=%d", city, lat, lon, (int)apply_loc);
    return true;
}

static void wmo_to_cond_icon(int code, bool is_day, const char** cond_out, int* icon_out) {
    const char* c = "多云"; int ic = is_day ? 2 : 3;
    switch (code) {
        case 0: c = "晴"; ic = is_day ? 0 : 1; break;
        case 1: c = "少云"; ic = is_day ? 2 : 1; break;
        case 2: c = "多云"; ic = 2; break;
        case 3: c = "阴"; ic = 3; break;
        case 45: case 48: c = "雾"; ic = 4; break;
        case 51: case 53: case 55: c = "毛毛雨"; ic = 5; break;
        case 56: case 57: case 66: case 67: c = "冻雨"; ic = 5; break;
        case 61: case 80: c = "小雨"; ic = 5; break;
        case 63: c = "中雨"; ic = 5; break;
        case 65: case 81: case 82: c = "大雨"; ic = 5; break;
        case 71: case 85: c = "小雪"; ic = 7; break;
        case 73: c = "中雪"; ic = 7; break;
        case 75: case 86: c = "大雪"; ic = 7; break;
        case 77: c = "雪粒"; ic = 7; break;
        case 95: c = "雷暴"; ic = 6; break;
        case 96: case 99: c = "雷雨冰雹"; ic = 6; break;
        default: if (code >= 50 && code < 70) { c = "降雨"; ic = 5; } break;
    }
    *cond_out = c; *icon_out = ic;
}

// 手机 APP 推送天气时不覆盖其天气/地名，仅按当前经纬度补拉地形海拔（坐标移动或超 30 分钟允许重拉）
static void board_self_elevation_fetch(float lat, float lon) {
    if (lat == 0.0f && lon == 0.0f) return;
    char url[384];
    snprintf(url, sizeof(url),
             "https://api.open-meteo.com/v1/forecast?latitude=%.4f&longitude=%.4f&current=temperature_2m&forecast_days=1",
             lat, lon);
    char* body = https_get_psram(url, 9000, nullptr);
    if (!body) return;
    float elev_f = json_get_float(body, "elevation", -99999.0f);
    if (elev_f > -1000.0f && elev_f < 9000.0f) {
        s_wx_elev_m = (int)lroundf(elev_f);
        s_wx_elev_ok = true;
        s_wx_elev_ms = now_ms();
        s_wx_elev_lat = lat;
        s_wx_elev_lon = lon;
        ESP_LOGI(TAG, "elev-only ok: %d m (%.4f,%.4f)", s_wx_elev_m, lat, lon);
    }
    heap_caps_free(body);
}

static bool board_self_weather_fetch(float lat, float lon) {
    if (lat == 0.0f && lon == 0.0f) return false;
    char url[512];
    snprintf(url, sizeof(url),
             "https://api.open-meteo.com/v1/forecast?latitude=%.4f&longitude=%.4f"
             "&current=temperature_2m,relative_humidity_2m,apparent_temperature,is_day,precipitation,weather_code,wind_speed_10m,wind_direction_10m,surface_pressure"
             "&daily=temperature_2m_max,temperature_2m_min,weather_code&forecast_days=6&timezone=auto", lat, lon);
    char* body = https_get_psram(url, 12000, nullptr);
    if (!body) return false;
    const char* cp = find_val(body, "current");
    if (!cp || *cp != '{') { heap_caps_free(body); return false; }
    float t = json_get_float(cp, "temperature_2m", 20.0f);
    float feels = json_get_float(cp, "apparent_temperature", t);
    int hum = json_get_int(cp, "relative_humidity_2m", 50);
    int is_day = json_get_int(cp, "is_day", 1);
    float prec = json_get_float(cp, "precipitation", 0.0f);
    int wcode = json_get_int(cp, "weather_code", 2);
    float wkmh = json_get_float(cp, "wind_speed_10m", 0.0f);
    int wdeg = json_get_int(cp, "wind_direction_10m", 0);
    int pres = (int)(json_get_float(cp, "surface_pressure", 1013.0f) + 0.5f);
    float tmax = t, tmin = t;
    const char* dp = find_val(body, "daily");
    if (dp && *dp == '{') {
        const char* p1 = find_val(dp, "temperature_2m_max");
        const char* p2 = find_val(dp, "temperature_2m_min");
        if (p1 && *p1 == '[') tmax = strtof(p1 + 1, nullptr);
        if (p2 && *p2 == '[') tmin = strtof(p2 + 1, nullptr);
    }
    {
        float elev_f = json_get_float(body, "elevation", -99999.0f);
        if (elev_f > -1000.0f && elev_f < 9000.0f) {
            s_wx_elev_m = (int)lroundf(elev_f);
            s_wx_elev_ok = true;
            s_wx_elev_ms = now_ms();
            s_wx_elev_lat = lat;
            s_wx_elev_lon = lon;
        }
    }
    heap_caps_free(body);

    const char* cnd = "多云"; int wic = 2;
    wmo_to_cond_icon(wcode, is_day == 1, &cnd, &wic);

    WeatherState nw;
    portENTER_CRITICAL(&g_w_lock);
    nw = g_w;
    portEXIT_CRITICAL(&g_w_lock);
    nw.valid = true;
    nw.upd_ms = now_ms();
    nw.temp_c10 = (int16_t)lroundf(t * 10.0f);
    nw.feels_c10 = (int16_t)lroundf(feels * 10.0f);
    nw.high_c10 = (int16_t)lroundf(tmax * 10.0f);
    nw.low_c10 = (int16_t)lroundf(tmin * 10.0f);
    nw.daily_mode = false;
    // 未来 5 天（明天起）最高温 + 图标，填入 1/3 页底部 5 格，杜绝全 0°/空图标
    if (dp && *dp == '{') {
        const char* dmax = find_val(dp, "temperature_2m_max");
        const char* dcode = find_val(dp, "weather_code");
        if (dmax && *dmax == '[' && dcode && *dcode == '[') {
            for (int i = 0; i < 5; ++i) {
                float mx = json_arr_float_at(dmax, i + 1, t);
                int wc = (int)lroundf(json_arr_float_at(dcode, i + 1, 2.0f));
                const char* dc = nullptr; int dic = 2;
                wmo_to_cond_icon(wc, true, &dc, &dic);
                nw.h_hour[i] = i + 1;
                nw.h_temp_c10[i] = (int16_t)lroundf(mx * 10.0f);
                nw.h_icon[i] = dic;
                nw.h_prob[i] = 0;
            }
            nw.daily_mode = true;
        }
    }
    nw.humidity = hum < 0 ? 0 : (hum > 100 ? 100 : hum);
    nw.wind_ms10 = (int16_t)lroundf(wkmh * 10.0f / 3.6f);
    nw.wind_deg = (uint16_t)((wdeg % 360 + 360) % 360);
    nw.pressure_hpa = (uint16_t)pres;
    nw.precip_mm10 = (uint16_t)lroundf(prec * 10.0f);
    nw.icon = wic;
    snprintf(nw.cond, sizeof(nw.cond), "%s", cnd);
    if (!str_has_cjk(nw.loc)) {
        // 尚无中文地名时先用坐标对应的城市兜底（下一次 geo 循环也会补）
        snprintf(nw.loc, sizeof(nw.loc), "当前位置");
    }
    nw.lmk[0] = '\0';
    commit_weather_state(nw);

    // AQI 单独拉（独立容错，失败不影响主天气）
    snprintf(url, sizeof(url),
             "https://air-quality-api.open-meteo.com/v1/air-quality?latitude=%.4f&longitude=%.4f"
             "&current=us_aqi,pm2_5,pm10&timezone=auto", lat, lon);
    char* ab = https_get_psram(url, 8000, nullptr);
    if (ab) {
        const char* ac = find_val(ab, "current");
        if (ac && *ac == '{') {
            int aqi = (int)(json_get_float(ac, "us_aqi", -1.0f) + 0.5f);
            portENTER_CRITICAL(&g_w_lock);
            if (aqi >= 0) g_w.aqi = aqi;
            g_w.pm25 = (uint16_t)(json_get_float(ac, "pm2_5", 0.0f) + 0.5f);
            g_w.pm10 = (uint16_t)(json_get_float(ac, "pm10", 0.0f) + 0.5f);
            portEXIT_CRITICAL(&g_w_lock);
            if (g_map) g_map_dirty = true;
        }
        heap_caps_free(ab);
    }
    ESP_LOGI(TAG, "self weather ok: %s %d.%dC hum=%d", cnd, nw.temp_c10 / 10, abs(nw.temp_c10 % 10), hum);
    return true;
}

static void nav_loc_weather_task(void* /*arg*/) {
    uint32_t last_geo_try = 0, last_wx_try = 0, last_elev_try = 0;
    char last_ssid[33] = {0};
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(4000));
        uint32_t now = now_ms();
        if (now < 25000) continue; // 前 25 秒留给配网/MQTT/OTA 稳定
        if (!board_has_wifi_ip()) continue;
        bool force = s_force_self_wx;
        if (force) s_force_self_wx = false;
        if (!force && Application::GetInstance().GetDeviceState() != kDeviceStateIdle) continue;

        wifi_config_t wc; memset(&wc, 0, sizeof(wc));
        char cur_ssid[33] = {0};
        if (esp_wifi_get_config(WIFI_IF_STA, &wc) == ESP_OK) {
            memcpy(cur_ssid, wc.sta.ssid, 32); cur_ssid[32] = '\0';
        }
        bool ssid_changed = (cur_ssid[0] != '\0' && strcmp(cur_ssid, last_ssid) != 0);
        if (ssid_changed) {
            memcpy(last_ssid, cur_ssid, 33);
            if (!force) last_geo_try = 0;
        }

        bool app_fresh = (s_app_loc_ms != 0 && (now - s_app_loc_ms) < 10 * 60 * 1000u);
        if (force) s_app_loc_ms = 0; // 手动 /wfix 强制以 IP 反查结果覆盖一次
        app_fresh = (s_app_loc_ms != 0 && (now - s_app_loc_ms) < 10 * 60 * 1000u);
        bool geo_due = force || ssid_changed || s_self_lat == 0.0f || (now - last_geo_try > 10 * 60 * 1000u);
        if (geo_due && (now - last_geo_try > 45000u || force)) {
            last_geo_try = now;
            bool apply = force || !app_fresh;
            board_ip_geolocate(apply, nullptr, 0);
        }

        now = now_ms();
        bool elev_moved = (s_wx_elev_lat != 0.0f || s_wx_elev_lon != 0.0f)
            && (fabsf(s_self_lat - s_wx_elev_lat) > 0.02f || fabsf(s_self_lon - s_wx_elev_lon) > 0.02f);
        bool elev_stale = !s_wx_elev_ok || elev_moved || (s_wx_elev_ms != 0 && now - s_wx_elev_ms > 30 * 60 * 1000u);
        // 手机刚推过天气海拔（10分钟内）时以手机同源海拔为准，板端不另拉 IP 地形海拔
        bool app_elev_fresh = (s_wx_elev_ms != 0 && now - s_wx_elev_ms < 10 * 60 * 1000u && app_fresh);
        if (elev_stale && !app_elev_fresh && (s_self_lat != 0.0f || s_self_lon != 0.0f)
            && (last_elev_try == 0 || now - last_elev_try > 120000u || force)) {
            last_elev_try = now;
            board_self_elevation_fetch(s_self_lat, s_self_lon);
        }
        bool ext_wx_fresh = (s_ext_wx_ms != 0 && (now - s_ext_wx_ms) < 10 * 60 * 1000u);
        bool wx_due = (!g_w.valid || now - last_wx_try > 15 * 60 * 1000u) || (force && !ext_wx_fresh);
        if (wx_due && (last_wx_try == 0 || now - last_wx_try > 60000u || force)) {
            if (s_self_lat != 0.0f || s_self_lon != 0.0f) {
                last_wx_try = now;
                board_self_weather_fetch(s_self_lat, s_self_lon);
            }
        }
    }
}

static void nav_net_bootstrap_task(void* /*arg*/) {
    static bool s_lw_started = false;
    if (!s_lw_started) {
        s_lw_started = true;
        BaseType_t lw_ok = xTaskCreateWithCaps(nav_loc_weather_task, "loc_wx", 16384, nullptr, 3, nullptr, MALLOC_CAP_SPIRAM);
        if (lw_ok != pdPASS) ESP_LOGW(TAG, "loc_wx task create failed");
        if (xTaskCreate(nav_lan_discover_task, "lan_disc", 4096, nullptr, 3, nullptr) != pdPASS) {
            ESP_LOGW(TAG, "lan_disc task create failed");
        }
    }
    uint32_t down_ms = 0;
    uint32_t last_ms = now_ms();
    while (true) {
        uint32_t now = now_ms();
        uint32_t dt = now - last_ms;
        last_ms = now;
        if (dt > 60000) dt = 60000;

        if (board_has_wifi_ip()) {
            down_ms = 0;
            if (g_tcp_created <= 0) {
                start_nav_tcp_once();
                if (g_tcp_created > 0) g_nav_init_stage = 10; // HTTP started after WiFi IP acquired
            }
            DeviceState ds = Application::GetInstance().GetDeviceState();
            if (ds == kDeviceStateStarting || ds == kDeviceStateWifiConfiguring) {
                Application::GetInstance().NotifyExternalNetworkConnected();
            }
        } else {
            down_ms += dt;
            // 宽限 35 秒让小智原生 WifiStation 自己连；超时就接管做干净直连，避免它无限 connecting 循环饿死 BLE
            if (down_ms > 35000) {
                down_ms = 0;
                g_nav_init_stage = 20; // rescue started
                WifiManager::GetInstance().StopStation();
                if (WifiManager::GetInstance().IsConfigMode()) WifiManager::GetInstance().StopConfigAp();
                vTaskDelay(pdMS_TO_TICKS(400));

                esp_netif_t* sn = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
                if (!sn) sn = esp_netif_create_default_wifi_sta();
                esp_wifi_set_mode(WIFI_MODE_STA);
                esp_wifi_start();
                vTaskDelay(pdMS_TO_TICKS(300));
                esp_wifi_disconnect();

                // 阻塞扫描一次（此时没有任何正在进行的连接，绝不会返回 ESP_ERR_WIFI_STATE）
                wifi_scan_config_t sc;
                memset(&sc, 0, sizeof(sc));
                sc.scan_type = WIFI_SCAN_TYPE_ACTIVE;
                sc.show_hidden = true;
                esp_wifi_scan_start(&sc, true);
                uint16_t apn = 0;
                esp_wifi_scan_get_ap_num(&apn);
                if (apn > 32) apn = 32;
                if (apn > 0) esp_wifi_scan_get_ap_records(&apn, s_rescue_aps);

                auto ssid_list = SsidManager::GetInstance().GetSsidList();
                // 候选队列：优先选扫描到信号最强的已存热点；扫不到则按已存顺序尝试
                std::string cand_ssid[8];
                std::string cand_pass[8];
                int cand_auth[8];
                int nc = 0;
                for (int k = 0; k < (int)ssid_list.size() && nc < 8; ++k) {
                    const char* target = ssid_list[k].ssid.c_str();
                    bool found = false;
                    int best_rssi = -200;
                    for (int a = 0; a < (int)apn; ++a) {
                        if (strcmp((const char*)s_rescue_aps[a].ssid, target) == 0 && s_rescue_aps[a].rssi > best_rssi) {
                            found = true; best_rssi = s_rescue_aps[a].rssi;
                        }
                    }
                    if (found) { cand_ssid[nc] = ssid_list[k].ssid; cand_pass[nc] = ssid_list[k].password; cand_auth[nc] = 1; nc++; }
                }
                // 未在扫描结果里的已存热点也放到后面兜底
                for (int k = 0; k < (int)ssid_list.size() && nc < 8; ++k) {
                    bool dup = false;
                    for (int q = 0; q < nc; ++q) if (cand_ssid[q] == ssid_list[k].ssid) dup = true;
                    if (!dup) { cand_ssid[nc] = ssid_list[k].ssid; cand_pass[nc] = ssid_list[k].password; cand_auth[nc] = 1; nc++; }
                }

                for (int c = 0; c < nc && c < 4; ++c) {
                    if (board_has_wifi_ip()) break;
                    memset(&s_rescue_cfg, 0, sizeof(s_rescue_cfg));
                    snprintf((char*)s_rescue_cfg.sta.ssid, sizeof(s_rescue_cfg.sta.ssid), "%s", cand_ssid[c].c_str());
                    snprintf((char*)s_rescue_cfg.sta.password, sizeof(s_rescue_cfg.sta.password), "%s", cand_pass[c].c_str());
                    s_rescue_cfg.sta.channel = 0; // 全信道搜索，绝不锁死单信道
                    s_rescue_cfg.sta.bssid_set = false;
                    s_rescue_cfg.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
                    s_rescue_cfg.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
                    s_rescue_cfg.sta.threshold.authmode = cand_pass[c].empty() ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
                    s_rescue_cfg.sta.failure_retry_cnt = 2;
                    esp_wifi_disconnect();
                    esp_wifi_set_config(WIFI_IF_STA, &s_rescue_cfg);
                    if (esp_wifi_connect() != ESP_OK) continue;

                    uint32_t t0 = now_ms();
                    while (now_ms() - t0 < 15000) {
                        vTaskDelay(pdMS_TO_TICKS(500));
                        if (board_has_wifi_ip()) break;
                    }
                    if (board_has_wifi_ip()) {
                        g_nav_init_stage = 21; // rescue got IP
                        Application::GetInstance().NotifyExternalNetworkConnected();
                        break;
                    }
                    esp_wifi_disconnect();
                }
                down_ms = 0;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

extern "C" void nav_diag_get_ring(uint32_t* out_words);

extern "C" void nav_panel_ble_trace_query(void) {
    static uint32_t w[193];
    memset(w, 0, sizeof(w));
    nav_diag_get_ring(w);
    uint16_t steps[64];
    uint16_t frees[64];
    uint16_t args[64];
    int n = 0;
    for (int k = 0; k < 64; ++k) {
        uint32_t m = w[1 + k * 3 + 0];
        if ((m & 0xFFFF0000u) != 0xA5000000u) continue;
        steps[n] = (uint16_t)(m & 0xFFFFu);
        uint32_t fb = w[1 + k * 3 + 2];
        frees[n] = (uint16_t)(fb / 1024u > 65535u ? 65535u : fb / 1024u);
        args[n] = (uint16_t)(w[1 + k * 3 + 1] & 0xFFFFu);
        n++;
    }
    int npk = (n + 7) / 8;
    for (int p = 0; p < npk; ++p) {
        uint8_t pb[50];
        memset(pb, 0, sizeof(pb));
        pb[0] = (uint8_t)(0xC0 | (p & 0x3F));
        pb[1] = (uint8_t)npk;
        for (int k = 0; k < 8; ++k) {
            int idx = p * 8 + k;
            if (idx >= n) break;
            uint8_t* e = pb + 2 + k * 6;
            e[0] = (uint8_t)(steps[idx] & 0xff); e[1] = (uint8_t)(steps[idx] >> 8);
            e[2] = (uint8_t)(frees[idx] & 0xff); e[3] = (uint8_t)(frees[idx] >> 8);
            e[4] = (uint8_t)(args[idx] & 0xff); e[5] = (uint8_t)(args[idx] >> 8);
        }
        nav_ble_send_trace_payload(pb, 50);
        vTaskDelay(pdMS_TO_TICKS(4));
    }
}

void nav_panel_init(void) {
    xTaskCreate(nav_ui_watchdog_task, "nav_ui_wd", 2048, nullptr, 4, nullptr);
    setenv("TZ", "CST-8", 1);
    tzset();
    esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "ntp.aliyun.com");
    esp_sntp_setservername(1, "time.cloudflare.com");
    esp_sntp_setservername(2, "pool.ntp.org");
    esp_sntp_init();

    (void)esp_event_handler_instance_register(WIFI_EVENT, WIFI_EVENT_SCAN_DONE, on_wifi_scan_done, nullptr, nullptr);
    g_nav_mux = xSemaphoreCreateMutex();
    g_map_mux = xSemaphoreCreateMutex();
    memset(&g_nav, 0, sizeof(g_nav));
    g_map = (MapScene*)heap_caps_calloc(1, sizeof(MapScene), MALLOC_CAP_SPIRAM);
    if (g_map) g_map->mpp = 2.2f;
    g_nav_init_stage = 1;

    // 保持 v40.3 已实测稳定通过的原始启动顺序：LVGL 定时器创建 -> MCP 注册 -> nav_tcp 任务
    lvgl_port_lock(portMAX_DELAY);
    lv_timer_t* bt = lv_timer_create(build_layer, 1000, nullptr);
    lv_timer_set_repeat_count(bt, 1);
    lv_timer_create(nav_poll, 150, nullptr);
    lv_timer_create(touch_poll, 50, nullptr);
    lv_timer_create(weather_poll, 120, nullptr);
    lv_timer_create(dash_poll, 100, nullptr);
    lv_timer_create(music_live_poll, 100, nullptr);
    lv_timer_create(settings_poll, 500, nullptr);
    lvgl_port_unlock();
    g_lvgl_timers_ok = 1;
    g_nav_init_stage = 3;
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
            s_nav_home_latch = false; s_nav_push_open = false;
            s_nav_manual_open = true; // 用户语音明确“打开导航”属于主动命令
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
            s_nav_manual_open = false;
            clear_map_scene();
            nav_set(d);
            ESP_LOGI(TAG, "nav: mcp stop");
            return std::string("已退出导航。");
        });


    nav_diag_mark(20, 1);
    g_nav_init_stage = 4;
    // HTTP 服务延后到 WiFi 拿到 IP 后由 net_bootstrap 拉起，避免启动期占用内部 SRAM 栈挤占 WiFi/BLE
    g_nav_init_done = 1;
    xTaskCreate(nav_net_bootstrap_task, "nav_net_boot", 4096, nullptr, 5, nullptr);
    nav_diag_mark(24, 0);
    nav_tf_init();
    nav_diag_mark(25, 0);
    ESP_LOGI(TAG, "nav panel initialized");
}
