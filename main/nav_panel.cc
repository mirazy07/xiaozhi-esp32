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

#include <lvgl.h>
#include <esp_lvgl_port.h>
#include "esp_log.h"
#include "esp_system.h"
#include "esp_heap_caps.h"
#include "esp_wifi.h"
#include "esp_netif.h"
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

LV_FONT_DECLARE(font_noto_sans_basic_14_1);
LV_FONT_DECLARE(font_noto_sans_basic_20_4);

#define TAG "nav_panel"

#define NAV_PORT         8080
#define NAV_TIMEOUT_MS   25000      // 非 manual 推送超过 25 秒自动收起
#define NAV_W            320        // 导航竖屏画布宽
#define NAV_H            480        // 导航竖屏画布高
#define HOME_W           480        // 主页横屏画布宽
#define HOME_H           320        // 主页横屏画布高

#define MAP_W            296
#define MAP_H            154
#define MAP_MAX_ROADS    48
#define MAP_MAX_PTS      56
#define MAP_MAX_ROUTE    256

static uint16_t rgb565(int r, int g, int b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
static uint16_t g_col_bg;
static uint16_t g_col_mapbg;
static uint16_t g_col_white;
static uint16_t g_col_blue;
static uint16_t g_col_grey1;
static uint16_t g_col_grey2;
static uint16_t g_col_grey3;
static uint16_t g_col_grey4;

static void init_colors() {
    g_col_bg    = rgb565(11, 14, 20);
    g_col_mapbg = rgb565(16, 23, 34);
    g_col_white = rgb565(245, 247, 250);
    g_col_blue  = rgb565(77, 163, 255);
    g_col_grey1 = rgb565(40, 53, 74);
    g_col_grey2 = rgb565(58, 75, 102);
    g_col_grey3 = rgb565(75, 93, 122);
    g_col_grey4 = rgb565(91, 110, 140);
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
static lv_obj_t* g_phrase      = nullptr;
static lv_obj_t* g_road_canvas = nullptr;
static uint8_t*  g_road_buf    = nullptr;
static int       g_road_stride_px = 200;
static lv_obj_t* g_digits[4]   = {nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* g_val[4]      = {nullptr, nullptr, nullptr, nullptr};
static lv_obj_t* g_ip_label    = nullptr;
static lv_obj_t* g_map_canvas  = nullptr;
static uint8_t*  g_map_buf     = nullptr;
static int       g_map_stride_px = MAP_W;
static lv_obj_t* g_tip_pill    = nullptr;

static bool      g_ready       = false;
static bool      g_portrait_on = false;
static int       g_last_arrow  = -1;
static int       g_last_dist   = -999999;
static char      g_shown_road[96] = "";
static int       g_last_ti_phrase = -1;

// 地图缩放/平移状态
static float     g_zoom        = 1.0f;    // 在 mpp 基础上的额外缩放倍率 0.4..5.0
static float     g_pan_x       = 0.0f;
static float     g_pan_y       = 0.0f;
static bool      g_map_dirty   = true;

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
    xSemaphoreTake(g_nav_mux, portMAX_DELAY);
    g_nav = d;
    xSemaphoreGive(g_nav_mux);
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

static int draw_cjk_text(uint16_t* base, int stride_px, int max_x, int canvas_h,
                         int x, int y, const char* utf8, uint16_t color, bool do_draw) {
    const char* p = utf8;
    int pen_x = x;
    while (*p) {
        uint32_t cp = utf8_next(&p);
        if (cp < 32) continue;
        if (pen_x >= max_x - 6) break;
        const NavGlyph* g = find_glyph((uint16_t)cp);
        if (!g) { pen_x += 10; continue; }
        if (do_draw && g->w > 0 && g->h > 0) {
            int bytes_per_row = (g->w + 1) >> 1;
            for (int gy = 0; gy < g->h; gy++) {
                int py = y + g->oy + gy;
                if (py < 0 || py >= canvas_h) continue;
                uint16_t* row = base + py * stride_px;
                const uint8_t* src = NAV_GLYPH_DATA + g->off + gy * bytes_per_row;
                for (int gx = 0; gx < g->w; gx++) {
                    int px = pen_x + gx;
                    if (px < 0 || px >= max_x) continue;
                    uint8_t byte = src[gx >> 1];
                    int a = (gx & 1) ? (byte & 0x0F) : (byte >> 4);
                    if (a > 0) blend_px(row, px, color, a);
                }
            }
        }
        pen_x += g->adv;
    }
    return pen_x - x;
}

// ---------------------------------------------------------------------------
// 地图矢量线光栅器：直接写 canvas 像素（整数 Bresenham + 圆盘笔刷，抗锯齿无依赖）
// ---------------------------------------------------------------------------
static void plot_disc(uint16_t* base, int stride, int w, int h, int cx, int cy, int r, uint16_t col) {
    for (int dy = -r; dy <= r; dy++) {
        int py = cy + dy;
        if (py < 0 || py >= h) continue;
        uint16_t* row = base + py * stride;
        for (int dx = -r; dx <= r; dx++) {
            int px = cx + dx;
            if (px < 0 || px >= w) continue;
            if (dx * dx + dy * dy <= r * r + 1) row[px] = col;
        }
    }
}

static uint8_t outcode(int x, int y, int w, int h) {
    uint8_t c = 0;
    if (x < 0) c |= 1; else if (x >= w) c |= 2;
    if (y < 0) c |= 4; else if (y >= h) c |= 8;
    return c;
}

static void draw_segment(uint16_t* base, int stride, int w, int h,
                         int x0, int y0, int x1, int y1, int r, uint16_t col) {
    // Cohen-Sutherland 同侧快速剔除（允许略微画出裁剪框边缘）
    int m = 64;
    uint8_t c0 = outcode(x0, y0, w, h), c1 = outcode(x1, y1, w, h);
    (void)c0; (void)c1;
    // 仅当两端都在同侧远处时剔除，避免放大后长跨线段被误裁
    bool far = (x0 < -m && x1 < -m) || (x0 >= w + m && x1 >= w + m) ||
               (y0 < -m && y1 < -m) || (y0 >= h + m && y1 >= h + m);
    if (far) return;
    int dx = abs(x1 - x0), dy = abs(y1 - y0);
    int sx = (x0 < x1) ? 1 : -1, sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;
    int guard = 0;
    while (guard++ < 4000) {
        plot_disc(base, stride, w, h, x0, y0, r, col);
        if (x0 == x1 && y0 == y1) break;
        int e2 = err * 2;
        if (e2 > -dy) { err -= dy; x0 += sx; }
        if (e2 < dx)  { err += dx; y0 += sy; }
    }
}

static void fill_tri(uint16_t* base, int stride, int w, int h,
                     int x0, int y0, int x1, int y1, int x2, int y2, uint16_t col) {
    int minx = x0, maxx = x0;
        if (x1 < minx) minx = x1;
    if (x2 < minx) minx = x2;
        if (x1 > maxx) maxx = x1;
    if (x2 > maxx) maxx = x2;
    int miny = y0, maxy = y0;
        if (y1 < miny) miny = y1;
    if (y2 < miny) miny = y2;
        if (y1 > maxy) maxy = y1;
    if (y2 > maxy) maxy = y2;
        if (minx < 0) minx = 0;
    if (miny < 0) miny = 0;
        if (maxx >= w) maxx = w - 1;
    if (maxy >= h) maxy = h - 1;
    int area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
    if (area == 0) return;
    for (int y = miny; y <= maxy; y++) {
        uint16_t* row = base + y * stride;
        for (int x = minx; x <= maxx; x++) {
            long w0 = (long)(x1 - x0) * (y - y0) - (long)(y1 - y0) * (x - x0);
            long w1 = (long)(x2 - x1) * (y - y1) - (long)(y2 - y1) * (x - x1);
            long w2 = (long)(x0 - x2) * (y - y2) - (long)(y0 - y2) * (x - x2);
            if (area > 0) { if (w0 >= 0 && w1 >= 0 && w2 >= 0) row[x] = col; }
            else          { if (w0 <= 0 && w1 <= 0 && w2 <= 0) row[x] = col; }
        }
    }
}

static void draw_map_scene(const MapScene& m, float zoom, float pan_x, float pan_y) {
    if (!g_map_canvas || !g_map_buf) return;
    uint16_t* base = (uint16_t*)g_map_buf;
    int stride = g_map_stride_px;

    // 1) 背景（圆角外涂主页背景色，使卡片圆角自然融合）
    for (int y = 0; y < MAP_H; y++) {
        uint16_t* row = base + y * stride;
        for (int x = 0; x < MAP_W; x++) {
            bool outside = false;
            int dx = 0, dy = 0;
            if (x < 10 && y < 10)            { dx = 10 - x; dy = 10 - y; }
            else if (x >= MAP_W - 10 && y < 10) { dx = x - (MAP_W - 11); dy = 10 - y; }
            else if (x < 10 && y >= MAP_H - 10) { dx = 10 - x; dy = y - (MAP_H - 11); }
            else if (x >= MAP_W - 10 && y >= MAP_H - 10) { dx = x - (MAP_W - 11); dy = y - (MAP_H - 11); }
            if (dx > 0 || dy > 0) outside = (dx * dx + dy * dy > 100);
            row[x] = outside ? g_col_bg : g_col_mapbg;
        }
    }

    // 2) 骑手位置锚点与比例尺
    const int rider_x = MAP_W / 2;
    const int rider_y = MAP_H * 0.72f;
    float rad = m.hdg * 0.0174532925f;
    float ch = cosf(rad), sh = sinf(rad);
    float ppm = (1.0f / m.mpp) * zoom;   // 像素/米
    if (ppm <= 0.001f) ppm = 0.4f;
    int ox = rider_x + (int)(pan_x + 0.5f);
    int oy = rider_y + (int)(pan_y + 0.5f);

    auto proj_x = [&](int dx, int dy) -> int {
        float east = (float)dx, north = (float)dy;
        float right = east * ch - north * sh;
        return ox + (int)lroundf(right * ppm);
    };
    auto proj_y = [&](int dx, int dy) -> int {
        float east = (float)dx, north = (float)dy;
        float fwd = east * sh + north * ch;
        return oy - (int)lroundf(fwd * ppm);
    };

    // 3) 背景道路（等级越高线越粗、色越亮）
    for (int i = 0; i < m.road_cnt && i < MAP_MAX_ROADS; i++) {
        const RoadLine& r = m.roads[i];
        if (r.n < 2) continue;
        int rad_px = 1;
        uint16_t col = g_col_grey1;
        if (r.cls >= 4)      { rad_px = 3; col = g_col_grey4; }
        else if (r.cls == 3) { rad_px = 2; col = g_col_grey3; }
        else if (r.cls == 2) { rad_px = 2; col = g_col_grey2; }
        for (int j = 0; j + 1 < r.n; j++) {
            draw_segment(base, stride, MAP_W, MAP_H,
                         proj_x(r.dx[j], r.dy[j]), proj_y(r.dx[j], r.dy[j]),
                         proj_x(r.dx[j+1], r.dy[j+1]), proj_y(r.dx[j+1], r.dy[j+1]),
                         rad_px, col);
        }
    }

    // 4) 规划路线（白色主线 + 深色描边，参考预览稿）
    if (m.route_n >= 2) {
        for (int pass = 0; pass < 2; pass++) {
            int rad_px = pass == 0 ? 5 : 3;
            uint16_t col = pass == 0 ? g_col_bg : g_col_white;
            for (int j = 0; j + 1 < m.route_n; j++) {
                draw_segment(base, stride, MAP_W, MAP_H,
                             proj_x(m.rx[j], m.ry[j]), proj_y(m.rx[j], m.ry[j]),
                             proj_x(m.rx[j+1], m.ry[j+1]), proj_y(m.rx[j+1], m.ry[j+1]),
                             rad_px, col);
            }
        }
    } else if (!m.has_data) {
        // 尚未收到手机地图：画简洁网格底纹表示待命
        for (int gx = 30; gx < MAP_W; gx += 48)
            draw_segment(base, stride, MAP_W, MAP_H, gx, 0, gx, MAP_H - 1, 0, g_col_grey1);
        for (int gy = 30; gy < MAP_H; gy += 44)
            draw_segment(base, stride, MAP_W, MAP_H, 0, gy, MAP_W - 1, gy, 0, g_col_grey1);
    }

    // 5) 骑手蓝色车头箭头（指向上方 = 车头朝上）
    int cx = ox, cy = oy;
    fill_tri(base, stride, MAP_W, MAP_H, cx, cy - 13, cx - 12, cy + 10, cx + 12, cy + 10, g_col_bg);
    fill_tri(base, stride, MAP_W, MAP_H, cx, cy - 10, cx - 8,  cy + 8,  cx + 8,  cy + 8,  g_col_blue);

    lv_obj_invalidate(g_map_canvas);
}

// ---------------------------------------------------------------------------
// 主页壁纸
// ---------------------------------------------------------------------------
static void apply_home_wallpaper(lv_obj_t* scr) {
    if (!scr) return;
    lv_obj_t* container = lv_obj_get_child(scr, 0);
    if (!container) return;
    if (lv_obj_get_style_bg_image_src(container, LV_PART_MAIN) != &g_nav_wallpaper_dsc) {
        lv_obj_set_style_bg_image_src(container, &g_nav_wallpaper_dsc, 0);
        lv_obj_set_style_bg_image_opa(container, LV_OPA_COVER, 0);
        ESP_LOGI(TAG, "home wallpaper applied");
    }
}

// ---------------------------------------------------------------------------
// 控件构建（320x480 竖屏逻辑坐标，flush 旋正到物理玻璃）
// ---------------------------------------------------------------------------
static lv_obj_t* make_label(lv_obj_t* parent, const char* text,
                            int x, int y, int w, int h, uint32_t hex_color, const lv_font_t* font) {
    lv_obj_t* lab = lv_label_create(parent);
    lv_label_set_text(lab, text);
    lv_obj_set_pos(lab, x, y);
    lv_obj_set_size(lab, w, h);
    lv_obj_set_style_text_color(lab, lv_color_hex(hex_color), 0);
    lv_obj_set_style_text_font(lab, font, 0);
    lv_obj_set_style_pad_all(lab, 0, 0);
    return lab;
}

static lv_obj_t* make_img(lv_obj_t* parent, const NavBmp& b, int x, int y) {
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

static lv_obj_t* make_zoom_btn(lv_obj_t* parent, int x, int y, const char* txt, int dir) {
    lv_obj_t* b = make_rect(parent, x, y, 30, 30, 0x1A2434, 8);
    lv_obj_set_style_border_width(b, 1, 0);
    lv_obj_set_style_border_color(b, lv_color_hex(0x2B3A50), 0);
    lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(b, on_zoom_btn, LV_EVENT_CLICKED, (void*)(intptr_t)dir);
    lv_obj_t* l = make_label(b, txt, 0, 2, 30, 26, 0xF5F7FA, &font_noto_sans_basic_20_4);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    return b;
}

static void build_layer(lv_timer_t* /*timer*/) {
    if (g_layer) return;
    init_colors();

    lv_obj_t* scr = lv_screen_active();
    apply_home_wallpaper(scr);

    g_layer = lv_obj_create(scr);
    lv_obj_set_size(g_layer, NAV_W, NAV_H);
    lv_obj_set_pos(g_layer, 0, 0);
    lv_obj_set_style_bg_color(g_layer, lv_color_hex(0x0B0E14), 0);
    lv_obj_set_style_bg_opa(g_layer, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_layer, 0, 0);
    lv_obj_set_style_pad_all(g_layer, 0, 0);
    lv_obj_set_style_radius(g_layer, 0, 0);
    lv_obj_remove_flag(g_layer, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(g_layer, LV_OBJ_FLAG_CLICKABLE);  // 拦截点击，避免误触底下小智主页按钮

    // 顶栏：绿点 + GPS 定位中 + 右侧副屏 IP + 分隔线
    make_rect(g_layer, 16, 19, 8, 8, 0x3DDC84, 4);
    make_img(g_layer, NAV_BMP_GPS, 30, 11);
    g_ip_label = make_label(g_layer, "IP --", 124, 13, 182, 22, 0x8B96A8, &font_noto_sans_basic_14_1);
    lv_obj_set_style_text_align(g_ip_label, LV_TEXT_ALIGN_RIGHT, 0);
    make_rect(g_layer, 16, 39, 288, 2, 0x1E2635, 0);

    // 大转向箭头（预渲染抗锯齿位图，5 方向切换）
    g_arrow = make_img(g_layer, NAV_BMP_ARROW[2], 60, 42);

    // 大距离数字位图槽位（每个 36px 步距）
    for (int i = 0; i < 4; i++) {
        g_digits[i] = make_img(g_layer, NAV_BMP_DIGIT[0], 0, 136);
        lv_obj_add_flag(g_digits[i], LV_OBJ_FLAG_HIDDEN);
    }

    // 字幕：短语位图 + 动态路名 canvas（支持中文路名）
    g_phrase = make_img(g_layer, NAV_BMP_PHRASE[0], 20, 203);
    g_road_buf = (uint8_t*)heap_caps_aligned_alloc(64, 200 * 2 * 24 + 128, MALLOC_CAP_SPIRAM);
    g_road_canvas = lv_canvas_create(g_layer);
    if (g_road_buf && g_road_canvas) {
        lv_canvas_set_buffer(g_road_canvas, g_road_buf, 200, 24, LV_COLOR_FORMAT_RGB565);
        lv_draw_buf_t* db = lv_canvas_get_draw_buf(g_road_canvas);
        if (db && db->header.stride) g_road_stride_px = (int)(db->header.stride / 2);
        g_road_buf = (uint8_t*)lv_canvas_get_buf(g_road_canvas);
    }
    lv_obj_set_size(g_road_canvas, 200, 24);
    lv_obj_set_pos(g_road_canvas, 100, 202);

    // 地图 canvas：真实道路矢量线渲染
    g_map_buf = (uint8_t*)heap_caps_aligned_alloc(64, MAP_W * 2 * MAP_H + 128, MALLOC_CAP_SPIRAM);
    g_map_canvas = lv_canvas_create(g_layer);
    if (g_map_buf && g_map_canvas) {
        lv_canvas_set_buffer(g_map_canvas, g_map_buf, MAP_W, MAP_H, LV_COLOR_FORMAT_RGB565);
        lv_draw_buf_t* db = lv_canvas_get_draw_buf(g_map_canvas);
        if (db && db->header.stride) g_map_stride_px = (int)(db->header.stride / 2);
        g_map_buf = (uint8_t*)lv_canvas_get_buf(g_map_canvas);
    }
    lv_obj_set_size(g_map_canvas, MAP_W, MAP_H);
    lv_obj_set_pos(g_map_canvas, 12, 232);

    // 提示卡：请打开手机导航（手机数据推送后自动隐藏）
    g_tip_pill = make_rect(g_layer, 24, 344, 240, 30, 0x182234, 14);
    lv_obj_set_style_border_width(g_tip_pill, 1, 0);
    lv_obj_set_style_border_color(g_tip_pill, lv_color_hex(0x4DA3FF), 0);
    int tip_x = (240 - NAV_BMP_TIP.w - 12) / 2;
    if (tip_x < 2) tip_x = 2;
    make_img(g_tip_pill, NAV_BMP_TIP, tip_x, (30 - NAV_BMP_TIP.h) / 2);
    lv_obj_add_flag(g_tip_pill, LV_OBJ_FLAG_HIDDEN);   // 进入导航后再按状态决定显示

    // 地图右上角 + / - 缩放按钮
    make_zoom_btn(g_layer, 240, 238, "+", 1);
    make_zoom_btn(g_layer, 273, 238, "-", -1);

    // 4 张中文数据卡：车速 / 海拔 / 温度 / 预计到达
    for (int i = 0; i < 4; i++) {
        int cx = 12 + i * 76;
        make_rect(g_layer, cx, 392, 69, 52, 0x141D2B, 8);
        make_img(g_layer, NAV_BMP_CARD_T[i], cx + (69 - NAV_BMP_CARD_T[i].w) / 2, 395);
        g_val[i] = make_label(g_layer, "--", cx, 416, 69, 26, 0xF5F7FA, &font_noto_sans_basic_20_4);
        lv_obj_set_style_text_align(g_val[i], LV_TEXT_ALIGN_CENTER, 0);
    }

    // 底部状态：蓝点 + 小智待命提示
    make_rect(g_layer, 14, 462, 6, 6, 0x4DA3FF, 3);
    make_img(g_layer, NAV_BMP_HINT, 24, 455);

    lv_obj_add_flag(g_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_layer, -1);
    g_ready = true;
    ESP_LOGI(TAG, "nav layer built (portrait 320x480 layout, road canvas stride px=%d, map stride px=%d)",
             g_road_stride_px, g_map_stride_px);
}

// ---------------------------------------------------------------------------
// 刷新仪表盘控件（仅在数值/内容变化时更新，减少重绘）
// ---------------------------------------------------------------------------
static void set_label_if_changed(lv_obj_t* lab, const char* s) {
    if (lab && strcmp(lv_label_get_text(lab), s) != 0) lv_label_set_text(lab, s);
}

static void update_nav_widgets(const NavData& d) {
    int ti = turn_index(d.turn);
    if (ti != g_last_arrow) {
        lv_image_set_src(g_arrow, NAV_BMP_ARROW[ti].dsc);
        lv_image_set_src(g_phrase, NAV_BMP_PHRASE[ti].dsc);
        g_last_arrow = ti;
    }

    // 距离大数字
    if (d.dist != g_last_dist) {
        g_last_dist = d.dist;
        int v = d.dist < 0 ? 0 : d.dist;
        if (v > 9999) v = 9999;
        char ds[8];
        snprintf(ds, sizeof(ds), "%d", v);
        int n = strlen(ds);
        int x0 = (NAV_W - n * 36) / 2;
        for (int i = 0; i < 4; i++) {
            if (i < n) {
                int digit = ds[i] - '0';
                lv_image_set_src(g_digits[i], NAV_BMP_DIGIT[digit].dsc);
                lv_obj_set_pos(g_digits[i], x0 + i * 36, 136);
                lv_obj_remove_flag(g_digits[i], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(g_digits[i], LV_OBJ_FLAG_HIDDEN);
            }
        }
    }

    // 字幕行（短语 + 中文路名居中组合），仅短语或路名变化时重绘
    const char* road_show = d.road[0] ? d.road : "前方道路";
    if (ti != g_last_ti_phrase || strcmp(g_shown_road, road_show) != 0) {
        strncpy(g_shown_road, road_show, sizeof(g_shown_road) - 1);
        g_shown_road[sizeof(g_shown_road) - 1] = '\0';
        g_last_ti_phrase = ti;
        const NavBmp& ph = NAV_BMP_PHRASE[ti >= 0 && ti < 5 ? ti : 2];
        const char* road = road_show;
        int max_rw = 200;
        int rw = draw_cjk_text(nullptr, 0, max_rw, 24, 0, 0, road, g_col_white, false);
        // 画布宽 200，超出部分由 max_x 截断保护；rw 不超过画布可用宽
        if (rw > 192) rw = 192;
        int total = ph.w + rw;
        int x0 = (NAV_W - total) / 2;
        if (x0 < 8) x0 = 8;
        lv_obj_set_pos(g_phrase, x0, 202 + (24 - ph.h) / 2);
        lv_obj_set_pos(g_road_canvas, x0 + ph.w, 202);
        if (g_road_canvas && g_road_buf) {
            // 用画布实际 stride 清空背景
            int max_x = 200;
            if (x0 + ph.w + max_x > 316) max_x = 316 - (x0 + ph.w);
            if (max_x < 0) max_x = 0;
            for (int yy = 0; yy < 24; yy++) {
                uint16_t* row = (uint16_t*)(g_road_buf + yy * g_road_stride_px * 2);
                for (int xx = 0; xx < 200; xx++) row[xx] = g_col_bg;
            }
            draw_cjk_text((uint16_t*)g_road_buf, g_road_stride_px, max_x > 0 ? max_x : 1, 24,
                          0, 0, road, rgb565(215, 224, 236), true);
            lv_obj_invalidate(g_road_canvas);
        }
    }

    // 提示卡：语音/手动进入但未收到手机数据时显示，收到手机推送即隐藏
    bool show_tip = !d.phone_data;
    if (g_tip_pill) {
        if (show_tip) lv_obj_remove_flag(g_tip_pill, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(g_tip_pill, LV_OBJ_FLAG_HIDDEN);
    }

    char b[24];
    snprintf(b, sizeof(b), "%d", d.speed);
    set_label_if_changed(g_val[0], b);
    snprintf(b, sizeof(b), "%d", d.alt);
    set_label_if_changed(g_val[1], b);
    if (d.has_temp) snprintf(b, sizeof(b), "%d", d.temp);
    else strcpy(b, "--");
    set_label_if_changed(g_val[2], b);
    set_label_if_changed(g_val[3], d.eta[0] ? d.eta : "--:--");
}

// ---------------------------------------------------------------------------
// 竖屏切换：在 LVGL 定时器线程内执行
// ---------------------------------------------------------------------------
static void enter_portrait() {
    lv_display_t* disp = lv_display_get_default();
    custom_lcd_set_nav_portrait(true);
    lv_display_set_resolution(disp, NAV_W, NAV_H);
    lv_obj_t* scr = lv_screen_active();
    if (lv_obj_get_parent(g_layer) != scr) lv_obj_set_parent(g_layer, scr);
    lv_obj_set_pos(g_layer, 0, 0);
    lv_obj_set_size(g_layer, NAV_W, NAV_H);
    lv_obj_remove_flag(g_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_layer, -1);
    lv_obj_invalidate(scr);
    g_portrait_on = true;
    g_map_dirty = true;
    ESP_LOGI(TAG, "entered portrait nav (LVGL %ldx%ld)",
             (long)lv_display_get_horizontal_resolution(disp),
             (long)lv_display_get_vertical_resolution(disp));
}

static void leave_portrait() {
    lv_display_t* disp = lv_display_get_default();
    if (g_layer) lv_obj_add_flag(g_layer, LV_OBJ_FLAG_HIDDEN);
    custom_lcd_set_nav_portrait(false);
    lv_display_set_resolution(disp, HOME_W, HOME_H);
    lv_obj_t* scr = lv_screen_active();
    apply_home_wallpaper(scr);
    lv_obj_invalidate(scr);
    g_portrait_on = false;
    ESP_LOGI(TAG, "left portrait nav -> home landscape");
}

// ---------------------------------------------------------------------------
// 双指缩放 / 单指平移触摸定时器（50ms）
// ---------------------------------------------------------------------------
static void touch_poll(lv_timer_t* /*timer*/) {
    if (!g_portrait_on || !g_layer) return;
    int16_t tx[5] = {0}, ty[5] = {0};
    int n = waveshare_3_5b_touch_points(tx, ty, 5);
    static float pinch_prev = 0.0f;
    static float last_mx = 0.0f, last_my = 0.0f;
    static bool drag_active = false;
    static int last_count = 0;
    static int last_px = 0, last_py = 0;

    float px[5], py[5];
    for (int i = 0; i < n && i < 5; i++) {
        // 触摸坐标是横屏 LVGL 坐标系 (tx 0..479, ty 0..319)，映射到竖屏 (px 0..319, py 0..479)
        px[i] = (float)ty[i];
        py[i] = (float)(NAV_H - 1 - tx[i]);
    }

    if (n >= 2) {
        float dx = px[0] - px[1], dy = py[0] - py[1];
        float d = sqrtf(dx * dx + dy * dy);
        float mx = (px[0] + px[1]) * 0.5f, my = (py[0] + py[1]) * 0.5f;
        if (last_count < 2) {
            pinch_prev = d;
            last_mx = mx; last_my = my;
        } else {
            if (pinch_prev > 8.0f && d > 8.0f) adjust_zoom(g_zoom * (d / pinch_prev));
            // 双指平移
            g_pan_x += (mx - last_mx);
            g_pan_y += (my - last_my);
            if (mx - last_mx != 0 || my - last_my != 0) g_map_dirty = true;
            pinch_prev = d;
            last_mx = mx; last_my = my;
        }
        drag_active = false;
    } else if (n == 1) {
        bool in_map = (px[0] >= 8 && px[0] <= 312 && py[0] >= 230 && py[0] <= 388);
        bool on_btn = (px[0] >= 236 && py[0] <= 272);
        if (in_map && !on_btn) {
            if (last_count == 1 && drag_active) {
                float dxm = px[0] - last_px, dym = py[0] - last_py;
                if (dxm != 0 || dym != 0) {
                    g_pan_x += dxm; g_pan_y += dym; g_map_dirty = true;
                }
            }
            drag_active = true;
            last_px = (int)px[0]; last_py = (int)py[0];
        } else {
            drag_active = false;
        }
        pinch_prev = 0.0f;
    } else {
        pinch_prev = 0.0f;
        drag_active = false;
    }
    last_count = n;

    // 平移范围约束
        if (g_pan_x > 200) g_pan_x = 200;
    if (g_pan_x < -200) g_pan_x = -200;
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

    NavData d;
    if (xSemaphoreTake(g_nav_mux, 0) == pdTRUE) {
        d = g_nav;
        xSemaphoreGive(g_nav_mux);
    } else {
        return;
    }

    uint32_t now = now_ms();
    bool timeout = !d.manual && (now - d.stamp_ms) > NAV_TIMEOUT_MS;
    bool show = d.fresh && !timeout && !d.stop;

    if (!show) {
        if (g_portrait_on) leave_portrait();
        else apply_home_wallpaper(lv_screen_active());
        return;
    }

    if (!g_portrait_on) enter_portrait();

    // 小智若切了屏幕，把覆盖层带回当前屏
    lv_obj_t* scr = lv_screen_active();
    if (lv_obj_get_parent(g_layer) != scr) lv_obj_set_parent(g_layer, scr);
    lv_obj_remove_flag(g_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_layer, -1);

    update_nav_widgets(d);

    // 顶栏显示副屏 IP，方便手机网页填地址
    if (tick_cnt % 33 == 1 && g_ip_label) {
        esp_netif_t* netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        esp_netif_ip_info_t info;
        if (netif && esp_netif_get_ip_info(netif, &info) == ESP_OK && info.ip.addr != 0) {
            char ipbuf[32];
            snprintf(ipbuf, sizeof(ipbuf), IPSTR, IP2STR(&info.ip));
            set_label_if_changed(g_ip_label, ipbuf);
        }
    }

    // 地图重绘（有新场景或缩放/平移变化时）
    if (g_map && g_map_mux) {
        if (xSemaphoreTake(g_map_mux, 0) == pdTRUE) {
            static uint32_t last_rev = 0;
            if (g_map_dirty || g_map->rev != last_rev) {
                draw_map_scene(*g_map, g_zoom, g_pan_x, g_pan_y);
                last_rev = g_map->rev;
                g_map_dirty = false;
            }
            xSemaphoreGive(g_map_mux);
        }
    }
}

// ---------------------------------------------------------------------------
// HTTP 解析与处理
// ---------------------------------------------------------------------------
// 从 "key":[x1,y1,x2,y2,...] 解析整数对到米制偏移
static int parse_pairs(const char* obj_start, const char* key,
                       int16_t* xs, int16_t* ys, int max_pts, const char* hard_end) {
    char pat[24];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(obj_start, pat);
    if (!p || (hard_end && p > hard_end)) return 0;
    p = strchr(p, '[');
    if (!p || (hard_end && p > hard_end)) return 0;
    ++p;
    int cnt = 0;
    while (*p && *p != ']' && (!hard_end || p < hard_end) && cnt < max_pts) {
        while (*p && *p != ']' && *p != '-' && (*p < '0' || *p > '9') && (!hard_end || p < hard_end)) ++p;
        if (*p == ']' || *p == '\0' || (hard_end && p >= hard_end)) break;
        char* endp = nullptr;
        long vx = strtol(p, &endp, 10);
        p = endp;
        while (*p && *p != ']' && *p != '-' && (*p < '0' || *p > '9') && (!hard_end || p < hard_end)) ++p;
        if (*p == ']' || *p == '\0' || (hard_end && p >= hard_end)) break;
        long vy = strtol(p, &endp, 10);
        p = endp;
                if (vx < -32000) vx = -32000;
        if (vx > 32000) vx = 32000;
                if (vy < -32000) vy = -32000;
        if (vy > 32000) vy = 32000;
        xs[cnt] = (int16_t)vx;
        ys[cnt] = (int16_t)vy;
        cnt++;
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

static const char NAV_PAGE[] =
    "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nCache-Control: no-store\r\n"
    "Access-Control-Allow-Origin: *\r\nAccess-Control-Allow-Private-Network: true\r\nConnection: close\r\n\r\n"
    "<!DOCTYPE html><html lang='zh-CN'><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'><title>副屏导航遥控</title>"
    "<style>body{margin:0;padding:22px 18px;font:16px/1.5 sans-serif;background:#0b0e14;color:#f5f7fa;text-align:center}"
    "button,a.btn{display:block;box-sizing:border-box;width:100%;padding:18px 0;margin:12px 0;font-size:22px;font-weight:700;"
    "border:0;border-radius:12px;text-decoration:none;cursor:pointer}.s{background:#1a7f4b;color:#fff}.t{background:#b0302c;color:#fff}"
    ".m{background:#1b2a41;color:#7cc0ff}.g{background:#263145;color:#ffd166;font-size:18px;padding:14px 0}"
    "input{width:90%;padding:12px;font-size:18px;border-radius:10px;border:1px solid #334155;background:#101722;color:#fff;margin:8px 0}"
    "#st{margin-top:14px;color:#8b96a8;font-size:14px}</style></head><body>"
    "<h2 style='margin:0 0 8px'>副屏导航遥控</h2>"
    "<div style='color:#8b96a8;font-size:13px;margin-bottom:12px'>语音唤醒「探路先锋」可直接说开始/结束导航</div>"
    "<button class='s' onclick=\"go('/start?turn=right&dist=300','已开始导航')\">开始导航</button>"
    "<button class='t' onclick=\"go('/stop','已结束导航')\">结束导航</button>"
    "<a class='btn m' href='androidamap://route?sourceApplication=nav'>打开高德地图</a>"
    "<a class='btn m' href='baidumap://map/'>打开百度地图</a>"
    "<hr style='border-color:#1e2635;margin:20px 0'>"
    "<div style='text-align:left;margin:8px 2px;color:#8b96a8;font-size:14px'>手动模拟一条导航（验证画线/数据）</div>"
    "<input id='road' value='中山一路'><input id='dist' type='number' value='300'>"
    "<button class='g' onclick='pushNav()'>推送测试导航</button>"
    "<div id='st'>提示：完整真地图导航请打开 GitHub Pages 地图网页</div>"
    "<script>function go(u,t){fetch(u).then(r=>r.json()).then(()=>{"
    "document.getElementById('st').textContent=t+' '+new Date().toLocaleTimeString()})"
    ".catch(e=>{document.getElementById('st').textContent='失败: '+e})}"
    "function pushNav(){fetch('/start').catch(()=>{});const j={turn:'right',dist:+document.getElementById('dist').value||300,"
    "road:document.getElementById('road').value,alt:26,speed:42,temp:24,eta:'12:35',manual:true};"
    "fetch('/',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(j)})"
    ".then(()=>document.getElementById('st').textContent='已推送测试导航').catch(e=>alert(e))}</script>"
    "</body></html>";

// 判断非阻塞缓冲里是否已收完整条 HTTP 请求
static bool req_complete(const char* buf, int len) {
    if (len <= 0) return false;
    // 保证 NUL 结尾安全
    const char* hdr_end = strstr(buf, "\r\n\r\n");
    if (!hdr_end) return len >= 32760;   // 头太大按现有内容处理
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
    return body_len > 0 && len >= 32760;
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

static void process_request(int fd, const char* req) {
    if (strncmp(req, "OPTIONS", 7) == 0) {
        char r[512];
        int n = snprintf(r, sizeof(r), "HTTP/1.1 204 No Content\r\n%sConnection: close\r\n\r\n", CORS_HDR);
        if (n < 0 || n > (int)sizeof(r)) n = (int)sizeof(r);
        send_all_blocking(fd, r, n);
        return;
    }

    if (strncmp(req, "GET /ping", 9) == 0 || strncmp(req, "GET /status", 11) == 0) {
        char r[512];
        int n = snprintf(r, sizeof(r),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n%sConnection: close\r\n\r\n"
            "{\"ok\":true,\"nav_portrait\":%d}", CORS_HDR, (int)g_portrait_on);
        if (n < 0 || n > (int)sizeof(r)) n = (int)sizeof(r);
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
        ESP_LOGI(TAG, "http GET /start turn=%s dist=%d", d.turn, d.dist);
    } else if (strncmp(req, "GET /stop", 9) == 0) {
        NavData d;
        memset(&d, 0, sizeof(d));
        nav_set(d);
        ESP_LOGI(TAG, "http GET /stop");
    } else if (strncmp(req, "GET / ", 6) == 0) {
        send_all_blocking(fd, NAV_PAGE, (int)strlen(NAV_PAGE));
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
    const int MAX_CONN = 4;
    const int BUF_CAP  = 32768;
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
                process_request(fd, slots[i].buf);
                close(fd);
                slots[i].fd = -1; slots[i].len = 0;
            } else if (closed_peer || (now - slots[i].last_ms > 4000)) {
                close(fd);
                slots[i].fd = -1; slots[i].len = 0;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 对外入口
// ---------------------------------------------------------------------------
void nav_panel_init(void) {
    g_nav_mux = xSemaphoreCreateMutex();
    g_map_mux = xSemaphoreCreateMutex();
    memset(&g_nav, 0, sizeof(g_nav));
    g_map = (MapScene*)heap_caps_calloc(1, sizeof(MapScene), MALLOC_CAP_SPIRAM);
    if (g_map) g_map->mpp = 2.5f;

    lvgl_port_lock(portMAX_DELAY);
    lv_timer_t* bt = lv_timer_create(build_layer, 1000, nullptr);
    lv_timer_set_repeat_count(bt, 1);
    lv_timer_create(nav_poll, 150, nullptr);
    lv_timer_create(touch_poll, 50, nullptr);
    lvgl_port_unlock();

    McpServer::GetInstance().AddTool(
        "self.nav.start",
        "打开车载导航副屏界面，并在语音回复中提醒用户打开手机上的导航 App（如高德地图、百度地图）并点击开始导航。"
        "当用户说“开始导航”“打开导航”“导航去某地”时调用。",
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
            nav_set(d);
            ESP_LOGI(TAG, "nav: mcp start turn=%s dist=%d", d.turn, d.dist);
            return std::string("副屏导航界面已打开。请明确口头提醒用户：现在请打开手机上的高德地图或百度地图，点击开始导航，路线就会同步到副屏上。");
        });

    McpServer::GetInstance().AddTool(
        "self.nav.stop",
        "关闭车载导航界面，退回照片主页。当用户说“结束导航”“退出导航”“关闭导航”时调用。",
        PropertyList(),
        [](const PropertyList&) -> ReturnValue {
            NavData d;
            memset(&d, 0, sizeof(d));
            nav_set(d);
            ESP_LOGI(TAG, "nav: mcp stop");
            return std::string("已退出导航界面，回到照片主页。");
        });

    xTaskCreate(nav_tcp_task, "nav_tcp", 12288, nullptr, 5, nullptr);
    ESP_LOGI(TAG, "nav panel initialized");
}
