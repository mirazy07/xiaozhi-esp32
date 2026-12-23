// ============================================================================
// 导航副屏覆盖层 · 适配小智 v2.6.0 + ESP32-S3-Touch-LCD-3.5B (320x480 竖屏)
// ----------------------------------------------------------------------------
// 工作方式：
//   1) 手机点「开始导航」后，Tasker 自动把导航信息 POST 到本板 IP:8080，一行 JSON
//   2) 本文件起一个 TCP 任务收数据，放进全局结构体（互斥锁保护）
//   3) LVGL 定时器在主线程读结构体、更新覆盖层；25 秒无新数据自动收起，
//      手机发 {"stop":true} 时立即收起
//   4) 覆盖层浮在小智原界面之上；隐藏后小智语音/字幕一切照常，互不干扰
//
// 依赖：全部是小智已有的组件（lvgl / esp_lvgl_port / lwip / freertos），无需新增
// 中文字体：第一版路名建议先用拼音或英文；中文需按手册打包字库后再开
// ============================================================================

#include "nav_panel.h"

#include <lvgl.h>
#include <esp_lvgl_port.h>
#include "esp_log.h"
#include "esp_system.h"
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
#include <string>

extern "C" {
extern const lv_img_dsc_t g_nav_wallpaper_dsc;   // nav_wallpaper.c
}

#define TAG "nav_panel"

#define NAV_PORT         8080
#define NAV_TIMEOUT_MS   25000   // 超过 25 秒没有新数据就收起导航页
#define NAV_SCREEN_W     480   // LVGL 逻辑分辨率 480x320（横屏，与官方 flush 90° 转置匹配）
#define NAV_SCREEN_H     320

// ---------------------------------------------------------------------------
// 全局数据：TCP 任务写，LVGL 定时器读，用互斥锁保护
// ---------------------------------------------------------------------------
struct NavData {
    char turn[24];      // turn: right / left / straight / uturn / arrive / 右转 ...
    char road[64];      // road: 路名（第一版可用拼音/英文）
    char eta[16];       // eta: 预计到达时间，如 "12:35"
    int  dist;          // dist: 距离(米)
    int  alt;           // alt: 海拔(米)，手机 GPS 推来
    int  speed;         // speed: 车速(km/h)，手机 GPS 推来，可选
    int  temp;          // temp: 环境温度(°C)，手机查天气推来，可选
    bool has_temp;      // 是否收到过温度（区分 0°C 与未提供）
    bool stop;          // stop: true 表示手机通知"导航结束"，立即收起
    uint32_t stamp_ms;  // 收到该条数据的时间戳（与数据同锁保护）
    bool fresh;         // 是否有数据
    bool manual;        // 手动/语音进入的导航：不做 25 秒超时，需显式停止或语音结束
};

static NavData      g_nav;
static SemaphoreHandle_t g_nav_mux = nullptr;

// 覆盖层控件
static lv_obj_t* g_layer  = nullptr;   // 整页覆盖层
static lv_obj_t* g_arrow  = nullptr;   // 转向箭头
static lv_obj_t* g_turn   = nullptr;   // 转向文字（ASCII 备用，防止字体缺箭头字形）
static lv_obj_t* g_dist   = nullptr;   // 距离数字
static lv_obj_t* g_road   = nullptr;   // 路名
static lv_obj_t* g_alt    = nullptr;   // 海拔
static lv_obj_t* g_speed  = nullptr;   // 车速
static lv_obj_t* g_temp   = nullptr;   // 环境温度
static lv_obj_t* g_eta    = nullptr;   // 预计到达
static bool      g_ready  = false;

// ---------------------------------------------------------------------------
// 极简 JSON 取字段：小智已带 cJSON，但这里不依赖它，减少编译变数。
// 只支持扁平 JSON：字符串值和整数值，正好够 Tasker 推送用。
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
    if (*p != '"') return;              // 不是字符串，交给 json_get_int
    ++p;
    size_t i = 0;
    while (*p && *p != '"' && i + 1 < cap) {
        // 只拷贝原始 UTF-8 字节；Tasker 发中文即可直接显示（需字库）
        out[i++] = *p++;
    }
    out[i] = '\0';
}

static int json_get_int(const char* json, const char* key, int def) {
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(json, pat);
    if (!p) return def;
    p = strchr(p, ':');
    if (!p) return def;
    ++p;
    while (*p == ' ' || *p == '\t') ++p;
    return atoi(p);                     // 非数字会返回 0，可接受
}

static bool json_has_key(const char* json, const char* key) {
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    return strstr(json, pat) != nullptr;
}

static bool json_get_bool(const char* json, const char* key) {
    char pat[40];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char* p = strstr(json, pat);
    if (!p) return false;
    p = strchr(p, ':');
    if (!p) return false;
    ++p;
    while (*p == ' ' || *p == '\t') ++p;
    return strncmp(p, "true", 4) == 0 || *p == '1';
}

// 把 turn 字段映射成箭头字符和 ASCII 转向词
// 箭头字符在部分字库里可能缺字形，所以同时显示 ASCII 词兜底
static void turn_for(const char* turn, const char** sym, const char** word) {
    if (!turn || turn[0] == '\0') {
        *sym = "↑"; *word = "STRAIGHT"; return;
    }
    if (strstr(turn, "right") || strstr(turn, "右")) {
        *sym = "↱"; *word = "RIGHT"; return;
    }
    if (strstr(turn, "left") || strstr(turn, "左")) {
        *sym = "↰"; *word = "LEFT"; return;
    }
    if (strstr(turn, "straight") || strstr(turn, "直")) {
        *sym = "↑"; *word = "STRAIGHT"; return;
    }
    if (strstr(turn, "uturn") || strstr(turn, "掉头")) {
        *sym = "↶"; *word = "U-TURN"; return;
    }
    if (strstr(turn, "arrive") || strstr(turn, "到达")) {
        *sym = "◉"; *word = "ARRIVE"; return;
    }
    *sym = "↑"; *word = "STRAIGHT";
}

// ---------------------------------------------------------------------------
// 主页照片壁纸：挂在小智主容器(全屏 container_)的背景上。
// LcdDisplay::SetupUI() 创建的第一个 screen 子对象就是 container_，它原本是不透明
// 背景色；把照片设为它的 bg_image 后，小智的表情/字幕/状态栏仍浮在照片之上，
// 而导航覆盖层(g_layer)不透明且置顶，导航显示时完全盖住照片，互不影响。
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
// 建覆盖层：运行在 LVGL 定时器回调里（LVGL 主线程），可直接操作控件
// ---------------------------------------------------------------------------
static lv_obj_t* make_label(lv_obj_t* parent, const char* text,
                            lv_coord_t x, lv_coord_t y, lv_coord_t w, lv_coord_t h,
                            lv_color_t color, const lv_font_t* font) {
    lv_obj_t* lab = lv_label_create(parent);
    lv_label_set_text(lab, text);
    lv_obj_set_pos(lab, x, y);
    lv_obj_set_size(lab, w, h);
    lv_obj_set_style_text_color(lab, color, 0);
    lv_obj_set_style_text_font(lab, font, 0);
    lv_obj_set_style_pad_all(lab, 0, 0);
    return lab;
}

static void build_layer(lv_timer_t* /*timer*/) {
    if (g_layer) return;

    // 3.5B 的 LVGL 逻辑画布为 480x320（lv_display_create(480,320)），横向排布
    lv_display_t* disp = lv_display_get_default();
    ESP_LOGI(TAG, "LVGL resolution %ld x %ld",
             (long)lv_display_get_horizontal_resolution(disp),
             (long)lv_display_get_vertical_resolution(disp));

    lv_obj_t* scr = lv_screen_active();   // 小智当前屏幕，覆盖层浮在它上面
    apply_home_wallpaper(scr);

    g_layer = lv_obj_create(scr);
    lv_obj_set_size(g_layer, NAV_SCREEN_W, NAV_SCREEN_H);
    lv_obj_set_pos(g_layer, 0, 0);
    lv_obj_set_style_bg_color(g_layer, lv_color_hex(0x0B0E14), 0);
    lv_obj_set_style_bg_opa(g_layer, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(g_layer, 0, 0);
    lv_obj_set_style_pad_all(g_layer, 0, 0);
    lv_obj_set_style_radius(g_layer, 0, 0);

    // 用默认字体即可显示数字和 ASCII；中文路名需打包字库
    const lv_font_t* f = LV_FONT_DEFAULT;

    // 顶部状态（480 宽横屏）
    make_label(g_layer, "NAV", 14, 8, 60, 22, lv_color_hex(0x8B96A8), f);
    make_label(g_layer, "GPS", 412, 8, 54, 22, lv_color_hex(0x3DDC84), f);

    // 左侧大箭头 + 转向文字；右侧距离 + 路名
    g_arrow = make_label(g_layer, "↑", 20, 38, 150, 92, lv_color_hex(0x4DA3FF), f);
    g_turn  = make_label(g_layer, "STRAIGHT", 20, 132, 156, 22, lv_color_hex(0x4DA3FF), f);
    g_dist  = make_label(g_layer, "---", 190, 38, 280, 52, lv_color_hex(0xF5F7FA), f);
    g_road  = make_label(g_layer, "", 190, 94, 280, 26, lv_color_hex(0x8B96A8), f);

    // 简化路线示意（横线 + 圆点），第一版图形占位
    lv_obj_t* line = lv_obj_create(g_layer);
    lv_obj_set_size(line, 150, 8);
    lv_obj_set_pos(line, 20, 178);
    lv_obj_set_style_bg_color(line, lv_color_hex(0x2B3546), 0);
    lv_obj_set_style_border_width(line, 0, 0);
    lv_obj_set_style_radius(line, 4, 0);
    lv_obj_t* dot = lv_obj_create(g_layer);
    lv_obj_set_size(dot, 18, 18);
    lv_obj_set_pos(dot, 160, 173);
    lv_obj_set_style_bg_color(dot, lv_color_hex(0x4DA3FF), 0);
    lv_obj_set_style_border_width(dot, 0, 0);
    lv_obj_set_style_radius(dot, 9, 0);

    // 底部一行四格：车速 / 海拔 / 温度 / ETA
    g_speed = make_label(g_layer, "SPD --",   14,  232, 110, 26, lv_color_hex(0xF5F7FA), f);
    g_alt   = make_label(g_layer, "ALT -- m", 128, 232, 110, 26, lv_color_hex(0xF5F7FA), f);
    g_temp  = make_label(g_layer, "TMP -- C", 242, 232, 110, 26, lv_color_hex(0xFFC857), f);
    g_eta   = make_label(g_layer, "ETA --:--", 356, 232, 116, 26, lv_color_hex(0xF5F7FA), f);

    // 提示
    make_label(g_layer, "Xiaozhi ready", 14, 276, 440, 22, lv_color_hex(0x8B96A8), f);

    lv_obj_add_flag(g_layer, LV_OBJ_FLAG_HIDDEN);   // 默认隐藏
    lv_obj_move_to_index(g_layer, -1);                  // 置于最上层
    g_ready = true;
    ESP_LOGI(TAG, "nav layer built");
}

// LVGL 主线程：每 150ms 检查数据并刷新覆盖层
static void nav_poll(lv_timer_t* /*timer*/) {
    if (!g_ready || !g_layer) return;

    // 小智切换主题/屏幕时可能清掉背景图，这里按指针比对，必要时恢复
    apply_home_wallpaper(lv_screen_active());

    NavData d;
    xSemaphoreTake(g_nav_mux, 0);
    d = g_nav;
    xSemaphoreGive(g_nav_mux);

    uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    // 无符号减法天然处理 49 天 tick 回绕
    bool timeout = !d.manual && (now - d.stamp_ms) > NAV_TIMEOUT_MS;

    if (!d.fresh || timeout) {
        if (!lv_obj_has_flag(g_layer, LV_OBJ_FLAG_HIDDEN)) {
            lv_obj_add_flag(g_layer, LV_OBJ_FLAG_HIDDEN);
            ESP_LOGI(TAG, "nav layer hidden (timeout)");
        }
        return;
    }

    // 小智若切换了 active screen，把覆盖层搬到当前屏，避免"数据来了却看不见"
    lv_obj_t* scr = lv_screen_active();
    if (lv_obj_get_screen(g_layer) != scr) {
        lv_obj_set_parent(g_layer, scr);
    }

    // 有新数据：显示并置顶
    if (lv_obj_has_flag(g_layer, LV_OBJ_FLAG_HIDDEN)) {
        lv_obj_remove_flag(g_layer, LV_OBJ_FLAG_HIDDEN);
    }
    lv_obj_move_to_index(g_layer, -1);

    const char* sym = "↑";
    const char* word = "STRAIGHT";
    turn_for(d.turn, &sym, &word);

    char buf[80];
    lv_label_set_text(g_arrow, sym);
    lv_label_set_text(g_turn, word);

    snprintf(buf, sizeof(buf), "%d m", d.dist);
    lv_label_set_text(g_dist, buf);

    lv_label_set_text(g_road, d.road[0] ? d.road : " ");

    snprintf(buf, sizeof(buf), "ALT %d m", d.alt);
    lv_label_set_text(g_alt, buf);

    snprintf(buf, sizeof(buf), "SPD %d km/h", d.speed);
    lv_label_set_text(g_speed, buf);

    if (d.has_temp) {
        snprintf(buf, sizeof(buf), "TMP %d C", d.temp);
    } else {
        snprintf(buf, sizeof(buf), "TMP -- C");
    }
    lv_label_set_text(g_temp, buf);

    snprintf(buf, sizeof(buf), "ETA %s", d.eta[0] ? d.eta : "--:--");
    lv_label_set_text(g_eta, buf);
}

// ---------------------------------------------------------------------------
// TCP 任务：监听 8080，收一行 JSON，解析后写入全局结构体
// ---------------------------------------------------------------------------
static void nav_set(const NavData& d) {
    xSemaphoreTake(g_nav_mux, portMAX_DELAY);
    g_nav = d;
    xSemaphoreGive(g_nav_mux);
}

static uint32_t nav_now_ms(void) {
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

// 从请求行 "GET /start?turn=left&dist=500 HTTP/1.1" 中取 query 参数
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
            size_t vlen = seg - klen - 1;
            if (vlen >= out_sz) vlen = out_sz - 1;
            memcpy(out, q + klen + 1, vlen);
            out[vlen] = '\0';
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

// 手机浏览器打开 http://副屏IP:8080/ 看到的遥控页：零安装 App
static const char NAV_PAGE[] =
    "HTTP/1.1 200 OK\r\n"
    "Content-Type: text/html; charset=utf-8\r\n"
    "Cache-Control: no-store\r\n"
    "Connection: close\r\n\r\n"
    "<!DOCTYPE html><html lang='zh-CN'><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>副屏导航遥控</title>"
    "<style>body{margin:0;padding:28px 20px;font:16px/1.6 sans-serif;background:#101820;color:#fff;text-align:center}"
    "button{display:block;width:100%;padding:28px 0;margin:18px 0;font-size:26px;font-weight:700;border:0;border-radius:14px}"
    ".s{background:#1a7f4b;color:#fff}.t{background:#c0392b;color:#fff}"
    "#st{margin-top:20px;color:#9fb3c8;font-size:15px}</style></head><body>"
    "<h2 style='margin-top:0'>副屏导航遥控</h2>"
    "<button class='s' onclick=\"go('/start?turn=right&dist=300','已进入导航')\">开始导航</button>"
    "<button class='t' onclick=\"go('/stop','已退出导航')\">结束导航</button>"
    "<div id='st'>点上面按钮即可切换副屏；浏览器「添加到主屏幕」可当图标用。</div>"
    "<script>function go(u,t){fetch(u).then(function(r){return r.text()}).then(function(){"
    "document.getElementById('st').textContent=t+'  '+new Date().toLocaleTimeString()})"
    ".catch(function(e){document.getElementById('st').textContent='失败：'+e})}</script>"
    "</body></html>";

static void nav_tcp_task(void* /*arg*/) {
    int sfd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (sfd < 0) {
        ESP_LOGE(TAG, "socket failed");
        vTaskDelete(nullptr);
        return;
    }
    int opt = 1;
    setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(NAV_PORT);

    if (bind(sfd, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "bind failed");
        close(sfd);
        vTaskDelete(nullptr);
        return;
    }
    listen(sfd, 2);
    ESP_LOGI(TAG, "nav HTTP server listening on port %d", NAV_PORT);

    static char buf[4096];
    while (true) {
        int fd = accept(sfd, nullptr, nullptr);
        if (fd < 0) continue;

        // 最多读 4 次，兼容 HTTP POST 分包；拿到完整 JSON 就提前结束
        int total = 0;
        for (int k = 0; k < 4; k++) {
            int n = recv(fd, buf + total, sizeof(buf) - 1 - total, 0);
            if (n <= 0) break;
            total += n;
            buf[total] = '\0';
            if (strchr(buf, '{') && strchr(buf, '}')) break;
        }

        bool handled = false;
        if (total > 0) {
            if (strncmp(buf, "GET /start", 10) == 0) {
                // 浏览器/快捷方式一键开始导航：GET /start?turn=right&dist=300
                NavData d;
                memset(&d, 0, sizeof(d));
                char v[24];
                if (query_param(buf, "turn", v, sizeof(v))) strncpy(d.turn, v, sizeof(d.turn) - 1);
                else strcpy(d.turn, "right");
                char rd[64];
                if (query_param(buf, "road", rd, sizeof(rd))) strncpy(d.road, rd, sizeof(d.road) - 1);
                d.dist     = query_int(buf, "dist", 300);
                d.alt      = query_int(buf, "alt", 0);
                d.speed    = query_int(buf, "speed", 0);
                d.temp     = query_int(buf, "temp", 0);
                d.has_temp = query_param(buf, "temp", v, sizeof(v));
                d.manual   = true;      // 手动/语音进入：不超时，等结束指令
                d.fresh    = true;
                d.stamp_ms = nav_now_ms();
                nav_set(d);
                ESP_LOGI(TAG, "nav: manual start turn=%s dist=%d", d.turn, d.dist);
                handled = true;
            } else if (strncmp(buf, "GET /stop", 9) == 0) {
                NavData d;
                memset(&d, 0, sizeof(d));
                nav_set(d);             // fresh=false, manual=false -> 立即收起
                ESP_LOGI(TAG, "nav: manual stop");
                handled = true;
            }
        }

        if (handled) {
            const char* resp =
                "HTTP/1.1 200 OK\r\n"
                "Content-Type: application/json\r\n"
                "Connection: close\r\n\r\n"
                "{\"ok\":true}";
            send(fd, resp, strlen(resp), 0);
            close(fd);
            continue;
        }

        // 浏览器打开根路径：返回遥控网页
        if (total > 0 && strncmp(buf, "GET / ", 6) == 0) {
            send(fd, NAV_PAGE, strlen(NAV_PAGE), 0);
            close(fd);
            continue;
        }

        if (total > 0) {
            // 找 HTTP body 里的 JSON（从第一个 '{' 开始）
            const char* body = strchr(buf, '{');
            if (body) {
                NavData d;
                memset(&d, 0, sizeof(d));
                json_get_str(body, "turn",  d.turn, sizeof(d.turn));
                json_get_str(body, "road",  d.road, sizeof(d.road));
                json_get_str(body, "eta",   d.eta,  sizeof(d.eta));
                d.dist     = json_get_int(body, "dist", 0);
                d.alt      = json_get_int(body, "alt", 0);
                d.speed    = json_get_int(body, "speed", 0);
                d.temp     = json_get_int(body, "temp", 0);
                d.has_temp = json_has_key(body, "temp");
                d.stop     = json_get_bool(body, "stop");
                d.manual   = json_get_bool(body, "manual");
                d.stamp_ms = nav_now_ms();
                d.fresh    = !d.stop;

                nav_set(d);
                ESP_LOGI(TAG, "nav: turn=%s dist=%d alt=%d temp=%d stop=%d road=%s",
                         d.turn, d.dist, d.alt, d.temp, (int)d.stop, d.road);
            }
        }
        const char* resp =
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: application/json\r\n"
            "Connection: close\r\n"
            "\r\n"
            "{\"ok\":true}";
        send(fd, resp, strlen(resp), 0);
        close(fd);
    }
}

// ---------------------------------------------------------------------------
// 对外入口：在 main.cc 的 app.Initialize() 之后调用
// ---------------------------------------------------------------------------
void nav_panel_init(void) {
    g_nav_mux = xSemaphoreCreateMutex();
    memset(&g_nav, 0, sizeof(g_nav));

    // 主任务创建 LVGL 定时器必须持锁（LVGL 跑在独立任务里）
    lvgl_port_lock(portMAX_DELAY);
    lv_timer_t* build_t = lv_timer_create(build_layer, 1000, nullptr);
    lv_timer_set_repeat_count(build_t, 1);   // 延迟 1 秒建一次覆盖层
    lv_timer_create(nav_poll, 150, nullptr); // 每 150ms 刷新一次
    lvgl_port_unlock();

    // 语音控制（零安装 App）：对小智说“开始导航”/“结束导航”，模型通过 MCP 调用
    McpServer::GetInstance().AddTool(
        "self.nav.start",
        "打开车载导航界面，让副屏切换显示到大箭头导航页。当用户说“开始导航”“打开导航”时调用此工具。",
        PropertyList({
            Property("turn", kPropertyTypeString, std::string("right")),
            Property("dist", kPropertyTypeInteger, 300, 0, 999999)
        }),
        [](const PropertyList& properties) -> ReturnValue {
            NavData d;
            memset(&d, 0, sizeof(d));
            std::string turn = properties["turn"].value<std::string>();
            strncpy(d.turn, turn.c_str(), sizeof(d.turn) - 1);
            d.dist     = properties["dist"].value<int>();
            d.manual   = true;
            d.fresh    = true;
            d.stamp_ms = nav_now_ms();
            nav_set(d);
            ESP_LOGI(TAG, "nav: mcp start turn=%s dist=%d", d.turn, d.dist);
            return std::string("已打开导航界面");
        });

    McpServer::GetInstance().AddTool(
        "self.nav.stop",
        "关闭车载导航界面，让副屏退回小智主页。当用户说“结束导航”“退出导航”“关闭导航”时调用此工具。",
        PropertyList(),
        [](const PropertyList&) -> ReturnValue {
            NavData d;
            memset(&d, 0, sizeof(d));
            nav_set(d);
            ESP_LOGI(TAG, "nav: mcp stop");
            return std::string("已关闭导航界面");
        });

    xTaskCreate(nav_tcp_task, "nav_tcp", 8192, nullptr, 5, nullptr);
    ESP_LOGI(TAG, "nav panel initialized");
}
