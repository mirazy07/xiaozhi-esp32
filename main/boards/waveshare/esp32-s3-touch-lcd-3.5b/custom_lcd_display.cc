
#include "config.h"
#include "custom_lcd_display.h"
#include "nav_tf.h"
extern "C" void nav_diag_mark(int step, uint32_t arg);
#include "lcd_display.h"
#include "assets/lang_config.h"
#include "settings.h"
#include "board.h"

#include <vector>
#include <cstring>
#include <mutex>

#include <esp_lcd_panel_io.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <esp_log.h>
#include <esp_err.h>
#include <esp_lvgl_port.h>
#include <esp_heap_caps.h>

#define TAG "CustomLcdDisplay"


static SemaphoreHandle_t trans_done_sem = NULL;
static uint16_t *trans_act;
static uint16_t *trans_buf_1;
static uint16_t *trans_buf_2;

// 导航竖屏模式：LVGL 画布临时切到 320x480，flush 时把每帧像素旋转映射到面板缓冲坐标
static volatile bool s_nav_portrait_mode = false;
void custom_lcd_set_nav_portrait(bool on) {
    s_nav_portrait_mode = on;
}

static CustomLcdDisplay* s_custom_lcd_self = nullptr;

// 供 nav_panel 远程诊断与激活码顶栏读取：记录最近一次非时钟状态、系统提示与 4~6 位激活码
static char s_real_status[96] = "";
static char s_sys_msg[128] = "";
static char s_act_code[16] = "";
static volatile uint32_t s_flush_timeouts = 0;

extern "C" const char* nav_xiaozhi_real_status(void) { return s_real_status; }
extern "C" const char* nav_xiaozhi_sys_msg(void) { return s_sys_msg; }
extern "C" const char* nav_xiaozhi_act_code(void) { return s_act_code; }
extern "C" uint32_t nav_lcd_flush_timeouts(void) { return s_flush_timeouts; }

static bool gb_is_digit_c(char c) { return c >= '0' && c <= '9'; }
static bool gb_is_clock_str(const char* s) {
    return s && strlen(s) == 5 && s[2] == ':' && gb_is_digit_c(s[0]) && gb_is_digit_c(s[1]) &&
           gb_is_digit_c(s[3]) && gb_is_digit_c(s[4]);
}

static void gb_extract_act_code(const char* msg) {
    if (!msg) return;
    int best_len = 0, best_pos = -1, cur_len = 0, cur_start = 0;
    for (int i = 0; ; ++i) {
        if (msg[i] >= '0' && msg[i] <= '9') {
            if (cur_len == 0) cur_start = i;
            cur_len++;
        } else {
            if (cur_len >= 4 && cur_len <= 6 && cur_len > best_len) { best_len = cur_len; best_pos = cur_start; }
            cur_len = 0;
            if (msg[i] == '\0') break;
        }
    }
    if (best_pos >= 0) {
        memcpy(s_act_code, msg + best_pos, (size_t)best_len);
        s_act_code[best_len] = '\0';
    }
}

void custom_lcd_apply_stopwatch_home(void) {
    if (s_custom_lcd_self) s_custom_lcd_self->ApplyStopwatchHomeStyle();
}

extern "C" const char* nav_xiaozhi_status_text(void) {
    return s_custom_lcd_self ? s_custom_lcd_self->GetStatusText() : "";
}

// ---------------------------------------------------------------------------
// StopWatch 小智主界面 + GrokBot 动态表情（借鉴 Ocean-lhy/xiaozhi-esp32 dev-grokbot）
// 原版 360x360 GBZ1 atlas -> 离线转 128x128 16 级灰度 RLE16（24 片段，内嵌 rodata）
// 无需 SPIFFS / miniz，LVGL 定时器 14fps 解码双缓冲，状态优先于表情（与原版一致）
// ---------------------------------------------------------------------------
extern "C" {
extern const uint8_t _binary_nav_grokbot_rle_start[];
extern const uint8_t _binary_nav_grokbot_rle_end[];
}

#define GB_SIZE 128
#define GB_MAX_CLIPS 32
#define GB_PERIOD_MS 70

struct GbClipInfo {
    char name[17];
    uint16_t nframes;
    uint16_t loop_start;
    uint32_t dptr;
};

struct GbPlayerState {
    bool inited = false;
    bool ok = false;
    uint32_t blob_size = 0;
    int nclips = 0;
    GbClipInfo clips[GB_MAX_CLIPS];
    int active_clip = -1;
    int frame = 0;
    uint16_t* fb[2] = {nullptr, nullptr};
    lv_image_dsc_t dsc[2];
    int cur_fb = 0;
    lv_obj_t* img = nullptr;
    lv_obj_t* capsule = nullptr;
    lv_obj_t* cap_label = nullptr;
    char cap_text[128] = {0};
    uint32_t cap_col = 0xF3F4EF;
    char req_emotion[32] = "neutral";
    char req_status[32] = "idle";
    char last_want[32] = {0};
    bool timer_started = false;
    std::mutex mtx;
};

static GbPlayerState s_gb;

static uint32_t gb_u16(const uint8_t* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8); }
static uint32_t gb_u32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void gb_parse() {
    if (s_gb.inited) return;
    s_gb.inited = true;
    const uint8_t* p = _binary_nav_grokbot_rle_start;
    uint32_t total = (uint32_t)(_binary_nav_grokbot_rle_end - _binary_nav_grokbot_rle_start);
    s_gb.blob_size = total;
    if (total < 12 || memcmp(p, "GBR1", 4) != 0) {
        ESP_LOGE(TAG, "GrokBot RLE bad magic, size=%lu", (unsigned long)total);
        return;
    }
    uint32_t w = gb_u16(p + 4), h = gb_u16(p + 6), nc = gb_u16(p + 10);
    if (w != GB_SIZE || h != GB_SIZE || nc == 0 || nc > GB_MAX_CLIPS || 12 + nc * 24 > total) {
        ESP_LOGE(TAG, "GrokBot RLE bad header w=%lu h=%lu nc=%lu", (unsigned long)w, (unsigned long)h, (unsigned long)nc);
        return;
    }
    s_gb.nclips = (int)nc;
    for (int i = 0; i < (int)nc; i++) {
        const uint8_t* r = p + 12 + i * 24;
        memcpy(s_gb.clips[i].name, r, 16);
        s_gb.clips[i].name[16] = '\0';
        s_gb.clips[i].nframes = (uint16_t)gb_u16(r + 16);
        s_gb.clips[i].loop_start = (uint16_t)gb_u16(r + 18);
        s_gb.clips[i].dptr = gb_u32(r + 20);
        if (s_gb.clips[i].nframes == 0 || s_gb.clips[i].dptr + (uint32_t)s_gb.clips[i].nframes * 8 > total) {
            ESP_LOGE(TAG, "GrokBot clip %d out of range", i);
            s_gb.nclips = 0;
            return;
        }
    }
    for (int i = 0; i < 2; i++) {
        s_gb.fb[i] = (uint16_t*)heap_caps_malloc(GB_SIZE * GB_SIZE * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_gb.fb[i]) {
            s_gb.fb[i] = (uint16_t*)heap_caps_malloc(GB_SIZE * GB_SIZE * sizeof(uint16_t), MALLOC_CAP_8BIT);
        }
        if (!s_gb.fb[i]) {
            ESP_LOGE(TAG, "GrokBot frame buffer alloc failed");
            return;
        }
        memset(&s_gb.dsc[i], 0, sizeof(lv_image_dsc_t));
        s_gb.dsc[i].header.magic = LV_IMAGE_HEADER_MAGIC;
        s_gb.dsc[i].header.cf = LV_COLOR_FORMAT_RGB565;
        s_gb.dsc[i].header.w = GB_SIZE;
        s_gb.dsc[i].header.h = GB_SIZE;
        s_gb.dsc[i].header.stride = GB_SIZE * 2;
        s_gb.dsc[i].data_size = GB_SIZE * GB_SIZE * sizeof(uint16_t);
        s_gb.dsc[i].data = (const uint8_t*)s_gb.fb[i];
    }
    s_gb.ok = true;
    ESP_LOGI(TAG, "GrokBot RLE ready: %d clips, %lu bytes, embedded in rodata", s_gb.nclips, (unsigned long)total);
}

static int gb_find_clip(const char* name) {
    if (!name) return -1;
    for (int i = 0; i < s_gb.nclips; i++) {
        if (strcmp(s_gb.clips[i].name, name) == 0) return i;
    }
    return -1;
}

static bool gb_decode_frame(int clip_idx, int frame_no, uint16_t* dst) {
    if (clip_idx < 0 || clip_idx >= s_gb.nclips || !dst) return false;
    const GbClipInfo& c = s_gb.clips[clip_idx];
    if (frame_no < 0 || frame_no >= c.nframes) return false;
    const uint8_t* base = _binary_nav_grokbot_rle_start + c.dptr;
    const uint8_t* fe = base + (uint32_t)frame_no * 8;
    uint32_t ro = gb_u32(fe), rl = gb_u32(fe + 4);
    const uint8_t* rle = base + (uint32_t)c.nframes * 8 + ro;
    if ((uint32_t)(rle - _binary_nav_grokbot_rle_start) + rl > s_gb.blob_size) return false;
    static uint16_t s_lut[16];
    static bool s_lut_ok = false;
    if (!s_lut_ok) {
        for (int v = 0; v < 16; v++) {
            uint32_t g8 = (uint32_t)v * 17;
            s_lut[v] = (uint16_t)(((g8 & 0xF8u) << 8) | ((g8 & 0xFCu) << 3) | (g8 >> 3));
        }
        s_lut_ok = true;
    }
    const uint32_t total_px = GB_SIZE * GB_SIZE;
    uint32_t pos = 0;
    for (uint32_t i = 0; i + 1 < rl; i += 2) {
        uint16_t tok = (uint16_t)gb_u16(rle + i);
        uint32_t v = (tok >> 12) & 0xFu;
        uint32_t run = (uint32_t)(tok & 0xFFFu);
        if (pos + run > total_px) run = total_px - pos;
        uint16_t col = s_lut[v];
        uint16_t* row = dst + pos;
        for (uint32_t k = 0; k < run; k++) row[k] = col;
        pos += run;
        if (pos >= total_px) break;
    }
    return pos == total_px;
}

// 24 个内置片段: idle listening thinking streaming searching loading waiting happy
// excited laughing proud curious playful shy surprised sad confused angry sleeping
// drowsy alerting notifying approving failed
static bool gb_is_builtin(const char* s) {
    static const char* const kBuiltins[24] = {
        "idle", "listening", "thinking", "streaming", "searching", "loading",
        "waiting", "happy", "excited", "laughing", "proud", "curious",
        "playful", "shy", "surprised", "sad", "confused", "angry",
        "sleeping", "drowsy", "alerting", "notifying", "approving", "failed"
    };
    for (int i = 0; i < 24; i++) if (strcmp(s, kBuiltins[i]) == 0) return true;
    return false;
}

static const char* gb_map_emotion_clip(const char* em) {
    if (!em) return "idle";
    if (gb_is_builtin(em)) return em;
    if (strcmp(em, "loving") == 0 || strcmp(em, "delicious") == 0) return "happy";
    if (strcmp(em, "funny") == 0 || strcmp(em, "silly") == 0 || strcmp(em, "winking") == 0 || strcmp(em, "kissy") == 0) return "playful";
    if (strcmp(em, "embarrassed") == 0) return "shy";
    if (strcmp(em, "confident") == 0 || strcmp(em, "cool") == 0) return "proud";
    if (strcmp(em, "crying") == 0) return "sad";
    if (strcmp(em, "sleepy") == 0) return "sleeping";
    if (strcmp(em, "shocked") == 0 || strcmp(em, "scared") == 0) return "surprised";
    if (strcmp(em, "warning") == 0) return "alerting";
    if (strcmp(em, "gear") == 0 || strcmp(em, "cloud_download") == 0 || strcmp(em, "download") == 0 || strcmp(em, "uploading") == 0) return "loading";
    if (strcmp(em, "cancel") == 0 || strcmp(em, "cloud_off") == 0) return "failed";
    if (strcmp(em, "link") == 0) return "approving";
    if (strcmp(em, "low_battery") == 0) return "drowsy";
    if (strcmp(em, "battery_connected") == 0 || strcmp(em, "waking") == 0) return "idle";
    return "idle";
}

static const char* gb_map_status_clip(const char* st) {
    if (!st) return "idle";
    if (strcmp(st, Lang::Strings::STANDBY) == 0 || strcmp(st, "idle") == 0) return "idle";
    if (strcmp(st, Lang::Strings::LISTENING) == 0) return "listening";
    if (strcmp(st, Lang::Strings::SPEAKING) == 0) return "streaming";
    if (strcmp(st, Lang::Strings::CONNECTING) == 0 || strcmp(st, Lang::Strings::LOADING_PROTOCOL) == 0 ||
        strcmp(st, Lang::Strings::INITIALIZING) == 0 || strcmp(st, Lang::Strings::LOADING_ASSETS) == 0) {
        return "loading";
    }
    if (strcmp(st, Lang::Strings::SCANNING_WIFI) == 0) return "searching";
    if (strcmp(st, Lang::Strings::REGISTERING_NETWORK) == 0 || strcmp(st, Lang::Strings::SERVER_NOT_FOUND) == 0 ||
        strcmp(st, Lang::Strings::PLEASE_WAIT) == 0) {
        return "waiting";
    }
    if (strcmp(st, Lang::Strings::DETECTING_MODULE) == 0 || strcmp(st, Lang::Strings::CHECKING_NEW_VERSION) == 0) return "searching";
    if (strcmp(st, Lang::Strings::ACTIVATION) == 0) return "idle";
    if (strcmp(st, Lang::Strings::CONNECTION_SUCCESSFUL) == 0) return "approving";
    if (strcmp(st, Lang::Strings::UPGRADING) == 0 || strcmp(st, Lang::Strings::OTA_UPGRADE) == 0) return "loading";
    if (strcmp(st, Lang::Strings::ERROR) == 0 || strcmp(st, Lang::Strings::SERVER_ERROR) == 0 ||
        strcmp(st, Lang::Strings::SERVER_TIMEOUT) == 0 || strcmp(st, Lang::Strings::SERVER_NOT_CONNECTED) == 0 ||
        strcmp(st, Lang::Strings::UPGRADE_FAILED) == 0 || strcmp(st, Lang::Strings::DOWNLOAD_ASSETS_FAILED) == 0) {
        return "failed";
    }
    if (strcmp(st, Lang::Strings::HELLO_MY_FRIEND) == 0) return "happy";
    // 与原版一致：未知 status 不遮蔽情绪动画
    return "idle";
}

static int gb_effective_clip() {
    char st[32], em[32];
    {
        std::lock_guard<std::mutex> lk(s_gb.mtx);
        strncpy(st, s_gb.req_status, sizeof(st) - 1); st[sizeof(st) - 1] = '\0';
        strncpy(em, s_gb.req_emotion, sizeof(em) - 1); em[sizeof(em) - 1] = '\0';
    }
    const char* sc = gb_map_status_clip(st);
    const char* want = (sc && strcmp(sc, "idle") != 0) ? sc : gb_map_emotion_clip(em);
    int idx = gb_find_clip(want);
    if (idx < 0) idx = gb_find_clip("idle");
    return idx;
}

static void style_sw_child_labels(lv_obj_t* parent, uint32_t hex_col) {
    if (!parent) return;
    lv_obj_set_style_text_color(parent, lv_color_hex(hex_col), 0);
    uint32_t n = lv_obj_get_child_count(parent);
    for (uint32_t i = 0; i < n; i++) {
        lv_obj_t* ch = lv_obj_get_child(parent, i);
        if (!ch) continue;
        if (lv_obj_check_type(ch, &lv_label_class)) {
            lv_obj_set_style_text_color(ch, lv_color_hex(hex_col), 0);
        } else {
            style_sw_child_labels(ch, hex_col);
        }
    }
}

// 安全截断 UTF-8 到 max_bytes 以内，不切断多字节汉字
static void gb_copy_utf8_trunc(char* dst, size_t dst_sz, const char* src, size_t max_bytes) {
    if (!dst || dst_sz == 0) return;
    dst[0] = '\0';
    if (!src) return;
    size_t len = strlen(src);
    if (len > max_bytes) len = max_bytes;
    while (len > 0) {
        size_t i = len - 1;
        while (i > 0 && ((unsigned char)src[i] & 0xC0) == 0x80) i--;
        unsigned char c = (unsigned char)src[i];
        size_t need = 1;
        if ((c & 0x80) == 0) need = 1;
        else if ((c & 0xE0) == 0xC0) need = 2;
        else if ((c & 0xF0) == 0xE0) need = 3;
        else if ((c & 0xF8) == 0xF0) need = 4;
        if (i + need <= len) break;
        len = i;
    }
    if (len >= dst_sz) len = dst_sz - 1;
    memcpy(dst, src, len);
    dst[len] = '\0';
}

void CustomLcdDisplay::ApplyStopwatchHomeStyle() {
    DisplayLockGuard lock(this);
    gb_parse();
    lv_obj_t* scr = lv_screen_active();
    if (!scr) return;

    lv_obj_set_style_bg_image_src(scr, nullptr, 0);
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    if (container_) {
        lv_obj_set_style_bg_image_src(container_, nullptr, 0);
        lv_obj_set_style_bg_color(container_, lv_color_hex(0x000000), 0);
        lv_obj_set_style_bg_opa(container_, LV_OPA_COVER, 0);
    }
    // WeChat 消息气泡列表保留在后台继续接收（不破坏原聊天历史逻辑），视觉层让给 StopWatch 主界面
    if (content_) {
        lv_obj_set_style_bg_opa(content_, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(content_, 0, 0);
        lv_obj_add_flag(content_, LV_OBJ_FLAG_HIDDEN);
    }
    if (top_bar_) {
        lv_obj_set_style_bg_opa(top_bar_, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(top_bar_, 0, 0);
        lv_obj_set_style_radius(top_bar_, 0, 0);
        lv_obj_align(top_bar_, LV_ALIGN_TOP_MID, 0, 2);
        style_sw_child_labels(top_bar_, 0xD0D4DC);
    }
    if (status_bar_) {
        lv_obj_set_style_bg_opa(status_bar_, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(status_bar_, 0, 0);
        lv_obj_align(status_bar_, LV_ALIGN_TOP_MID, 0, 4);
        style_sw_child_labels(status_bar_, 0xD0D4DC);
    }
    if (emoji_label_ && !lv_obj_has_flag(emoji_label_, LV_OBJ_FLAG_HIDDEN)) {
        lv_obj_add_flag(emoji_label_, LV_OBJ_FLAG_HIDDEN);
    }
    if (emoji_image_ && !lv_obj_has_flag(emoji_image_, LV_OBJ_FLAG_HIDDEN)) {
        lv_obj_add_flag(emoji_image_, LV_OBJ_FLAG_HIDDEN);
    }
    if (gif_controller_) {
        gif_controller_->Stop();
        gif_controller_.reset();
    }
    if (emoji_box_) {
        lv_obj_align(emoji_box_, LV_ALIGN_CENTER, 0, -22);
    }

    lv_display_t* disp = lv_display_get_default();
    int w = disp ? (int)lv_display_get_horizontal_resolution(disp) : 480;
    int h = disp ? (int)lv_display_get_vertical_resolution(disp) : 320;
    bool land = (w >= h);

    // 兼容经典非微信布局的 bottom_bar_（本板默认微信布局时 bottom_bar_ 为 nullptr）
    if (bottom_bar_) {
        lv_obj_set_width(bottom_bar_, w - 96);
        lv_obj_set_height(bottom_bar_, LV_SIZE_CONTENT);
        lv_obj_set_style_radius(bottom_bar_, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(bottom_bar_, lv_color_hex(0x12151C), 0);
        lv_obj_set_style_bg_opa(bottom_bar_, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(bottom_bar_, 1, 0);
        lv_obj_set_style_border_color(bottom_bar_, lv_color_hex(0x262C38), 0);
        lv_obj_set_style_border_opa(bottom_bar_, LV_OPA_COVER, 0);
        lv_obj_set_style_pad_left(bottom_bar_, 20, 0);
        lv_obj_set_style_pad_right(bottom_bar_, 20, 0);
        lv_obj_set_style_pad_top(bottom_bar_, 10, 0);
        lv_obj_set_style_pad_bottom(bottom_bar_, 10, 0);
        lv_obj_remove_flag(bottom_bar_, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_align(bottom_bar_, LV_ALIGN_BOTTOM_MID, 0, -16);
    }

    // GrokBot 白色小团子动画画布
    if (s_gb.ok && !s_gb.img) {
        if (gb_decode_frame(0, 0, s_gb.fb[0])) {
            lv_obj_t* im = lv_image_create(scr);
            lv_image_set_src(im, &s_gb.dsc[0]);
            lv_obj_remove_flag(im, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
            s_gb.img = im;
            ESP_LOGI(TAG, "GrokBot image widget created");
        }
    }
    if (s_gb.img) {
        lv_obj_align(s_gb.img, LV_ALIGN_CENTER, 0, -22);
        bool want_vis = land;
        if (want_vis && lv_obj_has_flag(s_gb.img, LV_OBJ_FLAG_HIDDEN)) lv_obj_remove_flag(s_gb.img, LV_OBJ_FLAG_HIDDEN);
        if (!want_vis && !lv_obj_has_flag(s_gb.img, LV_OBJ_FLAG_HIDDEN)) lv_obj_add_flag(s_gb.img, LV_OBJ_FLAG_HIDDEN);
    }

    // StopWatch 底部深色圆角字幕胶囊（自建，适配微信消息模式，不与 bottom_bar_ 冲突）
    if (!s_gb.capsule) {
        int cw = w - 96;
        lv_obj_t* cap = lv_obj_create(scr);
        lv_obj_set_size(cap, cw, LV_SIZE_CONTENT);
        lv_obj_set_layout(cap, LV_LAYOUT_NONE);
        lv_obj_set_style_radius(cap, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(cap, lv_color_hex(0x12151C), 0);
        lv_obj_set_style_bg_opa(cap, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(cap, 1, 0);
        lv_obj_set_style_border_color(cap, lv_color_hex(0x262C38), 0);
        lv_obj_set_style_border_opa(cap, LV_OPA_COVER, 0);
        lv_obj_set_style_pad_left(cap, 20, 0);
        lv_obj_set_style_pad_right(cap, 20, 0);
        lv_obj_set_style_pad_top(cap, 10, 0);
        lv_obj_set_style_pad_bottom(cap, 10, 0);
        lv_obj_set_style_shadow_width(cap, 0, 0);
        lv_obj_remove_flag(cap, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));
        lv_obj_align(cap, LV_ALIGN_BOTTOM_MID, 0, -16);

        lv_obj_t* lab = lv_label_create(cap);
        lv_obj_set_width(lab, cw - 44);
        lv_label_set_long_mode(lab, LV_LABEL_LONG_WRAP);
        lv_obj_set_style_text_align(lab, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_color(lab, lv_color_hex(0xF3F4EF), 0);
        lv_label_set_text(lab, "");
        lv_obj_align(lab, LV_ALIGN_CENTER, 0, 0);

        s_gb.capsule = cap;
        s_gb.cap_label = lab;
    }
    if (s_gb.capsule && s_gb.cap_label) {
        lv_obj_align(s_gb.capsule, LV_ALIGN_BOTTOM_MID, 0, -16);
        lv_label_set_text(s_gb.cap_label, s_gb.cap_text);
        lv_obj_set_style_text_color(s_gb.cap_label, lv_color_hex(s_gb.cap_col), 0);
        bool want_cap = land && (s_gb.cap_text[0] != '\0');
        if (want_cap && lv_obj_has_flag(s_gb.capsule, LV_OBJ_FLAG_HIDDEN)) lv_obj_remove_flag(s_gb.capsule, LV_OBJ_FLAG_HIDDEN);
        if (!want_cap && !lv_obj_has_flag(s_gb.capsule, LV_OBJ_FLAG_HIDDEN)) lv_obj_add_flag(s_gb.capsule, LV_OBJ_FLAG_HIDDEN);
    }

    if (!s_gb.timer_started) {
        s_gb.timer_started = true;
        lv_timer_create(&CustomLcdDisplay::grok_timer_cb, GB_PERIOD_MS, nullptr);
    }
}

void CustomLcdDisplay::grok_timer_cb(lv_timer_t* t) {
    (void)t;
    if (!s_custom_lcd_self) return;
    if (!s_gb.ok || !s_gb.img) return;
    CustomLcdDisplay* self = s_custom_lcd_self;

    lv_display_t* disp = lv_display_get_default();
    int w = disp ? (int)lv_display_get_horizontal_resolution(disp) : 480;
    int h = disp ? (int)lv_display_get_vertical_resolution(disp) : 320;
    if (w < h || nav_is_launcher_visible()) {
        // 竖屏导航/音乐/设置页：隐藏主页 GrokBot 与字幕胶囊，停止解码省 CPU
        if (!lv_obj_has_flag(s_gb.img, LV_OBJ_FLAG_HIDDEN)) lv_obj_add_flag(s_gb.img, LV_OBJ_FLAG_HIDDEN);
        if (s_gb.capsule && !lv_obj_has_flag(s_gb.capsule, LV_OBJ_FLAG_HIDDEN)) lv_obj_add_flag(s_gb.capsule, LV_OBJ_FLAG_HIDDEN);
        return;
    }

    if (lv_obj_has_flag(s_gb.img, LV_OBJ_FLAG_HIDDEN)) {
        lv_obj_remove_flag(s_gb.img, LV_OBJ_FLAG_HIDDEN);
    }
    if (s_gb.capsule) {
        bool want_cap = (s_gb.cap_text[0] != '\0');
        bool has_h = lv_obj_has_flag(s_gb.capsule, LV_OBJ_FLAG_HIDDEN);
        if (want_cap && has_h) lv_obj_remove_flag(s_gb.capsule, LV_OBJ_FLAG_HIDDEN);
        if (!want_cap && !has_h) lv_obj_add_flag(s_gb.capsule, LV_OBJ_FLAG_HIDDEN);
    }
    if (self->emoji_label_ && !lv_obj_has_flag(self->emoji_label_, LV_OBJ_FLAG_HIDDEN)) {
        lv_obj_add_flag(self->emoji_label_, LV_OBJ_FLAG_HIDDEN);
    }
    if (self->emoji_image_ && !lv_obj_has_flag(self->emoji_image_, LV_OBJ_FLAG_HIDDEN)) {
        lv_obj_add_flag(self->emoji_image_, LV_OBJ_FLAG_HIDDEN);
    }

    int ci = gb_effective_clip();
    if (ci < 0) return;
    if (ci != s_gb.active_clip) {
        s_gb.active_clip = ci;
        s_gb.frame = s_gb.clips[ci].loop_start;
        if (s_gb.frame >= s_gb.clips[ci].nframes) s_gb.frame = 0;
        strncpy(s_gb.last_want, s_gb.clips[ci].name, sizeof(s_gb.last_want) - 1);
        s_gb.last_want[sizeof(s_gb.last_want) - 1] = '\0';
        ESP_LOGI(TAG, "GrokBot clip -> %s", s_gb.last_want);
    }

    int back = s_gb.cur_fb ^ 1;
    if (gb_decode_frame(ci, s_gb.frame, s_gb.fb[back])) {
        s_gb.cur_fb = back;
        lv_image_set_src(s_gb.img, &s_gb.dsc[s_gb.cur_fb]);
    }
    s_gb.frame++;
    if (s_gb.frame >= s_gb.clips[ci].nframes) {
        uint16_t ls = s_gb.clips[ci].loop_start;
        s_gb.frame = (ls < s_gb.clips[ci].nframes) ? ls : 0;
    }
}

void CustomLcdDisplay::SetupUI() {
    LcdDisplay::SetupUI();
    s_custom_lcd_self = this;
    gb_parse();
    ApplyStopwatchHomeStyle();
}

void CustomLcdDisplay::SetChatMessage(const char* role, const char* content) {
    if (role && strcmp(role, "system") == 0 && content && content[0] != '\0') {
        strncpy(s_sys_msg, content, sizeof(s_sys_msg) - 1);
        s_sys_msg[sizeof(s_sys_msg) - 1] = '\0';
        gb_extract_act_code(content);
        strncpy(s_real_status, content, sizeof(s_real_status) - 1);
        s_real_status[sizeof(s_real_status) - 1] = '\0';
    }
    LcdDisplay::SetChatMessage(role, content);
    if (role && strcmp(role, "system") != 0 && content && content[0] != '\0') {
        if (strcmp(role, "user") == 0) nav_notify_xiaozhi_chat_event();
        {
            std::lock_guard<std::mutex> lk(s_gb.mtx);
            gb_copy_utf8_trunc(s_gb.cap_text, sizeof(s_gb.cap_text), content, 104);
            s_gb.cap_col = (strcmp(role, "user") == 0) ? 0xD0D4DC : 0xF3F4EF;
        }
    }
    ApplyStopwatchHomeStyle();
}

bool CustomLcdDisplay::SetEmotion(const char* emotion) {
    if (!emotion) return false;
    {
        std::lock_guard<std::mutex> lk(s_gb.mtx);
        strncpy(s_gb.req_emotion, emotion, sizeof(s_gb.req_emotion) - 1);
        s_gb.req_emotion[sizeof(s_gb.req_emotion) - 1] = '\0';
    }
    if (s_gb.ok) return true;
    return LcdDisplay::SetEmotion(emotion);
}

void CustomLcdDisplay::SetStatus(const char* status) {
    if (status && !gb_is_clock_str(status)) {
        strncpy(s_real_status, status, sizeof(s_real_status) - 1);
        s_real_status[sizeof(s_real_status) - 1] = '\0';
        if (strstr(status, "待命") || strstr(status, "Standby") || strstr(status, "standby")) {
            s_act_code[0] = '\0';
        }
    }
    {
        std::lock_guard<std::mutex> lk(s_gb.mtx);
        strncpy(s_gb.req_status, status ? status : "idle", sizeof(s_gb.req_status) - 1);
        s_gb.req_status[sizeof(s_gb.req_status) - 1] = '\0';
    }
    LcdDisplay::SetStatus(status);
}

bool CustomLcdDisplay::lvgl_port_flush_io_ready_callback(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *edata, void *user_ctx)
{
    BaseType_t taskAwake = pdFALSE;
    lv_display_t *disp_drv = (lv_display_t *)user_ctx;
    assert(disp_drv != NULL);
    if (trans_done_sem) {
        xSemaphoreGiveFromISR(trans_done_sem, &taskAwake);
    }
    return false;
}

void CustomLcdDisplay::lvgl_port_flush_callback(lv_display_t *drv, const lv_area_t *area, uint8_t *color_map)
{
    assert(drv != NULL);
    esp_lcd_panel_handle_t panel_handle = (esp_lcd_panel_handle_t)lv_display_get_driver_data(drv);
    assert(panel_handle != NULL);

    size_t len = lv_area_get_size(area);
    lv_draw_sw_rgb565_swap(color_map, len);

    const int x_start = area->x1;
    const int x_end = area->x2;
    const int y_start = area->y1;
    const int y_end = area->y2;
    const int width = x_end - x_start + 1;
    const int height = y_end - y_start + 1;
    
    int32_t hor_res = lv_display_get_horizontal_resolution(drv);
    int32_t ver_res = lv_display_get_vertical_resolution(drv);

    // printf("hor_res: %ld, ver_res: %ld\r\n", hor_res, ver_res);
    // printf("x_start: %d, x_end: %d, y_start: %d, y_end: %d, width: %d, height: %d\r\n", x_start, x_end, y_start, y_end, width, height);
    uint16_t *from = (uint16_t *)color_map;
    uint16_t *to = NULL;

    if (DISPLAY_TRANS_SIZE > 0) {
        assert(trans_buf_1 != NULL);

        int x_draw_start = 0;
        int x_draw_end = 0;
        int y_draw_start = 0;
        int y_draw_end = 0;
        int trans_count = 0;

        // 直接按 LVGL 实际分辨率判定竖屏导航，避免全局标志位不同步导致
        // 320x480 画布被当作 480x320 横屏写出（文字转 90° + 右侧露出主页壁纸）。
        const bool portrait_nav = (hor_res == 320 && ver_res == 480);
        if (portrait_nav || (s_nav_portrait_mode && hor_res == 320 && ver_res == 480)) {
            static bool s_logged = false;
            if (!s_logged) {
                ESP_LOGI(TAG, "nav portrait native 320x480 direct flush active");
                s_logged = true;
            }
            // 官方 BSP 确认原生面板 RAM 为 320 宽 x 480 高，原生直写零旋转、零越界，满屏铺满。
            const int SW = 320;
            const int SH = 480;
            int y_lo = y_start < 0 ? 0 : y_start;
            int y_hi = y_end > SH - 1 ? SH - 1 : y_end;
            int x_lo = x_start < 0 ? 0 : x_start;
            int x_hi = x_end > SW - 1 ? SW - 1 : x_end;
            int wc = x_hi - x_lo + 1;
            if (wc <= 0 || y_hi < y_lo) {
                lv_disp_flush_ready(drv);
                return;
            }
            uint16_t* cur = trans_buf_1;
            bool first = true;
            for (int py0 = y_lo; py0 <= y_hi; py0 += 10) {
                int nb = (py0 + 10 <= y_hi + 1) ? 10 : (y_hi + 1 - py0);
                cur = (cur == trans_buf_1) ? trans_buf_2 : trans_buf_1;
                for (int r = 0; r < nb; r++) {
                    const uint16_t* srow = from + (size_t)((py0 + r) - y_start) * width + (x_lo - x_start);
                    memcpy(cur + r * SW + x_lo, srow, (size_t)wc * sizeof(uint16_t));
                }
                if (first) {
                    xSemaphoreGive(trans_done_sem);
                    first = false;
                }
                if (xSemaphoreTake(trans_done_sem, pdMS_TO_TICKS(80)) != pdTRUE) {
                    s_flush_timeouts++;
                    xSemaphoreGive(trans_done_sem); // 补回令牌，杜绝 DMA 丢中断导致 LVGL 永久死等
                }
                esp_lcd_panel_draw_bitmap(panel_handle, 0, py0, SW, py0 + nb, cur);
            }
            lv_disp_flush_ready(drv);
            return;
        }

        trans_act = trans_buf_1;
        lv_display_rotation_t rotate = LV_DISPLAY_ROTATION;

        int x_start_tmp = 0;
        int x_end_tmp = 0;
        int max_width = 0;
        int trans_width = 0;

        int y_start_tmp = 0;
        int y_end_tmp = 0;
        int max_height = 0;
        int trans_height = 0;

        if (LV_DISPLAY_ROTATION_270 == rotate || LV_DISPLAY_ROTATION_90 == rotate) {
            max_width = ((DISPLAY_TRANS_SIZE / height) > width) ? (width) : (DISPLAY_TRANS_SIZE / height);
            trans_count = width / max_width + (width % max_width ? (1) : (0));

            x_start_tmp = x_start;
            x_end_tmp = x_end;
        } else {
            max_height = ((DISPLAY_TRANS_SIZE / width) > height) ? (height) : (DISPLAY_TRANS_SIZE / width);
            trans_count = height / max_height + (height % max_height ? (1) : (0));

            y_start_tmp = y_start;
            y_end_tmp = y_end;
        }

        for (int i = 0; i < trans_count; i++) {

            if (LV_DISPLAY_ROTATION_90 == rotate) {
                trans_width = (x_end - x_start_tmp + 1) > max_width ? max_width : (x_end - x_start_tmp + 1);
                x_end_tmp = (x_end - x_start_tmp + 1) > max_width ? (x_start_tmp + max_width - 1) : x_end;
            } else if (LV_DISPLAY_ROTATION_270 == rotate) {
                trans_width = (x_end_tmp - x_start + 1) > max_width ? max_width : (x_end_tmp - x_start + 1);
                x_start_tmp = (x_end_tmp - x_start + 1) > max_width ? (x_end_tmp - trans_width + 1) : x_start;
            } else if (LV_DISPLAY_ROTATION_0 == rotate) {
                trans_height = (y_end - y_start_tmp + 1) > max_height ? max_height : (y_end - y_start_tmp + 1);
                y_end_tmp = (y_end - y_start_tmp + 1) > max_height ? (y_start_tmp + max_height - 1) : y_end;
            } else {
                trans_height = (y_end_tmp - y_start + 1) > max_height ? max_height : (y_end_tmp - y_start + 1);
                y_start_tmp = (y_end_tmp - y_start + 1) > max_height ? (y_end_tmp - max_height + 1) : y_start;
            }

            trans_act = (trans_act == trans_buf_1) ? (trans_buf_2) : (trans_buf_1);
            to = trans_act;

            switch (rotate) {
            case LV_DISPLAY_ROTATION_90:
                for (int y = 0; y < height; y++) {
                    for (int x = 0; x < trans_width; x++) {
                        *(to + x * height + (height - y - 1)) = *(from + y * width + (x_start_tmp - x_start) + x);
                    }
                }
                x_draw_start = ver_res - y_end - 1;
                x_draw_end = ver_res - y_start - 1;
                y_draw_start = x_start_tmp;
                y_draw_end = x_end_tmp;
                break;
            case LV_DISPLAY_ROTATION_270:
                for (int y = 0; y < height; y++) {
                    for (int x = 0; x < trans_width; x++) {
                        *(to + (trans_width - x - 1) * height + y) = *(from + y * width + (x_start_tmp - x_start) + x);
                    }
                }
                x_draw_start = y_start;
                x_draw_end = y_end;
                y_draw_start = hor_res - x_end_tmp - 1;
                y_draw_end = hor_res - x_start_tmp - 1;
                break;
            case LV_DISPLAY_ROTATION_180:
                for (int y = 0; y < trans_height; y++) {
                    for (int x = 0; x < width; x++) {
                        *(to + (trans_height - y - 1)*width + (width - x - 1)) = *(from + (y_start_tmp - y_start) * width + y * (width) + x);
                    }
                }
                x_draw_start = hor_res - x_end - 1;
                x_draw_end = hor_res - x_start - 1;
                y_draw_start = ver_res - y_end_tmp - 1;
                y_draw_end = ver_res - y_start_tmp - 1;
                break;
            case LV_DISPLAY_ROTATION_0:
                for (int y = 0; y < trans_height; y++) {
                    for (int x = 0; x < width; x++) {
                        *(to + y * (width) + x) = *(from + (y_start_tmp - y_start) * width + y * (width) + x);
                    }
                }
                x_draw_start = x_start;
                x_draw_end = x_end;
                y_draw_start = y_start_tmp;
                y_draw_end = y_end_tmp;
                break;
            default:
                break;
            }

            if (0 == i) {
                // if (disp_ctx->draw_wait_cb) {
                //     disp_ctx->draw_wait_cb(disp_ctx->panel_handle->user_data);
                // }
                xSemaphoreGive(trans_done_sem);
            }

            if (xSemaphoreTake(trans_done_sem, pdMS_TO_TICKS(80)) != pdTRUE) {
                s_flush_timeouts++;
                xSemaphoreGive(trans_done_sem); // 超时自愈，杜绝 portMAX_DELAY 死锁
            }
            // printf("i: %d, x_draw_start: %d, x_draw_end: %d, y_draw_start: %d, y_draw_end: %d\r\n", i, x_draw_start, x_draw_end, y_draw_start, y_draw_end);
            esp_lcd_panel_draw_bitmap(panel_handle, x_draw_start, y_draw_start, x_draw_end + 1, y_draw_end + 1, to);

            if (LV_DISPLAY_ROTATION_90 == rotate) {
                x_start_tmp += max_width;
            } else if (LV_DISPLAY_ROTATION_270 == rotate) {
                x_end_tmp -= max_width;
            } if (LV_DISPLAY_ROTATION_0 == rotate) {
                y_start_tmp += max_height;
            } else {
                y_end_tmp -= max_height;
            }
        }
    } else {
        esp_lcd_panel_draw_bitmap(panel_handle, x_start, y_start, x_end + 1, y_end + 1, color_map);
    }
    lv_disp_flush_ready(drv);
}

CustomLcdDisplay::CustomLcdDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                           int width, int height, int offset_x, int offset_y, bool mirror_x, bool mirror_y, bool swap_xy)
    : LcdDisplay(panel_io, panel, width, height) {
    //     width_ = width;
    // height_ = height;

    // draw white
    std::vector<uint16_t> buffer(width_, 0xFFFF);
    for (int y = 0; y < height_; y++) {
        esp_lcd_panel_draw_bitmap(panel_, 0, y, width_, y + 1, buffer.data());
    }

    // Set the display to on
    ESP_LOGI(TAG, "Turning display on");
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_, true));

    ESP_LOGI(TAG, "Initialize LVGL library");
    lv_init();

    ESP_LOGI(TAG, "Initialize LVGL port");
    lvgl_port_cfg_t port_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    port_cfg.task_priority = 4;
    port_cfg.timer_period_ms = 30;
    lvgl_port_init(&port_cfg);
    trans_done_sem = xSemaphoreCreateCounting(1, 0);
    trans_buf_1 = (uint16_t *)heap_caps_malloc(DISPLAY_TRANS_SIZE * sizeof(uint16_t), MALLOC_CAP_DMA);
    trans_buf_2 = (uint16_t *)heap_caps_malloc(DISPLAY_TRANS_SIZE * sizeof(uint16_t), MALLOC_CAP_DMA);
#if 0
    ESP_LOGI(TAG, "Adding LCD screen");
    const lvgl_port_display_cfg_t display_cfg = {
        .io_handle = panel_io_,
        .panel_handle = panel_,
        .control_handle = nullptr,
        .buffer_size = static_cast<uint32_t>(width_ * height_),
        .double_buffer = false,
        .trans_size = 0,
        .hres = static_cast<uint32_t>(width_),
        .vres = static_cast<uint32_t>(height_),
        .monochrome = false,
        .rotation = {
            .swap_xy = swap_xy,
            .mirror_x = mirror_x,
            .mirror_y = mirror_y,
        },
        .color_format = LV_COLOR_FORMAT_RGB565,
        .flags = {
            .buff_dma = 0,
            .buff_spiram = 1,
            .sw_rotate = 0,
            .swap_bytes = 1,
            .full_refresh = 1,
            .direct_mode = 0,
        },
    };

    display_ = lvgl_port_add_disp(&display_cfg);
    lv_display_set_flush_cb(display_, lvgl_port_flush_callback);
#else

    uint32_t buffer_size = 0;
    lv_color_t *buf1 = NULL;
    lvgl_port_lock(0);
    uint8_t color_bytes = lv_color_format_get_size(LV_COLOR_FORMAT_RGB565);
    display_ = lv_display_create(width_, height_);
    lv_display_set_flush_cb(display_, lvgl_port_flush_callback);
    buffer_size = width_ * height_;
    buf1 = (lv_color_t *)heap_caps_aligned_alloc(1, buffer_size * color_bytes, MALLOC_CAP_SPIRAM);
    lv_display_set_buffers(display_, buf1, NULL, buffer_size * color_bytes, LV_DISPLAY_RENDER_MODE_FULL);
    lv_display_set_driver_data(display_, panel_);
    lvgl_port_unlock();

#endif

    esp_lcd_panel_io_callbacks_t cbs = {
        .on_color_trans_done = lvgl_port_flush_io_ready_callback,
    };
    /* Register done callback */
    esp_lcd_panel_io_register_event_callbacks(panel_io_, &cbs, display_);

    esp_lcd_panel_disp_on_off(panel_, false);

    if (display_ == nullptr) {
        ESP_LOGE(TAG, "Failed to add display");
        return;
    }

    if (offset_x != 0 || offset_y != 0) {
        lv_display_set_offset(display_, offset_x, offset_y);
    }

    // Note: SetupUI() should be called by Application::Initialize(), not in constructor
    // to ensure lvgl objects are created after the display is fully initialized.
}