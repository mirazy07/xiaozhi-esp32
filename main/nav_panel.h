#ifndef NAV_PANEL_H
#define NAV_PANEL_H

#include <stdint.h>

// 在 main.cc 的 app.Initialize() 之后调用一次。
// 内部会启动一个 HTTP 服务(端口 8080)接收手机推送的导航数据，
// 并在 LVGL 主线程上绘制一个覆盖式的导航页。
// 统一 StopWatch 点阵字库画布标签（所有自定义页面共用同一套 16x16 中文 + 12px ASCII 字形）
void* nav_ui_make_cjk_text(void* parent, int x, int y, int w, int h,
                           const char* txt, uint32_t fg, uint32_t bg,
                           bool center, bool bold,
                           uint8_t** buf_out, int* stride_out);
void nav_ui_set_cjk_text(void* cv, uint8_t* buf, int stride, int w, int h,
                         uint32_t bg, const char* txt, uint32_t fg,
                         bool center, bool bold);
void nav_panel_init(void);
void nav_settings_toggle(void);
void nav_settings_set(bool open);
bool nav_settings_is_open(void);
bool nav_ui_is_light(void);
bool nav_music_toggle(void);
bool nav_music_is_open(void);
void nav_panel_ble_snapshot_ex(const char* turn, int dist, int speed, int alt, int temp,
                               bool has_temp, float hdg, float mpp, const char* road, bool stop,
                               uint32_t rem_m, uint32_t rem_s,
                               uint8_t progress, uint8_t eta_h, uint8_t eta_m);

#endif

#ifdef __cplusplus
extern "C" {
#endif
void nav_panel_ble_diag_query(void);
void nav_panel_ble_mem_query(void);
void nav_panel_ble_trace_query(void);
#ifdef __cplusplus
}
#endif
