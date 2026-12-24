#ifndef NAV_PANEL_H
#define NAV_PANEL_H

// 在 main.cc 的 app.Initialize() 之后调用一次。
// 内部会启动一个 HTTP 服务(端口 8080)接收手机推送的导航数据，
// 并在 LVGL 主线程上绘制一个覆盖式的导航页。
void nav_panel_init(void);
void nav_settings_toggle(void);
bool nav_settings_is_open(void);
void nav_panel_ble_snapshot_ex(const char* turn, int dist, int speed, int alt, int temp,
                               bool has_temp, float hdg, float mpp, const char* road, bool stop,
                               unsigned int rem_m, unsigned int rem_s,
                               unsigned char progress, unsigned char eta_h, unsigned char eta_m);

#endif
