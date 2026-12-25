#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// TF 卡（SDMMC 1-bit：GPIO11 CLK / GPIO10 CMD / GPIO9 D0，挂载 /sdcard）媒体模块：
// - 音乐：MP3（内嵌 minimp3）/ WAV（16bit PCM）→ 24kHz 单声道 → ES8311 板载喇叭；小智说话时自动静音避让
// - 图库：JPG/JPEG（jpeg_to_image_fit）/ BMP（24/32/16bit）→ 480x320 RGB565 左右跟手滑动切换
// 线程约定：nav_tf_ui_poll / gallery_touch_* 仅在 LVGL 定时器上下文调用；其余接口内部使用原子量或 SD 互斥锁。

void nav_tf_init(void);
void nav_tf_ui_poll(void);

// 音乐源与播放状态（供 nav_panel.cc 挂钩）
bool nav_tf_is_source(void);       // 当前音乐页是否由本地 TF 会话主导
bool nav_tf_is_playing(void);      // TF 是否正在发声（暂停为 false，但会话保留）
bool nav_tf_wants_open(void);      // TF 会话存在且用户未收起页面
void nav_tf_dismiss_ui(void);      // 收起音乐页但后台继续播放 TF 音乐
void nav_tf_on_manual_open(void);  // 手动打开音乐页时复位收起标志
bool nav_tf_music_cmd(int cmd);    // 1上一曲 2播放/暂停 3下一曲；返回 true 表示本地已处理
bool nav_tf_has_songs(void);
void nav_tf_toggle_source(void);   // 音乐页点左上角源标签：TF 本地 ↔ 手机音乐切换
void nav_tf_yield_to_phone(void);  // 手机开始播放音乐时结束本地会话让位（不干扰用户手动切回）
void nav_tf_start_from_ui(int cmd);// 音乐页无手机曲目时按播放/切歌启动本地 TF
const char* nav_tf_title(void);
const char* nav_tf_subtitle(void);
const char* nav_tf_lyric(void);
uint32_t nav_tf_pos_ms(void);
uint32_t nav_tf_dur_ms(void);
void nav_tf_draw_viz(uint16_t* dst, int w, int h);

// 横屏滑动图库
void nav_tf_open_gallery(void);
void nav_tf_close_gallery(void);
void nav_tf_rescan_now(void);
bool nav_tf_gallery_open(void);
void nav_tf_gallery_touch_down(int x, int y);
void nav_tf_gallery_touch_move(int x, int y);
void nav_tf_gallery_touch_up(int x, int y);

// HTTP 扩展与状态字段
bool nav_tf_handle_http(int fd, const char* req, int req_len);
void nav_tf_status_fields(char* out, int out_sz);
void nav_tf_refresh_theme(void);

// ---- 由 nav_panel.cc 实现的桥接函数（供 nav_tf.cc 调用）----
void nav_music_open_manual_bridge(void);
void nav_music_close_all_bridge(void);
void nav_music_send_phone_cmd_bridge(int cmd);
bool nav_music_phone_connected_bridge(void);

// ---- 由 nav_panel.cc 实现、custom_lcd_display.cc 调用的主页模式接口 ----
bool nav_is_launcher_visible(void);
void nav_notify_xiaozhi_chat_event(void);
void nav_notify_boot_xiaozhi(void);

#ifdef __cplusplus
}
#endif
