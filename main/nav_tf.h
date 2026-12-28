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

// ---- Wi-Fi 网络收音机 / MP3 播客引擎（引擎在 nav_tf.cc，UI 在 nav_panel.cc）----
// 铁律：音乐页副屏绝不外放歌曲；本机喇叭只在用户主动进收音机/播客页点播放时使用。
// 小智语音交互/OTA（DeviceState != kDeviceStateIdle）或退出收音机页立即停流让出声卡。
typedef struct {
    char name[80];
    char url[256];
    char tag[16];
    int dur_s;     // 播客已知总时长（秒）；0 表示直播或未知
    bool is_pod;   // true 表示 MP3 文件播客（支持进度显示与 Range 断点续播）
} NavRadioStation;
#define NAV_RADIO_BUILTIN_COUNT 27

int nav_radio_station_count(void);
const NavRadioStation* nav_radio_station(int idx);
int nav_radio_cur_index(void);        // -1 表示正在播放通过 URL 下发的临时单集
const char* nav_radio_cur_name(void);
const char* nav_radio_cur_tag(void);
bool nav_radio_wants_play(void);
bool nav_radio_is_playing(void);
bool nav_radio_is_busy(void);
const char* nav_radio_status_text(void);
int nav_radio_bitrate_kbps(void);
int nav_radio_buf_ms(void);          // 当前 PCM 环形缓冲余量（毫秒），诊断预缓冲/抗抖动
uint32_t nav_radio_pos_ms(void);
uint32_t nav_radio_dur_ms(void);
bool nav_radio_is_pod(void);
void nav_radio_play_pause(void);
void nav_radio_play_index(int idx);
void nav_radio_prev(void);
void nav_radio_next(void);
void nav_radio_set_want_play(bool on);
void nav_radio_stop_for_voice(void);  // 立即停流让出小智音频通道
void nav_radio_play_custom(const char* url, const char* name, int dur_s, bool is_pod);
int  nav_radio_set_podcasts(const NavRadioStation* items, int count); // 手机 RSS 解析后批量推送
void nav_radio_init_engine(void);     // 幂等创建后台流任务

// ---- 由 nav_panel.cc 实现的桥接函数（供 nav_tf.cc 调用）----
void nav_music_open_manual_bridge(void);
void nav_music_close_all_bridge(void);
void nav_music_send_phone_cmd_bridge(int cmd);
bool nav_music_phone_connected_bridge(void);

// ---- 由 nav_panel.cc 实现、custom_lcd_display.cc 调用的主页模式接口 ----
// ---- 电子徽章（StopWatch 风格 8 槽位 320x320 展示，替代首页原相册入口）----
// 存储：PSRAM 常驻解码后像素；有 TF 卡时原 JPEG 另存 /sdcard/badge/slot1..8.jpg 重启自动恢复。
// 槽位参数 slot0 一律为 0..7（HTTP 接口对外用 1..8 槽号）。全部状态只放 RAM/TF 卡，绝不写 NVS。
bool nav_badge_has_slot(int slot0);
int  nav_badge_slot_count(void);             // 槽位总数（v41.64 起为 8）
int  nav_badge_active_slot(void);              // 返回 0..7
void nav_badge_set_active(int slot0);
void nav_badge_delete_slot(int slot0);       // 删除指定槽位图片与 TF 卡文件
bool nav_badge_ui_open_state(void);          // 由 nav_panel.cc 实现：徽章页当前是否在前台
int  nav_badge_next_filled(int slot0, int dir);// 找下一个有图槽位（dir=+1/-1），无图返回 -1
bool nav_badge_copy_px(int slot0, uint16_t* dst, int dst_stride_px, int out_w = 240, int out_h = 240); // 缩放拷贝 RGB565
uint32_t nav_badge_rev(void);                  // 图像/槽位变化版本号
bool nav_badge_slide_enabled(void);
void nav_badge_set_slide(bool on);
bool nav_badge_sd_mode(void);
bool nav_badge_take_open_req(void);            // 消费手机端“打开徽章页”请求（UI tick 调用）
bool nav_badge_take_close_req(void);           // 消费手机端“关闭徽章页”请求（UI tick 调用）
void nav_badge_tick_poll(void);                // 非阻塞后台恢复 TF 卡槽位（UI tick 调用）

bool nav_is_launcher_visible(void);
void nav_notify_xiaozhi_chat_event(void);
void nav_notify_boot_xiaozhi(void);

#ifdef __cplusplus
}
#endif
