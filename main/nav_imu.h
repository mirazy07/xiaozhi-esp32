#pragma once

// QMI8658 数据层 + esp32_Navigation LeanAngleMeter 倾角/G 值算法层
// 仅在 LVGL 定时器线程调用（nav_imu_poll 内部自带 30Hz 节流与互斥）

extern "C" {
bool  nav_imu_available(void);
void  nav_imu_poll(void);           // 建议 30~50ms 周期调用（非倾角页也可低频调用保持极值）
void  nav_imu_calibrate(void);      // 以当前静止重力方向校准车身零点，存 NVS
void  nav_imu_reset_stats(void);    // 清零最大倾角/G 值/包络统计

float nav_imu_lean_angle(void);     // 当前倾角（右倾正、左倾负，单位 °）
float nav_imu_roll_rate(void);      // 滚转角速度 °/s
float nav_imu_g_total(void);        // 综合动态 G
float nav_imu_g_long(void);         // 纵向动态 G（+加速，-减速）
float nav_imu_g_lat(void);          // 横向动态 G（+右弯，-左弯）
float nav_imu_max_left(void);
float nav_imu_max_right(void);
float nav_imu_max_g(void);
const float* nav_imu_env_max(void);     // 16 扇区会话包络
const float* nav_imu_env_recent(void);  // 16 扇区近期包络
unsigned long nav_imu_calib_ok_ms(void); // 最近一次校准成功时刻（millis）
unsigned long nav_imu_now_ms(void);
}
