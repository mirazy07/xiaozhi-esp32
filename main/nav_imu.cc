#include "nav_imu.h"

#include <math.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "settings.h"

static const char* TAG = "NavIMU";

extern "C" void* nav_board_i2c_bus_handle(void);

// ---------------- QMI8658 寄存器（微雪官方 bsp_qmi8658） ----------------
#define QMI8658_WHO_AM_I   0x00
#define QMI8658_CTRL1      0x02
#define QMI8658_CTRL2      0x03
#define QMI8658_CTRL3      0x04
#define QMI8658_CTRL7      0x08
#define QMI8658_STATUS0    0x2E
#define QMI8658_AX_L       0x35
#define QMI8658_RESET      0x60
#define QMI8658_ACC_SENS   (4.0f / 32768.0f)       // CTRL2=0x95 -> ±4g
#define QMI8658_GYR_SENS   (512.0f / 32768.0f)     // CTRL3=0xD5 -> ±512dps (°/s)

static i2c_master_dev_handle_t s_qmi_dev = nullptr;
static bool s_available = false;
static uint32_t s_last_try_ms = 0;

// ---------------- LeanAngleMeter 算法状态（原样移植，坐标改由 QMI8658 读取） ----------------
static bool  s_calibrated = false;
static bool  s_cal_loaded = false;
static float s_vUp[3]    = {0.0f, 1.0f, 0.0f};
static float s_vRight[3] = {1.0f, 0.0f, 0.0f};
static float s_vFwd[3]   = {0.0f, 0.0f, -1.0f};

static float s_leanAngle = 0.0f;
static float s_rollRate = 0.0f;
static float s_gTotal = 0.0f;
static float s_gLongitudinal = 0.0f;
static float s_gLateral = 0.0f;

static float s_maxLeftLean = 0.0f;
static float s_maxRightLean = 0.0f;
static float s_maxG = 0.0f;
static float s_maxEnv[16];
static float s_recentEnv[16];
static unsigned long s_lastUpdMs = 0;
static unsigned long s_calibOkUntil = 0;

unsigned long nav_imu_now_ms(void) { return (unsigned long)(esp_timer_get_time() / 1000ULL); }
unsigned long nav_imu_calib_ok_ms(void) { return s_calibOkUntil; }

static bool qmi_write(uint8_t reg, uint8_t val) {
    uint8_t b[2] = {reg, val};
    return i2c_master_transmit(s_qmi_dev, b, 2, pdMS_TO_TICKS(60)) == ESP_OK;
}

static bool qmi_read(uint8_t reg, uint8_t* out, size_t len) {
    return i2c_master_transmit_receive(s_qmi_dev, &reg, 1, out, len, pdMS_TO_TICKS(60)) == ESP_OK;
}

static bool read_axes_g(float& ax, float& ay, float& az, float& gx, float& gy, float& gz) {
    uint8_t raw[12];
    if (!qmi_read(QMI8658_AX_L, raw, sizeof(raw))) return false;
    int16_t v[6];
    memcpy(v, raw, sizeof(v));
    // 传感器原始轴 -> 屏幕视觉系 (x 右, y 上, z 垂直屏幕向外)：QMI8658 相对面板旋转约 90°
    ax = (float)v[1] * QMI8658_ACC_SENS;
    ay = -(float)v[0] * QMI8658_ACC_SENS;
    az = (float)v[2] * QMI8658_ACC_SENS;
    gx = (float)v[4] * QMI8658_GYR_SENS;
    gy = -(float)v[3] * QMI8658_GYR_SENS;
    gz = (float)v[5] * QMI8658_GYR_SENS;
    return true;
}

static void update_basis_from_up(float ux, float uy, float uz) {
    float norm = sqrtf(ux * ux + uy * uy + uz * uz);
    if (norm < 0.3f) return;
    s_vUp[0] = ux / norm; s_vUp[1] = uy / norm; s_vUp[2] = uz / norm;

    float refFwd[3] = {0.0f, s_vUp[2], -s_vUp[1]};
    float rfNorm = sqrtf(refFwd[1] * refFwd[1] + refFwd[2] * refFwd[2]);
    if (rfNorm < 0.05f) { refFwd[1] = 1.0f; refFwd[2] = 0.0f; }
    else { refFwd[1] /= rfNorm; refFwd[2] /= rfNorm; }

    float dot = refFwd[0] * s_vUp[0] + refFwd[1] * s_vUp[1] + refFwd[2] * s_vUp[2];
    float px = refFwd[0] - dot * s_vUp[0];
    float py = refFwd[1] - dot * s_vUp[1];
    float pz = refFwd[2] - dot * s_vUp[2];
    float pNorm = sqrtf(px * px + py * py + pz * pz);
    if (pNorm > 0.05f) {
        s_vFwd[0] = px / pNorm; s_vFwd[1] = py / pNorm; s_vFwd[2] = pz / pNorm;
    }

    s_vRight[0] = s_vFwd[1] * s_vUp[2] - s_vFwd[2] * s_vUp[1];
    s_vRight[1] = s_vFwd[2] * s_vUp[0] - s_vFwd[0] * s_vUp[2];
    s_vRight[2] = s_vFwd[0] * s_vUp[1] - s_vFwd[1] * s_vUp[0];
    float rNorm = sqrtf(s_vRight[0] * s_vRight[0] + s_vRight[1] * s_vRight[1] + s_vRight[2] * s_vRight[2]);
    if (rNorm > 0.001f) {
        s_vRight[0] /= rNorm; s_vRight[1] /= rNorm; s_vRight[2] /= rNorm;
    }
}

extern "C" void nav_imu_reset_stats(void) {
    s_maxLeftLean = 0.0f;
    s_maxRightLean = 0.0f;
    s_maxG = 0.0f;
    s_gLongitudinal = 0.0f;
    s_gLateral = 0.0f;
    for (int i = 0; i < 16; i++) { s_maxEnv[i] = 0.15f; s_recentEnv[i] = 0.15f; }
}

static void load_calibration(void) {
    if (s_cal_loaded) return;
    s_cal_loaded = true;
    for (int i = 0; i < 16; i++) { s_maxEnv[i] = 0.15f; s_recentEnv[i] = 0.15f; }
    Settings st("nav_imu", false);
    s_calibrated = st.GetBool("cal", false);
    if (s_calibrated) {
        float ux = st.GetInt("ux", 0) / 10000.0f;
        float uy = st.GetInt("uy", 10000) / 10000.0f;
        float uz = st.GetInt("uz", 0) / 10000.0f;
        update_basis_from_up(ux, uy, uz);
        ESP_LOGI(TAG, "QMI8658 calibration loaded from NVS: up=(%.3f,%.3f,%.3f)", ux, uy, uz);
    }
}

static bool try_init_qmi(void) {
    load_calibration();
    void* bus = nav_board_i2c_bus_handle();
    if (!bus) return false;
    // 先试官方地址 0x6B，再试 0x6A
    const uint8_t addrs[2] = {0x6B, 0x6A};
    for (int k = 0; k < 2; k++) {
        i2c_device_config_t cfg = {};
        cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        cfg.device_address = addrs[k];
        cfg.scl_speed_hz = 400 * 1000;
        if (i2c_master_bus_add_device((i2c_master_bus_handle_t)bus, &cfg, &s_qmi_dev) != ESP_OK || !s_qmi_dev) {
            s_qmi_dev = nullptr;
            continue;
        }
        uint8_t id = 0;
        if (qmi_read(QMI8658_WHO_AM_I, &id, 1) && id == 0x05) {
            qmi_write(QMI8658_RESET, 0xB0);
            vTaskDelay(pdMS_TO_TICKS(12));
            qmi_write(QMI8658_CTRL1, 0x40);   // 地址自增
            qmi_write(QMI8658_CTRL7, 0x03);   // 使能加速度 + 陀螺仪
            qmi_write(QMI8658_CTRL2, 0x95);   // ±4g, 250Hz
            qmi_write(QMI8658_CTRL3, 0xD5);   // ±512dps, 250Hz
            vTaskDelay(pdMS_TO_TICKS(20));
            // 未校准过则采样静止重力作为初始向上向量
            if (!s_calibrated) {
                float sx = 0, sy = 0, sz = 0;
                int ok = 0;
                for (int i = 0; i < 8; i++) {
                    float ax, ay, az, gx, gy, gz;
                    if (read_axes_g(ax, ay, az, gx, gy, gz)) { sx += ax; sy += ay; sz += az; ok++; }
                    vTaskDelay(pdMS_TO_TICKS(5));
                }
                if (ok >= 4) update_basis_from_up(sx / ok, sy / ok, sz / ok);
            }
            s_available = true;
            s_lastUpdMs = nav_imu_now_ms();
            ESP_LOGI(TAG, "QMI8658 initialized OK at 0x%02X (WHO_AM_I=0x05)", addrs[k]);
            return true;
        }
        i2c_master_bus_rm_device(s_qmi_dev);
        s_qmi_dev = nullptr;
    }
    return false;
}

extern "C" bool nav_imu_available(void) { return s_available; }

extern "C" void nav_imu_calibrate(void) {
    if (!s_available) return;
    float sx = 0, sy = 0, sz = 0;
    int ok = 0;
    for (int i = 0; i < 20; i++) {
        float ax, ay, az, gx, gy, gz;
        if (read_axes_g(ax, ay, az, gx, gy, gz)) { sx += ax; sy += ay; sz += az; ok++; }
        vTaskDelay(pdMS_TO_TICKS(6));
    }
    if (ok >= 10) {
        update_basis_from_up(sx / ok, sy / ok, sz / ok);
        s_calibrated = true;
        s_calibOkUntil = nav_imu_now_ms() + 2000;
        s_leanAngle = 0.0f;
        Settings st("nav_imu", true);
        st.SetBool("cal", true);
        st.SetInt("ux", (int32_t)lroundf(s_vUp[0] * 10000.0f));
        st.SetInt("uy", (int32_t)lroundf(s_vUp[1] * 10000.0f));
        st.SetInt("uz", (int32_t)lroundf(s_vUp[2] * 10000.0f));
        ESP_LOGI(TAG, "QMI8658 calibrated & saved: up=(%.3f,%.3f,%.3f)", s_vUp[0], s_vUp[1], s_vUp[2]);
    }
}

extern "C" void nav_imu_poll(void) {
    uint32_t now = nav_imu_now_ms();
    if (!s_available) {
        if (now - s_last_try_ms > 2500) { s_last_try_ms = now; try_init_qmi(); }
        return;
    }
    if (now - s_lastUpdMs < 30) return; // ~33Hz 上限

    unsigned long prevUpd = s_lastUpdMs;
    s_lastUpdMs = now;
    float dt = (now - prevUpd) / 1000.0f;
    if (dt <= 0.0f || dt > 0.2f) dt = 0.03f;

    float ax, ay, az, gx, gy, gz;
    if (!read_axes_g(ax, ay, az, gx, gy, gz)) return;

    float aUp  = ax * s_vUp[0]    + ay * s_vUp[1]    + az * s_vUp[2];
    float aRt  = ax * s_vRight[0] + ay * s_vRight[1] + az * s_vRight[2];
    float aFwd = ax * s_vFwd[0]   + ay * s_vFwd[1]   + az * s_vFwd[2];

    s_rollRate = gx * s_vFwd[0] + gy * s_vFwd[1] + gz * s_vFwd[2];
    float accRoll = atan2f(-aRt, aUp) * (180.0f / (float)M_PI);

    float angleDiff = fabsf(accRoll - s_leanAngle);
    float alpha = 0.90f;
    if (angleDiff > 10.0f) alpha = 0.70f;
    else if (angleDiff > 3.0f) alpha = 0.82f;
    s_leanAngle = alpha * (s_leanAngle + s_rollRate * dt) + (1.0f - alpha) * accRoll;
    if (s_leanAngle > 65.0f) s_leanAngle = 65.0f;
    if (s_leanAngle < -65.0f) s_leanAngle = -65.0f;

    float rawLong = -aFwd;
    float rollRad = s_leanAngle * (float)M_PI / 180.0f;
    float gravityRt = -sinf(rollRad);
    float dynamicRt = -(aRt - gravityRt);
    float rawLat = dynamicRt + sinf(rollRad);

    const float G_ALPHA = 0.15f;
    s_gLongitudinal += G_ALPHA * (rawLong - s_gLongitudinal);
    s_gLateral      += G_ALPHA * (rawLat - s_gLateral);
    s_gTotal = sqrtf(s_gLongitudinal * s_gLongitudinal + s_gLateral * s_gLateral);

    if (s_leanAngle > s_maxRightLean) s_maxRightLean = s_leanAngle;
    if (-s_leanAngle > s_maxLeftLean) s_maxLeftLean = -s_leanAngle;
    if (s_gTotal > s_maxG) s_maxG = s_gTotal;

    float gAng = atan2f(-s_gLongitudinal, s_gLateral);
    const float PI2 = 6.2831853f;
    for (int i = 0; i < 16; i++) {
        float secAng = (float)i * (PI2 / 16.0f) - (float)M_PI;
        float diff = fabsf(gAng - secAng);
        while (diff > (float)M_PI) diff = PI2 - diff;
        if (diff < ((float)M_PI / 3.0f)) {
            float w = cosf(diff * 1.5f);
            if (w > 0.0f) {
                float rVal = s_gTotal * w;
                if (rVal > s_maxEnv[i]) s_maxEnv[i] = rVal;
                if (rVal > s_recentEnv[i]) s_recentEnv[i] = rVal;
            }
        }
        s_recentEnv[i] *= 0.9994f;
        if (s_recentEnv[i] < 0.15f) s_recentEnv[i] = 0.15f;
        if (s_maxEnv[i] < 0.15f) s_maxEnv[i] = 0.15f;
    }
}

extern "C" float nav_imu_lean_angle(void)   { return s_leanAngle; }
extern "C" float nav_imu_roll_rate(void)    { return s_rollRate; }
extern "C" float nav_imu_g_total(void)      { return s_gTotal; }
extern "C" float nav_imu_g_long(void)       { return s_gLongitudinal; }
extern "C" float nav_imu_g_lat(void)        { return s_gLateral; }
extern "C" float nav_imu_max_left(void)     { return s_maxLeftLean; }
extern "C" float nav_imu_max_right(void)    { return s_maxRightLean; }
extern "C" float nav_imu_max_g(void)        { return s_maxG; }
extern "C" const float* nav_imu_env_max(void)    { return s_maxEnv; }
extern "C" const float* nav_imu_env_recent(void) { return s_recentEnv; }
