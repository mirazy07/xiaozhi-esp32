#include "nav_tf.h"
extern "C" void nav_diag_mark(int step, uint32_t arg);
#include "nav_panel.h"

#include <lvgl.h>
#include <esp_log.h>
#include <esp_err.h>
#include <esp_heap_caps.h>
#include <esp_attr.h>
#include <esp_timer.h>

#include <dirent.h>
#include <sys/stat.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>

#include <atomic>
#include <string>
#include <vector>
#include <utility>
#include <algorithm>
#include <new>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "driver/gpio.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include "esp_vfs_fat.h"
#include "esp_lvgl_port.h"
#include "lwip/sockets.h"

#include "board.h"
#include "audio_codec.h"
#include "application.h"
#include "device_state.h"
#include "mcp_server.h"
#include "settings.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"

#include "display/lvgl_display/jpg/jpeg_to_image.h"

#pragma GCC diagnostic ignored "-Wframe-larger-than=1536"
#define MINIMP3_IMPLEMENTATION
#include "minimp3.h"

LV_FONT_DECLARE(font_noto_sans_basic_16_4);

#define TAG_TF "nav_tf"
#define TF_MOUNT_POINT "/sdcard"
#define TF_OUT_HZ 24000
#define TF_MAX_SONGS 64
#define TF_MAX_PICS 64

#define TF_C_BG    (nav_ui_is_light() ? 0xF2F4F7u : 0x000000u)
#define TF_C_CARD  (nav_ui_is_light() ? 0xFFFFFFu : 0x12151Cu)
#define TF_C_PANEL (nav_ui_is_light() ? 0xE6EAF2u : 0x1C2029u)
#define TF_C_GRAF  (nav_ui_is_light() ? 0xB8C2D2u : 0x262C38u)
#define TF_C_ICE   (nav_ui_is_light() ? 0xD84300u : 0xFF5500u)
#define TF_C_WHITE (nav_ui_is_light() ? 0x11141Bu : 0xFFFFFFu)
#define TF_C_QUIET (nav_ui_is_light() ? 0x4D586Cu : 0x707888u)
#define TF_C_GREEN (nav_ui_is_light() ? 0x007A36u : 0x00E676u)
#define TF_C_SOFT  (nav_ui_is_light() ? 0x2B3442u : 0xD0D4DCu)

struct TfTrack {
    char path[192];
    char name[96];
    uint32_t size;
};

struct TfPic {
    char path[192];
    char name[96];
};

static SemaphoreHandle_t g_sd_mux = nullptr;
static sdmmc_card_t* g_sd_card = nullptr;
static std::atomic<bool> g_sd_ok{false};
static uint32_t g_sd_free_mb = 0;
static uint32_t g_sd_total_mb = 0;

static EXT_RAM_BSS_ATTR TfTrack g_songs[TF_MAX_SONGS];
static int g_n_songs = 0;
static EXT_RAM_BSS_ATTR TfPic g_pics[TF_MAX_PICS];
static int g_n_pics = 0;

// 播放控制原子状态
static std::atomic<bool> tf_session{false};     // 本地 TF 播放器是否处于会话（播放或暂停）
static std::atomic<bool> tf_playing{false};     // 是否发声（暂停=false）
static std::atomic<bool> tf_ui_dismiss{false};  // 用户手动收起音乐页（后台继续播放）
static std::atomic<int> tf_cur_idx{0};
static std::atomic<int> tf_cmd{0};              // 0无 2上一首 3下一首 4停止
static std::atomic<uint32_t> tf_change_seq{0};  // 曲目切换/重播序号，解码循环据此中断当前文件
static std::atomic<uint32_t> tf_pos_ms{0};
static std::atomic<uint32_t> tf_dur_ms{0};
static std::atomic<uint32_t> tf_voice_wait_until{0}; // 语音指令后延迟出声（等小智 TTS 说完）
static std::string tf_last_err = "";

static uint32_t tf_now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static bool ends_with_ci(const char* s, const char* ext) {
    size_t ls = strlen(s), le = strlen(ext);
    if (ls < le) return false;
    return strcasecmp(s + ls - le, ext) == 0;
}

static uint16_t pack565(int r, int g, int b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

static uint16_t hex565(uint32_t hex) {
    return pack565((int)((hex >> 16) & 0xFF), (int)((hex >> 8) & 0xFF), (int)(hex & 0xFF));
}

static std::string base_stem(const char* path) {
    const char* slash = strrchr(path, '/');
    const char* base = slash ? slash + 1 : path;
    std::string s(base);
    size_t dot = s.rfind('.');
    if (dot != std::string::npos && dot > 0) s = s.substr(0, dot);
    return s;
}

static std::string base_fname(const char* path) {
    const char* slash = strrchr(path, '/');
    return std::string(slash ? slash + 1 : path);
}

// 显示名映射 /sdcard/.nav_names.txt（文件名<TAB>UTF-8显示名 每行一条），兼容中文长文件名
static void apply_sidecar_names(void) {
    FILE* f = fopen("/sdcard/.nav_names.txt", "rb");
    if (!f) return;
    std::vector<std::pair<std::string, std::string>> kv;
    char line[320];
    while (fgets(line, sizeof(line), f)) {
        size_t n = strlen(line);
        while (n > 0 && (line[n - 1] == '\n' || line[n - 1] == '\r')) line[--n] = '\0';
        char* tab = strchr(line, '\t');
        if (!tab) continue;
        *tab = '\0';
        kv.push_back({std::string(line), std::string(tab + 1)});
    }
    fclose(f);
    for (int i = 0; i < g_n_songs; i++) {
        std::string fn = base_fname(g_songs[i].path);
        for (auto& p : kv) {
            if (p.first == fn && !p.second.empty()) {
                strncpy(g_songs[i].name, p.second.c_str(), sizeof(g_songs[i].name) - 1);
                g_songs[i].name[sizeof(g_songs[i].name) - 1] = '\0';
                break;
            }
        }
    }
    for (int i = 0; i < g_n_pics; i++) {
        std::string fn = base_fname(g_pics[i].path);
        for (auto& p : kv) {
            if (p.first == fn && !p.second.empty()) {
                strncpy(g_pics[i].name, p.second.c_str(), sizeof(g_pics[i].name) - 1);
                g_pics[i].name[sizeof(g_pics[i].name) - 1] = '\0';
                break;
            }
        }
    }
}

static void save_sidecar_name(const std::string& fname, const std::string& disp) {
    std::string content;
    FILE* f = fopen("/sdcard/.nav_names.txt", "rb");
    if (f) {
        char buf[1024];
        size_t r;
        while ((r = fread(buf, 1, sizeof(buf), f)) > 0) content.append(buf, r);
        fclose(f);
    }
    std::string out;
    size_t pos = 0;
    while (pos < content.size()) {
        size_t nl = content.find('\n', pos);
        std::string line = (nl == std::string::npos) ? content.substr(pos) : content.substr(pos, nl - pos);
        pos = (nl == std::string::npos) ? content.size() : nl + 1;
        while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) line.pop_back();
        if (line.empty()) continue;
        size_t tab = line.find('\t');
        if (tab != std::string::npos && line.substr(0, tab) == fname) continue;
        out += line + "\n";
    }
    std::string clean = disp;
    for (auto& ch : clean) { if (ch == '\t' || ch == '\n' || ch == '\r') ch = ' '; }
    if (clean.size() > 90) clean = clean.substr(0, 90);
    out += fname + "\t" + clean + "\n";
    FILE* wf = fopen("/sdcard/.nav_names.txt", "wb");
    if (wf) {
        fwrite(out.data(), 1, out.size(), wf);
        fclose(wf);
    }
}

static void scan_media_locked(void) {
    g_n_songs = 0;
    g_n_pics = 0;
    if (!g_sd_ok.load()) return;

    const char* mdirs[] = {"/sdcard/music", "/sdcard/Music", "/sdcard"};
    std::vector<TfTrack> svec;
    for (int d = 0; d < 3 && (int)svec.size() < TF_MAX_SONGS * 2; d++) {
        DIR* dp = opendir(mdirs[d]);
        if (!dp) continue;
        struct dirent* de;
        while ((de = readdir(dp)) != nullptr && (int)svec.size() < TF_MAX_SONGS * 2) {
            if (de->d_name[0] == '.') continue;
            bool is_mp3 = ends_with_ci(de->d_name, ".mp3");
            bool is_wav = ends_with_ci(de->d_name, ".wav");
            if (!is_mp3 && !is_wav) continue;
            std::string full = std::string(mdirs[d]) + "/" + de->d_name;
            struct stat st;
            if (stat(full.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) continue;
            bool dup = false;
            for (auto& ex : svec) { if (strcmp(ex.path, full.c_str()) == 0) { dup = true; break; } }
            if (dup) continue;
            TfTrack t;
            memset(&t, 0, sizeof(t));
            strncpy(t.path, full.c_str(), sizeof(t.path) - 1);
            std::string nm = base_stem(full.c_str());
            strncpy(t.name, nm.c_str(), sizeof(t.name) - 1);
            t.size = (uint32_t)st.st_size;
            svec.push_back(t);
        }
        closedir(dp);
    }
    std::sort(svec.begin(), svec.end(), [](const TfTrack& a, const TfTrack& b) {
        return strcmp(a.path, b.path) < 0;
    });
    if ((int)svec.size() > TF_MAX_SONGS) svec.resize(TF_MAX_SONGS);
    for (auto& t : svec) g_songs[g_n_songs++] = t;

    const char* pdirs[] = {"/sdcard/pics", "/sdcard/PICS", "/sdcard/pic", "/sdcard/photos", "/sdcard"};
    std::vector<TfPic> pvec;
    for (int d = 0; d < 5 && (int)pvec.size() < TF_MAX_PICS * 2; d++) {
        DIR* dp = opendir(pdirs[d]);
        if (!dp) continue;
        struct dirent* de;
        while ((de = readdir(dp)) != nullptr && (int)pvec.size() < TF_MAX_PICS * 2) {
            if (de->d_name[0] == '.') continue;
            if (!ends_with_ci(de->d_name, ".bmp") && !ends_with_ci(de->d_name, ".jpg") && !ends_with_ci(de->d_name, ".jpeg")) continue;
            std::string full = std::string(pdirs[d]) + "/" + de->d_name;
            struct stat st;
            if (stat(full.c_str(), &st) != 0 || !S_ISREG(st.st_mode)) continue;
            bool dup = false;
            for (auto& ex : pvec) { if (strcmp(ex.path, full.c_str()) == 0) { dup = true; break; } }
            if (dup) continue;
            TfPic p;
            memset(&p, 0, sizeof(p));
            strncpy(p.path, full.c_str(), sizeof(p.path) - 1);
            std::string nm = base_stem(full.c_str());
            strncpy(p.name, nm.c_str(), sizeof(p.name) - 1);
            pvec.push_back(p);
        }
        closedir(dp);
    }
    std::sort(pvec.begin(), pvec.end(), [](const TfPic& a, const TfPic& b) {
        return strcmp(a.path, b.path) < 0;
    });
    if ((int)pvec.size() > TF_MAX_PICS) pvec.resize(TF_MAX_PICS);
    for (auto& p : pvec) g_pics[g_n_pics++] = p;

    uint64_t tot = 0, fre = 0;
    if (esp_vfs_fat_info(TF_MOUNT_POINT, &tot, &fre) == ESP_OK && tot > 0) {
        g_sd_total_mb = (uint32_t)(tot / (1024ULL * 1024ULL));
        g_sd_free_mb = (uint32_t)(fre / (1024ULL * 1024ULL));
    }
    apply_sidecar_names();
    ESP_LOGI(TAG_TF, "SD scan: songs=%d pics=%d total=%luMB free=%luMB",
             g_n_songs, g_n_pics, (unsigned long)g_sd_total_mb, (unsigned long)g_sd_free_mb);
}

static void do_scan_media(void) {
    if (!g_sd_mux) return;
    if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(2000)) != pdTRUE) return;
    scan_media_locked();
    xSemaphoreGive(g_sd_mux);
}

static bool try_mount_sd(void) {
    if (g_sd_card) {
        esp_vfs_fat_sdcard_unmount(TF_MOUNT_POINT, g_sd_card);
        g_sd_card = nullptr;
    }
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.max_freq_khz = SDMMC_FREQ_DEFAULT;
    sdmmc_slot_config_t slot_config = {};
    slot_config.cd = SDMMC_SLOT_NO_CD;
    slot_config.wp = SDMMC_SLOT_NO_WP;
    slot_config.width = 1;
    slot_config.clk = GPIO_NUM_11;
    slot_config.cmd = GPIO_NUM_10;
    slot_config.d0 = GPIO_NUM_9;
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    esp_vfs_fat_mount_config_t mount_config = {};
    mount_config.format_if_mount_failed = false;
    mount_config.max_files = 10;
    mount_config.allocation_unit_size = 16 * 1024;

    esp_err_t ret = esp_vfs_fat_sdmmc_mount(TF_MOUNT_POINT, &host, &slot_config, &mount_config, &g_sd_card);
    if (ret != ESP_OK) {
        g_sd_card = nullptr;
        g_sd_ok.store(false);
        ESP_LOGW(TAG_TF, "SD mount failed (%s), retry in 5s (need FAT32 card)", esp_err_to_name(ret));
        return false;
    }
    g_sd_ok.store(true);
    ESP_LOGI(TAG_TF, "SD card mounted at /sdcard: %s", g_sd_card->cid.name);
    do_scan_media();
    return true;
}

static void sd_mount_task(void* /*arg*/) {
    // 挂载成功（或有限重试失败）后即退出释放内部栈，不做永久空转任务
    for (int attempt = 0; attempt < 6; ++attempt) {
        nav_diag_mark(50, g_sd_ok.load() ? 1 : 0);
        if (!g_sd_ok.load()) try_mount_sd();
        nav_diag_mark(51, g_sd_ok.load() ? 1 : 0);
        if (g_sd_ok.load()) break;
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
    vTaskDelete(nullptr);
}

// ---------------------------------------------------------------------------
// 本地音频解码与重采样（MP3/WAV → 24kHz 单声道 int16 → ES8311 OutputData）
// ---------------------------------------------------------------------------
struct Mp3Job {
    mp3dec_t dec;
    int16_t pcm[MINIMP3_MAX_SAMPLES_PER_FRAME];
    int16_t mono[1200];
    int16_t out_buf[4800];
    mp3dec_frame_info_t info;
    uint8_t* inbuf;
    std::vector<int16_t> out_vec;
};

static Mp3Job* s_job = nullptr;

// 相位无漂移线性重采样：mono_ext[0] 为上一帧最后一个样本，mono_ext[1..n] 为本帧样本
static void resample_accum(const int16_t* mono, int n, int src_hz, float* phase_io,
                          Mp3Job* job, AudioCodec* codec, uint32_t* emitted_ms, int& out_len) {
    if (n <= 0 || src_hz <= 0) return;
    if (n > 1152) n = 1152;
    static int16_t ext[1200]; // 静态非栈（1200*2=2400B 不占用任务栈）
    ext[0] = (n > 0) ? mono[0] : 0;
    if (out_len == 0) {
        // 首帧或刚 flush 过也要保持首尾相接：ext[0] 在下方用上一块保存的 last_s 覆盖
    }
    static int16_t s_last_s = 0;
    ext[0] = s_last_s;
    for (int i = 0; i < n; i++) ext[i + 1] = mono[i];
    s_last_s = mono[n - 1];

    float step = (float)src_hz / (float)TF_OUT_HZ;
    float ph = *phase_io;
    while (ph < (float)n) {
        int idx = (int)ph;
        float frac = ph - (float)idx;
        int16_t a = ext[idx], b = ext[idx + 1];
        job->out_buf[out_len++] = (int16_t)((float)a + ((float)b - (float)a) * frac);
        ph += step;
        if (out_len >= 2400) {
            job->out_vec.assign(job->out_buf, job->out_buf + out_len);
            if (codec) {
                codec->EnableOutput(true);
                codec->OutputData(job->out_vec);
                *emitted_ms += (uint32_t)((uint64_t)out_len * 1000ULL / TF_OUT_HZ);
            }
            out_len = 0;
        }
    }
    *phase_io = ph - (float)n;
}

// 在扬声器发声前判断是否允许输出：小智对话/播报/连接期间自动避让，避免 I2S 混音与互踩
static bool audio_bus_free_for_music(void) {
    DeviceState ds = Application::GetInstance().GetDeviceState();
    static uint32_t s_last_busy_ms = 0;
    uint32_t now = tf_now_ms();
    bool idle = (ds == kDeviceStateIdle || ds == kDeviceStateUnknown || ds == kDeviceStateStarting);
    if (!idle) {
        s_last_busy_ms = now;
        return false;
    }
    if (now - s_last_busy_ms < 650) return false;
    if (tf_voice_wait_until.load() > now) return false;
    return true;
}

static uint32_t wav_parse_header(FILE* fp, int* hz_out, int* ch_out, long* data_pos_out, long* data_end_out, long fsize) {
    uint8_t hdr[12];
    if (fread(hdr, 1, 12, fp) != 12) return 0;
    if (memcmp(hdr, "RIFF", 4) != 0 || memcmp(hdr + 8, "WAVE", 4) != 0) return 0;
    uint16_t fmt_audio = 1, ch = 1, bits = 16;
    uint32_t hz = 24000, byte_rate = 0;
    long data_pos = -1;
    uint32_t data_size = 0;
    while (true) {
        uint8_t chdr[8];
        if (fread(chdr, 1, 8, fp) != 8) break;
        uint32_t csz = (uint32_t)chdr[4] | ((uint32_t)chdr[5] << 8) | ((uint32_t)chdr[6] << 16) | ((uint32_t)chdr[7] << 24);
        if (memcmp(chdr, "fmt ", 4) == 0) {
            uint8_t fmt[40];
            uint32_t rd = csz > sizeof(fmt) ? sizeof(fmt) : csz;
            if (fread(fmt, 1, rd, fp) != rd) return 0;
            fmt_audio = (uint16_t)(fmt[0] | (fmt[1] << 8));
            ch = (uint16_t)(fmt[2] | (fmt[3] << 8));
            hz = (uint32_t)fmt[4] | ((uint32_t)fmt[5] << 8) | ((uint32_t)fmt[6] << 16) | ((uint32_t)fmt[7] << 24);
            byte_rate = (uint32_t)fmt[8] | ((uint32_t)fmt[9] << 8) | ((uint32_t)fmt[10] << 16) | ((uint32_t)fmt[11] << 24);
            bits = (uint16_t)(fmt[14] | (fmt[15] << 8));
            if (csz > rd) fseek(fp, (long)(csz - rd), SEEK_CUR);
            if (csz & 1) fseek(fp, 1, SEEK_CUR);
        } else if (memcmp(chdr, "data", 4) == 0) {
            data_pos = ftell(fp);
            data_size = csz;
            break;
        } else {
            fseek(fp, (long)(csz + (csz & 1)), SEEK_CUR);
        }
    }
    if (data_pos < 0 || fmt_audio != 1 || bits != 16 || ch < 1 || ch > 2 || hz < 8000 || hz > 96000) return 0;
    if (byte_rate == 0) byte_rate = hz * ch * 2;
    *hz_out = (int)hz;
    *ch_out = (int)ch;
    *data_pos_out = data_pos;
    long dend = data_pos + (long)data_size;
    if (dend > fsize) dend = fsize;
    *data_end_out = dend;
    fseek(fp, data_pos, SEEK_SET);
    return (uint32_t)(((uint64_t)(dend - data_pos) * 1000ULL) / (uint64_t)byte_rate);
}

static void flush_tail(Mp3Job* job, AudioCodec* codec, uint32_t* emitted_ms, int& out_len) {
    if (out_len <= 0) return;
    job->out_vec.assign(job->out_buf, job->out_buf + out_len);
    if (codec && audio_bus_free_for_music()) {
        codec->EnableOutput(true);
        codec->OutputData(job->out_vec);
        *emitted_ms += (uint32_t)((uint64_t)out_len * 1000ULL / TF_OUT_HZ);
    }
    out_len = 0;
}

// 播放单个文件；返回 1=自然播完自动下一首，2=切歌/重播打断（外层用新 tf_cur_idx），0=停止或会话结束
static int play_one_file(int idx, const char* path, uint32_t seq0) {
    AudioCodec* codec = Board::GetInstance().GetAudioCodec();
    if (!codec || !s_job) return 0;
    Mp3Job* job = s_job;

    FILE* fp = nullptr;
    if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(1500)) == pdTRUE) {
        fp = fopen(path, "rb");
        xSemaphoreGive(g_sd_mux);
    }
    if (!fp) {
        tf_last_err = "歌曲打开失败";
        vTaskDelay(pdMS_TO_TICKS(350));
        return 1;
    }
    fseek(fp, 0, SEEK_END);
    long fsize = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (fsize <= 64) {
        fclose(fp);
        return 1;
    }

    bool is_wav = ends_with_ci(path, ".wav");
    int wav_hz = 24000, wav_ch = 1;
    long wav_data_pos = 0, wav_data_end = fsize;
    uint32_t dur_ms = (uint32_t)(((uint64_t)fsize * 8ULL * 1000ULL) / (128ULL * 1000ULL));
    if (is_wav) {
        dur_ms = wav_parse_header(fp, &wav_hz, &wav_ch, &wav_data_pos, &wav_data_end, fsize);
        if (dur_ms == 0 || wav_data_pos <= 0) {
            fclose(fp);
            return 1;
        }
    }
    tf_dur_ms.store(dur_ms);
    tf_pos_ms.store(0);
    memset(&job->dec, 0, sizeof(job->dec));
    mp3dec_init(&job->dec);
    int in_off = 0, in_avail = 0;
    bool file_eof = false;
    float phase = 0.0f;
    uint32_t emitted_ms = 0;
    int out_len = 0;
    bool paused_prev = false;
    int result = 2;

    while (true) {
        if (!tf_session.load()) { result = 0; break; }
        int cmd_now = tf_cmd.load();
        if (cmd_now == 4) { tf_cmd.store(0); result = 0; break; }
        if (cmd_now == 2 || cmd_now == 3) {
            int n_s = g_n_songs > 0 ? g_n_songs : 1;
            int cur = idx;
            if (cmd_now == 2) { cur = idx - 1; if (cur < 0) cur = n_s - 1; }
            else { cur = idx + 1; if (cur >= n_s) cur = 0; }
            tf_cur_idx.store(cur);
            tf_cmd.store(0);
            result = 2;
            break;
        }
        if (tf_change_seq.load() != seq0) { result = 2; break; }

        if (!tf_playing.load()) {
            if (!paused_prev) { codec->EnableOutput(false); paused_prev = true; }
            vTaskDelay(pdMS_TO_TICKS(80));
            continue;
        }
        paused_prev = false;

        if (!audio_bus_free_for_music()) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        if (!file_eof && in_avail < 8192) {
            if (in_avail > 0) memmove(job->inbuf, job->inbuf + in_off, in_avail);
            in_off = 0;
            long cur_pos = ftell(fp);
            long limit = is_wav ? wav_data_end : fsize;
            long can_read = limit - cur_pos;
            if (can_read <= 0) {
                file_eof = true;
            } else {
                int to_read = (int)(can_read > 16384 ? 16384 : can_read);
                size_t got = 0;
                if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(2000)) == pdTRUE) {
                    got = fread(job->inbuf + in_avail, 1, to_read, fp);
                    xSemaphoreGive(g_sd_mux);
                }
                if (got == 0) file_eof = true;
                else in_avail += (int)got;
            }
        }

        if (is_wav) {
            if (in_avail < wav_ch * 2 * 8 && file_eof) { result = 1; break; }
            int frames_avail = in_avail / (wav_ch * 2);
            if (frames_avail <= 0) { result = 1; break; }
            int take = frames_avail > 512 ? 512 : frames_avail;
            const int16_t* s = (const int16_t*)(job->inbuf + in_off);
            for (int i = 0; i < take; i++) {
                int32_t m = (wav_ch == 2) ? ((int32_t)s[2 * i] + (int32_t)s[2 * i + 1]) / 2 : (int32_t)s[i];
                job->mono[i] = (int16_t)m;
            }
            in_off += take * wav_ch * 2;
            in_avail -= take * wav_ch * 2;
            resample_accum(job->mono, take, wav_hz, &phase, job, codec, &emitted_ms, out_len);
            long consumed_bytes = ftell(fp) - (long)in_avail - wav_data_pos;
            long total_bytes = wav_data_end - wav_data_pos;
            uint32_t pms = total_bytes > 0 ? (uint32_t)((uint64_t)consumed_bytes * (uint64_t)dur_ms / (uint64_t)total_bytes) : emitted_ms;
            tf_pos_ms.store(pms < dur_ms ? pms : dur_ms);
            if (file_eof && in_avail < wav_ch * 2) { result = 1; break; }
        } else {
            if (in_avail <= 0 && file_eof) { result = 1; break; }
            int samples = mp3dec_decode_frame(&job->dec, job->inbuf + in_off, in_avail, job->pcm, &job->info);
            if (job->info.frame_bytes > 0 && job->info.frame_bytes <= in_avail) {
                in_off += job->info.frame_bytes;
                in_avail -= job->info.frame_bytes;
            } else if (file_eof || in_avail < 4) {
                result = 1; break;
            } else {
                in_off += 1;
                in_avail -= 1;
                continue;
            }
            if (samples > 0 && job->info.hz > 0) {
                int ch = job->info.channels >= 2 ? 2 : 1;
                if (job->info.bitrate_kbps > 32 && job->info.bitrate_kbps <= 512) {
                    uint32_t est = (uint32_t)(((uint64_t)fsize * 8ULL) / (uint64_t)job->info.bitrate_kbps);
                    if (est > 5000 && est < 4 * 3600000U) { dur_ms = est; tf_dur_ms.store(est); }
                }
                for (int i = 0; i < samples && i < 1152; i++) {
                    int32_t m = (ch == 2) ? ((int32_t)job->pcm[2 * i] + (int32_t)job->pcm[2 * i + 1]) / 2 : (int32_t)job->pcm[i];
                    job->mono[i] = (int16_t)m;
                }
                resample_accum(job->mono, samples, job->info.hz, &phase, job, codec, &emitted_ms, out_len);
                tf_pos_ms.store(emitted_ms < dur_ms ? emitted_ms : dur_ms);
            }
            if (file_eof && samples <= 0 && in_avail < 2048) { result = 1; break; }
        }
    }

    flush_tail(job, codec, &emitted_ms, out_len);
    fclose(fp);
    if (result == 1) {
        // 让最后不足 100ms 的尾音播完再切下一首
        vTaskDelay(pdMS_TO_TICKS(90));
        tf_pos_ms.store(dur_ms);
    }
    return result;
}

static int read_n_songs_snapshot(char* out_path, size_t path_sz) {
    int n = 0;
    if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(500)) == pdTRUE) {
        n = g_n_songs;
        int idx = tf_cur_idx.load();
        if (idx >= 0 && idx < n && out_path) {
            strncpy(out_path, g_songs[idx].path, path_sz - 1);
            out_path[path_sz - 1] = '\0';
        }
        xSemaphoreGive(g_sd_mux);
    }
    return n;
}

static void music_play_task(void* /*arg*/) {
    while (true) {
        // 副屏喇叭绝不外放 TF 歌曲：任何残留会话一律立即终止，只保留曲目序号状态维护
        if (tf_session.load()) {
            tf_session.store(false);
            tf_playing.store(false);
        }
        if (!tf_session.load()) {
            int c = tf_cmd.load();
            if (c == 2 || c == 3) {
                if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(200)) == pdTRUE) {
                    int n = g_n_songs;
                    if (n > 0) {
                        int idx = tf_cur_idx.load();
                        idx = (c == 2) ? (idx - 1 < 0 ? n - 1 : idx - 1) : (idx + 1 >= n ? 0 : idx + 1);
                        tf_cur_idx.store(idx);
                    }
                    xSemaphoreGive(g_sd_mux);
                }
                tf_cmd.store(0);
            } else if (c == 4) {
                tf_cmd.store(0);
            }
            vTaskDelay(pdMS_TO_TICKS(80));
            continue;
        }

        char cur_path[192] = {0};
        int n_songs = 0;
        if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(1000)) == pdTRUE) {
            n_songs = g_n_songs;
            int idx = tf_cur_idx.load();
            if (idx < 0 || idx >= n_songs) idx = 0;
            if (n_songs > 0) {
                tf_cur_idx.store(idx);
                strncpy(cur_path, g_songs[idx].path, sizeof(cur_path) - 1);
            }
            xSemaphoreGive(g_sd_mux);
        }
        if (n_songs == 0 || cur_path[0] == '\0') {
            tf_playing.store(false);
            tf_session.store(false);
            tf_last_err = "TF卡音乐目录为空";
            vTaskDelay(pdMS_TO_TICKS(400));
            continue;
        }

        int cur_idx_val = tf_cur_idx.load();
        uint32_t seq0 = tf_change_seq.load();
        int r = play_one_file(cur_idx_val, cur_path, seq0);
        if (r == 1 && tf_session.load()) {
            int next_idx = cur_idx_val + 1;
            if (next_idx >= n_songs) next_idx = 0;
            tf_cur_idx.store(next_idx);
        } else if (r == 0 && !tf_session.load()) {
            // 外部已停止会话
        }
        vTaskDelay(pdMS_TO_TICKS(60));
    }
}


// ---------------------------------------------------------------------------
// 音乐公开接口（nav_panel.cc 挂钩）
// ---------------------------------------------------------------------------
static bool utf8_contains_ci(const std::string& hay, const std::string& needle) {
    if (needle.empty()) return false;
    auto lower_ascii = [](std::string s) {
        for (auto& c : s) c = (char)tolower((unsigned char)c);
        return s;
    };
    return lower_ascii(hay).find(lower_ascii(needle)) != std::string::npos;
}

static bool tf_find_track_by_keyword(const std::string& kw, int* out_idx) {
    if (kw.empty() || g_n_songs <= 0) return false;
    for (int i = 0; i < g_n_songs; i++) {
        if (utf8_contains_ci(g_songs[i].name, kw) || utf8_contains_ci(g_songs[i].path, kw)) {
            *out_idx = i;
            return true;
        }
    }
    return false;
}

static bool tf_start_track(int target_idx, bool set_target, bool restart_current) {
    int n_s = 0;
    if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(800)) == pdTRUE) {
        n_s = g_n_songs;
        xSemaphoreGive(g_sd_mux);
    }
    if (!g_sd_ok.load() || n_s <= 0) return false;
    int cur = tf_cur_idx.load();
    if (set_target && target_idx >= 0) cur = target_idx % n_s;
    if (cur >= n_s) cur = 0;
    bool track_changed = (cur != tf_cur_idx.load());
    tf_cur_idx.store(cur);
    tf_session.store(true);
    tf_ui_dismiss.store(false);
    tf_playing.store(true);
    tf_cmd.store(0);
    if (set_target || track_changed || restart_current) tf_change_seq.fetch_add(1);
    nav_music_open_manual_bridge();
    return true;
}

bool nav_tf_is_source(void) {
    return tf_session.load();
}

bool nav_tf_is_playing(void) {
    return tf_session.load() && tf_playing.load();
}

bool nav_tf_wants_open(void) {
    return tf_session.load() && !tf_ui_dismiss.load();
}

void nav_tf_dismiss_ui(void) {
    tf_ui_dismiss.store(true);
}

void nav_tf_on_manual_open(void) {
    tf_ui_dismiss.store(false);
}

static uint32_t s_last_nav_cmd_ms = 0;

bool nav_tf_music_cmd(int cmd) {
    if (cmd == 1 || cmd == 3) {
        uint32_t now = tf_now_ms();
        if (now - s_last_nav_cmd_ms < 220) return tf_session.load();
        s_last_nav_cmd_ms = now;
    }
    if (!tf_session.load()) return false;
    if (cmd == 2) {
        tf_playing.store(!tf_playing.load());
        return true;
    }
    if (cmd == 1 || cmd == 3) {
        tf_playing.store(true);
        tf_cmd.store(cmd);
        return true;
    }
    return false;
}

bool nav_tf_has_songs(void) {
    if (!g_sd_ok.load()) return false;
    int n = g_n_songs;
    if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
        n = g_n_songs;
        xSemaphoreGive(g_sd_mux);
    }
    return n > 0;
}

void nav_tf_start_from_ui(int cmd) {
    if (!nav_tf_has_songs()) return;
    int target = tf_cur_idx.load();
    if (cmd == 1) target -= 1;
    else if (cmd == 3) target += 1;
    tf_start_track(target, true, cmd != 2 || !tf_session.load());
    tf_playing.store(true);
    nav_music_open_manual_bridge();
}

void nav_tf_yield_to_phone(void) {
    tf_session.store(false);
    tf_playing.store(false);
    tf_cmd.store(0);
    tf_ui_dismiss.store(true);
    tf_change_seq.fetch_add(1);
}

void nav_tf_toggle_source(void) {
    if (tf_session.load()) {
        // 当前本地 TF → 切到手机音乐
        tf_session.store(false);
        tf_playing.store(false);
        tf_change_seq.fetch_add(1);
        nav_music_open_manual_bridge();
        if (nav_music_phone_connected_bridge()) nav_music_send_phone_cmd_bridge(2);
    } else {
        // 当前手机源 → 切到本地 TF 播放
        tf_start_track(tf_cur_idx.load(), false, false);
    }
}

static void tf_fmt_time(uint32_t ms, char* out, size_t sz) {
    uint32_t s = ms / 1000;
    snprintf(out, sz, "%02lu:%02lu", (unsigned long)(s / 60), (unsigned long)(s % 60));
}

const char* nav_tf_title(void) {
    static char s_t[96];
    s_t[0] = '\0';
    if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(20)) == pdTRUE) {
        int idx = tf_cur_idx.load();
        if (idx >= 0 && idx < g_n_songs) {
            strncpy(s_t, g_songs[idx].name, sizeof(s_t) - 1);
            s_t[sizeof(s_t) - 1] = '\0';
        }
        xSemaphoreGive(g_sd_mux);
    }
    if (!s_t[0]) {
        if (!g_sd_ok.load()) return "未插入 TF 卡";
        return g_n_songs > 0 ? "TF 音乐" : "TF 卡暂无音乐";
    }
    return s_t;
}

const char* nav_tf_subtitle(void) {
    static char s_sub[96];
    int idx = tf_cur_idx.load();
    snprintf(s_sub, sizeof(s_sub), "TF 本地音乐 · %d/%d", idx + 1, g_n_songs > 0 ? g_n_songs : 0);
    return s_sub;
}

const char* nav_tf_lyric(void) {
    static char s_l[128];
    if (!g_sd_ok.load()) return "请插入 FAT32 格式 TF 卡（/music 放 MP3/WAV）";
    if (g_n_songs == 0) return "TF 卡未找到歌曲：请放入 /music/*.mp3 或在网页上传";
    if (!tf_playing.load()) return tf_playing.load() ? "正在播放" : "已暂停 · 点圆钮继续播放";
    char t1[16], t2[16];
    tf_fmt_time(tf_pos_ms.load(), t1, sizeof(t1));
    tf_fmt_time(tf_dur_ms.load(), t2, sizeof(t2));
    snprintf(s_l, sizeof(s_l), "正在播放  %s / %s", t1, t2);
    return s_l;
}

uint32_t nav_tf_pos_ms(void) { return tf_pos_ms.load(); }
uint32_t nav_tf_dur_ms(void) { return tf_dur_ms.load(); }

void nav_tf_draw_viz(uint16_t* dst, int w, int h) {
    if (!dst || w <= 0 || h <= 0) return;
    uint16_t c_bg = hex565(TF_C_CARD);
    uint16_t c_graf = hex565(TF_C_GRAF);
    uint16_t c_ice = hex565(TF_C_ICE);
    uint16_t c_quiet = hex565(TF_C_QUIET);
    bool playing = nav_tf_is_playing();
    uint32_t t = playing ? (tf_now_ms() / 4) : 0;
    float cx = w * 0.5f, cy = h * 0.5f;
    float rmax = (w < h ? w : h) * 0.47f;
    for (int y = 0; y < h; y++) {
        uint16_t* row = dst + (size_t)y * w;
        for (int x = 0; x < w; x++) {
            float dx = x - cx, dy = y - cy;
            float r2 = sqrtf(dx * dx + dy * dy);
            uint16_t px = c_bg;
            if (r2 > rmax * 0.92f && r2 < rmax) px = c_graf;
            else if (r2 > rmax * 0.68f && r2 < rmax * 0.71f) px = c_graf;
            row[x] = px;
        }
    }
    // 底部均衡器柱（无专辑封面时的 StopWatch 律动占位视觉）
    int nb = 9;
    int bw = (int)(w * 0.60f) / nb;
    int gap = 3;
    int total_w = nb * bw + (nb - 1) * gap;
    int x0 = (int)((w - total_w) * 0.5f);
    for (int b = 0; b < nb; b++) {
        float ph = (float)t * 0.0016f * (1.0f + b * 0.17f) + b * 1.3f;
        float v = playing ? (0.5f + 0.5f * sinf(ph)) : 0.18f;
        int bh = (int)(h * 0.34f * v) + 4;
        for (int yy = 0; yy < bh; yy++) {
            int py = (int)(h * 0.66f) - yy;
            if (py < 0 || py >= h) continue;
            for (int xx = x0 + b * (bw + gap); xx < x0 + b * (bw + gap) + bw; xx++) {
                if (xx >= 0 && xx < w) dst[(size_t)py * w + xx] = (yy > bh - 4) ? c_ice : c_quiet;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// 图库：JPG / BMP → 480x320 RGB565，跟手左右滑动切换 + 弹性动画
// ---------------------------------------------------------------------------
#define GAL_W 480
#define GAL_H 320

static std::atomic<bool> gal_want_open{false};
static std::atomic<int> gal_req_idx{-1}; // HTTP/MCP 请求切到指定图片序号（-1 表示无）
static std::atomic<int> gal_step_req{0};

static lv_obj_t* g_gal_layer = nullptr;
static lv_obj_t* g_gal_img[2] = {nullptr, nullptr};
static lv_obj_t* g_gal_bar = nullptr;
static lv_obj_t* g_gal_lbl = nullptr;
static lv_obj_t* g_gal_cnt = nullptr;
static uint8_t* g_gal_lbl_buf = nullptr;
static int g_gal_lbl_stride = 0;
static uint8_t* g_gal_cnt_buf = nullptr;
static int g_gal_cnt_stride = 0;
static lv_obj_t* g_gal_back = nullptr;
static lv_obj_t* g_gal_empty = nullptr;
static lv_image_dsc_t g_gal_dsc[2];
static uint16_t* g_gal_fb[2] = {nullptr, nullptr};
static bool g_gal_objs_built = false;
static int s_g_cur_slot = 0;
static int s_g_idx = 0;
static bool s_g_suspended = false;

// 手势与滑动动画状态（全部只在 LVGL 线程读写）
static bool s_g_touch_down = false;
static bool s_g_dir_locked = false;
static bool s_g_dir_next = true;
static int s_g_start_x = 0, s_g_start_y = 0, s_g_cur_x = 0;
static int s_g_nbr_idx = -1;      // 当前已解码到另一槽的目标图片序号
static int s_g_nbr_dir = 0;       // -1 上一张 +1 下一张
static bool s_g_animating = false;
static uint32_t s_g_anim_t0 = 0;
static float s_g_anim_dx_start = 0.0f;
static bool s_g_anim_commit = false;
static int s_g_anim_target_idx = 0;
static bool s_g_nbr_decoded = false;

static lv_obj_t* tf_rect(lv_obj_t* parent, int x, int y, int w, int h, uint32_t bg, int radius) {
    lv_obj_t* o = lv_obj_create(parent);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_bg_color(o, lv_color_hex(bg), 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(o, 0, 0);
    lv_obj_set_style_radius(o, radius, 0);
    lv_obj_set_style_pad_all(o, 0, 0);
    lv_obj_remove_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    return o;
}

static bool decode_bmp_file(const char* path, uint16_t* dst, int W, int H) {
    FILE* fp = fopen(path, "rb");
    if (!fp) return false;
    uint8_t fh[54];
    if (fread(fh, 1, 54, fp) != 54 || fh[0] != 'B' || fh[1] != 'M') {
        fclose(fp);
        return false;
    }
    uint32_t data_off = (uint32_t)fh[10] | ((uint32_t)fh[11] << 8) | ((uint32_t)fh[12] << 16) | ((uint32_t)fh[13] << 24);
    uint32_t dib_sz = (uint32_t)fh[14] | ((uint32_t)fh[15] << 8) | ((uint32_t)fh[16] << 16) | ((uint32_t)fh[17] << 24);
    if (dib_sz < 40) { fclose(fp); return false; }
    int32_t sw = (int32_t)((uint32_t)fh[18] | ((uint32_t)fh[19] << 8) | ((uint32_t)fh[20] << 16) | ((uint32_t)fh[21] << 24));
    int32_t sh_raw = (int32_t)((uint32_t)fh[22] | ((uint32_t)fh[23] << 8) | ((uint32_t)fh[24] << 16) | ((uint32_t)fh[25] << 24));
    uint16_t bpp = (uint16_t)(fh[28] | (fh[29] << 8));
    uint32_t comp = (uint32_t)fh[30] | ((uint32_t)fh[31] << 8) | ((uint32_t)fh[32] << 16) | ((uint32_t)fh[33] << 24);
    if (sw <= 0 || sh_raw == 0 || sw > 12000 || abs(sh_raw) > 12000) { fclose(fp); return false; }
    if (bpp != 24 && bpp != 32 && bpp != 16) { fclose(fp); return false; }
    if (comp != 0 && !(comp == 3 && (bpp == 16 || bpp == 32))) { fclose(fp); return false; }
    int sh = sh_raw < 0 ? -sh_raw : sh_raw;
    bool top_down = (sh_raw < 0);
    int row_bytes = ((sw * (int)bpp + 31) / 32) * 4;
    uint8_t* row_buf = (uint8_t*)heap_caps_malloc(row_bytes + 16, MALLOC_CAP_SPIRAM);
    if (!row_buf) { fclose(fp); return false; }

    // cover-crop 映射：等比铺满 480x320 居中裁剪
    float scale = (float)W / (float)sw;
    if ((float)H / (float)sh > scale) scale = (float)H / (float)sh;
    int vis_w = (int)((float)W / scale);
    int vis_h = (int)((float)H / scale);
    if (vis_w > sw) vis_w = sw;
    if (vis_h > sh) vis_h = sh;
    int src_x0 = (sw - vis_w) / 2;
    int src_y0 = (sh - vis_h) / 2;

    uint16_t mask_r = 0xF800, mask_g = 0x07E0, mask_b = 0x001F;
    if (bpp == 16) {
        if (comp == 3) {
            fseek(fp, 54, SEEK_SET);
            uint8_t m[12];
            if (fread(m, 1, 12, fp) == 12) {
                mask_r = (uint16_t)(m[0] | (m[1] << 8));
                mask_g = (uint16_t)(m[4] | (m[5] << 8));
                mask_b = (uint16_t)(m[8] | (m[9] << 8));
            }
        } else {
            mask_r = 0x7C00; mask_g = 0x03E0; mask_b = 0x001F; // 默认 555
        }
    }

    int last_sy = -1;
    for (int y = 0; y < H; y++) {
        int sy = src_y0 + (int)((y * (int64_t)vis_h) / H);
        if (sy >= sh) sy = sh - 1;
        int fy = top_down ? sy : (sh - 1 - sy);
        if (sy != last_sy) {
            fseek(fp, (long)data_off + (long)fy * row_bytes, SEEK_SET);
            if (fread(row_buf, 1, row_bytes, fp) != (size_t)row_bytes) break;
            last_sy = sy;
        }
        uint16_t* drow = dst + (size_t)y * W;
        for (int x = 0; x < W; x++) {
            int sx = src_x0 + (int)((x * (int64_t)vis_w) / W);
            if (sx >= sw) sx = sw - 1;
            uint16_t out = 0;
            if (bpp == 24) {
                uint8_t* p = row_buf + sx * 3;
                out = pack565(p[2], p[1], p[0]);
            } else if (bpp == 32) {
                uint8_t* p = row_buf + sx * 4;
                out = pack565(p[2], p[1], p[0]);
            } else {
                uint16_t v = (uint16_t)(row_buf[sx * 2] | (row_buf[sx * 2 + 1] << 8));
                auto scale_bits = [](uint32_t val, uint32_t mask) -> int {
                    int shift = 0;
                    while (shift < 16 && ((mask >> shift) & 1u) == 0) shift++;
                    uint32_t m = mask >> shift;
                    return m ? (int)(((val >> shift) & m) * 255u / m) : 0;
                };
                out = pack565(scale_bits(v, mask_r), scale_bits(v, mask_g), scale_bits(v, mask_b));
            }
            drow[x] = out;
        }
    }
    free(row_buf);
    fclose(fp);
    return true;
}

static bool decode_jpg_file(const char* path, uint16_t* dst, int W, int H) {
    FILE* fp = fopen(path, "rb");
    if (!fp) return false;
    fseek(fp, 0, SEEK_END);
    long sz = ftell(fp);
    fseek(fp, 0, SEEK_SET);
    if (sz < 128 || sz > 16 * 1024 * 1024) { fclose(fp); return false; }
    uint8_t* buf = (uint8_t*)heap_caps_malloc((size_t)sz, MALLOC_CAP_SPIRAM);
    if (!buf) { fclose(fp); return false; }
    size_t rd = fread(buf, 1, (size_t)sz, fp);
    fclose(fp);
    if ((long)rd != sz) { heap_caps_free(buf); return false; }

    uint8_t* out = nullptr;
    size_t out_len = 0, jw = 0, jh = 0, stride = 0;
    // 预缩放到 ~960x720 以内（1/4 或 1/8 倍率软解），再 cover-crop 到 480x320，兼顾清晰度与速度
    esp_err_t err = jpeg_to_image_fit(buf, (size_t)sz, 960, 720, &out, &out_len, &jw, &jh, &stride);
    heap_caps_free(buf);
    if (err != ESP_OK || !out || jw == 0 || jh == 0 || stride == 0) {
        if (out) heap_caps_free(out);
        return false;
    }
    const uint16_t* src = (const uint16_t*)out;
    int sw = (int)jw, sh = (int)jh, st_px = (int)(stride / 2);
    float scale = (float)W / (float)sw;
    if ((float)H / (float)sh > scale) scale = (float)H / (float)sh;
    int vis_w = (int)((float)W / scale);
    int vis_h = (int)((float)H / scale);
    if (vis_w > sw) vis_w = sw;
    if (vis_h > sh) vis_h = sh;
    int src_x0 = (sw - vis_w) / 2;
    int src_y0 = (sh - vis_h) / 2;
    for (int y = 0; y < H; y++) {
        int sy = src_y0 + (int)((y * (int64_t)vis_h) / H);
        if (sy >= sh) sy = sh - 1;
        const uint16_t* srow = src + (size_t)sy * st_px;
        uint16_t* drow = dst + (size_t)y * W;
        for (int x = 0; x < W; x++) {
            int sx = src_x0 + (int)((x * (int64_t)vis_w) / W);
            if (sx >= sw) sx = sw - 1;
            drow[x] = srow[sx];
        }
    }
    heap_caps_free(out);
    return true;
}

static bool decode_pic_to(int pic_idx, uint16_t* dst) {
    char path[192] = {0};
    bool ok = false;
    if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(1500)) == pdTRUE) {
        if (pic_idx >= 0 && pic_idx < g_n_pics) strncpy(path, g_pics[pic_idx].path, sizeof(path) - 1);
        xSemaphoreGive(g_sd_mux);
    }
    if (!path[0] || !dst) return false;
    memset(dst, 0, GAL_W * GAL_H * sizeof(uint16_t));
    if (ends_with_ci(path, ".bmp")) ok = decode_bmp_file(path, dst, GAL_W, GAL_H);
    else ok = decode_jpg_file(path, dst, GAL_W, GAL_H);
    if (!ok) {
        // 解码失败画深色占位与细橙框
        uint16_t c = hex565(TF_C_CARD);
        uint16_t o = hex565(TF_C_ICE);
        for (int y = 0; y < GAL_H; y++) {
            for (int x = 0; x < GAL_W; x++) {
                bool edge = (x < 6 || x >= GAL_W - 6 || y < 6 || y >= GAL_H - 6);
                dst[y * GAL_W + x] = edge ? o : c;
            }
        }
        ESP_LOGW(TAG_TF, "pic decode failed: %s", path);
    }
    return true;
}

static void gal_update_caption(void) {
    if (!g_gal_lbl || !g_gal_cnt) return;
    char nm[96] = "TF 图库";
    int n = 0, idx = s_g_idx;
    if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
        n = g_n_pics;
        if (idx >= 0 && idx < g_n_pics) {
            strncpy(nm, g_pics[idx].name, sizeof(nm) - 1);
            nm[sizeof(nm) - 1] = '\0';
        }
        xSemaphoreGive(g_sd_mux);
    }
    if (lv_obj_get_width(g_gal_layer) > 0) {
        nav_ui_set_cjk_text(g_gal_lbl, g_gal_lbl_buf, g_gal_lbl_stride, GAL_W - 164, 22,
                            TF_C_CARD, nm, TF_C_WHITE, false, false);
        char cb[32];
        snprintf(cb, sizeof(cb), "%d / %d", idx + 1, n > 0 ? n : 0);
        nav_ui_set_cjk_text(g_gal_cnt, g_gal_cnt_buf, g_gal_cnt_stride, 96, 22,
                            TF_C_CARD, cb, TF_C_ICE, true, false);
        // 顶部居中轻提示
    }
}

static bool gal_build_objs(void) {
    if (g_gal_objs_built) return true;
    for (int i = 0; i < 2; i++) {
        if (!g_gal_fb[i]) {
            g_gal_fb[i] = (uint16_t*)heap_caps_calloc(1, GAL_W * GAL_H * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
            if (!g_gal_fb[i]) return false;
        }
        memset(&g_gal_dsc[i], 0, sizeof(lv_image_dsc_t));
        g_gal_dsc[i].header.magic = LV_IMAGE_HEADER_MAGIC;
        g_gal_dsc[i].header.cf = LV_COLOR_FORMAT_RGB565;
        g_gal_dsc[i].header.w = GAL_W;
        g_gal_dsc[i].header.h = GAL_H;
        g_gal_dsc[i].header.stride = GAL_W * 2;
        g_gal_dsc[i].data_size = GAL_W * GAL_H * sizeof(uint16_t);
        g_gal_dsc[i].data = (const uint8_t*)g_gal_fb[i];
    }

    lv_obj_t* scr = lv_screen_active();
    g_gal_layer = lv_obj_create(scr);
    lv_obj_remove_style_all(g_gal_layer);
    lv_obj_set_style_bg_color(g_gal_layer, lv_color_hex(TF_C_BG), 0);
    lv_obj_set_style_bg_opa(g_gal_layer, LV_OPA_COVER, 0);
    lv_obj_remove_flag(g_gal_layer, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));
    lv_obj_add_flag(g_gal_layer, LV_OBJ_FLAG_CLICKABLE);

    for (int i = 0; i < 2; i++) {
        g_gal_img[i] = lv_image_create(g_gal_layer);
        lv_image_set_src(g_gal_img[i], &g_gal_dsc[i]);
        lv_obj_set_pos(g_gal_img[i], 0, 0);
    }

    // 底部深色半透明信息胶囊
    g_gal_bar = tf_rect(g_gal_layer, 16, GAL_H - 46, GAL_W - 32, 34, TF_C_CARD, 17);
    lv_obj_set_style_bg_opa(g_gal_bar, LV_OPA_90, 0);
    lv_obj_set_style_border_width(g_gal_bar, 1, 0);
    lv_obj_set_style_border_color(g_gal_bar, lv_color_hex(TF_C_GRAF), 0);
    g_gal_lbl = (lv_obj_t*)nav_ui_make_cjk_text(g_gal_bar, 12, 6, GAL_W - 164, 22,
                                                "", TF_C_WHITE, TF_C_CARD, false, false,
                                                &g_gal_lbl_buf, &g_gal_lbl_stride);
    g_gal_cnt = (lv_obj_t*)nav_ui_make_cjk_text(g_gal_bar, GAL_W - 32 - 104, 6, 96, 22,
                                                "", TF_C_ICE, TF_C_CARD, true, false,
                                                &g_gal_cnt_buf, &g_gal_cnt_stride);

    // 右上角返回/关闭胶囊
    g_gal_back = tf_rect(g_gal_layer, GAL_W - 96, 10, 84, 32, TF_C_PANEL, 16);
    lv_obj_set_style_bg_opa(g_gal_back, LV_OPA_90, 0);
    lv_obj_set_style_border_width(g_gal_back, 1, 0);
    lv_obj_set_style_border_color(g_gal_back, lv_color_hex(TF_C_GRAF), 0);
    (void)nav_ui_make_cjk_text(g_gal_back, 5, 3, 74, 26, "关闭", TF_C_WHITE, TF_C_PANEL,
                               true, true, nullptr, nullptr);

    g_gal_empty = (lv_obj_t*)nav_ui_make_cjk_text(g_gal_layer, 20, 122, GAL_W - 40, 28,
                        "TF 卡暂无照片", TF_C_SOFT, TF_C_BG, true, false, nullptr, nullptr);
    (void)nav_ui_make_cjk_text(g_gal_layer, 20, 154, GAL_W - 40, 26,
                        "请在网页上传页上传或放入 /pics 目录", TF_C_SOFT, TF_C_BG, true, false, nullptr, nullptr);
    lv_obj_add_flag(g_gal_empty, LV_OBJ_FLAG_HIDDEN);

    // 顶部左下角提示胶囊
    lv_obj_t* tip = tf_rect(g_gal_layer, 12, 10, 236, 28, TF_C_CARD, 14);
    lv_obj_set_style_bg_opa(tip, LV_OPA_80, 0);
    (void)nav_ui_make_cjk_text(tip, 4, 3, 228, 22, "左右滑动切图 · 右上关闭", TF_C_SOFT,
                               TF_C_CARD, true, false, nullptr, nullptr);

    lv_obj_add_flag(g_gal_layer, LV_OBJ_FLAG_HIDDEN);
    g_gal_objs_built = true;
    return true;
}

void nav_tf_refresh_theme(void) {
    if (!g_gal_objs_built || !g_gal_layer) return;
    bool vis = !lv_obj_has_flag(g_gal_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_delete(g_gal_layer);
    g_gal_layer = nullptr;
    g_gal_img[0] = g_gal_img[1] = nullptr;
    g_gal_bar = nullptr;
    g_gal_back = nullptr;
    g_gal_lbl = nullptr;
    g_gal_cnt = nullptr;
    g_gal_empty = nullptr;
    g_gal_objs_built = false;
    if (vis && gal_build_objs()) {
        gal_update_caption();
        lv_obj_remove_flag(g_gal_layer, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_to_index(g_gal_layer, -1);
    }
}

static void gal_start_slide_to(int target_idx, bool commit, float from_dx) {
    if (g_n_pics <= 0) return;
    if (target_idx < 0) target_idx = 0;
    if (target_idx >= g_n_pics) target_idx = g_n_pics - 1;
    s_g_anim_target_idx = target_idx;
    s_g_anim_commit = commit;
    s_g_anim_dx_start = from_dx;
    s_g_anim_t0 = tf_now_ms();
    s_g_animating = true;
}

void nav_tf_open_gallery(void) {
    gal_want_open.store(true);
    gal_req_idx.store(-1);
}

bool nav_tf_gallery_open(void) {
    if (!gal_want_open.load() || !g_gal_objs_built || !g_gal_layer) return false;
    if (s_g_suspended || lv_obj_has_flag(g_gal_layer, LV_OBJ_FLAG_HIDDEN)) return false;
    return true;
}

void nav_tf_gallery_touch_down(int x, int y) {
    if (!nav_tf_gallery_open()) return;
    lv_area_t a;
    lv_obj_get_coords(g_gal_back, &a);
    if (x >= a.x1 - 8 && x <= a.x2 + 8 && y >= a.y1 - 8 && y <= a.y2 + 8) {
        gal_want_open.store(false);
        return;
    }
    if (s_g_animating) return;
    s_g_touch_down = true;
    s_g_dir_locked = false;
    s_g_start_x = x;
    s_g_start_y = y;
    s_g_cur_x = x;
}

void nav_tf_gallery_touch_move(int x, int y) {
    if (!s_g_touch_down || s_g_animating) return;
    s_g_cur_x = x;
    int dx = x - s_g_start_x;
    int dy = y - s_g_start_y;
    int adx = dx < 0 ? -dx : dx;
    int ady = dy < 0 ? -dy : dy;
    if (!s_g_dir_locked) {
        if (adx > 24 && adx > ady + 8 && g_n_pics > 1) {
            s_g_dir_locked = true;
            s_g_dir_next = (dx < 0);
            int nidx = s_g_dir_next ? (s_g_idx + 1) % g_n_pics : (s_g_idx - 1 + g_n_pics) % g_n_pics;
            int ns = 1 - s_g_cur_slot;
            decode_pic_to(nidx, g_gal_fb[ns]);
            s_g_nbr_idx = nidx;
            s_g_nbr_dir = s_g_dir_next ? 1 : -1;
            lv_obj_remove_flag(g_gal_img[ns], LV_OBJ_FLAG_HIDDEN);
        }
    }
    if (s_g_dir_locked) {
        int lim = GAL_W;
        if (dx > lim) dx = lim;
        if (dx < -lim) dx = -lim;
        lv_obj_set_x(g_gal_img[s_g_cur_slot], dx);
        int off = dx + (s_g_dir_next ? GAL_W : -GAL_W);
        lv_obj_set_x(g_gal_img[1 - s_g_cur_slot], off);
    }
}

void nav_tf_gallery_touch_up(int x, int y) {
    (void)x; (void)y;
    if (!s_g_touch_down) return;
    s_g_touch_down = false;
    if (!s_g_dir_locked) return;
    s_g_dir_locked = false;
    int dx = s_g_cur_x - s_g_start_x;
    int adx = dx < 0 ? -dx : dx;
    if (adx > 72 && g_n_pics > 1) {
        gal_start_slide_to(s_g_nbr_idx, true, (float)dx);
    } else {
        gal_start_slide_to(s_g_idx, false, (float)dx);
    }
}

static void gal_timer_cb(lv_timer_t* /*t*/) {
    bool want = gal_want_open.load();
    bool blocked = nav_settings_is_open();
    if (!want || blocked) {
        if (g_gal_objs_built && g_gal_layer && !lv_obj_has_flag(g_gal_layer, LV_OBJ_FLAG_HIDDEN)) {
            lv_obj_add_flag(g_gal_layer, LV_OBJ_FLAG_HIDDEN);
        }
        s_g_touch_down = false;
        s_g_dir_locked = false;
        s_g_animating = false;
        s_g_nbr_decoded = false;
        return;
    }

    if (!gal_build_objs()) return;
    lv_display_t* disp = lv_display_get_default();
    int W = (int)lv_display_get_horizontal_resolution(disp);
    int H = (int)lv_display_get_vertical_resolution(disp);
    if (W < H || W < 300 || H < 200) {
        // 导航/音乐竖屏时暂时让位，回到横屏自动恢复显示
        lv_obj_add_flag(g_gal_layer, LV_OBJ_FLAG_HIDDEN);
        s_g_suspended = true;
        s_g_touch_down = false;
        s_g_animating = false;
        return;
    }
    s_g_suspended = false;

    lv_obj_t* scr = lv_screen_active();
    if (lv_obj_get_parent(g_gal_layer) != scr) lv_obj_set_parent(g_gal_layer, scr);
    if (lv_obj_has_flag(g_gal_layer, LV_OBJ_FLAG_HIDDEN)) {
        // 首次显示：初始化当前图
        s_g_idx = s_g_idx % (g_n_pics > 0 ? g_n_pics : 1);
        int req = gal_req_idx.load();
        if (req >= 0 && req < g_n_pics) { s_g_idx = req; gal_req_idx.store(-1); }
        s_g_cur_slot = 0;
        decode_pic_to(s_g_idx, g_gal_fb[0]);
        lv_obj_set_pos(g_gal_img[0], 0, 0);
        lv_obj_remove_flag(g_gal_img[0], LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(g_gal_img[1], LV_OBJ_FLAG_HIDDEN);
        s_g_animating = false;
        s_g_touch_down = false;
        s_g_nbr_decoded = false;
        gal_update_caption();
    }
    lv_obj_set_pos(g_gal_layer, 0, 0);
    lv_obj_set_size(g_gal_layer, W, H);
    if (g_n_pics <= 0) {
        lv_obj_add_flag(g_gal_img[0], LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(g_gal_img[1], LV_OBJ_FLAG_HIDDEN);
        if (g_gal_bar) lv_obj_add_flag(g_gal_bar, LV_OBJ_FLAG_HIDDEN);
        if (g_gal_empty) lv_obj_remove_flag(g_gal_empty, LV_OBJ_FLAG_HIDDEN);
        s_g_touch_down = false;
        s_g_dir_locked = false;
        s_g_animating = false;
        lv_obj_remove_flag(g_gal_layer, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_to_index(g_gal_layer, -1);
        return;
    }
    if (g_gal_bar) lv_obj_remove_flag(g_gal_bar, LV_OBJ_FLAG_HIDDEN);
    if (g_gal_empty) lv_obj_add_flag(g_gal_empty, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_flag(g_gal_layer, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_to_index(g_gal_layer, -1);

    int step = gal_step_req.exchange(0);
    if (step != 0 && !s_g_touch_down && !s_g_animating && g_n_pics > 1) {
        int target = s_g_idx + (step > 0 ? 1 : -1);
        if (target < 0) target = g_n_pics - 1;
        if (target >= g_n_pics) target = 0;
        gal_req_idx.store(target);
    }

    // 外部请求切图（语音下一张 / HTTP 切图）
    int req_i = gal_req_idx.load();
    if (req_i >= 0 && !s_g_touch_down && !s_g_animating) {
        gal_req_idx.store(-1);
        if (req_i >= 0 && req_i < g_n_pics && req_i != s_g_idx) {
            s_g_dir_next = (req_i > s_g_idx);
            int ns = 1 - s_g_cur_slot;
            decode_pic_to(req_i, g_gal_fb[ns]);
            lv_obj_remove_flag(g_gal_img[ns], LV_OBJ_FLAG_HIDDEN);
            lv_obj_set_x(g_gal_img[s_g_cur_slot], 0);
            lv_obj_set_x(g_gal_img[ns], s_g_dir_next ? GAL_W : -GAL_W);
            gal_start_slide_to(req_i, true, 0.0f);
        }
    }

    if (s_g_animating) {
        uint32_t dt = tf_now_ms() - s_g_anim_t0;
        float t = dt >= 190 ? 1.0f : (float)dt / 190.0f;
        float ease = 1.0f - (1.0f - t) * (1.0f - t) * (1.0f - t);
        float dx;
        if (s_g_anim_commit) {
            float target_cur = s_g_dir_next ? -(float)GAL_W : (float)GAL_W;
            dx = s_g_anim_dx_start + (target_cur - s_g_anim_dx_start) * ease;
        } else {
            dx = s_g_anim_dx_start * (1.0f - ease);
        }
        int ns = 1 - s_g_cur_slot;
        float nx_off = dx + (s_g_dir_next ? (float)GAL_W : -(float)GAL_W);
        lv_obj_set_x(g_gal_img[s_g_cur_slot], (int)dx);
        lv_obj_set_x(g_gal_img[ns], (int)nx_off);

        if (t >= 1.0f) {
            s_g_animating = false;
            if (s_g_anim_commit) {
                int old_slot = s_g_cur_slot;
                s_g_idx = s_g_anim_target_idx;
                s_g_cur_slot = ns;
                lv_obj_add_flag(g_gal_img[old_slot], LV_OBJ_FLAG_HIDDEN);
                lv_obj_set_pos(g_gal_img[old_slot], 0, 0);
                lv_obj_set_pos(g_gal_img[s_g_cur_slot], 0, 0);
                lv_obj_remove_flag(g_gal_img[s_g_cur_slot], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(g_gal_img[ns], LV_OBJ_FLAG_HIDDEN);
                lv_obj_set_pos(g_gal_img[s_g_cur_slot], 0, 0);
            }
            gal_update_caption();
            s_g_nbr_decoded = false;
        }
        return;
    }

    // 空闲时预解码下一张，第一次左滑也能跟手
    if (!s_g_touch_down && !s_g_nbr_decoded && g_n_pics > 1) {
        int ns = 1 - s_g_cur_slot;
        int nidx = (s_g_idx + 1) % g_n_pics;
        decode_pic_to(nidx, g_gal_fb[ns]);
        s_g_nbr_decoded = true;
        // 预解码后若用户立刻往右滑，touch_move 会重新按方向覆盖该槽，安全
    }
}



// ---------------------------------------------------------------------------
// HTTP 接口：/upload 网页（自动转 480x320 图 / 分块传 MP3）+ /api/* 管理接口
// ---------------------------------------------------------------------------
static void tf_send_all(int fd, const char* data, int len) {
    int nb = 0;
    lwip_ioctl(fd, FIONBIO, &nb);
    struct timeval tv = {2, 0};
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    int sent = 0;
    while (sent < len) {
        int n = send(fd, data + sent, len - sent, 0);
        if (n <= 0) break;
        sent += n;
    }
}

static void tf_http_reply(int fd, const char* ctype, const char* body, int body_len) {
    char hdr[256];
    int n = snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %d\r\n"
        "Access-Control-Allow-Origin: *\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n",
        ctype, body_len);
    if (n > 0) tf_send_all(fd, hdr, n);
    if (body_len > 0 && body) tf_send_all(fd, body, body_len);
}

static void tf_json_reply(int fd, const std::string& js) {
    tf_http_reply(fd, "application/json; charset=utf-8", js.data(), (int)js.size());
}

static bool tf_qparam(const char* req, const char* key, char* out, size_t out_sz) {
    const char* q = strchr(req, '?');
    if (!q) return false;
    ++q;
    size_t klen = strlen(key);
    while (*q && *q != ' ' && *q != '\r') {
        const char* amp = strchr(q, '&');
        const char* sp = strchr(q, ' ');
        const char* cr = strchr(q, '\r');
        const char* end = sp;
        if (amp && (!end || amp < end)) end = amp;
        if (cr && (!end || cr < end)) end = cr;
        size_t seg = end ? (size_t)(end - q) : strlen(q);
        if (seg > klen + 1 && strncmp(q, key, klen) == 0 && q[klen] == '=') {
            size_t o = 0;
            const char* v = q + klen + 1;
            size_t vlen = seg - klen - 1;
            for (size_t i = 0; i < vlen && o + 1 < out_sz; i++) {
                if (v[i] == '%' && i + 2 < vlen) {
                    auto hx = [](char c) -> int {
                        if (c >= '0' && c <= '9') return c - '0';
                        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
                        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
                        return -1;
                    };
                    int h1 = hx(v[i + 1]), h2 = hx(v[i + 2]);
                    if (h1 >= 0 && h2 >= 0) { out[o++] = (char)((h1 << 4) | h2); i += 2; continue; }
                }
                out[o++] = (v[i] == '+') ? ' ' : v[i];
            }
            out[o] = '\0';
            return true;
        }
        if (!end || *end != '&') break;
        q = end + 1;
    }
    if (out_sz > 0) out[0] = '\0';
    return false;
}

static long tf_content_length(const char* req) {
    const char* p = strstr(req, "Content-Length:");
    if (!p) p = strstr(req, "content-length:");
    if (!p) return 0;
    return atol(p + 15);
}

static void json_escape_into(std::string& out, const char* s) {
    for (const unsigned char* p = (const unsigned char*)s; *p; p++) {
        char c = (char)*p;
        if (c == '"' || c == '\\') { out += '\\'; out += c; }
        else if (c == '\n') out += "\\n";
        else if (c >= 32) out += c;
    }
}

static const char TF_UPLOAD_HTML[] = R"HTML(<!DOCTYPE html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Nav35B TF卡媒体管理</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#0b0d12;color:#f3f4f6;font-family:-apple-system,"PingFang SC",sans-serif;padding:14px}
h1{font-size:20px;margin:4px 0 12px;color:#ff7a1a}.card{background:#151922;border:1px solid #262c38;border-radius:16px;padding:14px;margin-bottom:14px}
.card h2{font-size:16px;margin:0 0 10px}.muted{color:#8b93a5;font-size:12px;line-height:1.6}
button{background:#ff5500;color:#fff;border:0;border-radius:10px;padding:9px 14px;font-size:14px;cursor:pointer}
button.ghost{background:#242b38;color:#e5e7eb}button.sm{padding:5px 10px;font-size:12px;border-radius:8px;margin-left:6px}
.bar{height:8px;background:#242b38;border-radius:4px;overflow:hidden;margin-top:10px;display:none}.bar>div{height:100%;background:#ff5500;width:0%}
.row{display:flex;align-items:center;justify-content:space-between;padding:8px 0;border-bottom:1px solid #232936;font-size:14px;gap:6px}
.row span{overflow:hidden;text-overflow:ellipsis;white-space:nowrap;flex:1}
input[type=file]{width:100%;margin:6px 0;font-size:13px}.ok{color:#00e676}.bad{color:#ff5555}
</style></head><body>
<h1>Nav35B 副屏媒体管理（TF 卡）</h1>
<div class="card"><h2>TF 卡状态 <button class="ghost sm" onclick="refresh(true)">重新扫描</button></h2>
<div id="st" class="muted">读取中...</div><div id="msg" class="muted" style="margin-top:6px"></div></div>
<div class="card"><h2>上传图片到图库（左右滑动切换）</h2>
<input type="file" id="picIn" accept="image/*" multiple>
<label class="muted"><input type="checkbox" id="coverMode"> 铺满全屏（边缘裁切，不勾则完整显示留黑边）</label>
<div class="muted">浏览器自动缩放成 480×320 高清图，直接写入 TF 卡 /pics，无需转换格式、无需拔卡。也可传 JPG 原图。</div>
<div class="bar" id="picBar"><div></div></div></div>
<div class="card"><h2>上传音乐到 TF 卡（板载喇叭播放）</h2>
<input type="file" id="musIn" accept=".mp3,.wav,audio/mpeg,audio/wav" multiple>
<div class="muted">支持 MP3 / WAV，分块写入 TF 卡 /music 目录（建议 FAT32 格式）。写入后可直接语音说“播放音乐”。</div>
<div class="bar" id="musBar"><div></div></div></div>
<div class="card"><h2>TF 卡歌曲</h2><div id="songs" class="muted">无</div></div>
<div class="card"><h2>TF 卡图片</h2><div id="pics" class="muted">无</div></div>
<script>
function esc(s){return (s||'').replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;')}
async function postChunk(kind,fid,name,idx,last,blob){
  const u='/api/upload_chunk?kind='+kind+'&fid='+encodeURIComponent(fid)+'&name='+encodeURIComponent(name)+'&idx='+idx+'&last='+last;
  const r=await fetch(u,{method:'POST',headers:{'Content-Type':'application/octet-stream'},body:blob});
  const j=await r.json(); if(!j.ok) throw new Error(j.err||'写入失败'); return j;
}
async function sendBlob(kind,name,blob,fid){
  const CH=120*1024, total=Math.max(1,Math.ceil(blob.size/CH));
  for(let i=0;i<total;i++){
    await postChunk(kind,fid,name,i,i===total-1?1:0,blob.slice(i*CH,(i+1)*CH));
  }
}
async function uploadPics(){
  const fs=document.getElementById('picIn').files; if(!fs.length) return;
  const bar=document.getElementById('picBar'), fill=bar.firstElementChild; bar.style.display='block';
  const cover=document.getElementById('coverMode').checked;
  let done=0;
  for(const f of fs){
    const fid='p'+Date.now().toString(36).slice(-6)+Math.floor(Math.random()*90+10);
    document.getElementById('msg').textContent='正在转换并上传图片：'+f.name;
    try{
      let blob;
      const bmp=await createImageBitmap(f);
      const cv=document.createElement('canvas'); cv.width=480; cv.height=320;
      const ctx=cv.getContext('2d'); ctx.fillStyle='#000'; ctx.fillRect(0,0,480,320);
      const sc=cover?Math.max(480/bmp.width,320/bmp.height):Math.min(480/bmp.width,320/bmp.height);
      const dw=bmp.width*sc, dh=bmp.height*sc; ctx.drawImage(bmp,(480-dw)/2,(320-dh)/2,dw,dh);
      blob=await new Promise(r=>cv.toBlob(r,'image/jpeg',0.9));
      await sendBlob('pic',f.name,blob,fid);
      done++; fill.style.width=(done*100/fs.length)+'%';
    }catch(e){ document.getElementById('msg').innerHTML='<span class="bad">失败：'+esc(e.message)+'</span>'; return; }
  }
  document.getElementById('msg').innerHTML='<span class="ok">图片上传完成！可语音说“打开相册”，或在主页向左滑。</span>';
  bar.style.display='none'; document.getElementById('picIn').value=''; refresh(false);
}
async function uploadMus(){
  const fs=document.getElementById('musIn').files; if(!fs.length) return;
  const bar=document.getElementById('musBar'), fill=bar.firstElementChild; bar.style.display='block';
  let done=0;
  for(const f of fs){
    const fid='m'+Date.now().toString(36).slice(-6)+Math.floor(Math.random()*90+10);
    document.getElementById('msg').textContent='正在上传音乐：'+f.name;
    try{ await sendBlob('music',f.name,f,fid); done++; fill.style.width=(done*100/fs.length)+'%'; }
    catch(e){ document.getElementById('msg').innerHTML='<span class="bad">失败：'+esc(e.message)+'</span>'; return; }
  }
  document.getElementById('msg').innerHTML='<span class="ok">音乐上传完成！对小智说“播放音乐”即可。</span>';
  bar.style.display='none'; document.getElementById('musIn').value=''; refresh(false);
}
async function refresh(rescan){
  if(rescan) await fetch('/api/music?act=scan');
  const j=await(await fetch('/api/tf')).json();
  document.getElementById('st').innerHTML = j.sd
    ? '<span class="ok">● 已挂载 TF 卡</span> 容量 '+j.total_mb+'MB（剩余 '+j.free_mb+'MB） · 歌曲 '+j.nsongs+' 首 · 图片 '+j.npics+' 张'
    : '<span class="bad">● 未检测到 TF 卡</span> 请确认卡已格式化为 FAT32 并插紧卡槽（板子每 5 秒自动重试挂载）';
  let sh=''; (j.songs||[]).forEach((n,i)=>{sh+='<div class="row"><span>'+(i+1)+'. '+esc(n)+'</span><div><button class="sm" onclick="location.href=\'/api/music?act=play&i='+i+'\'">播放</button><button class="ghost sm" onclick="delItem(\'music\','+i+')">删除</button></div></div>';});
  document.getElementById('songs').innerHTML=sh||'TF 卡暂无歌曲（支持 /music 目录或根目录的 MP3/WAV）';
  let ph=''; (j.pics||[]).forEach((n,i)=>{ph+='<div class="row"><span>'+(i+1)+'. '+esc(n)+'</span><div><button class="sm" onclick="location.href=\'/api/gal?act=open&i='+i+'\'">副屏查看</button><button class="ghost sm" onclick="delItem(\'pic\','+i+')">删除</button></div></div>';});
  document.getElementById('pics').innerHTML=ph||'TF 卡暂无图片（支持 /pics 目录或根目录的 JPG/BMP）';
}
async function delItem(k,i){ await fetch('/api/del?kind='+k+'&i='+i); refresh(false); }
document.getElementById('picIn').addEventListener('change',uploadPics);
document.getElementById('musIn').addEventListener('change',uploadMus);
refresh(false); setInterval(()=>refresh(false), 8000);
</script></body></html>
)HTML";

// ===================== 电子徽章（8 槽 320x320 RGB565，全屏 1:1 高清） =====================
#define BD_SLOTS 8
#define BD_W 320
#define BD_H 320

static uint16_t* s_bd_px[BD_SLOTS] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr};
static bool s_bd_has[BD_SLOTS] = {false, false, false, false, false, false, false, false};
static int s_bd_active = 0;
static std::atomic<uint32_t> s_bd_rev{1};
static std::atomic<bool> s_bd_slide{false};
static SemaphoreHandle_t s_bd_mu = nullptr;      // 保护像素缓冲与槽位元数据（非 spinlock，memcpy 115KB 不阻塞中断）
static SemaphoreHandle_t s_bd_job_mu = nullptr;  // 串行化上传解码任务
static SemaphoreHandle_t s_bd_job_sem = nullptr;
static SemaphoreHandle_t s_bd_done_sem = nullptr;
static std::atomic<bool> s_bd_sync_init{false};
static std::atomic<bool> s_bd_worker_init{false};
static std::atomic<bool> s_bd_open_req{false};
static std::atomic<bool> s_bd_close_req{false};

static uint8_t* s_bd_job_buf = nullptr;          // 工作线程接管所有权
static size_t s_bd_job_len = 0;
static int s_bd_job_slot = 0;
static bool s_bd_job_ok = false;
static bool s_bd_job_sd = false;

static void ensure_bd_sync(void) {
    if (s_bd_sync_init.load()) return;
    s_bd_mu = xSemaphoreCreateMutex();
    s_bd_job_mu = xSemaphoreCreateMutex();
    s_bd_job_sem = xSemaphoreCreateBinary();
    s_bd_done_sem = xSemaphoreCreateBinary();
    s_bd_sync_init.store(true);
}

static uint16_t* bd_ensure_px(int slot0) {
    if (slot0 < 0 || slot0 >= BD_SLOTS) return nullptr;
    if (!s_bd_px[slot0]) {
        s_bd_px[slot0] = (uint16_t*)heap_caps_calloc(1, BD_W * BD_H * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    }
    return s_bd_px[slot0];
}

static int bd_pick_filled_locked(void) {
    if (s_bd_has[s_bd_active]) return s_bd_active;
    for (int i = 0; i < BD_SLOTS; i++) if (s_bd_has[i]) return i;
    return s_bd_active;
}

// 解码 JPEG 并 cover-fit 到 320x320；成功后替换槽位像素（原图保持不动直到解码成功）
static bool bd_decode_store(int slot0, const uint8_t* jpg, size_t jlen, bool make_active, bool save_sd, bool* sd_written) {
    if (sd_written) *sd_written = false;
    if (slot0 < 0 || slot0 >= BD_SLOTS || !jpg || jlen < 128 || jlen > 4 * 1024 * 1024) return false;
    ensure_bd_sync();
    uint8_t* out = nullptr;
    size_t out_len = 0, jw = 0, jh = 0, stride = 0;
    esp_err_t err = jpeg_to_image_fit(jpg, jlen, 480, 480, &out, &out_len, &jw, &jh, &stride);
    if (err != ESP_OK || !out || jw == 0 || jh == 0 || stride < jw * 2) {
        if (out) heap_caps_free(out);
        return false;
    }
    uint16_t* tmp = (uint16_t*)heap_caps_malloc(BD_W * BD_H * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    if (!tmp) { heap_caps_free(out); return false; }
    const uint16_t* src = (const uint16_t*)out;
    int sw = (int)jw, sh = (int)jh, st_px = (int)(stride / 2);
    float scale = (float)BD_W / (float)sw;
    if ((float)BD_H / (float)sh > scale) scale = (float)BD_H / (float)sh;
    int vis_w = (int)((float)BD_W / scale);
    int vis_h = (int)((float)BD_H / scale);
    if (vis_w > sw) vis_w = sw;
    if (vis_h > sh) vis_h = sh;
    int src_x0 = (sw - vis_w) / 2;
    int src_y0 = (sh - vis_h) / 2;
    for (int y = 0; y < BD_H; y++) {
        int sy = src_y0 + (int)((y * (int64_t)vis_h) / BD_H);
        if (sy >= sh) sy = sh - 1;
        const uint16_t* srow = src + (size_t)sy * st_px;
        uint16_t* drow = tmp + y * BD_W;
        for (int x = 0; x < BD_W; x++) {
            int sx = src_x0 + (int)((x * (int64_t)vis_w) / BD_W);
            if (sx >= sw) sx = sw - 1;
            drow[x] = srow[sx];
        }
    }
    heap_caps_free(out);

    uint16_t* dst = bd_ensure_px(slot0);
    if (!dst) { heap_caps_free(tmp); return false; }
    if (xSemaphoreTake(s_bd_mu, pdMS_TO_TICKS(500)) == pdTRUE) {
        memcpy(dst, tmp, BD_W * BD_H * sizeof(uint16_t));
        s_bd_has[slot0] = true;
        if (make_active) s_bd_active = slot0;
        else s_bd_active = bd_pick_filled_locked();
        xSemaphoreGive(s_bd_mu);
    } else {
        heap_caps_free(tmp);
        return false;
    }
    heap_caps_free(tmp);
    s_bd_rev.fetch_add(1);

    if (save_sd && g_sd_ok.load() && g_sd_mux) {
        if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(2000)) == pdTRUE) {
            mkdir("/sdcard/badge", 0775);
            char path[48];
            snprintf(path, sizeof(path), "/sdcard/badge/slot%d.jpg", slot0 + 1);
            FILE* fp = fopen(path, "wb");
            if (fp) {
                size_t wn = fwrite(jpg, 1, jlen, fp);
                fclose(fp);
                if (sd_written) *sd_written = (wn == jlen);
            }
            xSemaphoreGive(g_sd_mux);
        }
    }
    return true;
}

static void bd_delete_slots(int slot1 /*1..8 或 0 表示全部*/) {
    ensure_bd_sync();
    if (xSemaphoreTake(s_bd_mu, pdMS_TO_TICKS(500)) == pdTRUE) {
        for (int i = 0; i < BD_SLOTS; i++) {
            if (slot1 != 0 && i + 1 != slot1) continue;
            s_bd_has[i] = false;
            if (s_bd_px[i]) memset(s_bd_px[i], 0, BD_W * BD_H * sizeof(uint16_t));
        }
        xSemaphoreGive(s_bd_mu);
        s_bd_rev.fetch_add(1);
    }
    if (g_sd_ok.load() && g_sd_mux) {
        if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(2000)) == pdTRUE) {
            for (int k = 1; k <= BD_SLOTS; k++) {
                if (slot1 != 0 && k != slot1) continue;
                char path[48];
                snprintf(path, sizeof(path), "/sdcard/badge/slot%d.jpg", k);
                remove(path);
            }
            xSemaphoreGive(g_sd_mux);
        }
    }
}

void nav_badge_delete_slot(int slot0) {
    if (slot0 >= 0 && slot0 < BD_SLOTS) bd_delete_slots(slot0 + 1);
}

static void bd_worker_task(void* /*arg*/) {
    for (;;) {
        xSemaphoreTake(s_bd_job_sem, portMAX_DELAY);
        uint8_t* jb = s_bd_job_buf;
        size_t jlen = s_bd_job_len;
        int slot0 = s_bd_job_slot;
        s_bd_job_buf = nullptr;
        s_bd_job_len = 0;
        bool ok = jb ? bd_decode_store(slot0, jb, jlen, true, true, &s_bd_job_sd) : false;
        if (jb) heap_caps_free(jb);
        s_bd_job_ok = ok;
        xSemaphoreGive(s_bd_done_sem);
    }
}

static bool ensure_bd_worker(void) {
    ensure_bd_sync();
    if (!s_bd_mu || !s_bd_job_mu || !s_bd_job_sem || !s_bd_done_sem) return false;
    if (!s_bd_worker_init.load()) {
        if (xTaskCreate(bd_worker_task, "bd_jpg", 10240, nullptr, 4, nullptr) != pdPASS) return false;
        s_bd_worker_init.store(true);
    }
    return true;
}

bool nav_badge_has_slot(int slot0) {
    ensure_bd_sync();
    bool r = false;
    if (slot0 >= 0 && slot0 < BD_SLOTS && xSemaphoreTake(s_bd_mu, pdMS_TO_TICKS(30)) == pdTRUE) {
        r = s_bd_has[slot0];
        xSemaphoreGive(s_bd_mu);
    }
    return r;
}

int nav_badge_slot_count(void) { return BD_SLOTS; }

int nav_badge_active_slot(void) {
    ensure_bd_sync();
    int r = 0;
    if (xSemaphoreTake(s_bd_mu, pdMS_TO_TICKS(30)) == pdTRUE) {
        r = s_bd_active;
        xSemaphoreGive(s_bd_mu);
    }
    return r;
}

void nav_badge_set_active(int slot0) {
    if (slot0 < 0 || slot0 >= BD_SLOTS) return;
    ensure_bd_sync();
    if (xSemaphoreTake(s_bd_mu, pdMS_TO_TICKS(50)) == pdTRUE) {
        s_bd_active = slot0;
        xSemaphoreGive(s_bd_mu);
        s_bd_rev.fetch_add(1);
    }
}

int nav_badge_next_filled(int slot0, int dir) {
    ensure_bd_sync();
    int found = -1;
    if (xSemaphoreTake(s_bd_mu, pdMS_TO_TICKS(50)) == pdTRUE) {
        int d = (dir < 0) ? -1 : 1;
        for (int step = 1; step <= BD_SLOTS; step++) {
            int c = (slot0 + d * step + BD_SLOTS * 8) % BD_SLOTS;
            if (s_bd_has[c]) { found = c; break; }
        }
        xSemaphoreGive(s_bd_mu);
    }
    return found;
}

bool nav_badge_copy_px(int slot0, uint16_t* dst, int dst_stride_px, int out_w, int out_h) {
    if (!dst || dst_stride_px < out_w || out_w <= 0 || out_h <= 0 || slot0 < 0 || slot0 >= BD_SLOTS) return false;
    ensure_bd_sync();
    if (xSemaphoreTake(s_bd_mu, pdMS_TO_TICKS(60)) != pdTRUE) return false;
    bool ok = false;
    if (s_bd_has[slot0] && s_bd_px[slot0]) {
        const uint16_t* sp = s_bd_px[slot0];
        if (out_w == BD_W && out_h == BD_H) {
            for (int y = 0; y < BD_H; y++) memcpy(dst + y * dst_stride_px, sp + y * BD_W, BD_W * sizeof(uint16_t));
        } else {
            // 双线性缩放（主框 240x240 下采样保持锐利，避免最近邻锯齿）
            for (int y = 0; y < out_h; y++) {
                float fy = ((float)y + 0.5f) * (float)BD_H / (float)out_h - 0.5f;
                int y0 = (int)floorf(fy); if (y0 < 0) y0 = 0;
                int y1 = y0 + 1; if (y1 >= BD_H) y1 = BD_H - 1;
                float wy = fy - (float)y0; if (wy < 0.0f) wy = 0.0f; if (wy > 1.0f) wy = 1.0f;
                uint16_t* drow = dst + (size_t)y * dst_stride_px;
                const uint16_t* r0 = sp + (size_t)y0 * BD_W;
                const uint16_t* r1 = sp + (size_t)y1 * BD_W;
                for (int x = 0; x < out_w; x++) {
                    float fx = ((float)x + 0.5f) * (float)BD_W / (float)out_w - 0.5f;
                    int x0 = (int)floorf(fx); if (x0 < 0) x0 = 0;
                    int x1 = x0 + 1; if (x1 >= BD_W) x1 = BD_W - 1;
                    float wx = fx - (float)x0; if (wx < 0.0f) wx = 0.0f; if (wx > 1.0f) wx = 1.0f;
                    uint16_t c00 = r0[x0], c10 = r0[x1], c01 = r1[x0], c11 = r1[x1];
                    int r = (int)(((c00 >> 11) * (1 - wx) + (c10 >> 11) * wx) * (1 - wy)
                                + ((c01 >> 11) * (1 - wx) + (c11 >> 11) * wx) * wy + 0.5f);
                    int g = (int)((((c00 >> 5) & 63) * (1 - wx) + ((c10 >> 5) & 63) * wx) * (1 - wy)
                                + (((c01 >> 5) & 63) * (1 - wx) + ((c11 >> 5) & 63) * wx) * wy + 0.5f);
                    int b = (int)(((c00 & 31) * (1 - wx) + (c10 & 31) * wx) * (1 - wy)
                                + ((c01 & 31) * (1 - wx) + (c11 & 31) * wx) * wy + 0.5f);
                    drow[x] = (uint16_t)((r << 11) | (g << 5) | b);
                }
            }
        }
        ok = true;
    }
    xSemaphoreGive(s_bd_mu);
    return ok;
}

uint32_t nav_badge_rev(void) { return s_bd_rev.load(); }
bool nav_badge_slide_enabled(void) { return s_bd_slide.load(); }
void nav_badge_set_slide(bool on) { s_bd_slide.store(on); }
bool nav_badge_sd_mode(void) { return g_sd_ok.load(); }
bool nav_badge_take_open_req(void) { return s_bd_open_req.exchange(false); }
bool nav_badge_take_close_req(void) { return s_bd_close_req.exchange(false); }

void nav_badge_tick_poll(void) {
    // 在 UI tick 中调用：只在首次空闲时按“每拍最多恢复一个槽位”从 TF 卡读回，不阻塞界面
    static uint32_t s_first_ms = 0, s_last_ms = 0;
    static int s_idx = 0;
    static bool s_done = false;
    if (s_done) return;
    ensure_bd_sync();
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000LL);
    if (s_first_ms == 0) { s_first_ms = now; return; }
    if (now - s_first_ms < 3000u) return;
    if (!g_sd_ok.load()) {
        if (now - s_first_ms > 90000u) s_done = true;
        return;
    }
    if (!g_sd_mux || now - s_last_ms < 400u) return;
    s_last_ms = now;
    int k = s_idx;
    char path[48];
    snprintf(path, sizeof(path), "/sdcard/badge/slot%d.jpg", k + 1);
    uint8_t* fbuf = nullptr;
    long fsz = 0;
    if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(80)) != pdTRUE) return;
    struct stat st;
    if (stat(path, &st) == 0 && st.st_size >= 128 && st.st_size <= 240000) {
        FILE* fp = fopen(path, "rb");
        if (fp) {
            fsz = st.st_size;
            fbuf = (uint8_t*)heap_caps_malloc((size_t)fsz, MALLOC_CAP_SPIRAM);
            if (fbuf && fread(fbuf, 1, (size_t)fsz, fp) != (size_t)fsz) {
                heap_caps_free(fbuf); fbuf = nullptr;
            }
            fclose(fp);
        }
    }
    xSemaphoreGive(g_sd_mux);
    if (fbuf) {
        bd_decode_store(k, fbuf, (size_t)fsz, false, false, nullptr);
        heap_caps_free(fbuf);
    }
    s_idx++;
    if (s_idx >= BD_SLOTS) s_done = true;
}

static int bd_qint(const char* req, const char* key, int defv) {
    char b[24];
    if (!tf_qparam(req, key, b, sizeof(b))) return defv;
    return atoi(b);
}

static void bd_json_reply(int fd, bool ok, const char* extra) {
    ensure_bd_sync();
    int mask = 0;
    if (xSemaphoreTake(s_bd_mu, pdMS_TO_TICKS(80)) == pdTRUE) {
        for (int i = 0; i < BD_SLOTS; i++) if (s_bd_has[i]) mask |= (1 << i);
        xSemaphoreGive(s_bd_mu);
    }
    char js[384];
    int n = snprintf(js, sizeof(js),
        "{\"ok\":%s,\"sd\":%d,\"open\":%d,\"active\":%d,\"slide\":%d,\"mask\":%d,\"rev\":%lu%s%.60s}",
        ok ? "true" : "false", (int)g_sd_ok.load(), (int)nav_badge_ui_open_state(), nav_badge_active_slot() + 1,
        (int)s_bd_slide.load(), mask, (unsigned long)s_bd_rev.load(),
        extra ? "," : "", extra ? extra : "");
    if (n < 0 || n >= (int)sizeof(js)) n = (int)sizeof(js) - 1;
    tf_http_reply(fd, "application/json; charset=utf-8", js, n);
}

static bool badge_handle_http(int fd, const char* req, int req_len) {
    if (strncmp(req, "POST /api/badge", 15) == 0) {
        int slot1 = bd_qint(req, "slot", 1);
        if (slot1 < 1 || slot1 > BD_SLOTS) slot1 = 1;
        const char* hdr_end = strstr(req, "\r\n\r\n");
        int blen = hdr_end ? (req_len - (int)((hdr_end + 4) - req)) : 0;
        long cl = tf_content_length(req);
        if (cl >= 0 && (long)blen > cl) blen = (int)cl;
        if (!hdr_end || blen < 128 || blen > 260000 ||
            (uint8_t)hdr_end[4] != 0xFF || (uint8_t)hdr_end[5] != 0xD8) {
            bd_json_reply(fd, false, "\"err\":\"bad_jpeg\"");
            return true;
        }
        if (!ensure_bd_worker()) {
            bd_json_reply(fd, false, "\"err\":\"worker_unavailable\"");
            return true;
        }
        uint8_t* jb = (uint8_t*)heap_caps_malloc((size_t)blen, MALLOC_CAP_SPIRAM);
        if (!jb) { bd_json_reply(fd, false, "\"err\":\"no_mem\""); return true; }
        memcpy(jb, hdr_end + 4, (size_t)blen);

        bool ok = false;
        if (xSemaphoreTake(s_bd_job_mu, pdMS_TO_TICKS(10000)) == pdTRUE) {
            // 清理可能残留的旧完成信号
            while (xSemaphoreTake(s_bd_done_sem, 0) == pdTRUE) {}
            s_bd_job_buf = jb; s_bd_job_len = (size_t)blen; s_bd_job_slot = slot1 - 1;
            xSemaphoreGive(s_bd_job_sem);
            if (xSemaphoreTake(s_bd_done_sem, pdMS_TO_TICKS(9000)) == pdTRUE) ok = s_bd_job_ok;
            xSemaphoreGive(s_bd_job_mu);
        } else {
            heap_caps_free(jb);
            bd_json_reply(fd, false, "\"err\":\"busy\"");
            return true;
        }
        if (!ok) {
            bd_json_reply(fd, false, "\"err\":\"decode_failed\"");
            return true;
        }
        int want_open = bd_qint(req, "open", 1);
        if (want_open != 0) s_bd_open_req.store(true);
        char ex[48];
        snprintf(ex, sizeof(ex), "\"slot\":%d", slot1);
        bd_json_reply(fd, true, ex);
        return true;
    }

    if (strncmp(req, "GET /api/badge", 14) == 0) {
        char op[16] = {0};
        tf_qparam(req, "op", op, sizeof(op));
        int slot1 = bd_qint(req, "slot", -1);
        if (strcmp(op, "open") == 0) {
            if (slot1 >= 1 && slot1 <= BD_SLOTS) nav_badge_set_active(slot1 - 1);
            s_bd_open_req.store(true);
        } else if (strcmp(op, "close") == 0) {
            s_bd_close_req.store(true);
        } else if (strcmp(op, "slot") == 0) {
            if (slot1 >= 1 && slot1 <= BD_SLOTS) nav_badge_set_active(slot1 - 1);
            if (bd_qint(req, "open", 0) == 1) s_bd_open_req.store(true);
        } else if (strcmp(op, "slide") == 0) {
            int on = bd_qint(req, "on", -1);
            nav_badge_set_slide(on >= 0 ? (on != 0) : !nav_badge_slide_enabled());
        } else if (strcmp(op, "del") == 0) {
            if (bd_qint(req, "all", 0) == 1) bd_delete_slots(0);
            else if (slot1 >= 1 && slot1 <= BD_SLOTS) bd_delete_slots(slot1);
        } else if (bd_qint(req, "open", 0) == 1) {
            if (slot1 >= 1 && slot1 <= BD_SLOTS) nav_badge_set_active(slot1 - 1);
            s_bd_open_req.store(true);
        }
        bd_json_reply(fd, true, nullptr);
        return true;
    }
    return false;
}

bool nav_tf_handle_http(int fd, const char* req, int req_len) {
    if (!req || req_len <= 0) return false;
    if (badge_handle_http(fd, req, req_len)) return true;

    if (strncmp(req, "GET /upload", 11) == 0 || strncmp(req, "GET /pics", 9) == 0) {
        tf_http_reply(fd, "text/html; charset=utf-8", TF_UPLOAD_HTML, (int)strlen(TF_UPLOAD_HTML));
        return true;
    }

    if (strncmp(req, "GET /api/tf", 11) == 0) {
        std::string js = "{";
        char head[128];
        snprintf(head, sizeof(head), "\"ok\":true,\"sd\":%d,\"total_mb\":%lu,\"free_mb\":%lu,\"nsongs\":%d,\"npics\":%d,\"playing\":%d,\"title\":\"",
                 (int)g_sd_ok.load(), (unsigned long)g_sd_total_mb, (unsigned long)g_sd_free_mb,
                 g_n_songs, g_n_pics, (int)nav_tf_is_playing());
        js += head;
        json_escape_into(js, nav_tf_title());
        js += "\",\"songs\":[";
        if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(500)) == pdTRUE) {
            for (int i = 0; i < g_n_songs; i++) {
                if (i) js += ",";
                js += "\"";
                json_escape_into(js, g_songs[i].name);
                js += "\"";
            }
            xSemaphoreGive(g_sd_mux);
        }
        js += "],\"pics\":[";
        if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(500)) == pdTRUE) {
            for (int i = 0; i < g_n_pics; i++) {
                if (i) js += ",";
                js += "\"";
                json_escape_into(js, g_pics[i].name);
                js += "\"";
            }
            xSemaphoreGive(g_sd_mux);
        }
        js += "]}";
        tf_json_reply(fd, js);
        return true;
    }

    if (strncmp(req, "POST /api/upload_chunk", 22) == 0) {
        if (!g_sd_ok.load()) {
            tf_json_reply(fd, "{\"ok\":false,\"err\":\"未检测到TF卡，请插入FAT32卡\"}");
            return true;
        }
        char kind[16] = {0}, name[128] = {0}, fid[24] = {0}, idx_s[12] = {0}, last_s[8] = {0};
        tf_qparam(req, "kind", kind, sizeof(kind));
        tf_qparam(req, "name", name, sizeof(name));
        tf_qparam(req, "fid", fid, sizeof(fid));
        tf_qparam(req, "idx", idx_s, sizeof(idx_s));
        tf_qparam(req, "last", last_s, sizeof(last_s));
        int idx = atoi(idx_s);
        int last = atoi(last_s);
        bool is_pic = (strcmp(kind, "pic") == 0);
        const char* ext = is_pic ? ".jpg" : ".mp3";
        if (ends_with_ci(name, ".bmp")) ext = ".bmp";
        else if (ends_with_ci(name, ".png")) ext = ".png"; // 网页已转jpg，保底
        else if (ends_with_ci(name, ".wav") && !is_pic) ext = ".wav";

        char safe_fid[16] = {0};
        int sf = 0;
        for (const char* p = fid; *p && sf < 12; p++) {
            if (isalnum((unsigned char)*p)) safe_fid[sf++] = *p;
        }
        if (sf == 0) snprintf(safe_fid, sizeof(safe_fid), "t%lu", (unsigned long)(tf_now_ms() % 100000UL));

        const char* dir = is_pic ? "/sdcard/pics" : "/sdcard/music";
        mkdir(dir, 0777);
        char fname[48];
        snprintf(fname, sizeof(fname), "u_%s%s", safe_fid, ext);
        char full[160];
        snprintf(full, sizeof(full), "%s/%s", dir, fname);

        const char* hdr_end = strstr(req, "\r\n\r\n");
        long cl = tf_content_length(req);
        if (!hdr_end || cl <= 0 || cl > 200000) {
            tf_json_reply(fd, "{\"ok\":false,\"err\":\"bad_body\"}");
            return true;
        }
        const char* body = hdr_end + 4;
        int avail = req_len - (int)(body - req);
        if (cl > avail) cl = avail;
        if (cl <= 0) {
            tf_json_reply(fd, "{\"ok\":false,\"err\":\"empty_body\"}");
            return true;
        }

        bool ok = false;
        if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(6000)) == pdTRUE) {
            FILE* fp = fopen(full, idx == 0 ? "wb" : "ab");
            if (fp) {
                size_t wn = fwrite(body, 1, (size_t)cl, fp);
                fclose(fp);
                ok = (wn == (size_t)cl);
            }
            if (ok && last != 0) {
                std::string disp = base_stem(name);
                save_sidecar_name(std::string(fname), disp);
                scan_media_locked();
            }
            xSemaphoreGive(g_sd_mux);
        }
        if (ok) tf_json_reply(fd, "{\"ok\":true}");
        else tf_json_reply(fd, "{\"ok\":false,\"err\":\"sd_write_failed\"}");
        return true;
    }

    if (strncmp(req, "GET /api/del", 12) == 0) {
        char kind[16] = {0}, is[16] = {0};
        tf_qparam(req, "kind", kind, sizeof(kind));
        tf_qparam(req, "i", is, sizeof(is));
        int idx = atoi(is);
        bool ok = false;
        if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(2000)) == pdTRUE) {
            if (strcmp(kind, "music") == 0 && idx >= 0 && idx < g_n_songs) {
                // 若删的是当前播放曲，先停掉本地会话
                if (idx == tf_cur_idx.load()) {
                    tf_session.store(false);
                    tf_playing.store(false);
                    tf_change_seq.fetch_add(1);
                }
                ok = (remove(g_songs[idx].path) == 0);
            } else if (strcmp(kind, "pic") == 0 && idx >= 0 && idx < g_n_pics) {
                ok = (remove(g_pics[idx].path) == 0);
            }
            scan_media_locked();
            xSemaphoreGive(g_sd_mux);
        }
        tf_json_reply(fd, ok ? "{\"ok\":true}" : "{\"ok\":false}");
        return true;
    }

    if (strncmp(req, "GET /api/music", 14) == 0) {
        char act[16] = {0}, is[16] = {0};
        tf_qparam(req, "act", act, sizeof(act));
        tf_qparam(req, "i", is, sizeof(is));
        if (strcmp(act, "scan") == 0) {
            do_scan_media();
            tf_json_reply(fd, "{\"ok\":true}");
            return true;
        }
        if (strcmp(act, "play") == 0) {
            int i = atoi(is);
            bool ok = tf_start_track(i, true, true);
            tf_json_reply(fd, ok ? "{\"ok\":true}" : "{\"ok\":false}");
            return true;
        }
        if (strcmp(act, "pause") == 0) {
            if (tf_session.load()) nav_tf_music_cmd(2);
            else tf_start_track(tf_cur_idx.load(), false, false);
            tf_json_reply(fd, "{\"ok\":true}");
            return true;
        }
        if (strcmp(act, "next") == 0) { nav_tf_music_cmd(3); tf_json_reply(fd, "{\"ok\":true}"); return true; }
        if (strcmp(act, "prev") == 0) { nav_tf_music_cmd(1); tf_json_reply(fd, "{\"ok\":true}"); return true; }
        if (strcmp(act, "stop") == 0) {
            tf_session.store(false);
            tf_playing.store(false);
            nav_music_close_all_bridge();
            tf_json_reply(fd, "{\"ok\":true}");
            return true;
        }
        tf_json_reply(fd, "{\"ok\":false}");
        return true;
    }

    if (strncmp(req, "GET /api/gal", 12) == 0 || strncmp(req, "GET /gallery", 12) == 0) {
        char act[16] = {0}, open_s[8] = {0}, v_idx[12] = {0};
        tf_qparam(req, "act", act, sizeof(act));
        tf_qparam(req, "open", open_s, sizeof(open_s));
        tf_qparam(req, "idx", v_idx, sizeof(v_idx));
        if (strcmp(open_s, "0") == 0 || strcmp(act, "close") == 0) {
            gal_want_open.store(false);
        } else {
            if (strcmp(open_s, "1") == 0 || strcmp(act, "open") == 0) {
                char v_i[12] = {0};
                if (tf_qparam(req, "i", v_i, sizeof(v_i))) gal_req_idx.store(atoi(v_i));
                else if (v_idx[0]) gal_req_idx.store(atoi(v_idx));
                gal_want_open.store(true);
            } else if (strcmp(act, "next") == 0) {
                gal_want_open.store(true);
                gal_step_req.store(1);
            } else if (strcmp(act, "prev") == 0) {
                gal_want_open.store(true);
                gal_step_req.store(-1);
            }
        }
        tf_json_reply(fd, "{\"ok\":true}");
        return true;
    }

    return false;
}

void nav_tf_status_fields(char* out, int out_sz) {
    if (!out || out_sz <= 0) return;
    snprintf(out, out_sz, ",\"sd\":%d,\"songs\":%d,\"pics\":%d,\"tf_play\":%d,\"tf_idx\":%d,\"gal\":%d",
             (int)g_sd_ok.load(), g_n_songs, g_n_pics, (int)nav_tf_is_playing(),
             tf_cur_idx.load(), (int)nav_tf_gallery_open());
}

// ---------------------------------------------------------------------------
// MCP 语音工具：让小智听懂“播放音乐 / 暂停音乐 / 下一首 / 打开相册 / 下一张”
// ---------------------------------------------------------------------------
static void register_tf_mcp_tools(void) {
    McpServer::GetInstance().AddTool(
        "self.music.play",
        "播放/继续手机音乐并打开副屏音乐界面。副屏只作显示与遥控，喇叭不外放歌曲。当用户说“播放音乐”“放首歌”“来首歌”“听首歌”时调用。",
        PropertyList({
            Property("keyword", kPropertyTypeString, std::string(""))
        }),
        [](const PropertyList&) -> ReturnValue {
            if (tf_session.load()) nav_tf_yield_to_phone();
            nav_music_open_manual_bridge();
            if (nav_music_phone_connected_bridge()) {
                nav_music_send_phone_cmd_bridge(2);
                return std::string("已让手机播放音乐，副屏同步显示封面与歌词（副屏喇叭不外放）。");
            }
            return std::string("副屏音乐遥控仅控制手机或车机播放，请先用手机音乐 App 播放或连接蓝牙。");
        });

    McpServer::GetInstance().AddTool(
        "self.music.pause",
        "暂停当前播放的音乐（保留播放界面和歌曲信息）。当用户说“暂停音乐”“暂停一下”时调用。",
        PropertyList(),
        [](const PropertyList&) -> ReturnValue {
            nav_music_send_phone_cmd_bridge(2);
            return std::string("已发送暂停指令。");
        });

    McpServer::GetInstance().AddTool(
        "self.music.next",
        "播放下一首音乐。当用户说“下一首”“切歌”“换一首”时调用。",
        PropertyList(),
        [](const PropertyList&) -> ReturnValue {
            nav_music_send_phone_cmd_bridge(3);
            return std::string("已切换手机音乐到下一首。");
        });

    McpServer::GetInstance().AddTool(
        "self.music.prev",
        "播放上一首音乐。当用户说“上一首”“上一曲”时调用。",
        PropertyList(),
        [](const PropertyList&) -> ReturnValue {
            nav_music_send_phone_cmd_bridge(1);
            return std::string("已切换手机音乐到上一首。");
        });

    McpServer::GetInstance().AddTool(
        "self.music.stop",
        "停止音乐播放并关闭音乐播放界面。当用户说“停止音乐”“关闭音乐”“别放了”时调用。",
        PropertyList(),
        [](const PropertyList&) -> ReturnValue {
            tf_session.store(false);
            tf_playing.store(false);
            tf_cmd.store(0);
            tf_change_seq.fetch_add(1);
            nav_music_send_phone_cmd_bridge(2);
            nav_music_close_all_bridge();
            return std::string("已让手机暂停播放。");
        });

    McpServer::GetInstance().AddTool(
        "self.gallery.show",
        "打开 TF 卡照片图库，全屏显示照片。当用户说“打开相册”“看看照片”“打开图库”“播放相册”时调用。",
        PropertyList(),
        [](const PropertyList&) -> ReturnValue {
            if (!g_sd_ok.load() || g_n_pics <= 0) {
                return std::string("TF 卡里还没有照片，请把 JPG 或 BMP 图片放进 pics 文件夹，或用网页打开开发板上传页。");
            }
            gal_want_open.store(true);
            return std::string("已打开相册，左右滑动屏幕可以切换照片，点右上角关闭。");
        });

    McpServer::GetInstance().AddTool(
        "self.gallery.next",
        "图库切换到下一张照片。当用户说“下一张”“下一张图片”时调用。",
        PropertyList(),
        [](const PropertyList&) -> ReturnValue {
            if (g_n_pics <= 0) return std::string("图库里还没有照片。");
            gal_want_open.store(true);
            gal_step_req.store(1);
            return std::string("已切换到下一张。");
        });

    McpServer::GetInstance().AddTool(
        "self.gallery.prev",
        "图库切换到上一张照片。当用户说“上一张”“上一张图片”时调用。",
        PropertyList(),
        [](const PropertyList&) -> ReturnValue {
            if (g_n_pics <= 0) return std::string("图库里还没有照片。");
            gal_want_open.store(true);
            gal_step_req.store(-1);
            return std::string("已切换到上一张。");
        });

    McpServer::GetInstance().AddTool(
        "self.gallery.close",
        "关闭照片图库回到小智表情主页。当用户说“关闭相册”“退出相册”“不看了”时调用。",
        PropertyList(),
        [](const PropertyList&) -> ReturnValue {
            gal_want_open.store(false);
            return std::string("相册已关闭。");
        });

    McpServer::GetInstance().AddTool(
        "self.tf.scan",
        "重新扫描 TF 卡里的歌曲和图片文件。",
        PropertyList(),
        [](const PropertyList&) -> ReturnValue {
            do_scan_media();
            char buf[96];
            snprintf(buf, sizeof(buf), "已重新扫描 TF 卡，找到 %d 首歌曲和 %d 张图片。", g_n_songs, g_n_pics);
            return std::string(buf);
        });
}

void nav_tf_ui_poll(void) {
    // 预留：nav_poll 的 LVGL 线程周期回调（当前进度刷新由 nav_panel.cc 直接读取 TF 状态完成）
}

static void tf_delayed_init_task(void*) {
    vTaskDelay(pdMS_TO_TICKS(8000));
    nav_diag_mark(40, (uint32_t)esp_get_free_internal_heap_size());
    g_sd_mux = xSemaphoreCreateMutex();
    s_job = (Mp3Job*)heap_caps_calloc(1, sizeof(Mp3Job), MALLOC_CAP_SPIRAM);
    if (s_job) {
        s_job->inbuf = (uint8_t*)heap_caps_calloc(1, 32768, MALLOC_CAP_SPIRAM);
        s_job->out_vec.reserve(4096);
    }
    nav_diag_mark(41, s_job ? 1 : 0);
    BaseType_t t1 = xTaskCreate(sd_mount_task, "sd_mount", 5120, nullptr, 4, nullptr);
    (void)music_play_task; // 副屏喇叭不外放 TF：不再创建本地 MP3 常驻播放任务，节省内部栈
    BaseType_t t2 = pdPASS;
    nav_diag_mark(42, (uint32_t)t1 | ((uint32_t)t2 << 8));

    lvgl_port_lock(portMAX_DELAY);
    lv_timer_create(gal_timer_cb, 40, nullptr);
    lvgl_port_unlock();
    nav_diag_mark(43, 0);
    register_tf_mcp_tools();
    nav_diag_mark(44, 0);
    ESP_LOGI(TAG_TF, "nav_tf initialized (deferred)");
    vTaskDelete(nullptr);
}

void nav_tf_init(void) {
    xTaskCreate(tf_delayed_init_task, "tf_init_d", 4096, nullptr, 4, nullptr);
}


// ---------------------------------------------------------------------------
// Wi-Fi 网络收音机 + MP3 播客引擎（参考拾声 app_radio/app_audio 思路精简重写到本工程 ES8311）
// - 拉流：esp_http_client（HTTP/HTTPS、自动重定向、chunked），禁 TLS 与语音并发
// - 解码：minimp3 → 混单声道 → 相位无漂移线性重采样 → ES8311 AudioCodec::OutputData
// - 让路：ds != kDeviceStateIdle（小智语音/OTA）或停止/切台/暂停/关页 → 立即停写 PCM 并断流
// - 播客：Content-Length >= 1MB 识别为文件，Range 断点续播，断点按字节存 NVS（15s 节流）
// ---------------------------------------------------------------------------
static const int RAD_IN_CAP = 24576;
// 内置台源均经逐台实测：纯 MP3 直连、无 ICY 元数据夹杂、15 秒连续下发零断流
// 注：原蜻蜓 lhttp.qingting.fm / qtfm.cn 边缘节点实测先发 ~16KB 后停流 10 秒以上，不内置蜻蜓源；
// 国内分类收录中文新闻/谈话/综合台（大陆中文网络台、海外华语台及中国电台），名称控制在 5~6 字内适配卡片宽度
static const NavRadioStation s_rad_builtin[] = {
    {"1766 百家知识", "http://livestream.1766.today:1768/live1.mp3", "国内", 0, false},
    {"中文即时新闻", "https://replaynewszh.ice.infomaniak.ch/replaynewszh-128.mp3", "国内", 0, false},
    {"宝岛联播网", "http://125.227.87.206:8000/FM98.5", "国内", 0, false},
    {"城市广播网", "http://fm929.cityfm.tw:8080/929.mp3", "国内", 0, false},
    {"台北健康台", "http://fm901.cityfm.tw:8080/901.mp3", "国内", 0, false},
    {"台南知音台", "http://fm971.cityfm.tw:8080/971.mp3", "国内", 0, false},
    {"快乐联播网", "https://happyradio.com.tw/live", "国内", 0, false},
    {"正声台北台", "http://test.taiwan-radio.tw:8000/TP.AM819", "国内", 0, false},
    {"台湾广播1台", "http://test.taiwan-radio.tw:8000/TP.AM1323", "国内", 0, false},
    {"客家文化台", "http://test.taiwan-radio.tw:8000/ML.FM91.7", "国内", 0, false},
    {"大千电台", "http://taiwan-radio.tw:8000/ML.FM97.1", "国内", 0, false},
    {"嘉义北回台", "http://test.taiwan-radio.tw:8000/CY.FM91.7", "国内", 0, false},
    {"旧金山中文台", "http://radiokest.serverroom.us:6670/stream.mp3", "国内", 0, false},
    {"西雅图中文台", "http://kxparadio.serverroom.us:5852/stream.mp3", "国内", 0, false},
    {"星岛国语台", "http://nap.casthost.net:8759/;?icy=http", "国内", 0, false},
    {"中文电影台", "https://s10.webradio-hosting.com/proxy/fredradiocn/stream", "国内", 0, false},
    {"NPR 英语新闻", "http://npr-ice.streamguys1.com/live.mp3", "国际", 0, false},
    {"R-A-DIO 日系", "https://relay0.r-a-d.io/main.mp3", "国际", 0, false},
    {"地下电音台", "https://listen.belowground.fm/radio/8000/radio.mp3", "国际", 0, false},
    {"亚洲热歌台", "http://hot.asiafm.net:8000/asiafm", "音乐", 0, false},
    {"华语流行台", "https://antares.dribbcast.com/proxy/cpop?mp=/s", "音乐", 0, false},
    {"听云音乐台", "https://m.tyradio.uk/radio.mp3", "音乐", 0, false},
    {"国风民乐台", "http://vip.wongsong.cn/proxy/wongsong/stream-mp3-WongSong", "音乐", 0, false},
    {"动漫音乐台", "http://pool.anison.fm:9000/AniSonFM(320)", "音乐", 0, false},
    {"古典音乐台", "http://59.120.88.155:8000/live.mp3", "音乐", 0, false},
    {"栗子轻音乐", "http://lizeradio.com:8080/", "音乐", 0, false},
    {"Radio Paradise", "http://stream.radioparadise.com/mp3-128", "音乐", 0, false},
};
#define RAD_BUILTIN_N ((int)(sizeof(s_rad_builtin) / sizeof(s_rad_builtin[0])))
#define RAD_POD_MAX 16

struct RadioMp3Job {
    mp3dec_t dec;
    mp3dec_frame_info_t info;
    int16_t pcm[MINIMP3_MAX_SAMPLES_PER_FRAME];
    int16_t mono[1200];
    int16_t ext[1200];
    int16_t out_buf[960];
    uint8_t* inbuf;
    float phase;
    int16_t last_s;
    int out_len;
    std::vector<int16_t> out_vec;
};

static portMUX_TYPE g_rad_mux = portMUX_INITIALIZER_UNLOCKED;
static NavRadioStation s_rad_pods[RAD_POD_MAX];
static int s_rad_pod_cnt = 0;
static NavRadioStation s_rad_custom = {"自定义 MP3", "", "播客", 0, true};
static std::atomic<bool> g_rad_custom_cur{false};
static std::atomic<int> g_rad_cur_idx{0};
static std::atomic<bool> g_rad_want{false};
static std::atomic<bool> g_rad_playing{false};
static std::atomic<bool> g_rad_busy{false};
static std::atomic<uint32_t> g_rad_gen{1};
static std::atomic<int> g_rad_kbps{0};
static std::atomic<uint32_t> g_rad_pos_ms{0};
static std::atomic<uint32_t> g_rad_dur_ms{0};
static std::atomic<bool> g_rad_is_pod{false};
static RadioMp3Job* s_rad_job = nullptr;
static std::atomic<bool> s_rad_task_started{false};
static char s_rad_status[96] = "已停止";
static char s_rad_cname[80] = "1766 百家知识";
static char s_rad_ctag[16] = "国内";

// 无锁 SPSC PCM 环形缓冲（PSRAM 256KB = 131072 个采样点 ≈ 24kHz 下 5.46 秒）
// 解码线程只写 wpos、喂声卡线程只读 rpos，吸收 CDN 突发停顿与 read 凑包延迟，杜绝断粮卡顿
#define RAD_PCM_RING_CAP 131072u
#define RAD_PCM_PREBUF_MS 2000u
static int16_t* s_rad_pcm_ring = nullptr;
static std::vector<int16_t> s_rad_out_vec; // 仅供喂声卡线程使用（解码线程不碰，避免数据竞争）
static std::atomic<uint32_t> g_rad_ring_wpos{0};
static std::atomic<uint32_t> g_rad_ring_rpos{0};
static std::atomic<bool> g_rad_stream_active{false}; // HTTP 流连接存活中（区别于解码已进缓冲）
static std::atomic<uint32_t> g_rad_feed_seq{0};      // 每次新 HTTP 流开始自增，通知写声卡侧重置预缓冲
static std::atomic<uint32_t> g_rad_base_ms{0};       // 播客续播起始毫秒偏移（直播为 0）
static std::atomic<uint32_t> g_rad_rbytes{0};        // 当前连接累计 HTTP 读取字节（诊断）
static std::atomic<uint32_t> g_rad_rerr{0};          // 当前连接累计读超时次数（诊断）

static void rad_set_status(const char* s) {
    portENTER_CRITICAL(&g_rad_mux);
    strncpy(s_rad_status, s ? s : "", sizeof(s_rad_status) - 1);
    s_rad_status[sizeof(s_rad_status) - 1] = '\0';
    portEXIT_CRITICAL(&g_rad_mux);
}

static void rad_copy_station_locked(NavRadioStation* dst, int idx) {
    int cur = idx >= 0 ? idx : 0;
    const NavRadioStation* src = &s_rad_builtin[cur];
    if (g_rad_custom_cur.load()) {
        src = &s_rad_custom;
    } else {
        int extra = idx - RAD_BUILTIN_N;
        if (extra >= 0 && extra < s_rad_pod_cnt) src = &s_rad_pods[extra];
    }
    memcpy(dst, src, sizeof(NavRadioStation));
    strncpy(s_rad_cname, dst->name, sizeof(s_rad_cname) - 1);
    s_rad_cname[sizeof(s_rad_cname) - 1] = '\0';
    strncpy(s_rad_ctag, dst->tag, sizeof(s_rad_ctag) - 1);
    s_rad_ctag[sizeof(s_rad_ctag) - 1] = '\0';
}

static void rad_station_snapshot(int idx, bool custom, NavRadioStation* dst) {
    portENTER_CRITICAL(&g_rad_mux);
    if (custom) memcpy(dst, &s_rad_custom, sizeof(NavRadioStation));
    else if (idx >= RAD_BUILTIN_N && idx - RAD_BUILTIN_N < s_rad_pod_cnt)
        memcpy(dst, &s_rad_pods[idx - RAD_BUILTIN_N], sizeof(NavRadioStation));
    else memcpy(dst, &s_rad_builtin[idx >= 0 && idx < RAD_BUILTIN_N ? idx : 0], sizeof(NavRadioStation));
    portEXIT_CRITICAL(&g_rad_mux);
}

int nav_radio_station_count(void) {
    int pc;
    portENTER_CRITICAL(&g_rad_mux);
    pc = s_rad_pod_cnt;
    portEXIT_CRITICAL(&g_rad_mux);
    return RAD_BUILTIN_N + pc;
}

const NavRadioStation* nav_radio_station(int idx) {
    static NavRadioStation s_ret;
    rad_station_snapshot(idx, false, &s_ret);
    return &s_ret;
}

int nav_radio_cur_index(void) { return g_rad_custom_cur.load() ? -1 : g_rad_cur_idx.load(); }
const char* nav_radio_cur_name(void) { return s_rad_cname; }
const char* nav_radio_cur_tag(void) { return s_rad_ctag; }
bool nav_radio_wants_play(void) { return g_rad_want.load(); }
bool nav_radio_is_playing(void) { return g_rad_playing.load(); }
bool nav_radio_is_busy(void) { return g_rad_busy.load(); }
const char* nav_radio_status_text(void) { return s_rad_status; }
int nav_radio_bitrate_kbps(void) { return g_rad_kbps.load(); }
int nav_radio_buf_ms(void) {
    if (!s_rad_pcm_ring) return 0;
    AudioCodec* c = Board::GetInstance().GetAudioCodec();
    int ohz = c ? c->output_sample_rate() : 24000;
    if (ohz < 8000 || ohz > 48000) ohz = 24000;
    uint32_t av = g_rad_ring_wpos.load() - g_rad_ring_rpos.load();
    if (av > RAD_PCM_RING_CAP) av = RAD_PCM_RING_CAP;
    return (int)((uint64_t)av * 1000ULL / (uint64_t)ohz);
}
uint32_t nav_radio_pos_ms(void) { return g_rad_pos_ms.load(); }
uint32_t nav_radio_dur_ms(void) { return g_rad_dur_ms.load(); }
bool nav_radio_is_pod(void) { return g_rad_is_pod.load(); }

static void rad_save_pod_pos(const char* url, long pos_byte, bool clear_it) {
    if (!url || !url[0]) return;
    Settings sp("radio_pod", true);
    if (clear_it) {
        if (sp.GetString("url") == url) sp.SetInt("pos", 0);
        return;
    }
    if (pos_byte < 32768) return;
    sp.SetString("url", url);
    sp.SetInt("pos", (int)pos_byte);
}

// 相位无漂移线性重采样输出块：只写入 PSRAM PCM 环形缓冲，绝不直接阻塞写 I2S
// 环形缓冲满（约 5.5 秒预存满）时短睡回压，自然节流 HTTP 拉流速率到实时播放速度
static void rad_emit_mono(RadioMp3Job* j, AudioCodec* codec, int src_hz, uint32_t my_gen) {
    if (src_hz <= 0 || j->out_len <= 0) { j->out_len = 0; return; }
    int n = j->out_len;
    j->out_len = 0;
    (void)codec;
    if (!s_rad_pcm_ring) return;
    int waited_ms = 0;
    while (g_rad_want.load() && g_rad_gen.load() == my_gen) {
        if (Application::GetInstance().GetDeviceState() != kDeviceStateIdle) return;
        uint32_t w = g_rad_ring_wpos.load(std::memory_order_relaxed);
        uint32_t r = g_rad_ring_rpos.load(std::memory_order_acquire);
        uint32_t used = w - r;
        if (used + (uint32_t)n <= RAD_PCM_RING_CAP - 256) {
            uint32_t idx = w & (RAD_PCM_RING_CAP - 1u);
            uint32_t first = RAD_PCM_RING_CAP - idx;
            if (first > (uint32_t)n) first = (uint32_t)n;
            memcpy(s_rad_pcm_ring + idx, j->out_buf, first * sizeof(int16_t));
            if ((uint32_t)n > first)
                memcpy(s_rad_pcm_ring, j->out_buf + first, ((uint32_t)n - first) * sizeof(int16_t));
            g_rad_ring_wpos.store(w + (uint32_t)n, std::memory_order_release);
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
        waited_ms += 10;
        if (waited_ms >= 2000) return; // 长时间满缓冲则丢弃本小块避免卡死解码
    }
}

// 独立喂声卡任务：优先保证 I2S DMA 不断粮，攒够 2 秒预缓冲才开声，断粮后自动再缓冲
static void radio_pcm_out_task(void* /*arg*/) {
    uint32_t seen_feed = 0;
    bool primed = false;
    uint32_t emitted_ms = 0;
    for (;;) {
        DeviceState ds = Application::GetInstance().GetDeviceState();
        AudioCodec* codec = Board::GetInstance().GetAudioCodec();
        if (!g_rad_want.load()) {
            g_rad_ring_rpos.store(g_rad_ring_wpos.load());
            g_rad_stream_active.store(false);
            g_rad_playing.store(false);
            primed = false;
            emitted_ms = 0;
            if (codec && ds == kDeviceStateIdle && codec->output_enabled()) codec->EnableOutput(false);
            vTaskDelay(pdMS_TO_TICKS(40));
            continue;
        }
        if (!s_rad_pcm_ring || !codec) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }

        uint32_t fseq = g_rad_feed_seq.load();
        if (fseq != seen_feed) { seen_feed = fseq; primed = false; emitted_ms = 0; }

        int ohz = codec->output_sample_rate();
        if (ohz < 8000 || ohz > 48000) ohz = 24000;

        if (ds != kDeviceStateIdle || !audio_bus_free_for_music()) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        uint32_t rpos = g_rad_ring_rpos.load(std::memory_order_acquire);
        uint32_t avail = g_rad_ring_wpos.load(std::memory_order_acquire) - rpos;
        if (avail > RAD_PCM_RING_CAP) avail = RAD_PCM_RING_CAP;

        if (!g_rad_stream_active.load() && avail < 120) {
            // 流已结束且环形缓冲播空
            if (g_rad_playing.load()) {
                g_rad_playing.store(false);
                if (ds == kDeviceStateIdle) codec->EnableOutput(false);
            }
            primed = false;
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        if (!primed) {
            uint32_t need = (uint32_t)((uint64_t)RAD_PCM_PREBUF_MS * (uint64_t)ohz / 1000ULL);
            if (avail < need && g_rad_stream_active.load()) {
                g_rad_playing.store(false);
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }
            if (avail < 240) { vTaskDelay(pdMS_TO_TICKS(15)); continue; }
            primed = true;
        }

        if (avail < 240) {
            // 突发网络断供把缓冲播空：重新攒够预缓冲再播，避免断续碎音
            primed = false;
            if (g_rad_stream_active.load()) rad_set_status("网络缓冲中…");
            vTaskDelay(pdMS_TO_TICKS(15));
            continue;
        }

        uint32_t n = avail > 960u ? 960u : avail; // 每次约 40ms PCM（24kHz 下 960 点）
        s_rad_out_vec.resize(n);
        uint32_t idx = rpos & (RAD_PCM_RING_CAP - 1u);
        uint32_t first = RAD_PCM_RING_CAP - idx;
        if (first > n) first = n;
        memcpy(s_rad_out_vec.data(), s_rad_pcm_ring + idx, first * sizeof(int16_t));
        if (n > first) memcpy(s_rad_out_vec.data() + first, s_rad_pcm_ring, (n - first) * sizeof(int16_t));
        g_rad_ring_rpos.store(rpos + n, std::memory_order_release);

        if (!g_rad_playing.load()) {
            g_rad_busy.store(false);
            g_rad_playing.store(true);
            rad_set_status(g_rad_is_pod.load() ? "正在播放播客" : "正在播放直播");
        }
        codec->EnableOutput(true);
        codec->OutputData(s_rad_out_vec);
        emitted_ms += (uint32_t)((uint64_t)n * 1000ULL / (uint64_t)ohz);
        g_rad_pos_ms.store(g_rad_base_ms.load() + emitted_ms);
    }
}

static void rad_resample_push(const int16_t* mono, int n, int src_hz, RadioMp3Job* j, AudioCodec* codec, uint32_t my_gen) {
    if (n <= 0 || src_hz <= 0) return;
    if (n > 1152) n = 1152;
    int out_hz = codec->output_sample_rate();
    if (out_hz < 8000 || out_hz > 48000) out_hz = 24000;
    j->ext[0] = j->last_s;
    for (int i = 0; i < n; i++) j->ext[i + 1] = mono[i];
    j->last_s = mono[n - 1];
    float step = (float)src_hz / (float)out_hz;
    float ph = j->phase;
    while (ph < (float)n) {
        int idx = (int)ph;
        float frac = ph - (float)idx;
        int16_t a = j->ext[idx], b = j->ext[idx + 1];
        j->out_buf[j->out_len++] = (int16_t)((float)a + ((float)b - (float)a) * frac);
        ph += step;
        if (j->out_len >= 480) rad_emit_mono(j, codec, src_hz, my_gen);
        if (!g_rad_want.load() || g_rad_gen.load() != my_gen) { ph = 0; break; }
        if (Application::GetInstance().GetDeviceState() != kDeviceStateIdle) { ph = 0; break; }
    }
    j->phase = ph - (float)n;
    if (j->phase < 0) j->phase = 0;
}

// 单条电台流或播客文件的一次连接循环；返回：0=用户停止/切台/语音打断，1=直播掉线需重连，2=播客自然播完
static int rad_stream_once(const NavRadioStation* st, uint32_t my_gen, long start_byte, long* cur_byte_io, bool* out_is_file) {
    AudioCodec* codec = Board::GetInstance().GetAudioCodec();
    if (!codec || !s_rad_job || !s_rad_job->inbuf) return 0;
    RadioMp3Job* j = s_rad_job;

    esp_http_client_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.url = st->url;
    cfg.timeout_ms = 4000;
    cfg.buffer_size = 8192;
    cfg.buffer_size_tx = 1024;
    cfg.disable_auto_redirect = false;
    cfg.crt_bundle_attach = esp_crt_bundle_attach;
    cfg.user_agent = "XiaoZhi-Radio/1.0";

    g_rad_kbps.store(0);
    rad_set_status("连接电台中…");
    g_rad_playing.store(false);
    g_rad_busy.store(true);
    esp_http_client_handle_t h = esp_http_client_init(&cfg);
    if (!h) { g_rad_busy.store(false); rad_set_status("HTTP 初始化失败"); return 1; }
    esp_http_client_set_header(h, "Icy-MetaData", "0");

    long seek_byte = start_byte > 0 ? start_byte : 0;
    char range_hdr[48];
    if (seek_byte > 0) {
        snprintf(range_hdr, sizeof(range_hdr), "bytes=%ld-", seek_byte);
        esp_http_client_set_header(h, "Range", range_hdr);
    }
    esp_err_t oerr = esp_http_client_open(h, 0);
    int64_t cl = 0;
    int st_code = 0;
    if (oerr == ESP_OK) {
        cl = esp_http_client_fetch_headers(h);
        st_code = esp_http_client_get_status_code(h);
    }
    if (oerr != ESP_OK || st_code < 200 || st_code >= 300) {
        char eb[64];
        snprintf(eb, sizeof(eb), "连接失败 HTTP %d", st_code > 0 ? st_code : -1);
        esp_http_client_close(h);
        esp_http_client_cleanup(h);
        g_rad_busy.store(false);
        if (Application::GetInstance().GetDeviceState() == kDeviceStateIdle) rad_set_status(eb);
        return 1;
    }
    if (seek_byte > 0 && st_code != 206) {
        // 服务器不支持 Range：从头开始播，不沿用旧偏移
        seek_byte = 0;
    }

    char* ctype = nullptr;
    esp_http_client_get_header(h, "Content-Type", &ctype);
    if (ctype && (strstr(ctype, "mpegurl") || strstr(ctype, "m3u8") || strstr(ctype, "html"))) {
        esp_http_client_close(h);
        esp_http_client_cleanup(h);
        g_rad_busy.store(false);
        rad_set_status("该流为 m3u8/网页，本版请用 MP3 直连流");
        return 0;
    }
    int64_t total_file_bytes = (cl > 0) ? (cl + seek_byte) : 0;
    bool is_file = (total_file_bytes >= 1048576LL); // >=1MB 视为文件（直播流无 Content-Length）
    if (out_is_file) *out_is_file = is_file || st->is_pod;
    bool pod_like = (st->is_pod || is_file);
    g_rad_is_pod.store(pod_like);
    if (pod_like && total_file_bytes > 0) {
        // 粗估总时长（拿到码率后会再精确）
        g_rad_dur_ms.store((uint32_t)std::min((long long)36000000LL, (long long)(total_file_bytes * 8LL / 128)));
    } else {
        g_rad_dur_ms.store(0);
    }

    // 先不置 playing：由喂声卡线程在攒满 2 秒 PCM 预缓冲、真正向声卡送样时置 playing=1
    g_rad_busy.store(true);
    rad_set_status("缓冲解码中…");
    g_rad_rbytes.store(0);
    g_rad_rerr.store(0);
    g_rad_ring_wpos.store(0);
    g_rad_ring_rpos.store(0);
    g_rad_base_ms.store(0);
    g_rad_feed_seq.fetch_add(1); // 通知写声卡任务开始新一轮预缓冲
    g_rad_stream_active.store(true);
    ESP_LOGI(TAG_TF, "radio open st=%d file=%d cl=%lld seek=%ld", st_code, (int)is_file, (long long)cl, seek_byte);

    memset(&j->dec, 0, sizeof(j->dec));
    mp3dec_init(&j->dec);
    int in_off = 0, in_avail = 0;
    long consumed_bytes = 0;
    long cur_byte = seek_byte;
    long base_pos_byte = seek_byte;
    bool eof = false;
    bool started = false;
    int result = 1;
    uint32_t last_save_ms = tf_now_ms();
    uint32_t last_yield_ms = tf_now_ms();
    uint32_t first_read_ms = tf_now_ms();

    while (g_rad_want.load() && g_rad_gen.load() == my_gen) {
        DeviceState ds = Application::GetInstance().GetDeviceState();
        if (ds != kDeviceStateIdle) { result = 0; break; }
        if (!started && tf_now_ms() - first_read_ms > 12000) {
            // 12 秒仍解不出一帧 MP3：多为 AAC/AAC+ 流，提示并不自动重连外放
            rad_set_status("未解出 MP3 帧（AAC流暂不支持）");
            g_rad_want.store(false);
            result = 0;
            break;
        }

        // 低水位 2048B 补流、单次最多 4KB；配合 5.5 秒 PCM 环形缓冲吸收网络突发间隔
        if (!eof && in_avail < 2048) {
            if (in_off > 0) {
                if (in_avail > 0) memmove(j->inbuf, j->inbuf + in_off, (size_t)in_avail);
                in_off = 0;
            }
            int room = RAD_IN_CAP - in_avail;
            int want = room > 4096 ? 4096 : room;
            int got = esp_http_client_read(h, (char*)(j->inbuf + in_avail), want);
            if (!g_rad_want.load() || g_rad_gen.load() != my_gen ||
                Application::GetInstance().GetDeviceState() != kDeviceStateIdle) {
                result = 0; break;
            }
            if (got < 0) {
                // esp_http_client_read 在凑不满 want 且 4s 超时时返回 -ESP_ERR_HTTP_EAGAIN：
                // 这不代表断线！已缓冲的 PCM 仍在正常播放，容许短时 3 次连续超时再重连
                if (got == -ESP_ERR_HTTP_EAGAIN || got == -ESP_ERR_HTTP_READ_TIMEOUT) {
                    uint32_t ne = g_rad_rerr.load() + 1;
                    g_rad_rerr.store(ne);
                    if (ne < 3) { vTaskDelay(pdMS_TO_TICKS(25)); continue; }
                }
                result = 1; break;
            }
            if (got == 0) eof = true;
            else {
                in_avail += got;
                g_rad_rbytes.fetch_add((uint32_t)got);
                g_rad_rerr.store(0);
            }
        }

        if (in_avail <= 0) {
            if (eof) {
                result = pod_like ? 2 : 1;
            }
            break;
        }

        int samples = mp3dec_decode_frame(&j->dec, j->inbuf + in_off, in_avail, j->pcm, &j->info);
        if (j->info.frame_bytes > 0 && j->info.frame_bytes <= in_avail) {
            in_off += j->info.frame_bytes;
            in_avail -= j->info.frame_bytes;
            consumed_bytes += j->info.frame_bytes;
        } else if (in_avail < 4 || eof) {
            in_off += 1;
            in_avail -= 1;
            consumed_bytes += 1;
            continue;
        } else {
            // 非 MP3 垃圾数据重同步：每次跳 16B 推进并周期让出 CPU，绝不 1B 死循环拖垮调度
            int skip = in_avail > 4096 ? 16 : 1;
            in_off += skip;
            in_avail -= skip;
            consumed_bytes += skip;
            if (tf_now_ms() - last_yield_ms >= 30) {
                last_yield_ms = tf_now_ms();
                vTaskDelay(pdMS_TO_TICKS(10)); // 100Hz tick 下 1ms 会四舍五入成 0 tick，用 10ms 确保 IDLE1 真正得到调度
            }
            continue;
        }

        cur_byte = seek_byte + consumed_bytes;
        *cur_byte_io = cur_byte;
        if (samples > 0 && j->info.hz > 0) {
            if (j->info.bitrate_kbps >= 16 && j->info.bitrate_kbps <= 512) {
                g_rad_kbps.store(j->info.bitrate_kbps);
                if (pod_like) {
                    uint32_t est_dur = (uint32_t)(((double)total_file_bytes * 8.0) / ((double)j->info.bitrate_kbps * 1000.0));
                    if (total_file_bytes > 0 && est_dur > 10) g_rad_dur_ms.store(est_dur * 1000U);
                }
            }
            if (!started) {
                started = true;
                // 首帧解出即确定续播起始毫秒偏移，随后由写声卡侧累计真实播出毫秒数
                int kb0 = g_rad_kbps.load();
                if (kb0 > 16 && seek_byte > 0)
                    g_rad_base_ms.store((uint32_t)((double)seek_byte * 8.0 / (double)kb0));
                else
                    g_rad_base_ms.store(0);
                g_rad_pos_ms.store(g_rad_base_ms.load());
                rad_set_status("预缓冲中…");
            }
            int ch = j->info.channels >= 2 ? 2 : 1;
            for (int i = 0; i < samples && i < 1152; i++) {
                int32_t m = (ch == 2) ? ((int32_t)j->pcm[2 * i] + (int32_t)j->pcm[2 * i + 1]) / 2 : (int32_t)j->pcm[i];
                j->mono[i] = (int16_t)m;
            }
            // 解码结果一律推进 PCM 环形缓冲（即使短暂不在 Idle 也不丢帧给解码器，由外层状态分支及时停流）
            if (ds == kDeviceStateIdle) {
                rad_resample_push(j->mono, samples, j->info.hz, j, codec, my_gen);
            }
            if (pod_like) {
                uint32_t dur_ms = g_rad_dur_ms.load();
                if (dur_ms == 0 && total_file_bytes <= 0 && st->dur_s > 0) { dur_ms = (uint32_t)st->dur_s * 1000U; g_rad_dur_ms.store(dur_ms); }
                (void)base_pos_byte;
                if (tf_now_ms() - last_save_ms > 15000) {
                    last_save_ms = tf_now_ms();
                    int kb_now = g_rad_kbps.load();
                    int ohz = codec->output_sample_rate();
                    if (ohz < 8000 || ohz > 48000) ohz = 24000;
                    uint32_t buf_ms = (uint32_t)((uint64_t)(g_rad_ring_wpos.load() - g_rad_ring_rpos.load()) * 1000ULL / (uint64_t)ohz);
                    long unplayed = (kb_now > 16) ? (long)((uint64_t)buf_ms * (uint64_t)kb_now / 8ULL) : 0;
                    long play_byte = cur_byte - unplayed; // 按扬声器真实播到的字节位置存断点
                    if (play_byte > seek_byte && (total_file_bytes <= 0 || play_byte < total_file_bytes - 65536))
                        rad_save_pod_pos(st->url, play_byte, false);
                }
            }
        }
        // 正常解码路径也周期让出 CPU，避免长时间占满核导致板端 HTTP 控制指令超时
        if (tf_now_ms() - last_yield_ms >= 30) {
            last_yield_ms = tf_now_ms();
            vTaskDelay(pdMS_TO_TICKS(10)); // 100Hz tick 下 1ms 会四舍五入成 0 tick，用 10ms 确保 IDLE1 真正得到调度
        }
        if (eof && in_avail < 4) { result = pod_like ? 2 : 1; break; }
    }

    if (pod_like) {
        bool full_end = (result == 2) || (!g_rad_want.load() && result == 0 && eof && total_file_bytes > 0 && cur_byte >= total_file_bytes - 65536);
        rad_save_pod_pos(st->url, cur_byte, full_end || result == 2);
    }

    esp_http_client_close(h);
    esp_http_client_cleanup(h);
    g_rad_stream_active.store(false); // 环形缓冲余音由写声卡线程自然播完；用户暂停/切页则立即停声
    g_rad_busy.store(false);
    if (!g_rad_want.load() || result == 0) {
        g_rad_playing.store(false);
        // 仅在空闲态关闭功放，绝不打断小智语音正在使用的扬声器
        if (Application::GetInstance().GetDeviceState() == kDeviceStateIdle) {
            codec->EnableOutput(false);
        }
    }
    return result;
}

static void radio_stream_task(void* /*arg*/) {
    for (;;) {
        if (!g_rad_want.load()) {
            g_rad_playing.store(false);
            g_rad_busy.store(false);
            if (Application::GetInstance().GetDeviceState() == kDeviceStateIdle) {
                AudioCodec* c = Board::GetInstance().GetAudioCodec();
                if (c && c->output_enabled()) c->EnableOutput(false);
            }
            vTaskDelay(pdMS_TO_TICKS(90));
            continue;
        }

        uint32_t my_gen = g_rad_gen.load();
        int idx = g_rad_cur_idx.load();
        bool custom = g_rad_custom_cur.load();
        NavRadioStation st;
        rad_station_snapshot(idx, custom, &st);
        if (!st.url[0]) {
            g_rad_want.store(false);
            rad_set_status("台地址为空");
            continue;
        }

        long seek_byte = 0;
        if (st.is_pod) {
            Settings sp("radio_pod", false);
            std::string su = sp.GetString("url", "");
            if (su == st.url) {
                long saved = (long)sp.GetInt("pos", 0);
                if (saved > 32768) seek_byte = saved - 1024;
            }
        }

        int fail_cnt = 0;
        bool ever_connected = false;
        while (g_rad_want.load() && g_rad_gen.load() == my_gen) {
            if (Application::GetInstance().GetDeviceState() != kDeviceStateIdle) {
                // 严格让路：小智语音/OTA 期间停止本机收音流，不自动恢复外放
                g_rad_want.store(false);
                g_rad_playing.store(false);
                rad_set_status("语音优先：电台已停");
                break;
            }
            long cur_byte = seek_byte;
            bool is_file_flag = st.is_pod;
            // 域名双备份：蜻蜓 lhttp.qingting.fm 与 lhttp.qtfm.cn 重试时互换提升连接成功率
            NavRadioStation try_st = st;
            if (!ever_connected && fail_cnt == 1) {
                const char* h1 = "lhttp.qingting.fm";
                const char* h2 = "lhttp.qtfm.cn";
                const char* from_h = strstr(try_st.url, h1) ? h1 : (strstr(try_st.url, h2) ? h2 : nullptr);
                const char* to_h = (from_h == h1) ? h2 : (from_h == h2 ? h1 : nullptr);
                if (from_h && to_h) {
                    static char alt_u[256];
                    const char* p = strstr(try_st.url, from_h);
                    size_t fl = strlen(from_h), tl = strlen(to_h);
                    size_t pre = (size_t)(p - try_st.url);
                    size_t rem = strlen(p + fl);
                    if (pre + tl + rem + 1 <= sizeof(alt_u)) {
                        memcpy(alt_u, try_st.url, pre);
                        memcpy(alt_u + pre, to_h, tl);
                        memcpy(alt_u + pre + tl, p + fl, rem + 1);
                        memcpy(try_st.url, alt_u, pre + tl + rem + 1);
                    }
                }
            }

            uint32_t t_conn_ms = tf_now_ms();
            int r = rad_stream_once(&try_st, my_gen, seek_byte, &cur_byte, &is_file_flag);
            if (tf_now_ms() - t_conn_ms > 15000) fail_cnt = 0; // 稳定播过 15 秒，重连计数清零
            if (!g_rad_want.load() || g_rad_gen.load() != my_gen) break;
            if (r == 0) break;
            if (r == 2 && g_rad_want.load()) {
                // 播客自然播完：先让写声卡线程把环形缓冲中已解码余音播完，再置停且不自动跳台
                uint32_t dt0 = tf_now_ms();
                while (g_rad_want.load() && g_rad_gen.load() == my_gen && tf_now_ms() - dt0 < 20000) {
                    if (!g_rad_playing.load() && tf_now_ms() - dt0 > 3500) break;
                    vTaskDelay(pdMS_TO_TICKS(120));
                }
                g_rad_want.store(false);
                g_rad_playing.store(false);
                rad_set_status("本集播客已播完");
                break;
            }
            // 掉线重连：播客从当前字节位置续上，直播从头缓冲
            seek_byte = is_file_flag ? cur_byte : 0;
            fail_cnt++;
            if (fail_cnt > 4) {
                g_rad_want.store(false);
                g_rad_playing.store(false);
                rad_set_status("网络不稳或流不可用，请点播放重试");
                break;
            }
            ever_connected = true;
            rad_set_status("断线重连中…");
            vTaskDelay(pdMS_TO_TICKS(900));
        }
    }
}

void nav_radio_init_engine(void) {
    if (!s_rad_job) {
        void* raw = heap_caps_calloc(1, sizeof(RadioMp3Job), MALLOC_CAP_SPIRAM);
        s_rad_job = raw ? new (raw) RadioMp3Job() : nullptr; // placement new 正确构造 std::vector 成员
        if (s_rad_job) {
            s_rad_job->inbuf = (uint8_t*)heap_caps_calloc(1, RAD_IN_CAP, MALLOC_CAP_SPIRAM);
            s_rad_job->out_vec.reserve(1200);
        }
    }
    if (!s_rad_pcm_ring) {
        s_rad_pcm_ring = (int16_t*)heap_caps_calloc(RAD_PCM_RING_CAP, sizeof(int16_t), MALLOC_CAP_SPIRAM);
        s_rad_out_vec.reserve(2048); // 预分配容量，运行时 resize 不触发堆分配
    }
    if (!s_rad_job || !s_rad_job->inbuf || !s_rad_pcm_ring) {
        rad_set_status("内存不足，无法启动收音");
        g_rad_want.store(false);
        return;
    }
    bool expected = false;
    if (s_rad_task_started.compare_exchange_strong(expected, true)) {
        // minimp3 内部 mp3dec_scratch_t 栈帧约 16KB + 调用链约 4KB，必须给足栈：
        // 优先在 PSRAM 分配 40KB 栈（不占内部 RAM），优先级 3 低于 HTTP 服务(nav_tcp 优先级 5)
        BaseType_t ok = xTaskCreateWithCaps(radio_stream_task, "nav_radio", 40960, nullptr, 3, nullptr, MALLOC_CAP_SPIRAM);
        if (ok != pdPASS) {
            ok = xTaskCreate(radio_stream_task, "nav_radio", 32768, nullptr, 3, nullptr);
        }
        // 独立喂声卡线程（优先级 4，高于解码线程 3），专职从环形缓冲持续喂 I2S DMA
        BaseType_t ok2 = xTaskCreateWithCaps(radio_pcm_out_task, "nav_rad_out", 16384, nullptr, 4, nullptr, MALLOC_CAP_SPIRAM);
        if (ok2 != pdPASS) {
            ok2 = xTaskCreate(radio_pcm_out_task, "nav_rad_out", 12288, nullptr, 4, nullptr);
        }
        if (ok != pdPASS || ok2 != pdPASS) { s_rad_task_started.store(false); rad_set_status("收音任务创建失败"); }
    }
}

void nav_radio_set_want_play(bool on) {
    if (on) {
        if (Application::GetInstance().GetDeviceState() != kDeviceStateIdle) {
            rad_set_status("语音交互中，请稍后再播");
            return;
        }
        nav_radio_init_engine();
        if (!s_rad_job) return;
        g_rad_gen.fetch_add(1);
        g_rad_want.store(true);
    } else {
        g_rad_want.store(false);
        g_rad_gen.fetch_add(1);
        g_rad_playing.store(false);
        rad_set_status("已暂停");
    }
}

void nav_radio_play_pause(void) {
    if (g_rad_want.load()) nav_radio_set_want_play(false);
    else nav_radio_set_want_play(true);
}

void nav_radio_play_index(int idx) {
    int n = nav_radio_station_count();
    if (n <= 0) return;
    if (idx < 0) idx = n - 1;
    if (idx >= n) idx = 0;
    g_rad_gen.fetch_add(1);
    g_rad_want.store(false);
    NavRadioStation st;
    rad_station_snapshot(idx, false, &st);
    g_rad_custom_cur.store(false);
    g_rad_cur_idx.store(idx);
    g_rad_is_pod.store(st.is_pod);
    g_rad_pos_ms.store(0);
    g_rad_dur_ms.store(st.dur_s > 0 ? (uint32_t)st.dur_s * 1000U : 0);
    g_rad_kbps.store(0);
    portENTER_CRITICAL(&g_rad_mux);
    strncpy(s_rad_cname, st.name, sizeof(s_rad_cname) - 1);
    s_rad_cname[sizeof(s_rad_cname) - 1] = '\0';
    portEXIT_CRITICAL(&g_rad_mux);
    nav_radio_set_want_play(true);
}

void nav_radio_prev(void) { nav_radio_play_index(nav_radio_cur_index() < 0 ? 0 : nav_radio_cur_index() - 1); }
void nav_radio_next(void) { nav_radio_play_index(nav_radio_cur_index() < 0 ? 0 : nav_radio_cur_index() + 1); }

void nav_radio_stop_for_voice(void) {
    if (g_rad_want.load() || g_rad_playing.load() || g_rad_busy.load()) {
        g_rad_want.store(false);
        g_rad_gen.fetch_add(1);
        g_rad_playing.store(false);
        g_rad_busy.store(false);
        rad_set_status("语音优先：电台已停");
        AudioCodec* c = Board::GetInstance().GetAudioCodec();
        if (c && Application::GetInstance().GetDeviceState() == kDeviceStateIdle) c->EnableOutput(false);
    }
}

void nav_radio_play_custom(const char* url, const char* name, int dur_s, bool is_pod) {
    if (!url || !url[0]) return;
    g_rad_gen.fetch_add(1);
    g_rad_want.store(false);
    portENTER_CRITICAL(&g_rad_mux);
    strncpy(s_rad_custom.url, url, sizeof(s_rad_custom.url) - 1);
    s_rad_custom.url[sizeof(s_rad_custom.url) - 1] = '\0';
    const char* nm = (name && name[0]) ? name : "播客单集";
    strncpy(s_rad_custom.name, nm, sizeof(s_rad_custom.name) - 1);
    s_rad_custom.name[sizeof(s_rad_custom.name) - 1] = '\0';
    strncpy(s_rad_custom.tag, "播客", sizeof(s_rad_custom.tag) - 1);
    s_rad_custom.tag[sizeof(s_rad_custom.tag) - 1] = '\0';
    s_rad_custom.dur_s = dur_s > 0 ? dur_s : 0;
    s_rad_custom.is_pod = is_pod;
    portEXIT_CRITICAL(&g_rad_mux);
    g_rad_custom_cur.store(true);
    g_rad_cur_idx.store(-1);
    g_rad_is_pod.store(is_pod);
    g_rad_pos_ms.store(0);
    g_rad_dur_ms.store(dur_s > 0 ? (uint32_t)dur_s * 1000U : 0);
    g_rad_kbps.store(0);
    portENTER_CRITICAL(&g_rad_mux);
    strncpy(s_rad_cname, s_rad_custom.name, sizeof(s_rad_cname) - 1);
    s_rad_cname[sizeof(s_rad_cname) - 1] = '\0';
    portEXIT_CRITICAL(&g_rad_mux);
    nav_radio_set_want_play(true);
}

int nav_radio_set_podcasts(const NavRadioStation* items, int count) {
    if (count < 0) count = 0;
    if (count > RAD_POD_MAX) count = RAD_POD_MAX;
    portENTER_CRITICAL(&g_rad_mux);
    for (int i = 0; i < count; i++) {
        memcpy(&s_rad_pods[i], &items[i], sizeof(NavRadioStation));
        s_rad_pods[i].is_pod = true;
        strncpy(s_rad_pods[i].tag, "播客", sizeof(s_rad_pods[i].tag) - 1);
        s_rad_pods[i].tag[sizeof(s_rad_pods[i].tag) - 1] = '\0';
    }
    s_rad_pod_cnt = count;
    portEXIT_CRITICAL(&g_rad_mux);
    return count;
}

void nav_tf_rescan_now(void) {
    do_scan_media();
}

void nav_tf_close_gallery(void) {
    gal_want_open.store(false);
}
