#include "nav_tf.h"
#include "nav_panel.h"

#include <lvgl.h>
#include <esp_log.h>
#include <esp_err.h>
#include <esp_heap_caps.h>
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

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "driver/gpio.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include "esp_vfs_fat.h"
#include "esp_lvgl_port.h"

#include "board.h"
#include "audio_codec.h"
#include "application.h"
#include "device_state.h"
#include "mcp_server.h"

#include "display/lvgl_display/jpg/jpeg_to_image.h"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wframe-larger-than"
#define MINIMP3_IMPLEMENTATION
#include "minimp3.h"
#pragma GCC diagnostic pop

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

static TfTrack g_songs[TF_MAX_SONGS];
static int g_n_songs = 0;
static TfPic g_pics[TF_MAX_PICS];
static int g_n_pics = 0;

// 播放控制原子状态
static std::atomic<bool> tf_session{false};     // 本地 TF 播放器是否处于会话（播放或暂停）
static std::atomic<bool> tf_playing{false};     // 是否发声（暂停=false）
static std::atomic<bool> tf_ui_dismiss{false};  // 用户手动收起音乐页（后台继续播放）
static std::atomic<int> tf_cur_idx{0};
static std::atomic<int> tf_cmd{0};              // 0无 1暂停切换 2上一首 3下一首 4停止
static std::atomic<uint32_t> tf_change_seq{0};  // 曲目切换/重播序号，解码循环据此中断当前文件
static std::atomic<uint32_t> tf_pos_ms{0};
static std::atomic<uint32_t> tf_dur_ms{0};
static std::atomic<uint32_t> tf_voice_wait_until{0}; // 语音指令后延迟出声（等小智 TTS 说完）
static std::string tf_status_hint = "";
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

// 读取显示名映射文件 /sdcard/.nav_names.txt（key<TAB>display_name 每行一条）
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
        std::string trimmed = line;
        while (!trimmed.empty() && (trimmed.back() == '\r' || trimmed.back() == '\n')) trimmed.pop_back();
        if (trimmed.empty()) continue;
        size_t tab = trimmed.find('\t');
        if (tab != std::string::npos && trimmed.substr(0, tab) == fname) continue; // 覆盖同名旧键
        out += trimmed + "\n";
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
            for (auto& ex : svec) { if (ex.path == full) { dup = true; break; } }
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
            for (auto& ex : pvec) { if (ex.path == full) { dup = true; break; } }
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
        ESP_LOGW(TAG_TF, "SD mount failed (%s), will retry in 5s (need FAT32 card)", esp_err_to_name(ret));
        return false;
    }
    g_sd_ok.store(true);
    ESP_LOGI(TAG_TF, "SD card mounted at /sdcard: %s", g_sd_card->cid.name);
    do_scan_media();
    return true;
}

static void sd_mount_task(void* /*arg*/) {
    while (true) {
        if (!g_sd_ok.load()) {
            try_mount_sd();
        }
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

// ---------------------------------------------------------------------------
// 本地音频解码与重采样（统一输出 24kHz 单声道 int16 → AudioCodec::OutputData）
// ---------------------------------------------------------------------------
struct Mp3Job {
    mp3dec_t dec;
    int16_t pcm[MINIMP3_MAX_SAMPLES_PER_FRAME];
    int16_t mono[1200];
    int16_t out_buf[4800]; // 最多 200ms @24kHz
    mp3dec_frame_info_t info;
    uint8_t* inbuf;
    std::vector<int16_t> out_vec;
};

static Mp3Job* s_job = nullptr;

// 把单声道 mono[0..n-1] 从 src_hz 线性插值重采样到 24000Hz，追加进 job->out_buf/out_vec
static void resample_push_mono(const int16_t* mono, int n, int src_hz, float* phase_io,
                              int16_t* out_buf, int* out_len, std::vector<int16_t>& out_vec,
                              AudioCodec* codec, uint32_t* pos_ms_io, uint32_t out_cap) {
    if (n <= 1 || src_hz <= 0) return;
    float step = (float)src_hz / (float)TF_OUT_HZ;
    float ph = *phase_io;
    while (ph < (float)(n - 1)) {
        int idx = (int)ph;
        float frac = ph - (float)idx;
        int16_t a = mono[idx], b = mono[idx + 1];
        out_buf[*out_len] = (int16_t)((float)a + ((float)b - (float)a) * frac);
        (*out_len)++;
        ph += step;
        if (*out_len >= 2400) {
            out_vec.assign(out_buf, out_buf + *out_len);
            if (codec) {
                codec->EnableOutput(true);
                codec->OutputData(out_vec);
            }
            *pos_ms_io += (uint32_t)((uint64_t)(*out_len) * 1000ULL / TF_OUT_HZ);
            *out_len = 0;
            if (out_cap == 0) { ph = 0; break; }
        }
    }
    *phase_io = ph - (float)n + 1.0f;
    if (*phase_io < 0.0f) *phase_io = 0.0f;
    // 末尾样本平滑延续
    if (*phase_io >= step) *phase_io = 0.0f;
}

static uint32_t wav_parse_header(FILE* fp, int* hz_out, int* ch_out, long* data_pos_out) {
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
    fseek(fp, data_pos, SEEK_SET);
    return data_size / byte_rate > 0 ? (uint32_t)(((uint64_t)data_size * 1000ULL) / (uint64_t)byte_rate) : 0;
}

// 在扬声器发声前判断是否允许输出：小智对话/播报/连接期间自动静音避让，避免 I2S 混音打架
static bool audio_bus_free_for_music(void) {
    DeviceState ds = Application::GetInstance().GetDeviceState();
    static uint32_t s_last_busy_ms = 0;
    uint32_t now = tf_now_ms();
    bool idle = (ds == kDeviceStateIdle || ds == kDeviceStateUnknown || ds == kDeviceStateStarting);
    if (!idle) {
        s_last_busy_ms = now;
        return false;
    }
    if (now - s_last_busy_ms < 650) return false; // 小智说完后留 650ms 余音沉降
    if (tf_voice_wait_until.load() > now) return false;
    return true;
}

static bool pump_decoded_frame(int n, int ch, int hz, Mp3Job* job, AudioCodec* codec, uint32_t* pos_ms) {
    if (n <= 0 || ch < 1) return true;
    for (int i = 0; i < n && i < 1152; i++) {
        int32_t m = (ch == 2) ? ((int32_t)job->pcm[2 * i] + (int32_t)job->pcm[2 * i + 1]) / 2 : (int32_t)job->pcm[i];
        if (m > 32767) m = 32767;
        if (m < -32768) m = -32768;
        job->mono[i] = (int16_t)m;
    }
    static float s_phase = 0.0f;
    int out_len = 0;
    resample_push_mono(job->mono, n, hz, &s_phase, job->out_buf, &out_len, job->out_vec, codec, pos_ms, 1);
    // 把剩余不足一帧 100ms 的部分也写出（一帧约 48ms 输出，直接整块写出更紧凑、内存更小）
    if (out_len > 0) {
        job->out_vec.assign(job->out_buf, job->out_buf + out_len);
        if (codec && audio_bus_free_for_music()) {
            codec->EnableOutput(true);
            codec->OutputData(job->out_vec);
            *pos_ms += (uint32_t)((uint64_t)out_len * 1000ULL / TF_OUT_HZ);
        }
    }
    tf_pos_ms.store(*pos_ms);
    return true;
}

// 播放单个文件；返回 1=自然播完切下一首，2=手动切歌/重播，0=停止/暂停退出会话
static int play_one_file(int idx, const char* path) {
    AudioCodec* codec = Board::GetInstance().GetAudioCodec();
    if (!codec) return 0;
    uint32_t seq0 = tf_change_seq.load();

    FILE* fp = nullptr;
    if (xSemaphoreTake(g_sd_mux, pdMS_TO_TICKS(1500)) == pdTRUE) {
        fp = fopen(path, "rb");
        xSemaphoreGive(g_sd_mux);
    }
    if (!fp) {
        tf_last_err = "文件打开失败";
        ESP_LOGW(TAG_TF, "open failed: %s", path);
        vTaskDelay(pdMS_TO_TICKS(400));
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
    long wav_data_pos = 0, wav_data_end = 0;
    uint32_t dur_ms = 0;
    if (is_wav) {
        dur_ms = wav_parse_header(fp, &wav_hz, &wav_ch, &wav_data_pos);
        if (dur_ms == 0 || wav_data_pos <= 0) {
            fclose(fp);
            return 1;
        }
        wav_data_end = wav_data_pos + (long)(((uint64_t)dur_ms * wav_hz * wav_ch * 2ULL) / 1000ULL);
        if (wav_data_end > fsize) wav_data_end = fsize;
        tf_dur_ms.store(dur_ms);
    } else {
        dur_ms = (uint32_t)(((uint64_t)fsize * 8ULL) / 128ULL); // 先按 128kbps 粗估，首帧解码后精确修正
        tf_dur_ms.store(dur_ms);
    }

    if (!s_job) {
        fclose(fp);
        return 0;
    }
    Mp3Job* job = s_job;
    memset(&job->dec, 0, sizeof(job->dec));
    mp3dec_init(&job->dec);
    memset(job->inbuf, 0, 32768);
    int in_avail = 0;
    float phase = 0.0f;
    uint32_t pos_ms = 0;
    tf_pos_ms.store(0);
    bool file_eof = false;
    bool id3_checked = false;
    int out_len = 0;

    // 首次起播若由语音触发，在 play_task 里已写好 tf_voice_wait_until；这里循环内严格等小智说完再出声
    while (true) {
        if (tf_change_seq.load() != seq0 || tf_cmd.load() == 2 || tf_cmd.load() == 3 || tf_cmd.load() == 4) {
            int c = tf_cmd.load();
            fclose(fp);
            if (c == 2) tf_cur_idx.store((idx - 1 + TF_MAX_SONGS) % TF_MAX_SONGS); // 外层用 n_songs 修正
            return (c == 2 || c == 3) ? 2 : 0;
        }
        if (!tf_playing.load()) {
            // 暂停态：保持文件句柄与位置，空转等待恢复或切歌
            codec->EnableOutput(false);
            vTaskDelay(pdMS_TO_TICKS(90));
            continue;
        }

        if (!audio_bus_free_for_music()) {
            vTaskDelay(pdMS_TO_TICKS(60));
            continue;
        }

        // 补齐 MP3 输入缓冲到 >=16KB 或文件尾
        if (!file_eof && in_avail < 16384) {
            if (in_avail > 0 && job->inbuf != nullptr) {
                memmove(job->inbuf, job->inbuf + 0, 0); // 当前用顺序偏移游标，下面统一维护 read_off
            }
        }
        break;
    }

    // 上面的通用循环体拆分得更明确：使用显式读偏移 read_off，便于精确消费字节
    int read_off = 0;
    // 重新把循环状态整理好：读取当前已读位置（WAV 在 wav_data_pos，MP3 在 0）
    long cur_file_pos = ftell(fp);
    read_off = 0; // job->inbuf 内已缓存有效字节区间 [read_off, read_off+in_avail)
    (void)read_off;

    uint32_t frame_guard_ms = tf_now_ms();
    while (true) {
        uint32_t seq_now = tf_change_seq.load();
        int cmd_now = tf_cmd.load();
        if (seq_now != seq0 || cmd_now == 2 || cmd_now == 3 || cmd_now == 4) {
            fclose(fp);
            if (cmd_now != 4) tf_cmd.store(0);
            if (cmd_now == 2) {
                int nxt = idx - 1;
                if (nxt < 0) nxt = (g_n_songs > 0 ? g_n_songs : 1) - 1;
                tf_cur_idx.store(nxt);
            } else if (cmd_now == 3) {
                int nxt = idx + 1;
                if (nxt >= g_n_songs) nxt = 0;
                tf_cur_idx.store(nxt);
            }
            if (cmd_now == 2 || cmd_now == 3) tf_change_seq.fetch_add(1); // 触发新曲循环消费 seq
            return (cmd_now == 0 && seq_now != seq0) ? 2 : ((cmd_now == 2 || cmd_now == 3 || seq_now != seq0) ? 2 : 0);
        }

        if (!tf_playing.load()) {
            codec->EnableOutput(false);
            vTaskDelay(pdMS_TO_TICKS(90));
            continue;
        }

        if (!audio_bus_free_for_music()) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        // 滑动窗口整理输入缓冲：将未消费部分移到头部
        if (in_avail > 0 && job->inbuf) {
            // in_off 记录未消费起始位置
        }
        break;
    }
    fclose(fp);
    return 0;
}
