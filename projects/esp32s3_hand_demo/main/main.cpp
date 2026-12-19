/*
 * esp32s3_hand_demo —— 最小手部检测验证工程
 *
 * 目的：先回答三个问题，再谈关键点：
 *   ① ESP-DL 的 hand_detect 在 N16R8 + OV2640 上能不能稳定检测到手？
 *   ② 实际单帧推理 + 前后处理多少 ms、整条循环多少 fps？
 *   ③ 框稳不稳？换光照/背景会不会乱跳？
 *
 * 注意：hand_detect 只输出「手部框 + 分数」，不输出 21 关键点。
 * 捏合距离要等下一步（框内几何或 hand_landmark 模型）。
 */
#include <cstdio>
#include <cstring>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"

#include "esp_camera.h"
#include "hand_detect.hpp"
#include "dl_image_define.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "soc/soc.h"
#include "soc/uart_reg.h"

static const char *TAG = "hand_demo";

/* ---------------- 运行时可调参数（串口命令改，立即生效） ---------------- */
static int  g_aec      = 500;   /* 曝光行数 16..900 */
static int  g_gain     = 4;     /* 模拟增益 0..30 */
static int  g_bright   = 0;     /* -2..2 */
static int  g_contrast = 0;     /* -2..2 */
static int  g_thr_x10  = 400;   /* 检测阈值 x10，默认 0.40 */
static int  g_auto_aec = 1;     /* 1=软件闭环，0=完全手动 */
static int  g_dump_ms  = 300;   /* >0 时按此间隔导图，0=关闭；默认开，工具连上就有图 */
static int  g_enable_det = 1;   /* 0=只取帧不推理，用来测相机裸帧率 */

/* 自适应对比度增强：推理前把 Y 平面按 p2~p98 拉伸到 0~255。
 * 台灯项目要适应白天/暗光/逆光，不能靠改造环境来迁就模型，
 * 所以在算法侧把输入对比度归一化，模型看到的手始终是同一量级。
 * 只改 Y，U/V 保持原值；AEC 闭环仍用原始 Y，避免互相干扰。 */
static int      g_enh     = 1;      /* 1=开，0=关（PC 可调，便于 A/B 对比） */
static uint8_t *s_enh_buf = nullptr;/* YUYV 增强副本，PSRAM，153600 字节 */

/* ---------------- 摄像头引脚：S3 标准 DVP 映射 ----------------
 * 与交接包 gesture_config.h 的 S3 分支一致；
 * 换板只改这一段，别动下面的算法代码。
 */
#define CAM_PIN_PWDN   (-1)
#define CAM_PIN_RESET  (-1)
#define CAM_PIN_XCLK    15
#define CAM_PIN_SIOD     4
#define CAM_PIN_SIOC     5
#define CAM_PIN_D7      16
#define CAM_PIN_D6      17
#define CAM_PIN_D5      18
#define CAM_PIN_D4      12
#define CAM_PIN_D3      10
#define CAM_PIN_D2       8
#define CAM_PIN_D1       9
#define CAM_PIN_D0      11
#define CAM_PIN_VSYNC    6
#define CAM_PIN_HREF     7
#define CAM_PIN_PCLK    13

/* 用 OV2640 原生 YUV422（YUYV）而不是 RGB565。
 * 原因：实测 RGB565 首帧均值为 R=49 G=122 B=122，明显偏青绿，
 * 说明字节序/格式不对，模型看到的手部颜色完全失真 -> det 恒 0。
 * YUYV 是传感器原生输出，esp-dl 内部做 YUYV->RGB888 转换，没有字节序歧义。 */
#define DEMO_PIX_TYPE    dl::image::DL_IMAGE_PIX_TYPE_YUYV

/* ---------------- 调试用：把当前帧缩成 80x60 灰度，base64 打到串口 ----------------
 * 目的：不靠猜，直接把摄像头看到的画面还原成 PNG 亲眼看。
 * 80x60 灰度 = 4800 字节，base64 后约 6.4KB，115200 下约 0.6 秒。
 */
static const char B64TAB[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

/* ---------------- 串口调参命令 ----------------
 * PC 端往 UART0 发一行，例如：
 *   aec=500     曝光行数 16..900（会自动关闭软件闭环）
 *   gain=4      模拟增益 0..30
 *   bright=0    亮度 -2..2
 *   contrast=0  对比度 -2..2
 *   thr=40      检测分数阈值 0..100（对应 0.40）
 *   auto=1      软件曝光闭环开/关
 *   dump=5000   导图间隔 ms，0=关闭
 *   status      回一行当前参数
 * 直接读 UART0 寄存器，不装驱动，避免和日志/导图冲突。
 */
static void apply_sensor_params(void)
{
    sensor_t *s = esp_camera_sensor_get();
    if (!s) return;
    s->set_aec_value(s, g_aec);
    s->set_agc_gain(s, g_gain);
    s->set_brightness(s, g_bright);
    s->set_contrast(s, g_contrast);
}

static void handle_cmd(const char *line)
{
    int v = 0;
    if (sscanf(line, "aec=%d", &v) == 1) {
        if (v < 16) v = 16;
        if (v > 900) v = 900;
        g_aec = v; g_auto_aec = 0; apply_sensor_params();
        ESP_LOGI(TAG, "CMD aec=%d auto=0", g_aec);
    } else if (sscanf(line, "gain=%d", &v) == 1) {
        if (v < 0) v = 0;
        if (v > 30) v = 30;
        g_gain = v; apply_sensor_params();
        ESP_LOGI(TAG, "CMD gain=%d", g_gain);
    } else if (sscanf(line, "bright=%d", &v) == 1) {
        if (v < -2) v = -2;
        if (v > 2) v = 2;
        g_bright = v; apply_sensor_params();
        ESP_LOGI(TAG, "CMD bright=%d", g_bright);
    } else if (sscanf(line, "contrast=%d", &v) == 1) {
        if (v < -2) v = -2;
        if (v > 2) v = 2;
        g_contrast = v; apply_sensor_params();
        ESP_LOGI(TAG, "CMD contrast=%d", g_contrast);
    } else if (sscanf(line, "thr=%d", &v) == 1) {
        if (v < 0) v = 0;
        if (v > 100) v = 100;
        g_thr_x10 = v;
        ESP_LOGI(TAG, "CMD thr=%d", g_thr_x10);
    } else if (sscanf(line, "auto=%d", &v) == 1) {
        g_auto_aec = v ? 1 : 0;
        ESP_LOGI(TAG, "CMD auto=%d", g_auto_aec);
    } else if (sscanf(line, "dump=%d", &v) == 1) {
        if (v < 0) v = 0;
        g_dump_ms = v;
        ESP_LOGI(TAG, "CMD dump=%d", g_dump_ms);
    } else if (sscanf(line, "det=%d", &v) == 1) {
        g_enable_det = v ? 1 : 0;
        ESP_LOGI(TAG, "CMD det=%d", g_enable_det);
    } else if (sscanf(line, "enh=%d", &v) == 1) {
        g_enh = v ? 1 : 0;
        ESP_LOGI(TAG, "CMD enh=%d", g_enh);
    } else if (strncmp(line, "status", 6) == 0) {
        ESP_LOGI(TAG, "PARAM aec=%d gain=%d bright=%d contrast=%d thr=%d auto=%d dump=%d det=%d enh=%d",
                 g_aec, g_gain, g_bright, g_contrast, g_thr_x10, g_auto_aec, g_dump_ms, g_enable_det, g_enh);
    }
}

static void poll_uart_cmd(void)
{
    static char line[96];
    static int len = 0;
    uint32_t cnt = REG_READ(UART_STATUS_REG(0)) & UART_RXFIFO_CNT_V;
    if (cnt > 64) cnt = 64;
    for (uint32_t i = 0; i < cnt; i++) {
        uint8_t ch = (uint8_t)(REG_READ(UART_FIFO_REG(0)) & 0xFF);
        if (ch == '\r') continue;
        if (ch == '\n') {
            line[len] = 0;
            if (len > 0) handle_cmd(line);
            len = 0;
        } else if (len < (int)sizeof(line) - 1) {
            line[len++] = (char)ch;
        }
    }
}

/* ---------------- 自适应对比度增强（Y 平面直方图拉伸） ----------------
 * 目的：台灯要在白天/暗光/逆光下都工作，不能要求用户去改造灯光。
 * 做法：统计当前帧 Y 的直方图，取 p2/p98 当作黑场/白场，
 *       线性拉伸到 0~255，只改 Y，U/V 原样保留（色度不变）。
 * 效果：不管手是亮是暗，送进模型的都是「对比度拉满」的图，
 *       模型不必再适应曝光差异；AEC 闭环仍用原始 Y，两者互不干扰。
 * 代价：76800 像素直方图 + 逐像素查表，实测 < 5ms，可忽略。
 */
static void enhance_y_plane(const camera_fb_t *fb)
{
    if (!s_enh_buf) return;
    const int W = fb->width, H = fb->height;
    const size_t pixels = (size_t)W * H;
    const uint8_t *src = (const uint8_t *)fb->buf;
    uint8_t *dst = s_enh_buf;

    /* ① 直方图：只统计 Y（YUYV 每 2 像素 4 字节，Y 在 byte0/byte2） */
    uint32_t hist[256] = {0};
    for (size_t i = 0; i + 3 < (size_t)fb->len && i / 2 < pixels; i += 4) {
        hist[src[i]]++;
        hist[src[i + 2]]++;
    }
    size_t total = 0;
    for (int i = 0; i < 256; i++) total += hist[i];
    if (total == 0) {
        memcpy(dst, src, fb->len);
        return;
    }

    uint8_t lut[256];

    if (g_enh >= 2) {
        /* 模式 2：直方图均衡 + gamma 0.7 阴影提亮。
         * 为什么需要它：台灯场景常是「亮背景 + 暗手」的逆光剪影，
         * 线性拉伸只会把背景拉满、手压成黑块，反而强化剪影。
         * 均衡按像素数量重新分配灰度，暗部（手）占据的灰度级会被拉开；
         * 再叠一层 gamma 0.7，把手背纹理从黑里提出来。 */
        uint32_t cdf[256];
        uint32_t acc = 0;
        uint32_t cdf_min = 0;
        for (int i = 0; i < 256; i++) {
            acc += hist[i];
            cdf[i] = acc;
        }
        for (int i = 0; i < 256; i++) {
            if (cdf[i]) { cdf_min = cdf[i]; break; }
        }
        const uint32_t denom = (total > cdf_min) ? (total - cdf_min) : 1;
        for (int i = 0; i < 256; i++) {
            int v = (int)((cdf[i] - cdf_min) * 255u / denom);
            if (v < 0) v = 0;
            if (v > 255) v = 255;
            /* gamma 0.7：pow(v/255, 0.7) * 255，提亮暗部 */
            float g = powf((float)v / 255.0f, 0.7f) * 255.0f;
            int gv = (int)(g + 0.5f);
            if (gv < 0) gv = 0;
            if (gv > 255) gv = 255;
            lut[i] = (uint8_t)gv;
        }
    } else {
        /* 模式 1：p2 / p98 线性拉伸（适合整体偏暗/偏亮的图） */
        size_t lo_target = total * 2 / 100;
        size_t hi_target = total * 98 / 100;
        int lo = 0, hi = 255;
        size_t acc = 0;
        for (int i = 0; i < 256; i++) {
            acc += hist[i];
            if (acc >= lo_target) { lo = i; break; }
        }
        acc = 0;
        for (int i = 0; i < 256; i++) {
            acc += hist[i];
            if (acc >= hi_target) { hi = i; break; }
        }
        /* 对比度本来就足够（或画面近乎全平）时，不做拉伸，避免放大噪点 */
        if (hi - lo < 24) { lo = 0; hi = 255; }

        const int span = (hi > lo) ? (hi - lo) : 1;
        for (int i = 0; i < 256; i++) {
            int v = (i - lo) * 255 / span;
            if (v < 0) v = 0;
            if (v > 255) v = 255;
            lut[i] = (uint8_t)v;
        }
    }

    /* ③ 按 LUT 复制：Y 查表，U/V 原样 */
    for (size_t i = 0; i + 3 < (size_t)fb->len && i / 2 < pixels; i += 4) {
        dst[i]     = lut[src[i]];
        dst[i + 1] = src[i + 1];
        dst[i + 2] = lut[src[i + 2]];
        dst[i + 3] = src[i + 3];
    }
    if ((size_t)fb->len % 4) {
        size_t rest = (size_t)fb->len & ~(size_t)3;
        memcpy(dst + rest, src + rest, (size_t)fb->len - rest);
    }
}

static void dump_frame_b64(const camera_fb_t *fb)
{
    /* 80x60 而不是 160x120：115200 下 160x120 的 base64 约 25KB，
     * 传一帧要 2 秒多，会把主循环卡到 0.4 fps。
     * 80x60 只有 6.4KB，配合 921600 波特率约 70ms，几乎不影响检测。 */
    const int OW = 80, OH = 60;
    static uint8_t gray[OW * OH];
    const uint8_t *p = (const uint8_t *)fb->buf;

    for (int y = 0; y < OH; y++) {
        int sy = y * fb->height / OH;
        for (int x = 0; x < OW; x++) {
            int sx = x * fb->width / OW;
            size_t idx = ((size_t)sy * fb->width + sx) * 2;  /* YUYV: 每像素 2 字节，Y 在偶数字节 */
            gray[y * OW + x] = (idx < fb->len) ? p[idx] : 0;
        }
    }

    printf("IMG_BEGIN %d %d\n", OW, OH);
    char line[80];
    int li = 0;
    for (size_t i = 0; i < sizeof(gray); i += 3) {
        uint8_t b0 = gray[i];
        uint8_t b1 = (i + 1 < sizeof(gray)) ? gray[i + 1] : 0;
        uint8_t b2 = (i + 2 < sizeof(gray)) ? gray[i + 2] : 0;
        line[li++] = B64TAB[b0 >> 2];
        line[li++] = B64TAB[((b0 & 0x03) << 4) | (b1 >> 4)];
        line[li++] = B64TAB[((b1 & 0x0F) << 2) | (b2 >> 6)];
        line[li++] = B64TAB[b2 & 0x3F];
        if (li >= 72) {
            line[li] = 0;
            printf("IMG:%s\n", line);
            li = 0;
        }
    }
    if (li > 0) {
        line[li] = 0;
        printf("IMG:%s\n", line);
    }
    printf("IMG_END\n");
    fflush(stdout);
}

/* ---------------- 框内几何：估 pinch ----------------
 * 输入 hand_detect 的框，框内做：
 *   ① 肤色掩码（YUV 的 Cr/Cb）
 *   ② 距离变换找手掌中心，R = 最大内切半径
 *   ③ 从框边界洪泛背景，没被淹到的是「孔」
 *   ④ 孔面积归一化：s = sqrt(hole)*100/R，pinch = clamp((s-10)*100/60,0,100)
 * 返回 pinch；outR/outHole/outDist 用于日志。
 */
#define GP_MAX_PIX (320 * 240)
static uint8_t  *s_gp_mask = nullptr;
static int16_t  *s_gp_dt   = nullptr;
static uint16_t *s_gp_q    = nullptr;

static int estimate_pinch(const camera_fb_t *fb, const int *box,
                          int *outR, int *outHole, int *outDist)
{
    *outR = 0; *outHole = 0; *outDist = 0;
    if (!s_gp_mask || !s_gp_dt || !s_gp_q) return 0;

    int x0 = box[0], y0 = box[1], x1 = box[2], y1 = box[3];
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > (int)fb->width  - 1) x1 = (int)fb->width  - 1;
    if (y1 > (int)fb->height - 1) y1 = (int)fb->height - 1;
    int w = x1 - x0 + 1, h = y1 - y0 + 1;
    if (w < 8 || h < 8 || w * h > GP_MAX_PIX) return 0;

    const uint8_t *p = (const uint8_t *)fb->buf;

    /* ① 肤色掩码 */
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            int sx = x0 + x, sy = y0 + y;
            size_t off = ((size_t)sy * fb->width + sx) * 2;
            uint8_t Y = p[off];
            uint8_t Cb, Cr;
            if ((sx & 1) == 0) { Cb = p[off + 1]; Cr = p[off + 3]; }
            else              { Cb = p[off - 1]; Cr = p[off + 1]; }
            bool skin = (Y >= 32) && (Cr >= 132) && (Cr <= 185) &&
                        (Cb >= 88) && (Cb <= 135) && ((int)Cr - (int)Cb >= 10);
            s_gp_mask[y * w + x] = skin ? 1 : 0;
        }
    }

    /* ② 距离变换（3-4 chamfer），找手掌中心与 R */
    const int16_t INF = 30000;
    for (int i = 0; i < w * h; i++) s_gp_dt[i] = s_gp_mask[i] ? INF : 0;
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            int i = y * w + x;
            if (!s_gp_mask[i]) continue;
            int16_t v = s_gp_dt[i];
            if (x > 0)          { int16_t t = s_gp_dt[i-1] + 3; if (t < v) v = t; }
            if (y > 0)          { int16_t t = s_gp_dt[i-w] + 3; if (t < v) v = t; }
            if (x > 0 && y > 0) { int16_t t = s_gp_dt[i-w-1] + 4; if (t < v) v = t; }
            if (x < w-1 && y > 0){ int16_t t = s_gp_dt[i-w+1] + 4; if (t < v) v = t; }
            s_gp_dt[i] = v;
        }
    }
    for (int y = h - 1; y >= 0; y--) {
        for (int x = w - 1; x >= 0; x--) {
            int i = y * w + x;
            if (!s_gp_mask[i]) continue;
            int16_t v = s_gp_dt[i];
            if (x < w-1)           { int16_t t = s_gp_dt[i+1] + 3; if (t < v) v = t; }
            if (y < h-1)           { int16_t t = s_gp_dt[i+w] + 3; if (t < v) v = t; }
            if (x < w-1 && y < h-1) { int16_t t = s_gp_dt[i+w+1] + 4; if (t < v) v = t; }
            if (x > 0   && y < h-1) { int16_t t = s_gp_dt[i+w-1] + 4; if (t < v) v = t; }
            s_gp_dt[i] = v;
        }
    }
    int maxdt = 0, mcx = 0, mcy = 0;
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            int i = y * w + x;
            if (s_gp_mask[i] && s_gp_dt[i] > maxdt) { maxdt = s_gp_dt[i]; mcx = x; mcy = y; }
        }
    }
    if (maxdt < 12) return 0;              /* 12/3 = 4 px 半径，太小 */
    int R = maxdt / 3;                     /* 转成像素半径 */
    if (R < 4) R = 4;
    *outR = R;

    /* ③ 从框边界洪泛背景，没淹到的是孔 */
    for (int i = 0; i < w * h; i++) s_gp_dt[i] = 0;   /* 复用为 visited */
    int qh = 0, qt = 0;
    for (int x = 0; x < w; x++) {
        int i = 0 * w + x; if (!s_gp_mask[i] && !s_gp_dt[i]) { s_gp_dt[i] = 1; s_gp_q[qt++] = (uint16_t)i; }
        i = (h-1) * w + x; if (!s_gp_mask[i] && !s_gp_dt[i]) { s_gp_dt[i] = 1; s_gp_q[qt++] = (uint16_t)i; }
    }
    for (int y = 0; y < h; y++) {
        int i = y * w + 0; if (!s_gp_mask[i] && !s_gp_dt[i]) { s_gp_dt[i] = 1; s_gp_q[qt++] = (uint16_t)i; }
        i = y * w + (w-1); if (!s_gp_mask[i] && !s_gp_dt[i]) { s_gp_dt[i] = 1; s_gp_q[qt++] = (uint16_t)i; }
    }
    while (qh < qt) {
        int i = s_gp_q[qh++];
        int x = i % w, y = i / w;
        if (x > 0   && !s_gp_mask[i-1] && !s_gp_dt[i-1]) { s_gp_dt[i-1] = 1; s_gp_q[qt++] = (uint16_t)(i-1); }
        if (x < w-1 && !s_gp_mask[i+1] && !s_gp_dt[i+1]) { s_gp_dt[i+1] = 1; s_gp_q[qt++] = (uint16_t)(i+1); }
        if (y > 0   && !s_gp_mask[i-w] && !s_gp_dt[i-w]) { s_gp_dt[i-w] = 1; s_gp_q[qt++] = (uint16_t)(i-w); }
        if (y < h-1 && !s_gp_mask[i+w] && !s_gp_dt[i+w]) { s_gp_dt[i+w] = 1; s_gp_q[qt++] = (uint16_t)(i+w); }
    }

    /* ④ 最大的未访问背景连通域 = 孔 */
    int bestArea = 0, bestCx = 0, bestCy = 0;
    for (int y = 0; y < h; y++) {
        for (int x = 0; x < w; x++) {
            int i = y * w + x;
            if (s_gp_mask[i] || s_gp_dt[i]) continue;
            /* BFS 这个孔 */
            int qh2 = 0, qt2 = 0;
            s_gp_dt[i] = 1; s_gp_q[qt2++] = (uint16_t)i;
            int area = 0, sx = 0, sy = 0;
            while (qh2 < qt2) {
                int j = s_gp_q[qh2++];
                int jx = j % w, jy = j / w;
                area++; sx += jx; sy += jy;
                if (jx > 0   && !s_gp_mask[j-1] && !s_gp_dt[j-1]) { s_gp_dt[j-1] = 1; s_gp_q[qt2++] = (uint16_t)(j-1); }
                if (jx < w-1 && !s_gp_mask[j+1] && !s_gp_dt[j+1]) { s_gp_dt[j+1] = 1; s_gp_q[qt2++] = (uint16_t)(j+1); }
                if (jy > 0   && !s_gp_mask[j-w] && !s_gp_dt[j-w]) { s_gp_dt[j-w] = 1; s_gp_q[qt2++] = (uint16_t)(j-w); }
                if (jy < h-1 && !s_gp_mask[j+w] && !s_gp_dt[j+w]) { s_gp_dt[j+w] = 1; s_gp_q[qt2++] = (uint16_t)(j+w); }
            }
            if (area > bestArea) { bestArea = area; bestCx = sx / area; bestCy = sy / area; }
        }
    }
    if (bestArea <= 0) return 0;

    int dx = bestCx - mcx, dy = bestCy - mcy;
    int dist = (int)sqrtf((float)(dx*dx + dy*dy));
    *outHole = bestArea;
    *outDist = dist;

    /* 孔太大或太远，多半是分割破洞/指缝，不是捏合 */
    if (bestArea > (R * R * 6) / 10) return 0;
    if (dist > 2 * R) return 0;

    float s = sqrtf((float)bestArea) * 100.0f / (float)R;
    int pinch = (int)((s - 10.0f) * 100.0f / 60.0f);
    if (pinch < 0) pinch = 0;
    if (pinch > 100) pinch = 100;
    return pinch;
}

static esp_err_t camera_init(void)
{
    camera_config_t cfg = {};
    cfg.pin_pwdn     = CAM_PIN_PWDN;
    cfg.pin_reset    = CAM_PIN_RESET;
    cfg.pin_xclk     = CAM_PIN_XCLK;
    cfg.pin_sccb_sda = CAM_PIN_SIOD;
    cfg.pin_sccb_scl = CAM_PIN_SIOC;
    cfg.pin_d7 = CAM_PIN_D7;
    cfg.pin_d6 = CAM_PIN_D6;
    cfg.pin_d5 = CAM_PIN_D5;
    cfg.pin_d4 = CAM_PIN_D4;
    cfg.pin_d3 = CAM_PIN_D3;
    cfg.pin_d2 = CAM_PIN_D2;
    cfg.pin_d1 = CAM_PIN_D1;
    cfg.pin_d0 = CAM_PIN_D0;
    cfg.pin_vsync = CAM_PIN_VSYNC;
    cfg.pin_href  = CAM_PIN_HREF;
    cfg.pin_pclk  = CAM_PIN_PCLK;

    cfg.xclk_freq_hz = 20000000;
    cfg.ledc_timer   = LEDC_TIMER_0;
    cfg.ledc_channel = LEDC_CHANNEL_0;

    cfg.pixel_format = PIXFORMAT_YUV422;   /* YUYV，与 DEMO_PIX_TYPE 对应 */
    cfg.frame_size   = FRAMESIZE_QVGA;   /* 320x240：QQVGA 实测不降推理耗时，反而掉精度 */
    cfg.jpeg_quality = 12;
    cfg.fb_count     = 2;
    cfg.fb_location  = CAMERA_FB_IN_PSRAM;
    cfg.grab_mode    = CAMERA_GRAB_LATEST;

    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_camera_init failed: 0x%x", err);
        ESP_LOGE(TAG, "查：① 排线方向 ② PSRAM 模式(OCT) ③ 5V 供电 ④ 引脚表");
        return err;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (!s) {
        ESP_LOGE(TAG, "no sensor handle");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "sensor PID=0x%04X (%s)", s->id.PID,
             s->id.PID == OV2640_PID ? "OV2640" : "other");

    /* 手动曝光 + 软件闭环：
     * 实测自动曝光首帧 Y=47 偏暗；固定 aec=600/gain=16 又过曝到 Y=216。
     * 所以这里给一个中间初值，主循环按整幅 Y 均值把 aec 收敛到 Y≈120。 */
    s->set_exposure_ctrl(s, 0);
    s->set_gain_ctrl(s, 0);
    s->set_aec2(s, 0);
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    apply_sensor_params();
    ESP_LOGI(TAG, "exposure manual: aec=%d gain=%d bright=%d contrast=%d auto=%d",
             g_aec, g_gain, g_bright, g_contrast, g_auto_aec);
    return ESP_OK;
}

static void selfcheck(void)
{
    esp_chip_info_t info;
    esp_chip_info(&info);
    ESP_LOGI(TAG, "chip=esp32s3 cores=%d", info.cores);
    ESP_LOGI(TAG, "PSRAM total=%u KB free=%u KB",
             (unsigned)(heap_caps_get_total_size(MALLOC_CAP_SPIRAM) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
}

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "=== esp32s3_hand_demo boot ===");
    selfcheck();

    if (camera_init() != ESP_OK) {
        return;
    }

    /* 框内几何缓冲区：QVGA 320x240 上限 */
    s_gp_mask = (uint8_t *)heap_caps_malloc(GP_MAX_PIX, MALLOC_CAP_SPIRAM);
    s_gp_dt   = (int16_t *)heap_caps_malloc(GP_MAX_PIX * sizeof(int16_t), MALLOC_CAP_SPIRAM);
    s_gp_q    = (uint16_t *)heap_caps_malloc(GP_MAX_PIX * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    if (!s_gp_mask || !s_gp_dt || !s_gp_q) {
        ESP_LOGE(TAG, "geometry buffers alloc failed");
        return;
    }
    ESP_LOGI(TAG, "geometry buffers ready (%d px)", GP_MAX_PIX);

    /* 自适应增强用的 YUYV 副本：QVGA 320x240 每像素 2 字节 = 153600。
     * 放 PSRAM，不占内部 SRAM；拿不到就自动降级为「不增强」。 */
    s_enh_buf = (uint8_t *)heap_caps_malloc((size_t)320 * 240 * 2, MALLOC_CAP_SPIRAM);
    if (!s_enh_buf) {
        ESP_LOGW(TAG, "enhance buffer alloc failed, adaptive contrast disabled");
        g_enh = 0;
    } else {
        ESP_LOGI(TAG, "enhance buffer ready, adaptive contrast %s", g_enh ? "on" : "off");
    }

    /* 启动时加载模型：lazy_load=false。
     * 这样模型加载失败会直接在这里报，不会等到第一帧才崩。 */
    ESP_LOGI(TAG, "loading hand_detect model...");
    int64_t t_load = esp_timer_get_time();
    HandDetect *det = new HandDetect(HandDetect::ESPDET_PICO_224_224_HAND, false);
    /* 阈值降到 0.05，让模型把所有候选都吐出来；
     * 真正的过滤在 g_thr_x10（PC 可调），几何也只在分数够时才做。 */
    det->set_score_thr(0.05f, 0);
    ESP_LOGI(TAG, "model loaded in %lld ms (model_thr=0.05, app_thr=%d)",
             (long long)((esp_timer_get_time() - t_load) / 1000), g_thr_x10);

    int frame_cnt = 0;
    int det_cnt = 0;
    int64_t t_sum_us = 0;
    int64_t t_last_log = esp_timer_get_time();
    bool first_frame = true;
    uint32_t y_sum_sec = 0;
    uint32_t y_cnt_sec = 0;
    float best_score = 0.0f;
    float fps_now = 0.0f;   /* 每秒更新，供 ST 行使用 */

    while (true) {
        int64_t t_get0 = esp_timer_get_time();
        camera_fb_t *fb = esp_camera_fb_get();
        int64_t get_us = esp_timer_get_time() - t_get0;
        if (!fb) {
            ESP_LOGW(TAG, "fb_get failed");
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        poll_uart_cmd();

        /* 推理前自适应对比度增强：只改 Y、不动 U/V，也不动原始 fb。
         * 原始 fb 留给 AEC 闭环（它要测真实亮度），增强副本给模型和预览。
         * 预览走增强后的副本，屏幕上看到的就是模型实际吃到的画面。 */
        camera_fb_t view = *fb;
        if (g_enh && s_enh_buf) {
            enhance_y_plane(fb);
            view.buf = s_enh_buf;
        }

        static int64_t s_last_dump = 0;
        if (g_dump_ms > 0 &&
            esp_timer_get_time() - s_last_dump > (int64_t)g_dump_ms * 1000) {
            s_last_dump = esp_timer_get_time();
            dump_frame_b64(&view);
        }

        if (first_frame) {
            first_frame = false;
            /* YUV422(YUYV)：每 2 像素 4 字节 Y0 U Y1 V，Y 在 byte0/byte2。
             * 这里只统计 Y 均值，确认画面不是全黑/全白。 */
            const uint8_t *p = (const uint8_t *)fb->buf;
            size_t n = (size_t)fb->width * fb->height;
            uint64_t sy = 0, su = 0, sv = 0;
            size_t cnt = 0;
            for (size_t i = 0; i + 3 < (size_t)fb->len && cnt * 2 < n; i += 4) {
                sy += p[i];
                su += p[i + 1];
                sv += p[i + 3];
                cnt += 2;
            }
            if (cnt == 0) cnt = 1;
            ESP_LOGI(TAG, "fb len=%u %ux%u fmt=%d Y=%u U=%u V=%u",
                     (unsigned)fb->len, (unsigned)fb->width, (unsigned)fb->height,
                     (int)fb->format, (unsigned)(sy * 2 / cnt), (unsigned)(su * 4 / cnt), (unsigned)(sv * 4 / cnt));

            /* 诊断：把中心点 YUYV 手算成 RGB，确认颜色通道没反。
             * 肤色应该是 R > G > B；如果是 B > G > R，说明 U/V 顺序反了。 */
            int cx = fb->width / 2, cy = fb->height / 2;
            size_t off = ((size_t)cy * fb->width + cx) * 2;
            if (off + 3 < fb->len) {
                int Yv = p[off];
                int Uv = p[off + 1];
                int Vv = p[off + 3];
                int R = Yv + (int)(1.402f * (Vv - 128));
                int G = Yv - (int)(0.344f * (Uv - 128)) - (int)(0.714f * (Vv - 128));
                int B = Yv + (int)(1.772f * (Uv - 128));
                if (R < 0) R = 0;
                if (R > 255) R = 255;
                if (G < 0) G = 0;
                if (G > 255) G = 255;
                if (B < 0) B = 0;
                if (B > 255) B = 255;
                ESP_LOGI(TAG, "center RGB: R=%d G=%d B=%d (Y=%d U=%d V=%d)", R, G, B, Yv, Uv, Vv);
            }
        }

        /* 模型吃增强后的副本（view），AEC 与几何仍用原始 fb。 */
        dl::image::img_t img = {};
        img.data     = view.buf;
        img.width    = view.width;
        img.height   = view.height;
        img.pix_type = DEMO_PIX_TYPE;

        /* 采样中央 50% 区域的 Y 均值（YUYV 的 Y 在偶数字节）。
         * 为什么不用整幅：键盘背光/窗口高光会把均值拉高，
         * 闭环为了压高光会把曝光压得很低，手反而变黑。
         * 只测中央区域，更接近手所在位置的亮度。 */
        uint32_t y_sum = 0;
        uint32_t y_n = 0;
        {
            const uint8_t *p = (const uint8_t *)fb->buf;
            int x0 = fb->width / 4;
            int x1 = fb->width * 3 / 4;
            int y0 = fb->height / 4;
            int y1 = fb->height * 3 / 4;
            for (int y = y0; y < y1; y++) {
                const uint8_t *row = p + (size_t)y * fb->width * 2;
                for (int x = x0; x < x1; x += 2) {
                    y_sum += row[x * 2];
                    y_n++;
                }
            }
        }
        uint32_t y_mean = y_n ? (y_sum / y_n) : 0;

        /* 软件曝光闭环：只有 auto=1 时工作；auto=0 时完全听 PC 的 aec。
         *
         * 2026-11-02 修正：之前每帧都可能调、步长 diff/2，实测 y 在 135~178
         * 之间来回抖，模型看到同一只手一会儿亮一会儿暗，det 时有时无。
         * 改成：目标 Y=140、死区 12、每 400ms 最多调一次、步长 diff/6 限幅 12。
         * 这样光照稳定时不调，真变了也慢慢收敛，不会制造亮度噪声。 */
        static int64_t s_last_aec_ms = 0;
        if (g_auto_aec && y_mean > 0) {
            int64_t now_ms = esp_timer_get_time() / 1000;
            if (now_ms - s_last_aec_ms >= 400) {
                int diff = (int)y_mean - 140;
                if (diff > 12 || diff < -12) {
                    int step = -diff / 6;
                    if (step == 0) step = (diff > 0) ? -1 : 1;
                    if (step > 12) step = 12;
                    if (step < -12) step = -12;
                    g_aec += step;
                    if (g_aec < 16) g_aec = 16;
                    if (g_aec > 900) g_aec = 900;
                    sensor_t *s = esp_camera_sensor_get();
                    if (s) s->set_aec_value(s, g_aec);
                    s_last_aec_ms = now_ms;
                }
            }
        }

        /* det=0 时跳过推理，只取帧：用来测「相机裸帧率」，
         * 区分「相机慢」还是「模型慢」。 */
        static std::list<dl::detect::result_t> s_empty;
        int64_t t0 = esp_timer_get_time();
        std::list<dl::detect::result_t> &res = g_enable_det ? det->run(img) : s_empty;
        int64_t dt_us = esp_timer_get_time() - t0;

        frame_cnt++;
        t_sum_us += dt_us;
        det_cnt += (int)res.size();
        y_sum_sec += y_mean;
        y_cnt_sec++;
        for (auto &r : res) {
            if (r.score > best_score) best_score = r.score;
        }

        float thr = (float)g_thr_x10 / 100.0f;
        int R = 0, hole = 0, dist = 0, pinch = 0;
        int bx0 = 0, by0 = 0, bx1 = 0, by1 = 0;
        float score = 0.0f;
        if (!res.empty()) {
            auto &r = res.front();
            bx0 = r.box[0]; by0 = r.box[1]; bx1 = r.box[2]; by1 = r.box[3];
            score = r.score;
            if (r.score >= thr) {
                pinch = estimate_pinch(fb, r.box.data(), &R, &hole, &dist);
            }
        }

        /* 每帧一行机器可读状态，PC 端直接解析，不依赖日志格式。 */
        /* 中心点 RGB：把 YUYV 按标准公式转 RGB，用来判断颜色通道有没有反。
         * 肤色应为 R>G>B；若 B>G>R 说明 U/V 顺序反了（YUYV vs YVYU）。 */
        int cr = 0, cg = 0, cb = 0;
        {
            const uint8_t *p = (const uint8_t *)fb->buf;
            int cx = fb->width / 2, cy = fb->height / 2;
            size_t off = ((size_t)cy * fb->width + cx) * 2;
            if (off + 3 < fb->len) {
                int Yv = p[off], Uv = p[off + 1], Vv = p[off + 3];
                cr = Yv + (int)(1.402f * (Vv - 128));
                cg = Yv - (int)(0.344f * (Uv - 128)) - (int)(0.714f * (Vv - 128));
                cb = Yv + (int)(1.772f * (Uv - 128));
                if (cr < 0) cr = 0;
                if (cr > 255) cr = 255;
                if (cg < 0) cg = 0;
                if (cg > 255) cg = 255;
                if (cb < 0) cb = 0;
                if (cb > 255) cb = 255;
            }
        }

        printf("ST y=%u fps=%.1f det=%d score=%.2f box=%d,%d,%d,%d "
               "R=%d hole=%d dist=%d pinch=%d aec=%d gain=%d thr=%d auto=%d "
               "get=%lld inf=%lld rgb=%d,%d,%d enh=%d\n",
               (unsigned)y_mean, fps_now, (int)res.size(), score,
               bx0, by0, bx1, by1, R, hole, dist, pinch,
               g_aec, g_gain, g_thr_x10, g_auto_aec,
               (long long)(get_us / 1000), (long long)(dt_us / 1000), cr, cg, cb, g_enh);
        fflush(stdout);

        esp_camera_fb_return(fb);
        vTaskDelay(pdMS_TO_TICKS(1));

        int64_t now = esp_timer_get_time();
        if (now - t_last_log >= 1000000) {
            float fps = frame_cnt * 1000000.0f / (float)(now - t_last_log);
            fps_now = fps;
            float avg_ms = (float)t_sum_us / 1000.0f / (float)frame_cnt;
            uint32_t y_avg = y_cnt_sec ? (y_sum_sec / y_cnt_sec) : 0;
            ESP_LOGI(TAG, "SUMMARY fps=%.1f infer_avg=%.1f ms frames=%d det_frames=%d Y=%u best=%.2f",
                     fps, avg_ms, frame_cnt, det_cnt, (unsigned)y_avg, best_score);
            frame_cnt = 0;
            det_cnt = 0;
            t_sum_us = 0;
            y_sum_sec = 0;
            y_cnt_sec = 0;
            best_score = 0.0f;
            t_last_log = now;
        }
    }
}
