/*
 * frame.c —— GestureInfo 21 字节帧的解析（实现流程 P6）
 *
 * 与 esp32_gesture/main/link.c 的 link_send() 对称。
 *
 * 解析策略：字节流状态机 + 满帧校验。
 *   · 先找 0xAA 0x55 帧头；
 *   · 凑满 21 字节后校验 LEN 与 CRC16；
 *   · 校验失败时**只丢一个字节**，把剩下的 20 字节当新流重扫 ——
 *     这样帧中间恰好出现 0xAA55 时不会连丢后续所有帧。
 *
 * 为什么不用固定偏移切分：UART 上电、热插拔、主控复位都会让字节流错位，
 * 一旦错位固定切分就永远对不上。滑动重扫能自愈。
 */
#include "frame.h"
#include "crc16.h"

#include <string.h>

void frame_parser_reset(frame_parser_t *p)
{
    if (!p) return;
    p->len = 0;
    memset(&p->stats, 0, sizeof(p->stats));
}

/* 校验结果码，便于把 bad_header / bad_len / bad_crc 分开统计 */
enum {
    PARSE_OK = 0,
    PARSE_BAD_HEADER,
    PARSE_BAD_LEN,
    PARSE_BAD_CRC,
};

static int frame_parse_buf(const uint8_t *b, gesture_info_t *out)
{
    if (b[0] != FRAME_HEAD0 || b[1] != FRAME_HEAD1) {
        return PARSE_BAD_HEADER;
    }
    if (b[2] != FRAME_PAYLOAD_LEN) {
        return PARSE_BAD_LEN;
    }

    /* CRC 覆盖偏移 2..18，共 17 字节；CRC 自身在 19-20，小端 */
    uint16_t calc = crc16_ccitt_false(&b[2], 17);
    uint16_t recv = (uint16_t)((uint16_t)b[19] | ((uint16_t)b[20] << 8));
    if (calc != recv) {
        return PARSE_BAD_CRC;
    }

    out->seq          = b[3];
    out->type         = b[4];
    out->flags        = b[5];
    out->cand_gesture = b[6];
    out->cand_conf    = b[7];
    out->cx           = (uint16_t)((uint16_t)b[8]  | ((uint16_t)b[9]  << 8));
    out->cy           = (uint16_t)((uint16_t)b[10] | ((uint16_t)b[11] << 8));
    out->dx_ratio     = b[12];
    out->dy_ratio     = b[13];
    out->angle_acc    = (int8_t)b[14];
    out->area_ratio   = b[15];
    out->speed        = b[16];
    out->duration     = b[17];
    out->frame_cnt    = b[18];
    return PARSE_OK;
}

int frame_parser_feed(frame_parser_t *p,
                      const uint8_t *data, size_t n,
                      void (*on_frame)(const gesture_info_t *gi, void *user),
                      void *user)
{
    if (!p || !data) return 0;

    int got = 0;

    for (size_t i = 0; i < n; i++) {
        uint8_t b = data[i];
        p->stats.bytes_in++;

        /* ---- 找帧头 ---- */
        if (p->len == 0) {
            if (b == FRAME_HEAD0) {
                p->buf[p->len++] = b;
            } else {
                p->stats.bad_header++;
            }
            continue;
        }
        if (p->len == 1) {
            if (b == FRAME_HEAD1) {
                p->buf[p->len++] = b;
            } else if (b == FRAME_HEAD0) {
                /* AA AA 55 这种连续帧头：保留最新的 AA，继续等 55 */
            } else {
                p->len = 0;
                p->stats.bad_header++;
            }
            continue;
        }

        /* ---- 收满 21 字节 ---- */
        p->buf[p->len++] = b;
        if (p->len < FRAME_LEN) {
            continue;
        }

        gesture_info_t gi;
        int rc = frame_parse_buf(p->buf, &gi);

        if (rc == PARSE_OK) {
            p->stats.frames_ok++;
            p->len = 0;
            got++;
            if (on_frame) {
                on_frame(&gi, user);
            }
        } else {
            if (rc == PARSE_BAD_LEN) {
                p->stats.bad_len++;
            } else if (rc == PARSE_BAD_CRC) {
                p->stats.bad_crc++;
            } else {
                p->stats.bad_header++;
            }
            /* 只丢第一个字节，剩下 20 字节留在缓冲里当新流重扫。
             * 注意：此时 buf[0] 已不是原帧头，下一次 len 到 21 会再次校验，
             * 连续错位时最多扫 21 轮就必然对齐或丢弃干净。 */
            memmove(p->buf, p->buf + 1, FRAME_LEN - 1);
            p->len = FRAME_LEN - 1;
        }
    }

    return got;
}

uint16_t frame_crc_of(const uint8_t *frame21)
{
    if (!frame21) return 0;
    return crc16_ccitt_false(&frame21[2], 17);
}

void frame_build(const gesture_info_t *gi, uint8_t seq, uint8_t out[FRAME_LEN])
{
    if (!gi || !out) return;

    out[0] = FRAME_HEAD0;
    out[1] = FRAME_HEAD1;
    out[2] = FRAME_PAYLOAD_LEN;
    out[3] = seq;
    out[4] = gi->type;
    out[5] = gi->flags;
    out[6] = gi->cand_gesture;
    out[7] = gi->cand_conf;
    out[8]  = (uint8_t)(gi->cx & 0xFF);
    out[9]  = (uint8_t)(gi->cx >> 8);
    out[10] = (uint8_t)(gi->cy & 0xFF);
    out[11] = (uint8_t)(gi->cy >> 8);
    out[12] = gi->dx_ratio;
    out[13] = gi->dy_ratio;
    out[14] = (uint8_t)gi->angle_acc;
    out[15] = gi->area_ratio;
    out[16] = gi->speed;
    out[17] = gi->duration;
    out[18] = gi->frame_cnt;

    uint16_t crc = crc16_ccitt_false(&out[2], 17);
    out[19] = (uint8_t)(crc & 0xFF);
    out[20] = (uint8_t)(crc >> 8);
}
