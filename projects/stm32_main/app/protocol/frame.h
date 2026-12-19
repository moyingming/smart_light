/*
 * frame.h —— GestureInfo 21 字节帧的解析与环形缓冲（实现流程 P6）
 *
 * 协议来源：技术方案 6.1 表 20；发送端实现：esp32_gesture/main/link.c
 *
 *  偏移  字段        长度  说明
 *  0     帧头1       1     固定 0xAA
 *  1     帧头2       1     固定 0x55
 *  2     LEN         1     payload 长度，固定 14
 *  3     SEQ         1     序号 0..255 循环
 *  4     TYPE        1     0x10 GestureInfo / 0x02 心跳 / 0x03 感知状态
 *  5     flags       1     bit0 手在交互区 / bit1 跟踪有效 / bit2 过曝 / bit3 感知降级 / bit4 光照不稳定
 *  6     cand_gesture 1    视觉端候选手势 0..5（仅供参考）
 *  7     cand_conf   1    候选置信度 0..100
 *  8-9   cx          u16   质心 x，归一化 0..65535（相对交互区），小端
 *  10-11 cy          u16   质心 y，归一化
 *  12    dx_ratio    1     水平位移 / 区宽 x100
 *  13    dy_ratio    1     垂直位移 / 区高 x100
 *  14    angle_acc   i8    角度累积 / 2，带符号（-128..127 表示 -256°..254°）
 *  15    area_ratio  1     手部面积 / 区面积 x100
 *  16    speed       1     归一化速度 x100
 *  17    duration    1     当前动作持续时间 x100 ms
 *  18    frame_cnt   1     感知端帧计数低 8 位
 *  19-20 CRC16       u16   对偏移 2..18 计算，CCITT-FALSE，小端
 *
 * 设计要点（技术方案 6.1）：
 *   · 心跳与数据分离：没有手时也必须持续发帧（flags=0），否则主控无法区分
 *     "没人做手势"和"感知模块死了"。
 *   · 校验失败只丢帧、不误动作：CRC 不过直接丢弃，用上一帧兜底，累计错误计数。
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FRAME_LEN            21
#define FRAME_HEAD0          0xAAu
#define FRAME_HEAD1          0x55u
#define FRAME_PAYLOAD_LEN    14

#define TYPE_GESTURE_INFO    0x10u
#define TYPE_HEARTBEAT       0x02u
#define TYPE_SENSE_STATUS    0x03u

/* flags 位定义（与 esp32_gesture/main/gesture_config.h 保持一致） */
#define FLAG_HAND_IN_ROI     (1u << 0)
#define FLAG_TRACK_VALID     (1u << 1)
#define FLAG_SATURATED       (1u << 2)
#define FLAG_DEGRADED        (1u << 3)
#define FLAG_LIGHT_UNSTABLE  (1u << 4)

/* 解析后的一帧（不含帧头与 CRC） */
typedef struct {
    uint8_t  seq;
    uint8_t  type;
    uint8_t  flags;
    uint8_t  cand_gesture;
    uint8_t  cand_conf;
    uint16_t cx;
    uint16_t cy;
    uint8_t  dx_ratio;
    uint8_t  dy_ratio;
    int8_t   angle_acc;   /* 角度累积 / 2，带符号 */
    uint8_t  area_ratio;
    uint8_t  speed;
    uint8_t  duration;    /* x100 ms */
    uint8_t  frame_cnt;
} gesture_info_t;

/* 解析统计（用于 P6 通过判据：连续 10 分钟 CRC 失败率 < 0.1%） */
typedef struct {
    uint32_t frames_ok;      /* CRC 通过、字段合法的帧数 */
    uint32_t bad_crc;        /* CRC 校验失败 */
    uint32_t bad_header;     /* 帧头不对 */
    uint32_t bad_len;        /* LEN 字段不是 14 */
    uint32_t bytes_in;       /* 累计喂入字节数 */
} frame_stats_t;

/* 状态机内部用，由 frame_parser_reset() 重置 */
typedef struct {
    uint8_t  buf[FRAME_LEN * 2];  /* 滑动窗口，最多跨两帧 */
    uint16_t len;                 /* 当前有效字节数 */
    frame_stats_t stats;
} frame_parser_t;

void frame_parser_reset(frame_parser_t *p);

/*
 * 喂入任意长度字节流，逐帧解析。
 * 每成功解析一帧调用 on_frame(out, user)。
 * 返回本次调用解析出的完整帧数。
 *
 * 流式安全：允许一帧被切成多次喂入，也允许一次喂入多帧；
 * 遇到坏字节按字节滑动重新找帧头，不会因为一个坏字节丢掉后续所有帧。
 */
int frame_parser_feed(frame_parser_t *p,
                      const uint8_t *data, size_t n,
                      void (*on_frame)(const gesture_info_t *gi, void *user),
                      void *user);

/* 从 CRC 通过的帧里取出 CRC 字段（调试用：把收到的特征原样回显，与发送端逐帧比对） */
uint16_t frame_crc_of(const uint8_t *frame21);

/* 组帧（主控侧不需要发，但自检/环回测试要用，与 ESP32 侧 link_send 对称） */
void frame_build(const gesture_info_t *gi, uint8_t seq, uint8_t out[FRAME_LEN]);

#ifdef __cplusplus
}
#endif