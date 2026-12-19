/*
 * crc16.h —— CRC16 CCITT-FALSE（与 ESP32 侧 link_crc16 逐位一致）
 *
 * 参数：poly 0x1021, init 0xFFFF, 不反转输入/输出, 不异或输出
 * 自检向量：对 "123456789" 应得 0x29B1
 *
 * 两侧必须用同一实现，否则每一帧都被判 CRC 失败。
 * ESP32 侧对应文件：esp32_gesture/main/link.c
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

uint16_t crc16_ccitt_false(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif