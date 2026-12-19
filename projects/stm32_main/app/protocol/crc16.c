/*
 * crc16.c —— CRC16 CCITT-FALSE
 *
 * 与 esp32_gesture/main/link.c 的 link_crc16() 算法完全相同：
 *   crc = 0xFFFF
 *   每字节：crc ^= byte << 8
 *           8 次：if (crc & 0x8000) crc = (crc<<1) ^ 0x1021; else crc <<= 1
 * 不做反射、不做最终异或。
 *
 * 实现上按位循环，和 ESP32 侧一样——不查表。理由：
 *   1. 逐位相同比省几十个周期重要（F103 @72MHz 处理 17 字节约 20us，可忽略）
 *   2. 不占 512B Flash 表，F103C8T6 只有 64KB
 * 若将来要提速，两侧必须同时换成查表版，否则协议不兼容。
 */
#include "crc16.h"

uint16_t crc16_ccitt_false(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;

    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}