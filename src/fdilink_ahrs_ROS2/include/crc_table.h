/**
 * @file crc_table.h
 * @brief CRC 查表法校验函数声明
 * @author 奶油糖派
 * @date 2026
 *
 * 本模块提供三种 CRC (循环冗余校验) 算法的查表法实现：
 * - CRC8:  8 位 CRC 校验，用于 FDILink 协议帧头完整性验证
 * - CRC16: 16 位 CRC 校验，用于 FDILink 协议数据载荷完整性验证
 * - CRC32: 32 位 CRC 校验，备用 (当前未在协议解析中使用)
 *
 * 查表法 (Table Lookup) 相比逐位计算法，将 CRC 计算的时间复杂度从 O(n*8) 降为 O(n)，
 * 以牺牲少量内存 (CRC8: 256B, CRC16: 512B, CRC32: 1024B) 换取极快的校验速度，
 * 非常适合嵌入式/实时系统中的高速数据流校验场景。
 *
 * 使用方法:
 * @code
 *   uint8_t data[] = {0xFC, 0x40, 0x38, 0x01};  // FDILink 帧头 4 字节
 *   uint8_t crc8 = CRC8_Table(data, 4);          // 计算 CRC8
 *   uint16_t crc16 = CRC16_Table(payload, 56);   // 计算 CRC16 (IMU 56字节载荷)
 * @endcode
 */

#ifndef CRC_TABLE_H
#define CRC_TABLE_H

#include <stdint.h>

/**
 * @brief CRC8 查表法校验
 * @param p       指向待校验数据缓冲区的指针
 * @param counter 待校验数据的字节数
 * @return uint8_t 计算得到的 8 位 CRC 校验值
 *
 * 算法特点:
 * - 多项式: 0x5E (x^8 + x^6 + x^5 + x^4 + x^3 + x^1 + 1，左移 CRC，初始值为 0)
 * - 输入增强: 对每个输入字节执行 crc8 ^= byte 后再查表
 * - 输出异或: 无 (final XOR = 0x00)
 *
 * 在 FDILink 协议中，CRC8 用于校验帧头前 4 个字节 (header_start + data_type + data_size + serial_num)
 */
uint8_t CRC8_Table(uint8_t* p, uint8_t counter);

/**
 * @brief CRC16 查表法校验
 * @param p       指向待校验数据缓冲区的指针
 * @param counter 待校验数据的字节数
 * @return uint16_t 计算得到的 16 位 CRC 校验值
 *
 * 算法特点:
 * - 多项式: 0x1021 (CRC-16-CCITT / XMODEM 标准)
 * - 初始值: 0x0000
 * - 输入不反转, 输出不反转
 * - 查表方式: crc16 = table[((crc16 >> 8) ^ byte) & 0xFF] ^ (crc16 << 8)
 *
 * 在 FDILink 协议中，CRC16 用于校验完整的数据载荷 (不含帧头和帧尾)
 */
uint16_t CRC16_Table(uint8_t *p, uint8_t counter);

/**
 * @brief CRC32 查表法校验 (备用)
 * @param p       指向待校验数据缓冲区的指针
 * @param counter 待校验数据的字节数
 * @return uint32_t 计算得到的 32 位 CRC 校验值
 *
 * @note 当前版本的 FDILink 协议未使用 CRC32，该函数保留用于将来的协议升级或自定义校验需求。
 * @warning 当前实现复用了 CRC16 的查找表，若要真正使用 CRC32，需要替换为正确的 CRC32 多项式查找表。
 */
uint32_t CRC32_Table(uint8_t *p, uint8_t counter);

#endif // CRC_TABLE_H
