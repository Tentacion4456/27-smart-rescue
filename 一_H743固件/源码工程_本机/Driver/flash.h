/**
 * @file    flash.h
 * @brief   通用 Flash 字编程（各日志模块共用）
 *
 * H7 的 Flash 只支持按 32 字节 Flash Word 编程，所以每个日志模块都要先把
 * 记录拷进自己对齐到 32 字节的缓冲（xxx_word[32]），再调用本函数。
 * 擦除、读回、校验由各模块自己的 xxx_EraseSector / xxx_Valid 负责。
 */
#ifndef __FLASH_H__
#define __FLASH_H__

#include <stdint.h>

/**
 * @brief 把一个 32 字节 Flash Word 写入指定地址。
 * @param addr 目标地址，必须 32 字节对齐
 * @param data 指向 32 字节、32 字节对齐的源缓冲
 * @return 0 = 成功，1 = 失败
 */
uint8_t Flash_ProgramWord(uint32_t addr, const uint8_t *data);

#endif /* __FLASH_H__ */
