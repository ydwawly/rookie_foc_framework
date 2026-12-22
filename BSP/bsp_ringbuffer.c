/**
  * @file  bsp_ringbuffer.c
  * @brief 无锁 SPSC 环形缓冲区实现（双段 memcpy 批量读写 + 单字节快路径）
  */

/* Includes */
#include "bsp_ringbuffer.h"
#include "foc_port.h"
#include <string.h>

/* 对外函数 */

/**
  * @brief  初始化无锁环形缓冲区
  * @param  rb 环形缓冲区句柄指针
  * @param  pool 用户提供的静态字节内存池
  * @param  size 内存池容量，必须为 2 的幂次方 (字节)
  * @retval true 初始化成功；false 参数非法或容量非 2 的幂次方
  */
bool RingBuffer_Init(RingBuffer_t *rb, uint8_t *pool, uint32_t size)
{
    if (rb == NULL || pool == NULL || size == 0U)
    {
        return false;
    }

    /* 2 的幂次方减 1 后二进制全为 1，方可用位与替代取模 */
    if ((size & (size - 1U)) != 0U)
    {
        return false;
    }

    rb->buffer = pool;
    rb->size = size;
    rb->mask = size - 1U;
    rb->head = 0U;
    rb->tail = 0U;

    memset(rb->buffer, 0, size);
    return true;
}

/**
  * @brief  查询缓冲区当前已存字节数
  * @param  rb 环形缓冲区句柄指针
  * @retval 已使用字节数
  */
uint32_t RingBuffer_GetUsed(const RingBuffer_t *rb)
{
    /* 利用 uint32_t 自然溢出特性，直接作差即得准确数量 */
    return rb->head - rb->tail;
}

/**
  * @brief  查询缓冲区当前剩余空闲字节数
  * @param  rb 环形缓冲区句柄指针
  * @retval 剩余空闲字节数
  */
uint32_t RingBuffer_GetFree(const RingBuffer_t *rb)
{
    return rb->size - (rb->head - rb->tail);
}

/**
  * @brief  批量写入数据块（剩余空间不足时整包拒绝）
  * @param  rb 环形缓冲区句柄指针
  * @param  data 待写入数据源指针
  * @param  len 待写入字节数
  * @retval true 写入成功；false 空闲空间不足或参数无效
  */
bool RingBuffer_Push(RingBuffer_t *rb, const void *data, uint32_t len)
{
    if (rb == NULL || data == NULL || len == 0U)
    {
        return false;
    }

    uint32_t head = rb->head;
    uint32_t tail = rb->tail;
    uint32_t free_bytes = rb->size - (head - tail);

    if (free_bytes < len)
    {
        return false;
    }

    uint32_t start_idx = head & rb->mask;
    uint32_t tail_space = rb->size - start_idx;
    const uint8_t *src = (const uint8_t *)data;

    if (len <= tail_space)
    {
        /* 物理空间连续，一次拷贝完成 */
        memcpy(rb->buffer + start_idx, src, len);
    }
    else
    {
        /* 跨越缓冲区物理末尾，分尾部与头部两段拷贝 */
        memcpy(rb->buffer + start_idx, src, tail_space);
        memcpy(rb->buffer, src + tail_space, len - tail_space);
    }

    /* 数据内存屏障：确保载荷完全落入 SRAM 后再发布新 head */
    FOC_DMB();
    rb->head = head + len;
    return true;
}

/**
  * @brief  批量读取数据块
  * @param  rb 环形缓冲区句柄指针
  * @param  out_data 读出目标缓冲区指针
  * @param  max_len 本次最多读取字节数
  * @retval 实际读出的字节数
  */
uint32_t RingBuffer_Pop(RingBuffer_t *rb, void *out_data, uint32_t max_len)
{
    if (rb == NULL || out_data == NULL || max_len == 0U)
    {
        return 0U;
    }

    uint32_t tail = rb->tail;
    uint32_t head = rb->head;
    uint32_t avail_bytes = head - tail;

    if (avail_bytes == 0U)
    {
        return 0U;
    }

    uint32_t read_len = (avail_bytes > max_len) ? max_len : avail_bytes;
    uint32_t start_idx = tail & rb->mask;
    uint32_t tail_space = rb->size - start_idx;
    uint8_t *dst = (uint8_t *)out_data;

    if (read_len <= tail_space)
    {
        memcpy(dst, rb->buffer + start_idx, read_len);
    }
    else
    {
        memcpy(dst, rb->buffer + start_idx, tail_space);
        memcpy(dst + tail_space, rb->buffer, read_len - tail_space);
    }

    /* 数据内存屏障：确保数据完全读出后再推进 tail 释放空间 */
    FOC_DMB();
    rb->tail = tail + read_len;
    return read_len;
}

/**
  * @brief  单字节写入（适用于高频字节接收中断）
  * @param  rb 环形缓冲区句柄指针
  * @param  data 待写入字节
  * @retval true 写入成功；false 缓冲区已满
  */
bool RingBuffer_PushByte(RingBuffer_t *rb, uint8_t data)
{
    uint32_t head = rb->head;
    uint32_t tail = rb->tail;

    if ((head - tail) >= rb->size)
    {
        return false;
    }

    rb->buffer[head & rb->mask] = data;
    FOC_DMB();
    rb->head = head + 1U;
    return true;
}

/**
  * @brief  单字节读取（适用于主循环逐字节协议解析）
  * @param  rb 环形缓冲区句柄指针
  * @param  out_data 读出字节输出指针
  * @retval true 读取成功；false 缓冲区为空
  */
bool RingBuffer_PopByte(RingBuffer_t *rb, uint8_t *out_data)
{
    uint32_t head = rb->head;
    uint32_t tail = rb->tail;

    if (head == tail)
    {
        return false;
    }

    *out_data = rb->buffer[tail & rb->mask];
    FOC_DMB();
    rb->tail = tail + 1U;
    return true;
}
