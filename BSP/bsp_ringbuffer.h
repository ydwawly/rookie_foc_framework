/**
  * @file  bsp_ringbuffer.h
  * @brief 无锁单生产者-单消费者 (SPSC) 环形缓冲区（容量强制为 2 的幂次方）
  * @note  仅保障单写单读并发安全；严禁多生产者同时写入或多消费者同时读取
  */

#ifndef BSP_RINGBUFFER_H
#define BSP_RINGBUFFER_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint8_t *buffer; /*!< 用户提供的底层静态内存池指针 */
    uint32_t size; /*!< 缓冲区总容量，必须为 2 的幂次方 (字节) */
    uint32_t mask; /*!< 索引掩码 size - 1，以位与替代取模运算 */
    volatile uint32_t head; /*!< 写入游标（仅生产者递增，依靠无符号自然溢出） */
    volatile uint32_t tail; /*!< 读取游标（仅消费者递增，依靠无符号自然溢出） */
} RingBuffer_t;

bool RingBuffer_Init(RingBuffer_t *rb, uint8_t *pool, uint32_t size);
uint32_t RingBuffer_GetUsed(const RingBuffer_t *rb);
uint32_t RingBuffer_GetFree(const RingBuffer_t *rb);
bool RingBuffer_PushByte(RingBuffer_t *rb, uint8_t data);
bool RingBuffer_PopByte(RingBuffer_t *rb, uint8_t *out_data);
bool RingBuffer_Push(RingBuffer_t *rb, const void *data, uint32_t len);
uint32_t RingBuffer_Pop(RingBuffer_t *rb, void *out_data, uint32_t max_len);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* BSP_RINGBUFFER_H */
