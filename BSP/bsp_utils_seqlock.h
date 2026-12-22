/**
  * @file  bsp_utils_seqlock.h
  * @brief 无锁序列锁（单写多读一致性快照，写者永不阻塞）
  * @note  适用于高优先级中断更新共享数据、主循环无锁读取一致快照的场景
  */

#ifndef BSP_UTILS_SEQLOCK_H
#define BSP_UTILS_SEQLOCK_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include "foc_port.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    volatile uint32_t sequence; /*!< 奇偶版本号：偶数为稳定可读，奇数为写者更新中 */
} SeqLock_t;

/**
  * @brief 初始化序列锁版本号为 0
  * @param lock 序列锁句柄指针
  */
static inline void SeqLock_Init(SeqLock_t *lock)
{
    lock->sequence = 0U;
}

/**
  * @brief 写者开始写入：递增为奇数并刷出内存屏障
  * @param lock 序列锁句柄指针
  */
static inline void SeqLock_WriteBegin(SeqLock_t *lock)
{
    lock->sequence++;
    FOC_DMB();
}

/**
  * @brief 写者结束写入：确保数据落内存后递增为偶数
  * @param lock 序列锁句柄指针
  */
static inline void SeqLock_WriteEnd(SeqLock_t *lock)
{
    FOC_DMB();
    lock->sequence++;
}

/**
  * @brief  读者开始读取：自旋等待版本号为偶数后返回起始版本
  * @param  lock 序列锁句柄指针
  * @retval 起始偶数版本号，供 SeqLock_ReadRetry 校验
  */
static inline uint32_t SeqLock_ReadBegin(const SeqLock_t *lock)
{
    uint32_t seq = 0U;

    do
    {
        seq = lock->sequence;
    }
    while ((seq & 1U) != 0U);

    FOC_DMB();
    return seq;
}

/**
  * @brief  读者校验读取期间是否被写者打断
  * @param  lock 序列锁句柄指针
  * @param  start_seq SeqLock_ReadBegin 返回的起始版本号
  * @retval true 期间发生写入，数据可能撕裂需重试；false 数据一致可用
  */
static inline bool SeqLock_ReadRetry(const SeqLock_t *lock, uint32_t start_seq)
{
    FOC_DMB();
    return (lock->sequence != start_seq);
}

/**
  * @brief  读者非阻塞读取当前版本号（返回奇数表示写者正忙）
  * @param  lock 序列锁句柄指针
  * @retval 当前序列号，由调用方按奇偶决定是否立即重试
  */
static inline uint32_t SeqLock_TryReadBegin(const SeqLock_t *lock)
{
    uint32_t seq = lock->sequence;

    FOC_DMB();
    return seq;
}

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* BSP_UTILS_SEQLOCK_H */
