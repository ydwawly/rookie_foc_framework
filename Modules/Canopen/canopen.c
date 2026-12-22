/**
  * @file  canopen.c
  * @brief 极简 CANopen 从站实现（基于 bsp_can + bsp_ringbuffer + bsp_sys）
  */

#include "canopen.h"
#include "bsp_can.h"
#include "bsp_ringbuffer.h"
#include "bsp_sys.h"
#include <string.h>

/* 标准 COB-ID 基址 */
#define CO_COBID_NMT 0x000U /*!< NMT 控制帧 */
#define CO_COBID_TPDO1_BASE 0x180U /*!< TPDO1 基址 (从 -> 主) */
#define CO_COBID_RPDO1_BASE 0x200U /*!< RPDO1 基址 (主 -> 从) */
#define CO_COBID_SDO_TX_BASE 0x580U /*!< SDO 应答基址 (从 -> 主) */
#define CO_COBID_SDO_RX_BASE 0x600U /*!< SDO 请求基址 (主 -> 从) */
#define CO_COBID_HB_BASE 0x700U /*!< 心跳/上线基址 (从 -> 主) */

/* NMT 命令码 */
#define CO_NMT_CMD_START 0x01U /*!< 切入 Operational */
#define CO_NMT_CMD_STOP 0x02U /*!< 切入 Stopped */
#define CO_NMT_CMD_PRE_OP 0x80U /*!< 切入 Pre-Operational */
#define CO_NMT_CMD_RESET 0x81U /*!< 复位节点（回 Pre-Op 并重发 Boot-up） */

/* SDO 中止错误码（标准 CiA 301） */
#define CO_SDO_ABORT_CMD 0x05040001U /*!< 不支持的 SDO 命令字 */
#define CO_SDO_ABORT_RO 0x06010002U /*!< 尝试写只读对象 */
#define CO_SDO_ABORT_WO 0x06010001U /*!< 尝试读只写对象 */
#define CO_SDO_ABORT_NO_OBJ 0x06020000U /*!< 对象字典中不存在该索引 */
#define CO_SDO_ABORT_LEN 0x06070010U /*!< 数据长度不匹配 */

/* 接收帧环形缓冲：16 帧 * 16 字节 = 256 字节（2 的幂次方） */
#define CO_RX_FRAME_CAP 16U
#define CO_RX_POOL_BYTES (CO_RX_FRAME_CAP * sizeof(BspCanFrame_t))

static CanOpenConfig_t co_cfg;
static CanOpenNmtState_t nmt_state = CO_NMT_PRE_OP;
static RingBuffer_t rx_fifo;
static uint8_t rx_pool[CO_RX_POOL_BYTES];
_Static_assert(sizeof(rx_pool) > 0U && (sizeof(rx_pool) & (sizeof(rx_pool) - 1U)) == 0U,
               "CANopen RX pool must have power-of-two size");
static uint32_t tx_failure_count;

static void CanOpen_Send(uint16_t id, const uint8_t *data, uint8_t dlc)
{
    if (!Bsp_CAN_Send(id, data, dlc))
    {
        ++tx_failure_count;
    }
}

static uint32_t last_hb_ms = 0U;
static uint32_t last_tpdo_ms = 0U;
static uint32_t last_rpdo_ms = 0U;
static bool co_inited = false;

/* 中断回调：只做极速块拷贝入无锁队列 */
static void CanOpen_OnRxFrame(const BspCanFrame_t *frame)
{
    (void)RingBuffer_Push(&rx_fifo, frame, sizeof(*frame));
}

/* 按 (index, subindex) 线性查找静态对象字典表 */
static const CanOpenOdEntry_t *CanOpen_FindOd(uint16_t index, uint8_t subindex)
{
    for (uint16_t i = 0U; i < co_cfg.od_count; ++i)
    {
        if (co_cfg.od_table[i].index == index && co_cfg.od_table[i].subindex == subindex)
        {
            return &co_cfg.od_table[i];
        }
    }

    return NULL;
}

/* 发送 SDO 中止帧 (cs = 0x80) */
static void CanOpen_SendSdoAbort(uint16_t index, uint8_t subindex, uint32_t abort_code)
{
    uint8_t tx[8] = { 0 };

    tx[0] = 0x80U;
    tx[1] = (uint8_t)(index & 0xFFU);
    tx[2] = (uint8_t)(index >> 8U);
    tx[3] = subindex;
    memcpy(&tx[4], &abort_code, 4U);
    CanOpen_Send((uint16_t)(CO_COBID_SDO_TX_BASE + co_cfg.node_id), tx, 8U);
}

/* 处理快速 SDO 读写请求（支持 1 / 2 / 4 字节标量对象） */
static void CanOpen_HandleSdo(const uint8_t rx[8])
{
    uint8_t cs = rx[0];
    uint16_t index = (uint16_t)rx[1] | ((uint16_t)rx[2] << 8U);
    uint8_t subindex = rx[3];
    const CanOpenOdEntry_t *entry = CanOpen_FindOd(index, subindex);

    if (entry == NULL || entry->ptr == NULL)
    {
        CanOpen_SendSdoAbort(index, subindex, CO_SDO_ABORT_NO_OBJ);
        return;
    }

    /* 1. 读对象字典 (Upload Request: cs = 0x40) */
    if (cs == 0x40U)
    {
        if ((entry->access & CO_ACCESS_RO) == 0U)
        {
            CanOpen_SendSdoAbort(index, subindex, CO_SDO_ABORT_WO);
            return;
        }

        uint8_t tx[8] = { 0 };
        uint8_t empty_bytes = (uint8_t)(4U - entry->size);

        /* 0x43=4B, 0x4B=2B, 0x4F=1B（CiA 301 快速上传编码：0x43 | (n << 2)） */
        tx[0] = (uint8_t)(0x43U | (empty_bytes << 2U));
        tx[1] = rx[1];
        tx[2] = rx[2];
        tx[3] = subindex;
        memcpy(&tx[4], entry->ptr, entry->size);
        CanOpen_Send((uint16_t)(CO_COBID_SDO_TX_BASE + co_cfg.node_id), tx, 8U);
        return;
    }

    /* 2. 写对象字典 (Expedited Download: 0x22=不定长, 0x23=4B, 0x2B=2B, 0x2F=1B) */
    if ((cs & 0xE2U) == 0x22U)
    {
        if ((entry->access & CO_ACCESS_WO) == 0U)
        {
            CanOpen_SendSdoAbort(index, subindex, CO_SDO_ABORT_RO);
            return;
        }

        if ((cs & 0x01U) != 0U)
        {
            uint8_t req_len = (uint8_t)(4U - ((cs >> 2U) & 0x03U));
            if (req_len != entry->size)
            {
                CanOpen_SendSdoAbort(index, subindex, CO_SDO_ABORT_LEN);
                return;
            }
        }

        if (entry->on_write != NULL && !entry->on_write(&rx[4], entry->size))
        {
            CanOpen_SendSdoAbort(index, subindex, 0x06090030U);
            return;
        }

        memcpy(entry->ptr, &rx[4], entry->size);

        uint8_t tx[8] = { 0x60U, rx[1], rx[2], subindex, 0U, 0U, 0U, 0U };

        CanOpen_Send((uint16_t)(CO_COBID_SDO_TX_BASE + co_cfg.node_id), tx, 8U);
        return;
    }

    CanOpen_SendSdoAbort(index, subindex, CO_SDO_ABORT_CMD);
}

/* 处理 NMT 网络管理帧（单播或广播 0x00） */
static void CanOpen_HandleNmt(const uint8_t rx[8], uint8_t dlc)
{
    if (dlc < 2U || (rx[1] != 0U && rx[1] != co_cfg.node_id))
    {
        return;
    }

    switch (rx[0])
    {
        case CO_NMT_CMD_START:
            nmt_state = CO_NMT_OPERATIONAL;
            break;

        case CO_NMT_CMD_STOP:
            nmt_state = CO_NMT_STOPPED;
            break;

        case CO_NMT_CMD_PRE_OP:
            nmt_state = CO_NMT_PRE_OP;
            break;

        case CO_NMT_CMD_RESET:
        {
            uint8_t boot = (uint8_t)CO_NMT_BOOTUP;
            nmt_state = CO_NMT_PRE_OP;
            CanOpen_Send((uint16_t)(CO_COBID_HB_BASE + co_cfg.node_id), &boot, 1U);
            break;
        }

        default:
            break;
    }
}

bool Mod_CanOpen_Init(const CanOpenConfig_t *cfg)
{
    if (cfg == NULL || cfg->node_id == 0U || cfg->node_id > 127U)
    {
        return false;
    }

    if (!RingBuffer_Init(&rx_fifo, rx_pool, sizeof(rx_pool)))
    {
        return false;
    }

    if (!Bsp_CAN_Init(CanOpen_OnRxFrame))
    {
        return false;
    }

    co_cfg = *cfg;
    tx_failure_count = 0U;
    nmt_state = CO_NMT_PRE_OP;
    last_hb_ms = Bsp_GetTickMs();
    last_tpdo_ms = last_hb_ms;
    last_rpdo_ms = last_hb_ms;
    co_inited = true;

    /* 上电发送 1 字节 Boot-up 帧，通知主站节点已上线 */
    uint8_t boot = (uint8_t)CO_NMT_BOOTUP;
    CanOpen_Send((uint16_t)(CO_COBID_HB_BASE + co_cfg.node_id), &boot, 1U);
    return true;
}

void Mod_CanOpen_Poll(void)
{
    if (!co_inited)
    {
        return;
    }

    /* 1. Bus-Off 自动恢复 */
    if (Bsp_CAN_IsBusOff())
    {
        (void)Bsp_CAN_RecoverBusOff();
        return;
    }

    /* 2. 排空无锁接收队列并按 COB-ID 分发 */
    BspCanFrame_t frame;

    while (RingBuffer_Pop(&rx_fifo, &frame, sizeof(frame)) == sizeof(frame))
    {
        if (frame.is_ext || frame.is_rtr)
        {
            continue;
        }

        if (frame.id == CO_COBID_NMT)
        {
            CanOpen_HandleNmt(frame.data, frame.dlc);
        }
        else if (frame.id == (uint32_t)(CO_COBID_SDO_RX_BASE + co_cfg.node_id) && nmt_state != CO_NMT_STOPPED && frame.dlc == 8U)
        {
            CanOpen_HandleSdo(frame.data);
        }
        else if (frame.id == (uint32_t)(CO_COBID_RPDO1_BASE + co_cfg.node_id) && nmt_state == CO_NMT_OPERATIONAL && co_cfg.on_rpdo1 != NULL)
        {
            last_rpdo_ms = Bsp_GetTickMs();
            co_cfg.on_rpdo1(frame.data, frame.dlc);
        }
    }

    /* 3. 定时发送 Heartbeat 心跳与 TPDO1 实时反馈 */
    uint32_t now_ms = Bsp_GetTickMs();

    if (co_cfg.hb_period_ms > 0U && (now_ms - last_hb_ms) >= co_cfg.hb_period_ms)
    {
        last_hb_ms = now_ms;
        uint8_t st = (uint8_t)nmt_state;
        CanOpen_Send((uint16_t)(CO_COBID_HB_BASE + co_cfg.node_id), &st, 1U);
    }

    if (nmt_state == CO_NMT_OPERATIONAL && co_cfg.tpdo_period_ms > 0U && co_cfg.on_tpdo1_pack != NULL && (now_ms - last_tpdo_ms) >= co_cfg.tpdo_period_ms)
    {
        last_tpdo_ms = now_ms;
        uint8_t tx[8] = { 0 };
        uint8_t dlc = co_cfg.on_tpdo1_pack(tx);
        if (dlc > 0U && dlc <= BSP_CAN_MAX_DLC)
        {
            CanOpen_Send((uint16_t)(CO_COBID_TPDO1_BASE + co_cfg.node_id), tx, dlc);
        }
    }
}

CanOpenNmtState_t Mod_CanOpen_GetState(void)
{
    return nmt_state;
}

uint32_t Mod_CanOpen_GetLastRpdoMs(void)
{
    return last_rpdo_ms;
}

/**
  * @brief 读取初始化以来的 CANopen 发送失败计数
  * @retval 发送失败次数
  */
uint32_t Mod_CanOpen_GetTxFailureCount(void)
{
    return tx_failure_count;
}
