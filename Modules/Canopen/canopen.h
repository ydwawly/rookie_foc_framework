/**
  * @file canopen.h
  */

#ifndef CANOPEN_H
#define CANOPEN_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdbool.h>
#include <stdint.h>

/* 对象字典读写权限 */
#define CO_ACCESS_RO 0x01U /*!< 只读 */
#define CO_ACCESS_WO 0x02U /*!< 只写 */
#define CO_ACCESS_RW 0x03U /*!< 可读可写 */

    typedef enum
    {
        CO_NMT_BOOTUP = 0x00U, /*!< 上电上线帧 */
        CO_NMT_STOPPED = 0x04U, /*!< 停止态：仅响应 NMT 与心跳 */
        CO_NMT_OPERATIONAL = 0x05U, /*!< 运行态：NMT / SDO / PDO 全部开放 */
        CO_NMT_PRE_OP = 0x7FU /*!< 预运行态：开放 NMT 与 SDO，关闭 PDO */
    } CanOpenNmtState_t;

    typedef struct
    {
        uint16_t index; /*!< 对象字典 16-bit 索引 */
        uint8_t subindex; /*!< 对象字典 8-bit 子索引 */
        uint8_t size; /*!< 数据字节数（仅支持 1 / 2 / 4） */
        uint8_t access; /*!< 权限标志（CO_ACCESS_RO / WO / RW） */
        void *ptr; /*!< 绑定的内存变量地址 */
        bool (*on_write)(const uint8_t *data, uint8_t size); /*!< 可选写入校验 */
    } CanOpenOdEntry_t;

    /* RPDO1 / TPDO1 回调：由上层 APP 决定怎么把 PDO 映射到 Motor_t */
    typedef void (*CanOpenRpdoCb_t)(const uint8_t data[8], uint8_t dlc);
    typedef uint8_t (*CanOpenTpdoPackCb_t)(uint8_t out_data[8]);

    typedef struct
    {
        uint8_t node_id; /*!< 节点号 (1~127) */
        uint16_t hb_period_ms; /*!< 心跳周期，0 表示关闭 (ms) */
        uint16_t tpdo_period_ms; /*!< TPDO1 上报周期，0 表示关闭 (ms) */
        const CanOpenOdEntry_t *od_table; /*!< 静态对象字典表首地址 */
        uint16_t od_count; /*!< 对象字典表项数量 */
        CanOpenRpdoCb_t on_rpdo1; /*!< 收到 RPDO1 时的解包回调 */
        CanOpenTpdoPackCb_t on_tpdo1_pack; /*!< 打包 TPDO1 的回调（返回 dlc: 0~8） */
    } CanOpenConfig_t;

    bool Mod_CanOpen_Init(const CanOpenConfig_t *cfg);
    void Mod_CanOpen_Poll(void);
    CanOpenNmtState_t Mod_CanOpen_GetState(void);
    uint32_t Mod_CanOpen_GetLastRpdoMs(void);
    uint32_t Mod_CanOpen_GetTxFailureCount(void);

#ifdef __cplusplus
}
#endif /* __cplusplus */
#endif /* CANOPEN_H */