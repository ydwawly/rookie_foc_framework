/**
  * @file bsp_adc.c
  * @brief 双 ADC 同步采样驱动实现（20 kHz 注入采样 + 零偏校准 + 1 kHz 常规扫描）
  * @note 采样架构：
  *       1. ADC1/ADC2 组成双 ADC 同步注入组，由 TIM8_CH5 在 PWM 波峰下管导通中点触发，同时锁存三相电流与母线电压；
  *       2. ADC2 常规组在 20 kHz 中断中做 20 分频（1 kHz）软件触发，经 DMA 更新 MOS 温度与板载电位器；
  *       3. 耗时的 NTC 对数换算放在主循环 Bsp_ADC_UpdateTempC()，同时在 Bsp_ADC_GetTempC() 保留原始码硬件过温兜底。
  */

/* Includes */
#include "bsp_adc.h"
#include "motor_config.h"
#include "adc.h"
#include "bsp_config.h"
#include "foc_port.h"
#include "stm32g4xx_ll_adc.h"
#include <math.h>
#include <stdint.h>

/* 私有宏定义 */
#define ADC_CAL_SKIP_CNT 32U /*!< 偏置校准丢弃前段样本数（等待模拟前端与采样保持电容稳定） */
#define ADC_CAL_AVG_CNT 2048U /*!< 零电流偏置平均样本数（20 kHz 下约 102 ms） */
#define ADC_CAL_TIMEOUT_MS 300U /*!< 零电流偏置校准超时上限 (ms) */
#define ADC_OFFSET_MIN_LSB 1500.0f /*!< 零电流偏置码值合理下限，约偏离中点 2048 的 -27% (LSB) */
#define ADC_OFFSET_MAX_LSB 2600.0f /*!< 零电流偏置码值合理上限，约偏离中点 2048 的 +27% (LSB) */
#define ADC_REG_CH_CNT 2U /*!< ADC2 常规组通道数：[0] MOS 温度 NTC，[1] 电位器 AUX_IN */
#define ADC_REG_DIV_CNT 20U /*!< 常规扫描分频比：20 kHz / 20 = 1 kHz */
#define ADC_REG_WAIT_MAX 5000U /*!< 启动首帧常规扫描轮询上限 */
#define ADC_NTC_RAW_MIN 10U /*!< NTC 对地短路判据下限 (LSB) */
#define ADC_NTC_RAW_MAX 4085U /*!< NTC 断路/开路判据上限 (LSB) */
#define ADC_TEMP_FAULT_C 150.0f /*!< NTC 开短路或硬过温时的安全兜底高温，确保立即触发过温保护 (℃) */
#define ADC_KELVIN_25C 298.15f /*!< 25 ℃ 对应绝对温度 (K) */
#define ADC_KELVIN_0C 273.15f /*!< 0 ℃ 对应绝对温度 (K) */

/* 合并相电流极性符号、硬件采样灵敏度与通道微调增益，避免快环重复连乘 */
#define ADC_CURR_SCALE_A (BSP_IA_SIGN * BSP_ADC_CURR_SCALE) /*!< A 相合并电流换算系数 (A/LSB) */
#define ADC_CURR_SCALE_B (BSP_IB_SIGN * BSP_ADC_CURR_SCALE * BSP_IB_GAIN_CORR) /*!< B 相合并电流换算系数 (A/LSB) */
#define ADC_CURR_SCALE_C (BSP_IC_SIGN * BSP_ADC_CURR_SCALE * BSP_IC_GAIN_CORR) /*!< C 相合并电流换算系数 (A/LSB) */

/* 私有变量 */
static volatile uint16_t reg_dma_buf[ADC_REG_CH_CNT]; /*!< ADC2 常规组 DMA 缓冲：[0] MOS NTC，[1] 电位器 */
static volatile uint16_t raw_ia = 2048U; /*!< A 相电流原始码值 (LSB) */
static volatile uint16_t raw_ib = 2048U; /*!< B 相电流原始码值 (LSB) */
static volatile uint16_t raw_ic = 2048U; /*!< C 相电流原始码值 (LSB) */
static volatile uint16_t raw_vbus = 0U; /*!< 母线电压原始码值 (LSB) */

static float offset_a = 2048.0f; /*!< A 相上电实测零电流偏置 (LSB) */
static float offset_b = 2048.0f; /*!< B 相上电实测零电流偏置 (LSB) */
static float offset_c = 2048.0f; /*!< C 相上电实测零电流偏置 (LSB) */

static volatile uint32_t cal_cnt = 0U; /*!< 偏置校准已接收样本计数 */
static volatile uint32_t cal_sum_a = 0U; /*!< A 相零偏累加和 */
static volatile uint32_t cal_sum_b = 0U; /*!< B 相零偏累加和 */
static volatile uint32_t cal_sum_c = 0U; /*!< C 相零偏累加和 */
static uint16_t adc_ntc_overtemp_raw; /*!< 对应 PROTECT_TEMP_MAX_C 的 NTC 原始码下限（温度越高码值越低） */
static volatile float cached_temp_c = ADC_TEMP_FAULT_C; /*!< 主循环更新的 MOS 温度缓存，上电默认故障高温直至首帧换算完成 (℃) */
static volatile bool cal_done = false; /*!< 零电流偏置校准完成标志 */
static uint8_t reg_div = 0U; /*!< 1 kHz 常规扫描软件分频计数 */

/* 对外函数 */

/**
  * @brief 初始化双 ADC：执行内部自校准、启动同步注入采样并完成零电流偏置校准
  * @note 调用前必须保证功率级处于关断零电流状态；阻塞等待 2048 点零偏平均（约 104 ms），超时或偏置越界返回 false
  * @retval true 初始化与偏置校准全部通过；false 外设启动失败、超时或偏置异常
  */
bool Bsp_ADC_Init(void)
{
    cal_done = false;
    cal_cnt = 0U;
    cal_sum_a = 0U;
    cal_sum_b = 0U;
    cal_sum_c = 0U;
    reg_div = 0U;

    /* 1. 执行双 ADC 内部线性度与零点自校准（单端模式） */
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK)
    {
        return false;
    }

    /* 2. 启动 ADC2 常规组循环 DMA（关闭半传输/全传输中断免占 CPU），并等首帧转换结束防总线冲突 */
    if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)reg_dma_buf, ADC_REG_CH_CNT) != HAL_OK)
    {
        return false;
    }

    __HAL_DMA_DISABLE_IT(hadc2.DMA_Handle, DMA_IT_HT | DMA_IT_TC);

    uint32_t wait_cnt = ADC_REG_WAIT_MAX;

    while ((LL_ADC_REG_IsConversionOngoing(ADC2) != 0U) && (--wait_cnt > 0U))
    {
    }

    /* 3. 清标志后先启动从 ADC2、再启动主 ADC1 注入中断，确保同步触发不错拍 */
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC | ADC_ISR_JQOVF | ADC_ISR_OVR;
    ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC | ADC_ISR_JQOVF | ADC_ISR_OVR;
    if (HAL_ADCEx_InjectedStart(&hadc2) != HAL_OK || HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK)
    {
        return false;
    }

    /* 4. 阻塞等待 20 kHz 注入中断采集满 2048 点零电流样本并求均值 */
    uint32_t start_ms = HAL_GetTick();

    while (!cal_done)
    {
        if ((HAL_GetTick() - start_ms) > ADC_CAL_TIMEOUT_MS)
        {
            return false;
        }
    }

    offset_a = (float)cal_sum_a / (float)ADC_CAL_AVG_CNT;
    offset_b = (float)cal_sum_b / (float)ADC_CAL_AVG_CNT;
    offset_c = (float)cal_sum_c / (float)ADC_CAL_AVG_CNT;

    /*
     * 5. 按 NTC B 值方程预计算过温保护阈值对应的原始 ADC 码值：
     *    下拉 NTC 阻值随温度升高单调下降，分压码值同步单调下降；
     *    预存硬阈值后，即使主循环异常卡死，1 kHz 保护仍可凭 DMA 原始码立即检出过温。
     */
    float threshold_k = PROTECT_TEMP_MAX_C + ADC_KELVIN_0C;
    float threshold_r = BSP_NTC_R25_OHM *
        expf(BSP_NTC_BETA * ((1.0f / threshold_k) - (1.0f / ADC_KELVIN_25C)));
    adc_ntc_overtemp_raw = (uint16_t)(BSP_ADC_MAX_CODE * threshold_r /
                                    (BSP_NTC_PULLUP_OHM + threshold_r));
    /* 首帧立刻换算一次温度，刷新 cached_temp_c 退出默认故障值 */
    Bsp_ADC_UpdateTempC();

    /* 6. 校验三相零偏是否落在合理中点窗口内，拦截运放损坏、电源异常或外部灌流 */
    return (offset_a >= ADC_OFFSET_MIN_LSB && offset_a <= ADC_OFFSET_MAX_LSB &&
            offset_b >= ADC_OFFSET_MIN_LSB && offset_b <= ADC_OFFSET_MAX_LSB &&
            offset_c >= ADC_OFFSET_MIN_LSB && offset_c <= ADC_OFFSET_MAX_LSB);
}

/**
  * @brief 20 kHz 注入完成中断处理：锁存四路原始码值，推进零偏校准或触发 1 kHz 常规扫描
  * @note 由 ADC1_2_IRQHandler 在 JEOS 置位时最先调用，随后再进入 Motor_FastLoop_20kHz()
  */
void Bsp_ADC_OnInjectedIRQ(void)
{
    /* 双 ADC 同步注入顺序：Rank1 同时采 (IA, IB)，Rank2 同时采 (IC, VBUS) */
    raw_ia = (uint16_t)ADC1->JDR1;
    raw_ib = (uint16_t)ADC2->JDR1;
    raw_ic = (uint16_t)ADC1->JDR2;
    raw_vbus = (uint16_t)ADC2->JDR2;

    /* 上电校准期：跳过前 32 拍，累加后续 2048 拍零电流样本，完成后用内存屏障发布标志 */
    if (!cal_done)
    {
        if (++cal_cnt > ADC_CAL_SKIP_CNT)
        {
            cal_sum_a += raw_ia;
            cal_sum_b += raw_ib;
            cal_sum_c += raw_ic;
            if (cal_cnt >= (ADC_CAL_SKIP_CNT + ADC_CAL_AVG_CNT))
            {
                FOC_DMB();
                cal_done = true;
            }
        }

        return;
    }

    /* 20 分频触发 1 kHz 温度与电位器常规扫描（紧跟波峰注入后启动，距下拍波峰余 >43 us 不会冲突） */
    if (++reg_div >= ADC_REG_DIV_CNT)
    {
        reg_div = 0U;
        if (LL_ADC_REG_IsConversionOngoing(ADC2) == 0U)
        {
            ADC2->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
            LL_ADC_REG_StartConversion(ADC2);
        }
    }
}

/**
  * @brief 读取三相相电流物理值（含零和投影抑制共模开关噪声）
  * @param ia A 相电流输出指针 (A)
  * @param ib B 相电流输出指针 (A)
  * @param ic C 相电流输出指针 (A)
  */
void Bsp_ADC_GetCurrent(float *ia, float *ib, float *ic)
{
    /* 1. 扣除上电零偏并乘以合并换算系数得到原始三相电流 */
    float cur_a = ((float)raw_ia - offset_a) * ADC_CURR_SCALE_A;
    float cur_b = ((float)raw_ib - offset_b) * ADC_CURR_SCALE_B;
    float cur_c = ((float)raw_ic - offset_c) * ADC_CURR_SCALE_C;

    /*
     * 2. 三低边对称零和投影：
     *    星形/三角形孤立中性点三相绕组满足基尔霍夫电流定律 ia + ib + ic = 0；
     *    减去三者均值 (cur_a + cur_b + cur_c)/3，可直接抵消三相共模开关噪声与基准温漂。
     */
    float avg_a = (cur_a + cur_b + cur_c) * (1.0f / 3.0f);

    *ia = cur_a - avg_a;
    *ib = cur_b - avg_a;
    *ic = cur_c - avg_a;
}

/**
  * @brief 读取直流母线电压物理值
  * @retval 母线电压 (V)
  */
float Bsp_ADC_GetVbus(void)
{
    return (float)raw_vbus * BSP_ADC_VBUS_SCALE;
}

/**
  * @brief 在主循环按 NTC 分压与 B 值方程刷新 MOS 温度缓存
  * @note 含 logf() 对数运算，因此安排在非实时主循环调用，不占用 20 kHz 快环中断时间
  */
void Bsp_ADC_UpdateTempC(void)
{
    uint16_t raw = reg_dma_buf[0];

    /* 码值贴近 0 或 4095 说明 NTC 短路或断线，强制输出兜底高温触发故障 */
    if (raw < ADC_NTC_RAW_MIN || raw > ADC_NTC_RAW_MAX)
    {
        cached_temp_c = ADC_TEMP_FAULT_C;
        return;
    }

    /* 上拉固定电阻 + 下拉 NTC 分压反解阻值，再套用 B 值方程 1/T = 1/T25 + ln(R/R25)/B */
    float r_ntc_ohm = BSP_NTC_PULLUP_OHM * (float)raw / (BSP_ADC_MAX_CODE - (float)raw);
    float inv_temp_k = (1.0f / ADC_KELVIN_25C) + logf(r_ntc_ohm / BSP_NTC_R25_OHM) / BSP_NTC_BETA;

    cached_temp_c = (1.0f / inv_temp_k) - ADC_KELVIN_0C;
}

/**
  * @brief 读取 MOS 温度（带 DMA 原始码硬过温与开短路兜底，可在 1 kHz 中断零开销调用）
  * @retval MOS 温度；一旦原始码越过过温硬阈值或 NTC 开短路，立即返回 ADC_TEMP_FAULT_C (℃)
  */
float Bsp_ADC_GetTempC(void)
{
    uint16_t raw = reg_dma_buf[0];

    /* 原始码须严格落在 (过温硬阈值, 开路阈值] 区间内才放行缓存温度，否则立即触发过温兜底 */
    return (raw > adc_ntc_overtemp_raw && raw <= ADC_NTC_RAW_MAX) ? cached_temp_c : ADC_TEMP_FAULT_C;
}

/**
  * @brief 读取板载电位器 (PC5) 的归一化模拟量
  * @retval 归一化位置 [0.0f, 1.0f]
  */
float Bsp_ADC_GetAuxNorm(void)
{
    return (float)reg_dma_buf[1] / BSP_ADC_MAX_CODE;
}
