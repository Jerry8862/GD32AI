/**
 * @file imu_n300_packet120.h
 * @brief N300 串口解析接口（FDILink 二进制协议）
 */

#ifndef IMU_N300_PACKET120_H
#define IMU_N300_PACKET120_H

#include "gd32h7xx.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 面向导航融合的最新样本结构
 */
typedef struct {
    uint8_t has_imu40;
    uint8_t has_ahr41;
    uint8_t seq_imu40;
    uint8_t seq_ahr41;
    int64_t ts_imu40_us;
    int64_t ts_ahr41_us;
    float acc_mps2[3];
    float gyr_rps[3];
    float rpy_rad[3];
    float quat[4];
} imu_n300_nav_sample_t;

/**
 * @brief 运行时统计信息
 */
typedef struct {
    uint32_t rx_bytes;
    uint32_t frame_ok;
    uint32_t frame_bad;
    uint32_t compat_ok;
    uint32_t sof_hits;
    uint32_t drops;
} imu_n300_stats_t;

typedef struct {
    float imu1_acc_mps2[3];
    float imu1_gyr_rps[3];
    float imu2_acc_mps2[3];
    float imu2_gyr_rps[3];
    uint8_t seq1;
    uint8_t seq2;
} imu_n300_dual_imu40_t;

/**
 * @brief 初始化调试输出串口（USART0）
 */
void uart_debug_init(void);

/**
 * @brief 初始化 IMU 接收串口（USART2）
 */
void uart_imu_init(void);

/**
 * @brief 主循环中调用：从环形缓冲取数据并解析帧
 */
void imu_process(void);

/**
 * @brief 获取最近一次成功解析的数据
 * @return 1 成功；0 失败（参数为空或尚无有效数据）
 */
int imu_n300_packet120_get_latest(imu_n300_nav_sample_t *out_sample);

/**
 * @brief 获取解析统计信息
 * @return 1 成功；0 失败（参数为空）
 */
int imu_n300_packet120_get_stats(imu_n300_stats_t *out_stats);
int imu_n300_packet120_pop_dual_imu40(imu_n300_dual_imu40_t *out_sample);

#ifdef __cplusplus
}
#endif

#endif /* IMU_N300_PACKET120_H */
