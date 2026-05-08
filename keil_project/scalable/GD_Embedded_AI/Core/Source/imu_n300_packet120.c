/**
 * @file imu_n300_packet120.c
 * @brief 双N300采集（USART2+USART1）并输出CSV（每行12列：IMU1/IMU2六轴）
 */

#include "imu_n300_packet120.h"

#include <stdio.h>
#include <string.h>
#include "gd32h759i_eval.h"

#define IMU_BAUDRATE                 (921600U)
#define IMU_BUF_SIZE                 (8192U)
#define IMU_DUAL_QUEUE_SIZE          (128U)

/* 1: 每行输出CSV；0: 不输出 */
#define IMU_DUAL_CSV_PRINT_ENABLE    (0U)
/* 1: 启动时输出CSV表头（建议保持开启，便于直接导入Excel/Matlab/Python） */
#define IMU_DUAL_CSV_PRINT_HEADER    (1U)

/* FDILink frame: FC ID LEN SEQ CRC8 CRC16_H CRC16_L PAYLOAD... FD */
#define FDI_SOF                      (0xFCU)
#define FDI_EOF                      (0xFDU)
#define FDI_HDR_SIZE                 (7U)
#define FDI_MAX_PAYLOAD              (255U)
#define FDI_MAX_FRAME                (FDI_HDR_SIZE + FDI_MAX_PAYLOAD + 1U)

/* IMU1: USART2 PB10/PB11 */
#define IMU1_UART_PERIPH             USART2
#define IMU1_UART_CLK                RCU_USART2
#define IMU1_UART_GPIO_PORT          GPIOB
#define IMU1_UART_GPIO_CLK           RCU_GPIOB
#define IMU1_UART_GPIO_AF            GPIO_AF_7
#define IMU1_UART_TX_PIN             GPIO_PIN_10
#define IMU1_UART_RX_PIN             GPIO_PIN_11
#define IMU1_UART_IRQn_VALUE         USART2_IRQn
#define IMU1_UART_IRQHandler         USART2_IRQHandler

/* IMU2: USART1 PA2/PA3（若你板上走线不同，改这组宏） */
#define IMU2_UART_PERIPH             USART1
#define IMU2_UART_CLK                RCU_USART1
#define IMU2_UART_GPIO_PORT          GPIOA
#define IMU2_UART_GPIO_CLK           RCU_GPIOA
#define IMU2_UART_GPIO_AF            GPIO_AF_7
#define IMU2_UART_TX_PIN             GPIO_PIN_2
#define IMU2_UART_RX_PIN             GPIO_PIN_3
#define IMU2_UART_IRQn_VALUE         USART1_IRQn
#define IMU2_UART_IRQHandler         USART1_IRQHandler

typedef struct {
    uint8_t rx_buf[IMU_BUF_SIZE];
    volatile uint16_t w;
    volatile uint16_t r;

    uint8_t frame[FDI_MAX_FRAME];
    uint16_t frame_idx;
    uint16_t expect_len;
    uint8_t in_frame;

    uint32_t rx_bytes;
    uint32_t frame_ok;
    uint32_t frame_bad;
    uint32_t drops;
    uint32_t sof_hits;

    uint8_t seq_imu40;
    float acc_mps2[3];
    float gyr_rps[3];
    int64_t ts_imu40_us;
    uint8_t has_imu40;
    uint8_t new_imu40;
} imu_stream_t;

static imu_stream_t g_imu1;
static imu_stream_t g_imu2;

/* 兼容原接口：latest/sample 仍返回 IMU1（后续可扩展） */
static imu_n300_nav_sample_t g_latest_sample;
static uint8_t g_has_valid_sample = 0U;

static uint8_t g_csv_header_printed = 0U;
static imu_n300_dual_imu40_t g_dual_queue[IMU_DUAL_QUEUE_SIZE];
static uint16_t g_dual_q_w = 0U;
static uint16_t g_dual_q_r = 0U;
static uint32_t g_dual_q_drop = 0U;

static int stream_get_byte(imu_stream_t *s, uint8_t *ch)
{
    if ((s == 0) || (ch == 0)) {
        return 0;
    }
    if (s->r == s->w) {
        return 0;
    }

    *ch = s->rx_buf[s->r];
    s->r = (uint16_t)((s->r + 1U) % IMU_BUF_SIZE);
    return 1;
}

/* 与你当前协议匹配的 CRC8（等价 CRC8Table，init=0） */
static uint8_t crc8_table_equiv(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00U;
    uint16_t i;
    uint8_t j;

    for (i = 0U; i < len; ++i) {
        crc ^= data[i];
        for (j = 0U; j < 8U; ++j) {
            if ((crc & 0x01U) != 0U) {
                crc = (uint8_t)((crc >> 1U) ^ 0x8CU);
            } else {
                crc >>= 1U;
            }
        }
    }

    return crc;
}

/* CRC16-CCITT, poly=0x1021, init=0x0000 */
static uint16_t crc16_ccitt_init0(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0x0000U;
    uint16_t i;
    uint8_t j;

    for (i = 0U; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8U;
        for (j = 0U; j < 8U; ++j) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1U) ^ 0x1021U);
            } else {
                crc <<= 1U;
            }
        }
    }

    return crc;
}

static float le_f32(const uint8_t *p)
{
    union {
        uint8_t b[4];
        float f;
    } u;

    u.b[0] = p[0];
    u.b[1] = p[1];
    u.b[2] = p[2];
    u.b[3] = p[3];
    return u.f;
}

static int64_t le_i64(const uint8_t *p)
{
    int64_t v = 0;
    uint8_t i;

    for (i = 0U; i < 8U; ++i) {
        v |= ((int64_t)p[i]) << (8U * i);
    }

    return v;
}

static void dual_queue_push(const imu_n300_dual_imu40_t *sample)
{
    uint16_t next;
    if (sample == 0) {
        return;
    }

    next = (uint16_t)((g_dual_q_w + 1U) % IMU_DUAL_QUEUE_SIZE);
    if (next == g_dual_q_r) {
        g_dual_q_drop++;
        return;
    }

    g_dual_queue[g_dual_q_w] = *sample;
    g_dual_q_w = next;
}

static void maybe_print_csv_row(void)
{
    if ((g_imu1.new_imu40 != 0U) && (g_imu2.new_imu40 != 0U)) {
        imu_n300_dual_imu40_t sample;
        sample.seq1 = g_imu1.seq_imu40;
        sample.seq2 = g_imu2.seq_imu40;
        sample.imu1_acc_mps2[0] = g_imu1.acc_mps2[0];
        sample.imu1_acc_mps2[1] = g_imu1.acc_mps2[1];
        sample.imu1_acc_mps2[2] = g_imu1.acc_mps2[2];
        sample.imu1_gyr_rps[0] = g_imu1.gyr_rps[0];
        sample.imu1_gyr_rps[1] = g_imu1.gyr_rps[1];
        sample.imu1_gyr_rps[2] = g_imu1.gyr_rps[2];
        sample.imu2_acc_mps2[0] = g_imu2.acc_mps2[0];
        sample.imu2_acc_mps2[1] = g_imu2.acc_mps2[1];
        sample.imu2_acc_mps2[2] = g_imu2.acc_mps2[2];
        sample.imu2_gyr_rps[0] = g_imu2.gyr_rps[0];
        sample.imu2_gyr_rps[1] = g_imu2.gyr_rps[1];
        sample.imu2_gyr_rps[2] = g_imu2.gyr_rps[2];
        dual_queue_push(&sample);

#if IMU_DUAL_CSV_PRINT_ENABLE
        /*
         * CSV每行12列，列定义如下（前6列IMU1，后6列IMU2）：
         * 1) imu1_ax: IMU1 X轴加速度，单位 m/s^2
         * 2) imu1_ay: IMU1 Y轴加速度，单位 m/s^2
         * 3) imu1_az: IMU1 Z轴加速度，单位 m/s^2
         * 4) imu1_gx: IMU1 X轴角速度，单位 rad/s
         * 5) imu1_gy: IMU1 Y轴角速度，单位 rad/s
         * 6) imu1_gz: IMU1 Z轴角速度，单位 rad/s
         * 7) imu2_ax: IMU2 X轴加速度，单位 m/s^2
         * 8) imu2_ay: IMU2 Y轴加速度，单位 m/s^2
         * 9) imu2_az: IMU2 Z轴加速度，单位 m/s^2
         * 10) imu2_gx: IMU2 X轴角速度，单位 rad/s
         * 11) imu2_gy: IMU2 Y轴角速度，单位 rad/s
         * 12) imu2_gz: IMU2 Z轴角速度，单位 rad/s
         */
        printf("%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\r\n",
               (double)g_imu1.acc_mps2[0], (double)g_imu1.acc_mps2[1], (double)g_imu1.acc_mps2[2],
               (double)g_imu1.gyr_rps[0],  (double)g_imu1.gyr_rps[1],  (double)g_imu1.gyr_rps[2],
               (double)g_imu2.acc_mps2[0], (double)g_imu2.acc_mps2[1], (double)g_imu2.acc_mps2[2],
               (double)g_imu2.gyr_rps[0],  (double)g_imu2.gyr_rps[1],  (double)g_imu2.gyr_rps[2]);
#endif

        g_imu1.new_imu40 = 0U;
        g_imu2.new_imu40 = 0U;
    }
}

static void handle_frame(imu_stream_t *s, uint8_t imu_id, const uint8_t *frm, uint16_t frm_len)
{
    uint8_t cmd;
    uint8_t len;
    uint8_t seq;
    uint8_t crc8_rx;
    uint8_t crc8_calc;
    uint16_t crc16_rx;
    uint16_t crc16_calc;
    const uint8_t *payload;

    if ((s == 0) || (frm == 0) || (frm_len < (FDI_HDR_SIZE + 1U))) {
        if (s != 0) {
            s->frame_bad++;
        }
        return;
    }

    cmd = frm[1];
    len = frm[2];
    seq = frm[3];
    crc8_rx = frm[4];
    crc16_rx = (uint16_t)((uint16_t)frm[5] << 8U) | frm[6];
    payload = &frm[7];

    crc8_calc = crc8_table_equiv(&frm[0], 4U);            /* FC+ID+LEN+SEQ */
    crc16_calc = crc16_ccitt_init0(payload, len);         /* payload */

    if ((crc8_calc != crc8_rx) || (crc16_calc != crc16_rx)) {
        s->frame_bad++;
        return;
    }

    s->frame_ok++;

    if ((cmd == 0x40U) && (len >= 24U)) {
        s->seq_imu40 = seq;
        s->gyr_rps[0] = le_f32(&payload[0]);
        s->gyr_rps[1] = le_f32(&payload[4]);
        s->gyr_rps[2] = le_f32(&payload[8]);
        s->acc_mps2[0] = le_f32(&payload[12]);
        s->acc_mps2[1] = le_f32(&payload[16]);
        s->acc_mps2[2] = le_f32(&payload[20]);
        s->has_imu40 = 1U;
        s->new_imu40 = 1U;

        if (len >= 56U) {
            s->ts_imu40_us = le_i64(&payload[48]);
        }

        if (imu_id == 1U) {
            g_latest_sample.has_imu40 = 1U;
            g_latest_sample.seq_imu40 = s->seq_imu40;
            g_latest_sample.gyr_rps[0] = s->gyr_rps[0];
            g_latest_sample.gyr_rps[1] = s->gyr_rps[1];
            g_latest_sample.gyr_rps[2] = s->gyr_rps[2];
            g_latest_sample.acc_mps2[0] = s->acc_mps2[0];
            g_latest_sample.acc_mps2[1] = s->acc_mps2[1];
            g_latest_sample.acc_mps2[2] = s->acc_mps2[2];
            g_latest_sample.ts_imu40_us = s->ts_imu40_us;
            g_has_valid_sample = 1U;
        }

        maybe_print_csv_row();
    }
}

static void feed_byte(imu_stream_t *s, uint8_t imu_id, uint8_t b)
{
    if (s->in_frame == 0U) {
        if (b == FDI_SOF) {
            s->sof_hits++;
            s->in_frame = 1U;
            s->frame_idx = 0U;
            s->expect_len = 0U;
            s->frame[s->frame_idx++] = b;
        }
        return;
    }

    if (s->frame_idx >= FDI_MAX_FRAME) {
        s->in_frame = 0U;
        s->frame_idx = 0U;
        s->drops++;
        return;
    }

    s->frame[s->frame_idx++] = b;

    if (s->frame_idx == 3U) {
        uint8_t payload_len = s->frame[2];
        if (payload_len > FDI_MAX_PAYLOAD) {
            s->in_frame = 0U;
            s->frame_idx = 0U;
            s->drops++;
            return;
        }
        s->expect_len = (uint16_t)(FDI_HDR_SIZE + payload_len + 1U);
    }

    if ((s->expect_len == 0U) || (s->frame_idx < s->expect_len)) {
        return;
    }

    if (s->frame[s->expect_len - 1U] == FDI_EOF) {
        handle_frame(s, imu_id, s->frame, s->expect_len);
    } else {
        s->frame_bad++;
    }

    s->in_frame = 0U;
    s->frame_idx = 0U;
    s->expect_len = 0U;
}

static void imu_uart_hw_init(uint32_t periph,
                             rcu_periph_enum uart_clk,
                             uint32_t gpio_port,
                             rcu_periph_enum gpio_clk,
                             uint32_t gpio_af,
                             uint32_t tx_pin,
                             uint32_t rx_pin,
                             IRQn_Type irqn)
{
    rcu_periph_clock_enable(gpio_clk);
    rcu_periph_clock_enable(uart_clk);

    gpio_af_set(gpio_port, gpio_af, tx_pin | rx_pin);
    gpio_mode_set(gpio_port, GPIO_MODE_AF, GPIO_PUPD_PULLUP, tx_pin | rx_pin);
    gpio_output_options_set(gpio_port, GPIO_OTYPE_PP, GPIO_OSPEED_100_220MHZ, tx_pin | rx_pin);

    usart_deinit(periph);
    usart_baudrate_set(periph, IMU_BAUDRATE);
    usart_receive_config(periph, USART_RECEIVE_ENABLE);
    usart_transmit_config(periph, USART_TRANSMIT_ENABLE);
    usart_interrupt_enable(periph, USART_INT_RBNE);
    nvic_irq_enable(irqn, 2U, 0U);
    usart_enable(periph);
}

void uart_debug_init(void)
{
    gd_eval_com_init(EVAL_COM);
}

void uart_imu_init(void)
{
    memset(&g_imu1, 0, sizeof(g_imu1));
    memset(&g_imu2, 0, sizeof(g_imu2));
    memset(&g_latest_sample, 0, sizeof(g_latest_sample));
    memset(g_dual_queue, 0, sizeof(g_dual_queue));
    g_has_valid_sample = 0U;
    g_dual_q_w = 0U;
    g_dual_q_r = 0U;
    g_dual_q_drop = 0U;

    imu_uart_hw_init(IMU1_UART_PERIPH,
                     IMU1_UART_CLK,
                     IMU1_UART_GPIO_PORT,
                     IMU1_UART_GPIO_CLK,
                     IMU1_UART_GPIO_AF,
                     IMU1_UART_TX_PIN,
                     IMU1_UART_RX_PIN,
                     IMU1_UART_IRQn_VALUE);

    imu_uart_hw_init(IMU2_UART_PERIPH,
                     IMU2_UART_CLK,
                     IMU2_UART_GPIO_PORT,
                     IMU2_UART_GPIO_CLK,
                     IMU2_UART_GPIO_AF,
                     IMU2_UART_TX_PIN,
                     IMU2_UART_RX_PIN,
                     IMU2_UART_IRQn_VALUE);

#if IMU_DUAL_CSV_PRINT_ENABLE && IMU_DUAL_CSV_PRINT_HEADER
    /*
     * CSV导出说明：
     * 1. 打开GD32调试串口（USART0/EVAL_COM，对应你电脑上的串口号）。
     * 2. 串口工具勾选“保存接收数据到文件/日志”，文件名用 .csv 后缀。
     * 3. 上电后先收到下面这行表头，再持续收到每帧数据行。
     * 4. 停止保存后即可得到标准CSV文件（逗号分隔，可直接用Excel打开）。
     */
    if (g_csv_header_printed == 0U) {
        printf("imu1_ax,imu1_ay,imu1_az,imu1_gx,imu1_gy,imu1_gz,imu2_ax,imu2_ay,imu2_az,imu2_gx,imu2_gy,imu2_gz\r\n");
        g_csv_header_printed = 1U;
    }
#endif
}

void imu_process(void)
{
    uint8_t ch;

    while (stream_get_byte(&g_imu1, &ch)) {
        feed_byte(&g_imu1, 1U, ch);
    }

    while (stream_get_byte(&g_imu2, &ch)) {
        feed_byte(&g_imu2, 2U, ch);
    }
}

int imu_n300_packet120_get_latest(imu_n300_nav_sample_t *out_sample)
{
    if (out_sample == 0) {
        return 0;
    }
    if (g_has_valid_sample == 0U) {
        return 0;
    }

    *out_sample = g_latest_sample;
    return 1;
}

int imu_n300_packet120_get_stats(imu_n300_stats_t *out_stats)
{
    if (out_stats == 0) {
        return 0;
    }

    out_stats->rx_bytes = g_imu1.rx_bytes + g_imu2.rx_bytes;
    out_stats->frame_ok = g_imu1.frame_ok + g_imu2.frame_ok;
    out_stats->frame_bad = g_imu1.frame_bad + g_imu2.frame_bad;
    out_stats->compat_ok = 0U;
    out_stats->sof_hits = g_imu1.sof_hits + g_imu2.sof_hits;
    out_stats->drops = g_imu1.drops + g_imu2.drops + g_dual_q_drop;
    return 1;
}

int imu_n300_packet120_pop_dual_imu40(imu_n300_dual_imu40_t *out_sample)
{
    if (out_sample == 0) {
        return 0;
    }
    if (g_dual_q_r == g_dual_q_w) {
        return 0;
    }

    *out_sample = g_dual_queue[g_dual_q_r];
    g_dual_q_r = (uint16_t)((g_dual_q_r + 1U) % IMU_DUAL_QUEUE_SIZE);
    return 1;
}

void IMU1_UART_IRQHandler(void)
{
    if (RESET != usart_interrupt_flag_get(IMU1_UART_PERIPH, USART_INT_FLAG_RBNE)) {
        uint8_t ch = (uint8_t)usart_data_receive(IMU1_UART_PERIPH);
        uint16_t next = (uint16_t)((g_imu1.w + 1U) % IMU_BUF_SIZE);
        g_imu1.rx_bytes++;

        if (next != g_imu1.r) {
            g_imu1.rx_buf[g_imu1.w] = ch;
            g_imu1.w = next;
        } else {
            g_imu1.drops++;
        }
    }
}

void IMU2_UART_IRQHandler(void)
{
    if (RESET != usart_interrupt_flag_get(IMU2_UART_PERIPH, USART_INT_FLAG_RBNE)) {
        uint8_t ch = (uint8_t)usart_data_receive(IMU2_UART_PERIPH);
        uint16_t next = (uint16_t)((g_imu2.w + 1U) % IMU_BUF_SIZE);
        g_imu2.rx_bytes++;

        if (next != g_imu2.r) {
            g_imu2.rx_buf[g_imu2.w] = ch;
            g_imu2.w = next;
        } else {
            g_imu2.drops++;
        }
    }
}
