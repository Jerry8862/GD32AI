/*!
    \file    main.c
    \brief    
    
    \version  
*/

/*
    Copyright (c) 2023, GigaDevice Semiconductor Inc.

    Redistribution and use in source and binary forms, with or without modification, 
are permitted provided that the following conditions are met:

    1. Redistributions of source code must retain the above copyright notice, this 
       list of conditions and the following disclaimer.
    2. Redistributions in binary form must reproduce the above copyright notice, 
       this list of conditions and the following disclaimer in the documentation 
       and/or other materials provided with the distribution.
    3. Neither the name of the copyright holder nor the names of its contributors 
       may be used to endorse or promote products derived from this software without 
       specific prior written permission.

    THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" 
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED 
WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. 
IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, 
INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT 
NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR 
PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, 
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) 
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY 
OF SUCH DAMAGE.
*/

#include <stdio.h>
#include <string.h>
#include "gd32h759i_eval.h"
#include "gd_nn_interface.h"
#include "nn_model_configure.h"
#include "nn_model_benchmark.h"
#include "imu_n300_packet120.h"

void mpu_config(void);
/* 1: 运行双IMU CSV采集；0: 运行原NN流程 */
#define IMU_N300_FUSION_DEMO     (1U)
#define IMU_FEATURES_PER_FRAME   (12U)

/* input and output code */
/* 注意：不要把滑窗输入放在 static_buffer_peak 上。
 * static_buffer_peak 也是模型中间层/输出工作内存，invoke 后会被覆盖，
 * 造成下一次滑窗输入被污染并引发输出发散。 */
static float g_model_input_buf[INPUT_SIZE];
float* input_data = g_model_input_buf;  
float* output_data_ptr[1];  
    
/* nn_report init macro */
#define nn_report_init(nn_report, clock, m_name, opera_name) \
    nn_report.core_clock = clock;\
    nn_report.model_name = m_name;\
    nn_report.operator_name = (char**)opera_name;\

/* model reporter instance, if need invoke two models, please create two nn_report*/
nn_model_report_struct nn_report;

/* gd model_paras_array_dict arr, if need invoke two models, please create two buf*/
nn_uint8 model_paras_array_info_buf[8];

/* gd model_paras_array addr and model_paras_data addr */
const nn_uint8* model_paras_array_and_data[2] = {model_paras_arr, model_paras_data};

/* benchmark struct instance */
#if defined (BENCHMARK)
    static  nn_benchmark benchmark;                         
#endif

/* model parameters struct */
static nn_model imu_error_scalable_window; 

#define nn_model_struct_init(m_struct)\
    m_struct.user_input = input_data;\
    m_struct.user_input_size = INPUT_SIZE * INPUT_TYPE_SIZE;\
    m_struct.user_output = (void**)output_data_ptr;\
    m_struct.user_output_size = OUTPUT_SIZE * OUTPUT_TYPE_SIZE;\
    \
    m_struct.operators_cb_array = func_cb_arr;\
    m_struct.model_paras_array = (const nn_uint8*)model_paras_array_and_data;\
    m_struct.model_paras_array_dict = model_paras_array_info_buf;\
    m_struct.report_ptr = &nn_report; 

/*!
    \brief      main function
    \param[in]  none
    \param[out] none
    \retval     none
*/
int main(void)
{
    /* error_record */
    error_type ret_error = ok;
#if defined(GD32H7XX) || defined(GD32H77D) || defined(GD32H77E)
    /* Enable I-Cache */
    SCB_EnableICache();
    /* Enable D-Cache */
    SCB_EnableDCache();
#endif
    /* systick */
    systick_config();
    /* mpu_config */
    mpu_config();

#if IMU_N300_FUSION_DEMO
    uint32_t frames_in_window = 0U;
    const uint32_t window_frames = (INPUT_SIZE / IMU_FEATURES_PER_FRAME);
    imu_n300_dual_imu40_t dual_sample;

    /* 先打开调试串口，确保任何后续错误都能打印出来 */
    uart_debug_init();
    printf("\r\n[BOOT] IMU fusion demo booting...\r\n");

    if ((INPUT_SIZE % IMU_FEATURES_PER_FRAME) != 0U) {
        printf("input size mismatch: INPUT_SIZE=%u not multiple of %u\r\n",
               (unsigned int)INPUT_SIZE,
               (unsigned int)IMU_FEATURES_PER_FRAME);
        while (1) {
        }
    }

    nn_model_struct_init(imu_error_scalable_window);
    ret_error = nn_model_init(&imu_error_scalable_window);
    if(ret_error != ok) {
        printf("init error: %d\r\n", ret_error);
        return -1;
    }

    nn_report_init(nn_report, SystemCoreClock, model_name, operator_name);
    uart_imu_init();
    printf("\r\n[FUSION] dual-IMU window=%u frame, input=%u\r\n",
           (unsigned int)window_frames,
           (unsigned int)INPUT_SIZE);

    while(1) {
        imu_process();
        while (imu_n300_packet120_pop_dual_imu40(&dual_sample)) {
            uint32_t base;

            if (frames_in_window < window_frames) {
                base = frames_in_window * IMU_FEATURES_PER_FRAME;
                frames_in_window++;
            } else {
                memmove(&input_data[0],
                        &input_data[IMU_FEATURES_PER_FRAME],
                        (INPUT_SIZE - IMU_FEATURES_PER_FRAME) * sizeof(float));
                base = INPUT_SIZE - IMU_FEATURES_PER_FRAME;
            }

            input_data[base + 0U]  = dual_sample.imu1_acc_mps2[0];
            input_data[base + 1U]  = dual_sample.imu1_acc_mps2[1];
            input_data[base + 2U]  = dual_sample.imu1_acc_mps2[2];
            input_data[base + 3U]  = dual_sample.imu1_gyr_rps[0];
            input_data[base + 4U]  = dual_sample.imu1_gyr_rps[1];
            input_data[base + 5U]  = dual_sample.imu1_gyr_rps[2];
            input_data[base + 6U]  = dual_sample.imu2_acc_mps2[0];
            input_data[base + 7U]  = dual_sample.imu2_acc_mps2[1];
            input_data[base + 8U]  = dual_sample.imu2_acc_mps2[2];
            input_data[base + 9U]  = dual_sample.imu2_gyr_rps[0];
            input_data[base + 10U] = dual_sample.imu2_gyr_rps[1];
            input_data[base + 11U] = dual_sample.imu2_gyr_rps[2];

            if (frames_in_window >= window_frames) {
                ret_error = nn_model_invoke(&imu_error_scalable_window);
                if (ret_error == ok) {
                    float *out = output_data_ptr[0];
                    printf("OUT,%f,%f,%f,%f,%f,%f\r\n",
                           (double)out[0], (double)out[1], (double)out[2],
                           (double)out[3], (double)out[4], (double)out[5]);
                } else {
                    printf("invoke error: %d\r\n", ret_error);
                }
            }
        }
    }
#else
    
    /* model init */
    nn_model_struct_init(imu_error_scalable_window);
    ret_error = nn_model_init(&imu_error_scalable_window);
    if(ret_error != ok) {
        printf("init error: %d\n", ret_error);
        return -1;
    }

    /* report init */
    nn_report_init(nn_report, SystemCoreClock, model_name, operator_name);

    /* MCU Benchmark with PC */
    #if defined (BENCHMARK)

        benchmark_state state = benchmark_ok;
        
        /* init benchmark from up software */
        state = nn_benchmark_init(&benchmark); 
            
        /* run benchmark, receive data from PC */
        state = nn_benchmark_start(&benchmark, &imu_error_scalable_window);

        if(state != benchmark_ok) {
            return -1;
        }

    /* regular invoke step */
    #else

        int i, j;
        /* uart init */
        gd_eval_com_init(EVAL_COM);

        for (i = 0; i < 10; i ++){
            
            /* fill input */
            for (j = 0; j < INPUT_SIZE; j++) {
                input_data[j] = 1;
            }
            
            /* model invoke and speed test */
            ret_error = nn_model_invoke(&imu_error_scalable_window);

            /* users get out buf ptr by output_data_ptr[0] */
            
            /* users process out data by output_data_ptr[0][0], output_data_ptr[0][1].... */

            /* printf report */
            gd_nn_report_printf(imu_error_scalable_window.report_ptr);

        }

    #endif

    while(1) {
    
    }
#endif

}

/*!
    \brief      mpu config function
    \param[in]  none
    \param[out] none
    \retval     none
*/
void mpu_config(void)
{
    mpu_region_init_struct mpu_init_struct;
    mpu_region_struct_para_init(&mpu_init_struct);

    /* disable the MPU */
    ARM_MPU_Disable();
    ARM_MPU_SetRegion(0, 0);

    /* configure the MPU attributes for the entire 4GB area, Reserved, no access */
    /* This configuration is highly recommended to prevent Speculative Prefetching of external memory, 
       which may cause CPU read locks and even system errors */
    mpu_init_struct.region_base_address  = 0x0;
    mpu_init_struct.region_size          = MPU_REGION_SIZE_4GB;
    mpu_init_struct.access_permission    = MPU_AP_NO_ACCESS;
    mpu_init_struct.access_bufferable    = MPU_ACCESS_NON_BUFFERABLE;
    mpu_init_struct.access_cacheable     = MPU_ACCESS_NON_CACHEABLE;
    mpu_init_struct.access_shareable     = MPU_ACCESS_SHAREABLE;
    mpu_init_struct.region_number        = MPU_REGION_NUMBER0;
    mpu_init_struct.subregion_disable    = 0x87;
    mpu_init_struct.instruction_exec     = MPU_INSTRUCTION_EXEC_NOT_PERMIT;
    mpu_init_struct.tex_type             = MPU_TEX_TYPE0;
    mpu_region_config(&mpu_init_struct);
    mpu_region_enable();

    /* enable the MPU */
    ARM_MPU_Enable(MPU_MODE_PRIV_DEFAULT);
}

/* retarget the C library printf function to the USART */
int fputc(int ch, FILE *f)
{
    usart_data_transmit(EVAL_COM, (uint8_t)ch);
    while(RESET == usart_flag_get(EVAL_COM, USART_FLAG_TBE));
    return ch;
}
