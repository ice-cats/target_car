/**
  * @file       remote_control.c
  * @brief      DT7遥控器数据解析
  * @note       通过串口3空闲中断+DMA双缓冲接收SBUS数据
  */

#include "remote_control.h"
#include "bsp_rc.h"
#include <string.h>

extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart3_rx;

/* ----------------------- 私有变量 ----------------------- */
static RC_ctrl_t rc_ctrl;                           // 遥控器数据
static uint8_t sbus_rx_buf[2][SBUS_RX_BUF_NUM];    // DMA双缓冲
static uint32_t last_receive_time = 0;              // 上次接收时间
static uint32_t receive_count = 0;                  // 连续接收计数

/* ----------------------- 私有函数 ----------------------- */

/**
  * @brief  解析DT7遥控器SBUS数据
  * @param  sbus_buf: 原始数据指针（18字节）
  * @param  rc_ctrl: 输出结构体指针
  */
static void sbus_to_rc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl)
{
    if (sbus_buf == NULL || rc_ctrl == NULL) return;

    // 解析通道数据（11bit per channel）
    rc_ctrl->rc.ch[0] = (sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff;
    rc_ctrl->rc.ch[1] = ((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff;
    rc_ctrl->rc.ch[2] = ((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff;
    rc_ctrl->rc.ch[3] = ((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff;

    // 解析拨杆（2bit per switch）
    rc_ctrl->rc.s[0] = ((sbus_buf[5] >> 4) & 0x0003);
    rc_ctrl->rc.s[1] = ((sbus_buf[5] >> 4) & 0x000C) >> 2;

    // 解析滚轮
    rc_ctrl->rc.ch[4] = sbus_buf[16] | (sbus_buf[17] << 8);

    // 减去中值，得到 -660 ~ +660 范围
    rc_ctrl->rc.ch[0] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[1] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[2] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[3] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[4] -= RC_CH_VALUE_OFFSET;
}

/* ----------------------- 公有函数 ----------------------- */

/**
  * @brief  初始化遥控器
  */
void remote_control_init(void)
{
    memset(&rc_ctrl, 0, sizeof(rc_ctrl));
    RC_Init(sbus_rx_buf[0], sbus_rx_buf[1], SBUS_RX_BUF_NUM);
}

/**
  * @brief  获取遥控器数据指针
  * @retval 遥控器数据结构体指针
  */
const RC_ctrl_t *get_remote_control_point(void)
{
    return &rc_ctrl;
}

/**
  * @brief  判断遥控器是否离线
  * @retval true:离线 false:在线
  */
bool RC_is_offline(void)
{
    // 超过RC_LOST_TIME时间没有收到数据，认为离线
    return (HAL_GetTick() - last_receive_time > RC_LOST_TIME);
}

/**
  * @brief  串口3中断处理（空闲中断 + DMA双缓冲切换）
  * @note   在stm32f4xx_it.c的USART3_IRQHandler中调用
  */
void RC_UART_IRQHandler(void)
{
    if (huart3.Instance->SR & UART_FLAG_RXNE) {
        __HAL_UART_CLEAR_PEFLAG(&huart3);
    }
    else if (USART3->SR & UART_FLAG_IDLE) {
        static uint16_t this_time_rx_len = 0;
        __HAL_UART_CLEAR_PEFLAG(&huart3);

        uint32_t now = HAL_GetTick();

        // 根据DMA当前缓冲区处理数据
        if ((hdma_usart3_rx.Instance->CR & DMA_SxCR_CT) == RESET) {
            // 当前使用缓冲区0
            __HAL_DMA_DISABLE(&hdma_usart3_rx);
            this_time_rx_len = SBUS_RX_BUF_NUM - hdma_usart3_rx.Instance->NDTR;
            hdma_usart3_rx.Instance->NDTR = SBUS_RX_BUF_NUM;
            hdma_usart3_rx.Instance->CR |= DMA_SxCR_CT;  // 切换到缓冲区1
            __HAL_DMA_ENABLE(&hdma_usart3_rx);

            if (this_time_rx_len == RC_FRAME_LENGTH) {
                sbus_to_rc(sbus_rx_buf[0], &rc_ctrl);
                // 记录接收时间
                if (now - last_receive_time > RC_LOST_TIME) receive_count = 0;
                receive_count++;
                last_receive_time = now;
            }
        } else {
            // 当前使用缓冲区1
            __HAL_DMA_DISABLE(&hdma_usart3_rx);
            this_time_rx_len = SBUS_RX_BUF_NUM - hdma_usart3_rx.Instance->NDTR;
            hdma_usart3_rx.Instance->NDTR = SBUS_RX_BUF_NUM;
            DMA1_Stream1->CR &= ~(DMA_SxCR_CT);  // 切换到缓冲区0
            __HAL_DMA_ENABLE(&hdma_usart3_rx);

            if (this_time_rx_len == RC_FRAME_LENGTH) {
                sbus_to_rc(sbus_rx_buf[1], &rc_ctrl);
                // 记录接收时间
                if (now - last_receive_time > RC_LOST_TIME) receive_count = 0;
                receive_count++;
                last_receive_time = now;
            }
        }
    }
}
