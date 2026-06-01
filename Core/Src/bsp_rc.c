/**
  * @file       bsp_rc.c
  * @brief      DT7遥控器底层驱动 - 串口3 DMA双缓冲接收
  * @note       配置USART3 DMA双缓冲模式，用于接收SBUS协议数据
  */

#include "bsp_rc.h"

extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart3_rx;

/**
  * @brief  初始化遥控器DMA双缓冲接收
  * @param  rx1_buf: 缓冲区1地址
  * @param  rx2_buf: 缓冲区2地址
  * @param  dma_buf_num: 每个缓冲区大小
  */
void RC_Init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{
    // 使能串口DMA接收
    SET_BIT(huart3.Instance->CR3, USART_CR3_DMAR);

    // 使能空闲中断
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);

    // 配置DMA双缓冲
    __HAL_DMA_DISABLE(&hdma_usart3_rx);
    while(hdma_usart3_rx.Instance->CR & DMA_SxCR_EN);

    hdma_usart3_rx.Instance->PAR = (uint32_t)&(USART3->DR);
    hdma_usart3_rx.Instance->M0AR = (uint32_t)(rx1_buf);
    hdma_usart3_rx.Instance->M1AR = (uint32_t)(rx2_buf);
    hdma_usart3_rx.Instance->NDTR = dma_buf_num;

    // 使能双缓冲模式
    SET_BIT(hdma_usart3_rx.Instance->CR, DMA_SxCR_DBM);
    __HAL_DMA_ENABLE(&hdma_usart3_rx);
}

/**
  * @brief  重启遥控器DMA接收（用于掉线恢复）
  * @param  dma_buf_num: 缓冲区大小
  */
void RC_restart(uint16_t dma_buf_num)
{
    __HAL_UART_DISABLE(&huart3);
    __HAL_DMA_DISABLE(&hdma_usart3_rx);
    hdma_usart3_rx.Instance->NDTR = dma_buf_num;
    __HAL_DMA_ENABLE(&hdma_usart3_rx);
    __HAL_UART_ENABLE(&huart3);
}
