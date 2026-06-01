/**
  * @file       bsp_rc.h
  * @brief      DT7遥控器底层驱动 - 串口3 DMA接收
  */

#ifndef BSP_RC_H
#define BSP_RC_H

#include "main.h"

// 初始化遥控器DMA接收
void RC_Init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num);

// 重启遥控器DMA接收（掉线恢复用）
void RC_restart(uint16_t dma_buf_num);

#endif /* BSP_RC_H */
