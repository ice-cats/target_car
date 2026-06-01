/**
  * @file       remote_control.h
  * @brief      DT7遥控器数据解析与状态管理
  */

#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

#include <stdbool.h>
#include "main.h"

/* ----------------------- 常量定义 ----------------------- */
#define SBUS_RX_BUF_NUM     36u     // DMA缓冲区大小
#define RC_FRAME_LENGTH     18u     // DT7帧长度

// 通道值范围
#define RC_CH_VALUE_OFFSET  1024u   // 通道中值
#define RC_CH_VALUE_MAX     1684u   // 通道最大值
#define RC_CH_VALUE_MIN     364u    // 通道最小值

// 掉线检测阈值
#define RC_LOST_TIME        50      // ms，超过此时间无数据认为掉线

/* ----------------------- 拨杆定义 ----------------------- */
#define RC_SW_UP    1
#define RC_SW_MID   3
#define RC_SW_DOWN  2

#define RC_SW_LEFT  1
#define RC_SW_RIGHT 0

/* ----------------------- 数据结构 ----------------------- */
typedef struct {
    struct {
        int16_t ch[5];  // 通道0-4：右水平、右垂直、左水平、左垂直、滚轮
        char s[2];      // 拨杆：0-右，1-左
    } rc;
} RC_ctrl_t;

/* ----------------------- 函数声明 ----------------------- */

// 初始化遥控器
void remote_control_init(void);

// 获取遥控器数据指针
const RC_ctrl_t *get_remote_control_point(void);

// 判断遥控器是否离线
bool RC_is_offline(void);

// 串口3中断处理函数（在stm32f4xx_it.c中调用）
void RC_UART_IRQHandler(void);

#endif /* REMOTE_CONTROL_H */
