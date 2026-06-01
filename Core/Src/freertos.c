/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "can.h"
#include "remote_control.h"  // DT7遥控器
#include <string.h>

// 外部接收变量
extern volatile uint8_t CAN_RxData[8];
extern volatile uint16_t CAN_RxID;
extern volatile uint8_t CAN_RxFlag;
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
// 电机控制变量
static uint16_t motor_can_id = 0x141;  // 电机CAN ID
static uint8_t motor_running = 0;       // 电机运行状态
static uint8_t motor_enabled = 0;       // 电机使能状态
/* USER CODE END Variables */
/* Definitions for REMOTE_CONTROL */
osThreadId_t REMOTE_CONTROLHandle;
const osThreadAttr_t REMOTE_CONTROL_attributes = {
  .name = "REMOTE_CONTROL",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for CAN_TASK */
osThreadId_t CAN_TASKHandle;
const osThreadAttr_t CAN_TASK_attributes = {
  .name = "CAN_TASK",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
// 电机控制函数声明
void Motor_Stop(void);
void Motor_Enable(void);
void Motor_SetSpeed(int32_t dps);
void Motor_Disable(void);
/* USER CODE END FunctionPrototypes */

void Remote_Task(void *argument);
void Can_Task(void *argument);

/**
  * @brief  电机停止
  */
void Motor_Stop(void)
{
    uint8_t tx_data[8] = {0};
    tx_data[0] = 0x81;  // 停止命令
    CAN_SendMessage(motor_can_id, tx_data, 8);
    motor_running = 0;
}

/**
  * @brief  电机使能
  */
void Motor_Enable(void)
{
    uint8_t tx_data[8] = {0};
    tx_data[0] = 0x88;  // 使能命令
    CAN_SendMessage(motor_can_id, tx_data, 8);
    motor_enabled = 1;
}

/**
  * @brief  电机失能（断电）
  */
void Motor_Disable(void)
{
    Motor_Stop();
    uint8_t tx_data[8] = {0};
    tx_data[0] = 0x80;  // 失能命令
    CAN_SendMessage(motor_can_id, tx_data, 8);
    motor_enabled = 0;
}

/**
  * @brief  设置电机速度
  * @param  dps: 速度（度/秒）
  */
void Motor_SetSpeed(int32_t dps)
{
    uint8_t tx_data[8] = {0};
    int32_t speed_raw = dps * 100;  // 速度编码：dps × 100

    tx_data[0] = 0xA2;  // 速度闭环命令
    tx_data[4] = (uint8_t)(speed_raw & 0xFF);
    tx_data[5] = (uint8_t)((speed_raw >> 8) & 0xFF);
    tx_data[6] = (uint8_t)((speed_raw >> 16) & 0xFF);
    tx_data[7] = (uint8_t)((speed_raw >> 24) & 0xFF);
    CAN_SendMessage(motor_can_id, tx_data, 8);
    motor_running = 1;
}

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of REMOTE_CONTROL */
  REMOTE_CONTROLHandle = osThreadNew(Remote_Task, NULL, &REMOTE_CONTROL_attributes);

  /* creation of CAN_TASK */
  CAN_TASKHandle = osThreadNew(Can_Task, NULL, &CAN_TASK_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_Remote_Task */
/**
  * @brief  遥控器控制任务
  * @note   右拨杆上：电机转动（360dps）
  *         右拨杆中/下：电机停止
  *         遥控器离线：电机断电
  */
/* USER CODE END Header_Remote_Task */
void Remote_Task(void *argument)
{
  /* USER CODE BEGIN Remote_Task */
  // 初始化遥控器
  remote_control_init();

  // 本地状态记录
  uint8_t last_sw_state = 0;      // 0:停止 1:转动
  uint8_t last_rc_online = 0;     // 上一次遥控器在线状态
  uint8_t sw_up_count = 0;        // 连续检测到上档的次数（防抖）

  for(;;)
  {
    uint8_t rc_online = !RC_is_offline();  // 当前遥控器是否在线

    if (!rc_online) {
      // 遥控器离线，无条件强制停止电机并断电
      Motor_Stop();
      Motor_Disable();
      last_sw_state = 0;
      last_rc_online = 0;
      sw_up_count = 0;
    } else {
      // 遥控器刚上线，等待数据稳定
      if (!last_rc_online) {
        osDelay(100);  // 等待100ms让遥控器数据稳定
        sw_up_count = 0;
      }

      // 读取右拨杆状态
      const RC_ctrl_t *rc = get_remote_control_point();
      uint8_t sw_right = rc->rc.s[RC_SW_RIGHT];

      // 数据有效性校验：拨杆值必须是1(上)、2(下)、3(中)
      if (sw_right < 1 || sw_right > 3) {
        // 数据无效，当作离线处理
        Motor_Stop();
        Motor_Disable();
        last_sw_state = 0;
        last_rc_online = 0;
        sw_up_count = 0;
        continue;
      }

      // 防抖：连续3次检测到上档才启动电机
      if (sw_right == RC_SW_UP) {
        if (sw_up_count < 3) sw_up_count++;
      } else {
        sw_up_count = 0;
      }

      // 更新电机状态
      if (sw_up_count >= 3 && last_sw_state != 1) {
        // 连续3次上档，启动电机
        if (!motor_enabled) Motor_Enable();
        Motor_SetSpeed(360);  // 360度/秒
        last_sw_state = 1;
      } else if (sw_up_count == 0 && last_sw_state != 0) {
        // 拨杆离开上档，停止电机
        Motor_Stop();
        last_sw_state = 0;
      }
    }

    last_rc_online = rc_online;  // 记录本次状态
    osDelay(20);  // 50Hz检测频率
  }
  /* USER CODE END Remote_Task */
}

/* USER CODE BEGIN Header_Can_Task */
/**
* @brief CAN通信任务 - 初始化CAN总线并清除电机错误
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Can_Task */
void Can_Task(void *argument)
{
  /* USER CODE BEGIN Can_Task */
  osDelay(100);
  CAN_Start();  // 启动CAN总线
  osDelay(10);

  // 清除电机错误状态
  uint8_t tx_data[8] = {0};
  tx_data[0] = 0x9B;
  CAN_SendMessage(motor_can_id, tx_data, 8);
  osDelay(100);

  // CAN任务空闲，电机控制由Remote_Task负责
  for(;;)
  {
    osDelay(1000);
  }
  /* USER CODE END Can_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

