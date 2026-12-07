#include "key.h"

#include "foc.h"
#include "main.h"
#include "pid.h"
#include "tim.h"

static uint8_t motor_enable = 0;       // 电机启停状态：0-停止，1-使能
static uint8_t last_motor_enable = 0;  // 上一次的电机启停状态，用于检测状态变化

/**
 * @brief 非阻塞按键扫描状态机，置于 main 的 while(1) 中调用
 */
void Key_Scan_NonBlocking(void) {
  static KeyState_e state = KEY_IDLE;
  static uint32_t press_time = 0;

  // 读取当前物理引脚电平（假设带上拉，按下为 0）
  GPIO_PinState pin_state = HAL_GPIO_ReadPin(SW3_GPIO_Port, SW3_Pin);

  switch (state) {
    case KEY_IDLE:
      if (pin_state == GPIO_PIN_SET)  // 检测到按下动作
      {
        press_time = HAL_GetTick();  // 记录触发时间戳
        state = KEY_DEBOUNCE;
      }
      break;

    case KEY_DEBOUNCE:
      if (pin_state == GPIO_PIN_SET) {
        // 消抖时间达到
        if ((HAL_GetTick() - press_time) >= KEY_DEBOUNCE_TIME) {
          // 确认有效触发，翻转电机启停状态 (0 <-> 1)
          motor_enable = !motor_enable;
          state = KEY_WAIT_RELEASE;  // 转入松手检测
        }
      } else {
        // 消抖期内引脚变高，属于毛刺抖动，复位状态
        state = KEY_IDLE;
      }
      break;

    case KEY_WAIT_RELEASE:
      if (pin_state == GPIO_PIN_RESET)  
      {
        state = KEY_IDLE;
      }
      break;

    default:
      state = KEY_IDLE;
      break;
  }

  if (motor_enable == last_motor_enable) return;

  if (motor_enable) {
    TIM1->BDTR |= TIM_BDTR_MOE;  // 使能主输出
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
  } else {
    TIM1->BDTR &= ~TIM_BDTR_MOE;  // 禁止主输出
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
  }

  PID_Reset();  // 重置 PID 控制器，防止积分累积导致的电机抖动
  last_motor_enable = motor_enable;  // 更新上一次的电机启停状态
}

/**
 * @brief 获取当前电机使能标志位
 * @return 0: 停止, 1: 运行
 */
uint8_t Key_GetMotorEnableState(void) { return motor_enable; }
