#include "key.h"

#include "foc.h"
#include "main.h"
#include "tim.h"

static uint8_t motor_enable = 0;  // 电机启停状态：0-停止，1-使能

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
      if (pin_state == GPIO_PIN_RESET)  // 检测到按下动作
      {
        press_time = HAL_GetTick();  // 记录触发时间戳
        state = KEY_DEBOUNCE;
      }
      break;

    case KEY_DEBOUNCE:
      if (pin_state == GPIO_PIN_RESET) {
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
      if (pin_state == GPIO_PIN_SET)  // 松手恢复高电平
      {
        state = KEY_IDLE;
      }
      break;

    default:
      state = KEY_IDLE;
      break;
  }

#if FOC == SVPWM_MODE

  motor_enable
      ? (HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET),
         voltage_dq.Vq = 0.0f,
         voltage_dq.Vd = 0.0f)  // 电机使能时 LED 熄灭，电机停止时 LED 点亮
      : (HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET),
         voltage_dq.Vq = 1.0f);  // 电机使能时 LED 熄灭，电机停止时 LED 点亮

#elif FOC == BLDC_MODE
  motor_enable ? (HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET),
                  six_step_control.duty = 0.0f)
               : (HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET),
                  six_step_control.duty =
                      0.3f);  // 电机使能时 LED 熄灭，电机停止时 LED 点亮

#endif
}

/**
 * @brief 获取当前电机使能标志位
 * @return 0: 停止, 1: 运行
 */
uint8_t Key_GetMotorEnableState(void) { return motor_enable; }
