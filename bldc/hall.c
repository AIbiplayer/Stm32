#include "hall.h"

#include "foc.h"
#include "main.h"
#include "tim.h"

Hall_Typedef Hall;

static const uint8_t hall_to_sector[6] = {6, 4, 5,
                                          1, 3, 2};  // 霍尔状态到扇区的映射表

static uint32_t period_buf[6];   // 用于存储最近6次捕获的周期值
static int8_t period_index = 0;  // 当前周期值的索引
static uint32_t period_360 = 0;  // 用于标记是否已经捕获了完整的360度周期

float Normalize_Angle(float angle) {
  while (angle > 2 * PI) angle -= 2 * PI;
  while (angle < 0) angle += 2 * PI;
  return angle;
}

void Hall_Init(void) {
  __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
  __HAL_TIM_URS_ENABLE(&htim3);  // 仅在计数器溢出时触发更新中断
  HAL_TIMEx_HallSensor_Start_IT(&htim3);
  HAL_TIM_Base_Start_IT(&htim3);
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM3) {
    Hall.state = (HALL_GPIO_Port->IDR >> 6) & 0x07;
    Hall.last_sector = Hall.sector;  // 保存上一个扇区

    for (uint8_t i = 0; i < 6; i++) {
      if (hall_to_sector[i] == Hall.state) {
        Hall.sector = i;
        Hall.valid = 1;  // 标记为有效状态
        break;
      } else if (i == 5 && hall_to_sector[i] != Hall.state) {
        Hall.valid = 0;  // 标记为无效状态
        return;          // 直接返回，不进行后续处理
      }
    }

    uint8_t sector_diff = (Hall.sector + 6 - Hall.last_sector) % 6;
    if (sector_diff == 1)
      Hall.dir = 1;  // 顺时针
    else if (sector_diff == 5)
      Hall.dir = 0;  // 逆时针

    switch (Hall.sector) {
      case 0:
        Hall.theta[0] = (Hall.theta[0] + extX.theta) / 2.0f;
        Hall.angle = Hall.theta[0];
        break;
      case 1:
        Hall.theta[1] = (Hall.theta[1] + extX.theta) / 2.0f;
        Hall.angle = Hall.theta[1];
        break;
      case 2:
        Hall.theta[2] = (Hall.theta[2] + extX.theta) / 2.0f;
        Hall.angle = Hall.theta[2];
        break;
      case 3:
        Hall.theta[3] = (Hall.theta[3] + extX.theta) / 2.0f;
        Hall.angle = Hall.theta[3];
        break;
      case 4:
        Hall.theta[4] = (Hall.theta[4] + extX.theta) / 2.0f;
        Hall.angle = Hall.theta[4];
        break;
      case 5:
        Hall.theta[5] = (Hall.theta[5] + extX.theta) / 2.0f;
        Hall.angle = Hall.theta[5];
        break;
    }

    Hall.period = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
    if (Hall.period == 0) return;  // 防止除以零异常

    if (Hall.period > 1.4f * period_buf[period_index] ||
        period_buf[period_index] == 0) {
      Hall.speed = Normalize_Angle(Hall.theta[Hall.sector] -
                                   Hall.theta[Hall.last_sector]) /
                   ((float)Hall.period * 1e-6f);
    } else {
      period_360 -= period_buf[period_index];  // 减去旧的周期值
      period_360 += Hall.period;               // 加上新的周期值
      Hall.speed = 2 * PI / ((float)period_360 * 1e-6f);
    }
    period_buf[period_index] = Hall.period;  // 存储新的周期值
    period_index = (period_index + 1) % 6;   // 更新索引
  }
}

void Hall_Update(void) {
  if (!Hall.valid) return;

  if (TIM3->CNT > 1.5f * Hall.period) {
    float speed_max = Normalize_Angle(Hall.theta[Hall.sector] -
                                      Hall.theta[Hall.last_sector]) /
                      (TIM3->CNT * 1e-6f);
    if (Hall.speed > speed_max) Hall.speed = speed_max;
  }

  Hall.angle += Hall.speed * 1e-4f;  // 更新转子角度

  if (Hall.angle > 2 * PI)
    Hall.angle -= 2 * PI;
  else if (Hall.angle < 0)
    Hall.angle += 2 * PI;
}

void Hall_Overflow(void) {
  Hall.speed = 0.0f;  // 如果在一个周期内没有捕获到新的霍尔信号，则认为电机停止
  Hall.valid = 0;     // 标记为无效状态

  for (uint8_t i = 0; i < 6; i++) {
    period_buf[i] = 0;  // 清空周期缓冲区
  }
  period_360 = 0;  // 重置总周期
}
