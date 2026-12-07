#include "bldc.h"

#include "adc.h"
#include "foc.h"
#include "hall.h"
#include "math.h"
#include "opamp.h"
#include "tim.h"
#include "usart.h"

float I_WVU[3];
float I_WVU_Offset[3];
uint16_t adc1_buffer[2];
uint16_t adc2_buffer;
float Temp, Voltage;

void Motor_Init(void) {
  HAL_OPAMP_Start(&hopamp1);
  HAL_OPAMP_Start(&hopamp2);
  HAL_OPAMP_Start(&hopamp3);

  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);

  HAL_ADCEx_InjectedStart(&hadc2);

  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc1_buffer, 2);
  __HAL_DMA_DISABLE_IT(
      hadc1.DMA_Handle,
      DMA_IT_HT | DMA_IT_TC | DMA_IT_TE);  // 禁用DMA中断，避免干扰主循环
  HAL_ADCEx_InjectedStart_IT(&hadc1);

  __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);
  HAL_TIM_Base_Start_IT(&htim1);

  Current_Offset_Calibration();  // 校准电流采样偏置

  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);

  FOC_Init();

  Hall_Init();
}

void Motor_Run(void) {
  Get_Board_Temperature();
  Get_VBUS_Voltage();
  Get_Phase_Current();
  Set_Target();

  FOC_Run();
}

void Current_Offset_Calibration(void) {
  uint32_t sum[3] = {0, 0, 0};
  const uint16_t sample_count = 256;

  for (uint16_t i = 0; i < sample_count; i++) {
    HAL_Delay(1);  // 延时以确保采样间隔

    sum[0] += hadc1.Instance->JDR1;
    sum[1] += hadc2.Instance->JDR1;
    sum[2] += hadc2.Instance->JDR2;
  }

  I_WVU_Offset[0] = (float)sum[0] / sample_count;
  I_WVU_Offset[1] = (float)sum[1] / sample_count;
  I_WVU_Offset[2] = (float)sum[2] / sample_count;
}

// 1. 电压换算函数 (单位: V)
void Get_VBUS_Voltage(void) {
  // 分压比: (75k + 3k) / 3k = 26
  float v_pin = ((float)adc1_buffer[1] / ADC_MAX) * ADC_VREF;
  Voltage = v_pin * 26.0f;
}

// 2. 温度换算函数 (单位: ℃)
void Get_Board_Temperature(void) {
  if (adc1_buffer[0] == 0) return;  // 防除以零异常

  const float B_COEF = 4050.0f;      // NCP18WB473 B值
  const float R0 = 47000.0f;         // 25℃ 下基准电阻 47kΩ
  const float T0 = 298.15f;          // 25℃ 对应的开尔文温度 (273.15 + 25)
  const float R_DIVIDER = 10000.0f;  // 下下拉电阻 10kΩ

  // 根据分压比求当前 NTC 阻值
  float r_ntc = R_DIVIDER * ((ADC_MAX / (float)adc1_buffer[0]) - 1.0f);

  // B值公式计算开尔文温度
  float inv_T = (1.0f / T0) + (1.0f / B_COEF) * logf(r_ntc / R0);
  float temp_C = (1.0f / inv_T) - 273.15f;

  Temp = temp_C;
}

void Get_Phase_Current(void) {
  // 假设使用的是 3mΩ 电流采样电阻，放大倍数为 10
  float voltage_wvu[3];
  voltage_wvu[0] =
      (float)(hadc1.Instance->JDR1 - I_WVU_Offset[0]) * ADC_VREF / ADC_MAX;
  voltage_wvu[1] =
      (float)(hadc2.Instance->JDR1 - I_WVU_Offset[1]) * ADC_VREF / ADC_MAX;
  voltage_wvu[2] =
      (float)(hadc2.Instance->JDR2 - I_WVU_Offset[2]) * ADC_VREF / ADC_MAX;

  I_WVU[0] = voltage_wvu[0] / 10.0f / 0.003f;
  I_WVU[1] = voltage_wvu[1] / 10.0f / 0.003f;
  I_WVU[2] = voltage_wvu[2] / 10.0f / 0.003f;
}

static inline float ADC_Range(uint16_t raw, float max_value) {
  return (raw >= 4095U) ? max_value : (float)raw * max_value / 4095.0f;
}

void Set_Target(void) {
  static uint16_t div_cnt = 0;
  if (++div_cnt > 1000) {
    div_cnt = 0;
    adc2_buffer = HAL_ADC_GetValue(&hadc2);
    HAL_ADC_Stop(&hadc2);
    HAL_ADC_Start(&hadc2);

// 将 ADC 采样值映射到目标速度范围
#if CONTROL_MODE == CR_OPENLOOP
    extX.theta_add = ADC_Range(adc2_buffer, 0.05f);  // 映射到 0~0.1 rad/step
#endif
  }
}

int _write(int file, char *ptr, int len) {
  HAL_UART_Transmit_DMA(&huart2, (uint8_t *)ptr, len);
  return len;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM1) {
    // 在这里可以添加定时器中断处理代码
    Motor_Run();  // 调用电机运行函数
  }
  if (htim->Instance == TIM3) {
    Hall_Overflow();
  }
}

void HAL_TIMEx_BreakCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance == TIM1) {
    HAL_GPIO_WritePin(LED_BK_GPIO_Port, LED_BK_Pin, GPIO_PIN_RESET);
    // 在此行打断点！
    // 如果导线碰地能停在这里，说明硬件刹车完全生效，只是观察波形的位置不对
  }
}
