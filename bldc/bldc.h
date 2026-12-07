#ifndef BLDC_H
#define BLDC_H

#include "foc.h"
#include "main.h"
#include "stdint.h"

#define ADC_MAX 4096.0f
#define ADC_VREF 3.3f

#define R 0.75
#define L 0.0004
#define wc 2000 * PI

extern float I_WVU[3];
extern uint16_t adc1_buffer[2];
extern float I_WVU_Offset[3];
extern float Temp, Voltage;

void Motor_Init(void);
void Motor_Run(void);
void Current_Offset_Calibration(void);
void Get_VBUS_Voltage(void);
void Set_Target(void);
void Get_Board_Temperature(void);
void Get_Phase_Current(void);

#endif  // BLDC_H
