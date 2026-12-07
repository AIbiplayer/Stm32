#ifndef HALL_H
#define HALL_H

#include "main.h"
#include "stdint.h"

#define HALL_GPIO_Port GPIOC

#define HALL_A_Pin GPIO_PIN_6
#define HALL_B_Pin GPIO_PIN_7
#define HALL_C_Pin GPIO_PIN_8

#define HALL_FILTER 0.7f

typedef struct {
  uint16_t state : 4;
  uint16_t sector : 4;
  uint16_t last_sector : 4;
  uint16_t dir : 2;
  uint16_t valid : 2;

  uint16_t period;

  float angle;
  float speed;
  float speed_filter;
  float theta[6];
} Hall_Typedef;

extern Hall_Typedef Hall;

void Hall_Init(void);
void Hall_Update(void);
void Hall_Overflow(void);
float Diff_Angle(float target, float current);

#endif
