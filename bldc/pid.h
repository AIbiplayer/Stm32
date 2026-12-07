#ifndef _PID_H
#define _PID_H

#include "main.h"

typedef struct {
  float target;
  float actual;

  float kp;
  float ki;
  float Kb;         // 反向增益，用于调整积分和微分的影响
  float Up_limit;   // 输出上限
  float Low_limit;  // 输出下限

  float error;
  float error_kp;
  float error_ki;
  float error_kb;
} PID_TypeDef;

extern PID_TypeDef pid_current_d;
extern PID_TypeDef pid_current_q;

void PID_Init(void);
void PID_Calc(PID_TypeDef *pid, float setpoint, float measurement,
              float *output);
void PID_Reset(void);

#endif /* _PID_H */