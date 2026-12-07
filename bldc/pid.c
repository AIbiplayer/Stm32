#include "pid.h"

#include "bldc.h"
#include "main.h"

PID_TypeDef pid_current_d;
PID_TypeDef pid_current_q;

void PID_Init(void) {
  pid_current_d.kp = wc * L;
  pid_current_d.ki = wc * R;
  pid_current_d.Kb = 1.0f / pid_current_d.kp;
  pid_current_d.Up_limit = 2.0f;
  pid_current_d.Low_limit = -2.0f;

  pid_current_q.kp = wc * L;
  pid_current_q.ki = wc * R;
  pid_current_q.Kb = 1.0f / pid_current_q.kp;
  pid_current_q.Up_limit = 2.0f;
  pid_current_q.Low_limit = -2.0f;
}

void PID_Calc(PID_TypeDef *pid, float setpoint, float measurement,
              float *output) {
  static float temp, temp_un, temp_sum;

  pid->error = setpoint - measurement;

  pid->error_kp = pid->kp * pid->error;

  temp = pid->error_kp + pid->error_ki;

  if (temp > pid->Up_limit)
    temp_un = pid->Up_limit;
  else if (temp < pid->Low_limit)
    temp_un = pid->Low_limit;
  else
    temp = temp_un;

  *output = temp_un;
  temp_sum = temp_un - temp;

  pid->error_kb = pid->Kb * temp_sum;
  pid->error_ki += pid->ki * pid->error - pid->error_kb;  // 积分反向修正
}

static void PID_Clear(PID_TypeDef *pid) {
  pid->error = 0.0f;
  pid->error_kp = 0.0f;
  pid->error_ki = 0.0f;
  pid->error_kb = 0.0f;
}

void PID_Reset(void) {
  PID_Clear(&pid_current_d);
  PID_Clear(&pid_current_q);
}
