#ifndef FOC_H
#define FOC_H

#include "main.h"

#define PI 3.14159265358979323846f

#define BLDC_MODE 1
#define SVPWM_MODE 2
// #define FOC BLDC_MODE  // 选择 BLDC 控制模式
#define FOC SVPWM_MODE  // 选择 SVPWM 控制模式

#define CR_OPENLOOP 1
#define CR_SPEED 2
#define CR_POSITION 3
#define CR_TORQUE 4
#define CONTROL_MODE CR_OPENLOOP  // 选择控制模式

typedef struct {
  float theta;            // 电机转子角度
  float Udc;              // 直流母线电压
  float Tpwm;             // PWM周期
  uint8_t theta_cal : 1;  // 角度校准标志

  float Id_ref;     // d轴电流参考值
  float Iq_ref;     // q轴电流参考值
  float theta_add;  // 角度增量，用于开环控制
} ExtX;

#if FOC == BLDC_MODE
typedef enum {
  STEP_1 = 1,
  STEP_2,
  STEP_3,
  STEP_4,
  STEP_5,
  STEP_6
} Step_TypeDef;

typedef struct {
  uint8_t step;  // 当前步序
  float duty;    // 当前占空比
} SixStep_Control_t;

extern SixStep_Control_t six_step_control;

#elif FOC == SVPWM_MODE

typedef struct {
  float Vd;  // d轴电压
  float Vq;  // q轴电压
} Voltage_DQ_DEF;

typedef struct {
  float Cos;  // 转子角余弦值
  float Sin;  // 转子角正弦值
} Transf_DEF;

typedef struct {
  float Valpha;  // α轴电压
  float Vbeta;   // β轴电压
} Voltage_AlphaBeta_DEF;

typedef struct {
  float Ia;  // A相电流
  float Ib;  // B相电流
  float Ic;  // C相电流
} Current_ABC_DEF;

typedef struct {
  float Ialpha;  // α轴电流
  float Ibeta;   // β轴电流
} Current_AlphaBeta_DEF;

typedef struct {
  float Id;  // d轴电流
  float Iq;  // q轴电流
} Current_DQ_DEF;

extern Transf_DEF transf;
extern Voltage_DQ_DEF voltage_dq;
extern Voltage_AlphaBeta_DEF voltage_alphabeta;
extern Current_ABC_DEF current_abc;
extern Current_AlphaBeta_DEF current_alphabeta;
extern Current_DQ_DEF current_dq;

#endif

extern ExtX extX;

void FOC_Init(void);
void FOC_Run(void);

#if FOC == SVPWM_MODE

void Clarke_Transf(Current_ABC_DEF iabc, Current_AlphaBeta_DEF* ialphabeta);
void Park_Transf(Current_AlphaBeta_DEF ialphabeta, Transf_DEF cos_sin,
                 Current_DQ_DEF* idq);
void Angle_2_Cos_Sin(float angle, Transf_DEF* cos_sin);
void Rev_Park_Transf(Voltage_DQ_DEF vdq, Transf_DEF cos_sin,
                     Voltage_AlphaBeta_DEF* valphabeta);
void SVPWM_Calc(Voltage_AlphaBeta_DEF valphabeta, float Udc, float Tpwm);
void Hall_Angle_Cal(float theta);

#elif FOC == BLDC_MODE
void SixStep_Commutation(void);

#endif  // FOC

#endif  // FOC_H