#include "foc.h"

#include "bldc.h"
#include "cordic.h"
#include "hall.h"
#include "key.h"
#include "math.h"
#include "pid.h"
#include "stm32g431xx.h"

#if FOC == SVPWM_MODE

ExtX extX;
ExtY extY;
Transf_DEF transf;
Voltage_DQ_DEF voltage_dq;
Voltage_AlphaBeta_DEF voltage_alphabeta;
Current_ABC_DEF current_abc;
Current_AlphaBeta_DEF current_alphabeta;
Current_DQ_DEF current_dq;

#elif FOC == BLDC_MODE
SixStep_Control_t six_step_control;

void SixStep_Commutation(void);

#endif

void FOC_Init(void) {
#if FOC == SVPWM_MODE
  // 使能 CORDIC 时钟
  __HAL_RCC_CORDIC_CLK_ENABLE();

  // 配置 CSR 寄存器：
  // 功能: 余弦/正弦 (FUNC = 1)
  // 迭代精度: 24次迭代/6个时钟周期 (PRECISION = 6)
  // 写入1个参数，读出2个参数 (NRES = 1, NARGS = 0)
  // 32 位数据位宽
  CORDIC->CSR = (0 << CORDIC_CSR_FUNC_Pos) | (6 << CORDIC_CSR_PRECISION_Pos) |
                (1 << CORDIC_CSR_NRES_Pos);

  extX.Udc = 24.0f;  // 直流母线电压
  extX.Tpwm = 17000.0f;
  voltage_dq.Vd = 0.0f;  // d轴电压
  voltage_dq.Vq = 1.0f;  // q轴电压

  extX.Id_ref = 0.0f;  // d轴电流参考值
  extX.Iq_ref = 0.3f;  // q轴电流

  // PID_Init();  // 初始化 PID 控制器
#elif FOC == BLDC_MODE

  six_step_control.step = STEP_1;
  six_step_control.duty = 0.3f;  // 初始占空比为30%

#endif
}

void FOC_Run(void) {
  Hall_Update();  // 更新霍尔传感器状态

#if FOC == SVPWM_MODE
  current_abc.Ic = I_WVU[0];
  current_abc.Ib = I_WVU[1];
  current_abc.Ia = I_WVU[2];

  Angle_2_Cos_Sin(extX.theta, &transf);

  // Clarke_Transf(current_abc, &current_alphabeta);

  // Park_Transf(current_alphabeta, transf, &current_dq);

  // PID_Calc(&pid_current_d, extX.Id_ref, current_dq.Id, &voltage_dq.Vd);

  Key_Scan_NonBlocking();

  Rev_Park_Transf(voltage_dq, transf, &voltage_alphabeta);

  SVPWM_Calc(voltage_alphabeta, extX.Udc, extX.Tpwm);

#elif FOC == BLDC_MODE
  SixStep_Commutation();

#endif
}

#if FOC == SVPWM_MODE
void Angle_2_Cos_Sin(float angle, Transf_DEF* cos_sin) {
  float normalized_angle = angle / PI;  // 将角度归一化到 [-1, 1] 范围内

  while (normalized_angle < -1.0f)
    normalized_angle += 2.0f;  // 将角度调整到 [-1, 1] 范围内

  while (normalized_angle > 1.0f)
    normalized_angle -= 2.0f;  // 将角度调整到 [-1, 1] 范围内

  int32_t q31_angle = (int32_t)(normalized_angle *
                                2147483648.0f);  // 将归一化角度转换为 Q31 格式
  CORDIC->WDATA = q31_angle;  // 将角度写入 CORDIC 的输入寄存器

  int cos_raw = CORDIC->RDATA;  // 从 CORDIC 的输出寄存器读取余弦值
  int sin_raw = CORDIC->RDATA;  // 从 CORDIC 的输出寄存器读取正弦值

  cos_sin->Cos = (float)cos_raw / 2147483648.0f;  // 将余弦值转换为浮点数
  cos_sin->Sin = (float)sin_raw / 2147483648.0f;  // 将正弦值转换为浮点数
}

void Rev_Park_Transf(Voltage_DQ_DEF vdq, Transf_DEF cos_sin,
                     Voltage_AlphaBeta_DEF* valphabeta) {
  valphabeta->Valpha = vdq.Vd * cos_sin.Cos - vdq.Vq * cos_sin.Sin;
  valphabeta->Vbeta = vdq.Vd * cos_sin.Sin + vdq.Vq * cos_sin.Cos;
}

void Clarke_Transf(Current_ABC_DEF iabc, Current_AlphaBeta_DEF* ialphabeta) {
  ialphabeta->Ialpha = iabc.Ia;
  ialphabeta->Ibeta = (iabc.Ia + 2.0f * iabc.Ib) / 1.73205078f;  // sqrt(3)
}

void Park_Transf(Current_AlphaBeta_DEF ialphabeta, Transf_DEF cos_sin,
                 Current_DQ_DEF* idq) {
  idq->Id = ialphabeta.Ialpha * cos_sin.Cos + ialphabeta.Ibeta * cos_sin.Sin;
  idq->Iq = -ialphabeta.Ialpha * cos_sin.Sin + ialphabeta.Ibeta * cos_sin.Cos;
}

void SVPWM_Calc(Voltage_AlphaBeta_DEF valphabeta, float Udc, float Tpwm) {
  // 计算电压矢量的幅值和角度
  int sector;
  float Tx, Ty, T, Ta, Tb, Tc;

  sector = 0;
  if (valphabeta.Vbeta > 0) sector = 1;
  if ((1.73205078f * valphabeta.Valpha - valphabeta.Vbeta) / 2.0f > 0.0f)
    sector += 2;
  if ((-1.73205078f * valphabeta.Valpha - valphabeta.Vbeta) / 2.0f > 0.0f)
    sector += 4;

  switch (sector) {
    case 1:
      Tx = (-1.5f * valphabeta.Valpha + 0.86602540378f * valphabeta.Vbeta) *
           Tpwm / Udc;
      Ty = (1.5f * valphabeta.Valpha + 0.86602540378f * valphabeta.Vbeta) *
           Tpwm / Udc;
      break;

    case 2:
      Tx = (1.5f * valphabeta.Valpha + 0.86602540378f * valphabeta.Vbeta) *
           Tpwm / Udc;
      Ty = -(1.73205078f * valphabeta.Vbeta) * Tpwm / Udc;
      break;

    case 3:
      Tx = (1.5f * valphabeta.Valpha - 0.86602540378f * valphabeta.Vbeta) *
           Tpwm / Udc;
      Ty = (1.73205078f * valphabeta.Vbeta) * Tpwm / Udc;
      break;

    case 4:
      Tx = -(1.73205078f * valphabeta.Vbeta) * Tpwm / Udc;
      Ty = (-1.5f * valphabeta.Valpha + 0.86602540378f * valphabeta.Vbeta) *
           Tpwm / Udc;
      break;

    case 5:
      Tx = (1.73205078f * valphabeta.Vbeta) * Tpwm / Udc;
      Ty = (-1.5f * valphabeta.Valpha - 0.86602540378f * valphabeta.Vbeta) *
           Tpwm / Udc;
      break;

    default:
      Tx = (-1.5f * valphabeta.Valpha - 0.86602540378f * valphabeta.Vbeta) *
           Tpwm / Udc;
      Ty = (1.5f * valphabeta.Valpha - 0.86602540378f * valphabeta.Vbeta) *
           Tpwm / Udc;
      break;
  }

  T = Tx + Ty;
  if (T > Tpwm) {
    Tx = (Tx / T) * Tpwm;
    Ty = (Ty / T) * Tpwm;
  }

  Ta = (Tpwm - Tx - Ty) / 4.0f;
  Tb = Ta + Tx / 2.0f;
  Tc = Tb + Ty / 2.0f;

  switch (sector) {
    case 1:
      extY.Tcmp1 = Tb;
      extY.Tcmp2 = Ta;
      extY.Tcmp3 = Tc;
      break;

    case 2:
      extY.Tcmp1 = Ta;
      extY.Tcmp2 = Tc;
      extY.Tcmp3 = Tb;
      break;

    case 3:
      extY.Tcmp1 = Ta;
      extY.Tcmp2 = Tb;
      extY.Tcmp3 = Tc;
      break;

    case 4:
      extY.Tcmp1 = Tc;
      extY.Tcmp2 = Tb;
      extY.Tcmp3 = Ta;
      break;

    case 5:
      extY.Tcmp1 = Tc;
      extY.Tcmp2 = Ta;
      extY.Tcmp3 = Tb;
      break;

    default:  // sector 6
      extY.Tcmp1 = Tb;
      extY.Tcmp2 = Tc;
      extY.Tcmp3 = Ta;
  }

  TIM1->CCR1 = extY.Tcmp1;
  TIM1->CCR2 = extY.Tcmp2;
  TIM1->CCR3 = extY.Tcmp3;
}

#elif FOC == BLDC_MODE

void SixStep_Commutation(void) {
  float duty = six_step_control.duty;

  if (duty < 0.0f) duty = 0.0f;
  if (duty > 1.0f) duty = 1.0f;

  uint32_t compare_value =
      (uint32_t)((1.0f - duty) * 8500);  // 将占空比转换为比较值

  uint32_t ccer_reg = TIM1->CCER;
  ccer_reg &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC1NE |
                TIM_CCER_CC2NE | TIM_CCER_CC3NE);

  switch (six_step_control.step) {
    case STEP_1:
      TIM1->CCR1 = compare_value;
      TIM1->CCR2 = 0;
      ccer_reg |= TIM_CCER_CC1E | TIM_CCER_CC2NE;
      break;

    case STEP_2:
      TIM1->CCR1 = compare_value;
      TIM1->CCR3 = 0;
      ccer_reg |= TIM_CCER_CC1E | TIM_CCER_CC3NE;
      break;

    case STEP_3:
      TIM1->CCR2 = compare_value;
      TIM1->CCR3 = 0;
      ccer_reg |= TIM_CCER_CC2E | TIM_CCER_CC3NE;
      break;

    case STEP_4:
      TIM1->CCR2 = compare_value;
      TIM1->CCR1 = 0;
      ccer_reg |= TIM_CCER_CC2E | TIM_CCER_CC1NE;
      break;

    case STEP_5:
      TIM1->CCR3 = compare_value;
      TIM1->CCR1 = 0;
      ccer_reg |= TIM_CCER_CC3E | TIM_CCER_CC1NE;
      break;

    case STEP_6:
      TIM1->CCR3 = compare_value;
      TIM1->CCR2 = 0;
      ccer_reg |= TIM_CCER_CC3E | TIM_CCER_CC2NE;
      break;

    default:
      break;
  }
  TIM1->CCER = ccer_reg;
  TIM1->EGR |= TIM_EGR_COMG;  // 触发更新事件，确保 CCER 寄存器的更改立即生效
}

#endif
