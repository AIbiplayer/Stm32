#ifndef __KEY_H
#define __KEY_H

#include <stdint.h>

#include "main.h"

// 按键消抖时间（毫秒）
#define KEY_DEBOUNCE_TIME 20

typedef enum {
  KEY_IDLE = 0,     // 空闲状态
  KEY_DEBOUNCE,     // 正在消抖
  KEY_WAIT_RELEASE  // 等待释放
} KeyState_e;

void Key_Scan_NonBlocking(void);
uint8_t Key_GetMotorEnableState(void);

#endif