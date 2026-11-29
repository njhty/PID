#ifndef __REMOTE_H__
#define __REMOTE_H__

#include "main.h"
typedef struct
{
  int16_t right_stick_x; /* CH1   右摇杆 左右 */
  int16_t right_stick_y; /* CH2   右摇杆 上下 */
  int16_t left_stick_y;  /* CH3   左摇杆 上下（油门） */
  int16_t left_stick_x;  /* CH4   左摇杆 左右 */
  int16_t sw_a; /* CH5   三档开关 SWA */
  int16_t sw_b; /* CH6   三档开关 SWB */
  int16_t sw_c; /* CH7   二档开关 SWC */
  int16_t sw_d; /* CH8   二档开关 SWD */
  int16_t knob_a; /* CH9   旋钮 VRA */
  int16_t knob_b; /* CH10  旋钮 VRB */
} re_data;

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart);
extern re_data re;
extern uint8_t buf[256];
#endif