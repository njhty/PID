
#include "main.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"
#include "remote_control.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint32_t sbus_last_ms = 0;
volatile uint8_t  sbus_online  = 0;
volatile uint8_t  sbus_seen    = 0; 
uint8_t buf[256];//全局变量，用于接收遥控器数据
int16_t ch[16];
uint8_t st_byte;
uint8_t fl_byte;
uint8_t stp_byte;
volatile uint8_t pro;
volatile uint8_t lose;

re_data re;//全局变量，，遥控器传回的经过分析的数据

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart == &huart3 && Size==25 && buf[0]==0x0F)
  {
    st_byte = buf[0];
    fl_byte = buf[23];
    stp_byte = buf[24];
    ch[1] = (int16_t)(((uint32_t)buf[1] | ((uint32_t)buf[2] << 8)) & 0x07FFU                                   )-1024;
    ch[2] = (int16_t)((((uint32_t)buf[2] >> 3) | ((uint32_t)buf[3] << 5)) & 0x07FFU)-1024;
    ch[3] = (int16_t)((((uint32_t)buf[3] >> 6) | ((uint32_t)buf[4] << 2) | ((uint32_t)buf[5] << 10)) & 0x07FFU)-1024;
    ch[4] = (int16_t)((((uint32_t)buf[5] >> 1) | ((uint32_t)buf[6] << 7)) & 0x07FFU)-1024;
    ch[5] = (int16_t)((((uint32_t)buf[6] >> 4) | ((uint32_t)buf[7] << 4)) & 0x07FFU)-1024;
    ch[6] = (int16_t)((((uint32_t)buf[7] >> 7) | ((uint32_t)buf[8] << 1) | ((uint32_t)buf[9] << 9)) & 0x07FFU)-1024;
    ch[7] = (int16_t)((((uint32_t)buf[9] >> 2) | ((uint32_t)buf[10] << 6)) & 0x07FFU)-1024;
    ch[8] = (int16_t)((((uint32_t)buf[10] >> 5) | ((uint32_t)buf[11] << 3)) & 0x07FFU)-1024;
    ch[9] = (int16_t)(((uint32_t)buf[12] | ((uint32_t)buf[13] << 8)) & 0x07FFU)-1024;
    ch[10]= (int16_t)((((uint32_t)buf[13] >> 3) | ((uint32_t)buf[14] << 5)) & 0x07FFU)-1024;
    re.right_stick_x = ch[1];
    re.right_stick_y = ch[2];
    re.left_stick_y = ch[3];
    re.left_stick_x = ch[4];
    re.sw_a = ch[7];
    re.sw_b = ch[8];
    re.sw_c = ch[9];
    re.sw_d = ch[10];
    re.knob_a = ch[5];
    re.knob_b = ch[6];
    pro=(fl_byte>>3)&0x01;
    lose=(fl_byte>>2)&0x01;

  }
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, buf, 25);
    __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
  
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart){
  if (huart == &huart3){
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3, buf, 25);
    __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
  }
}
/* USER CODE END 0 */