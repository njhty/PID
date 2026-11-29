
#include "main.h"
#include "can_and_motor.h"
#include "can.h"
#include<math.h>
#include "pid.h"
#include<string.h>
float current_filter=0.08;
Caninstance motor1;
DJI_Motor_Measure_s motor1_measure;

void callbackmyself(CAN_HandleTypeDef *_hcan,uint32_t fifo){
  static CAN_RxHeaderTypeDef rxconf;
  uint8_t can_rx_buff[8];
  while(HAL_CAN_GetRxFifoFillLevel(_hcan,fifo)){
     if (HAL_CAN_GetRxMessage(_hcan, fifo, &rxconf, can_rx_buff) != HAL_OK)
    {
        break;         
    }
    if(_hcan==motor1.can_handle && rxconf.StdId==motor1.rx_id){
      motor1.rx_len=rxconf.DLC;
      memcpy(motor1.rx_buff,can_rx_buff,rxconf.DLC);
      motor1_measure.last_ecd=motor1_measure.ecd;
      motor1_measure.ecd=((uint16_t)can_rx_buff[0]<<8)|(uint16_t)can_rx_buff[1];
      motor1_measure.speed_rpm=((uint16_t)can_rx_buff[2]<<8)|(uint16_t)can_rx_buff[3];
      motor1_measure.real_current=((uint16_t)can_rx_buff[4]<<8)|(uint16_t)can_rx_buff[5];
      motor1_measure.temperature=can_rx_buff[6];
      
      motor1_measure.angle_single_round=360.0/8192.0*(float)motor1_measure.ecd;
      motor1_measure.speed_aps=0.15*motor1_measure.speed_aps+0.85*(360.0/60.0)*(float)motor1_measure.speed_rpm;
      motor1_measure.real_current_handle=(1.0-current_filter)*motor1_measure.real_current_handle+ current_filter *(float)motor1_measure.real_current;

      if(motor1_measure.ecd-motor1_measure.last_ecd>4096) motor1_measure.total_round--;
      else if (motor1_measure.ecd-motor1_measure.last_ecd<-4096) motor1_measure.total_round++;
      motor1_measure.total_angle=motor1_measure.total_round*360+motor1_measure.angle_single_round;
      }

   
  }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan){
  callbackmyself(hcan,CAN_RX_FIFO0);
}
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan){
  callbackmyself(hcan,CAN_RX_FIFO1);
}

void motorinit(){
  motor1.can_handle=&hcan1;
  motor1.txconf.StdId=0x200;
  motor1.txconf.IDE=0;
  motor1.txconf.RTR=0;
  motor1.txconf.DLC=8;
  motor1.can_handle=&hcan1;
  motor1.tx_id=0x200;
  motor1.rx_id=0x201;//电机设置

  CAN_FilterTypeDef can_filter_conf={0};
  static uint8_t can1_filter_idx=0,can2_filter_idx=14;
  can_filter_conf.FilterBank = motor1.can_handle==&hcan1?(can1_filter_idx++):(can2_filter_idx++);
  can_filter_conf.SlaveStartFilterBank = 14;
  can_filter_conf.FilterMode = CAN_FILTERMODE_IDLIST;
  can_filter_conf.FilterScale = CAN_FILTERSCALE_16BIT;
  can_filter_conf.FilterIdLow = (motor1.rx_id<<5) ;
  can_filter_conf.FilterMaskIdLow  = (motor1.rx_id << 5);
  can_filter_conf.FilterIdHigh     = (motor1.rx_id << 5);
  can_filter_conf.FilterMaskIdHigh = (motor1.rx_id << 5);
  can_filter_conf.FilterFIFOAssignment = (motor1.tx_id & 1)?CAN_RX_FIFO0:CAN_RX_FIFO1;
  can_filter_conf.FilterActivation = CAN_FILTER_ENABLE;
  HAL_CAN_ConfigFilter(&hcan1,&can_filter_conf);//过滤器配置

  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO1_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);//使能can通讯


  
}

void massagesend(int16_t current){
  if (HAL_CAN_GetTxMailboxesFreeLevel(motor1.can_handle)==0) ;
    else{
       motor1.tx_buff[0]=(uint8_t)(current>>8);
       motor1.tx_buff[1]=(uint8_t)(current&0x00ff);
       motor1.tx_buff[2]=0;      
       motor1.tx_buff[3]=0;
       motor1.tx_buff[4]=0;
       motor1.tx_buff[5]=0;
       motor1.tx_buff[6]=0;
       motor1.tx_buff[7]=0;
       HAL_CAN_AddTxMessage(motor1.can_handle,&motor1.txconf,motor1.tx_buff,&motor1.tx_mailbox);
    }
    
}