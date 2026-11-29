#include "dji-motor.h"
#include "can.h"
#include "memory.h"
#include "stdlib.h"

CANInstance motor1;
DJI_Motor_Measure_s motor1_measure;

float current_fitter = 0.9f;

void MotorDataRead(uint8_t *rx_buff)
{
  motor1_measure.ecd = (uint16_t)(rx_buff[0] << 8) | rx_buff[1];
  motor1_measure.speed_rpm = (int16_t)((rx_buff[2] << 8) | rx_buff[3]);
  motor1_measure.real_current = (int16_t)((rx_buff[4] << 8) | rx_buff[5]);
  motor1_measure.temperature = rx_buff[6];
}

static void CANFIFOxCallback(CAN_HandleTypeDef *_hcan, uint32_t fifox)
{
  static CAN_RxHeaderTypeDef rxconf;
  uint8_t can_rx_buff[8];
  while (HAL_CAN_GetRxFifoFillLevel(_hcan,fifox))
  {
    HAL_CAN_GetRxMessage(_hcan,fifox,&rxconf,can_rx_buff);
    if(_hcan == motor1.can_handle && rxconf.StdId == motor1.rx_id)
    {
      motor1.rx_len = rxconf.DLC;
      memcpy(motor1.rx_buff,can_rx_buff,rxconf.DLC);
      motor1_measure.last_ecd = motor1_measure.ecd;
      
      MotorDataRead(can_rx_buff);

      motor1_measure.angle_single_round =360.0f/8192.0f*(float)motor1_measure.ecd;
      motor1_measure.speed_aps = (1.0f - 0.85f) * motor1_measure.speed_aps + 0.85f * (360.0f/60.0f) * (float)motor1_measure.speed_rpm;
      motor1_measure.real_current_handle = (1.0f - current_fitter) * motor1_measure.real_current_handle + current_fitter * (float)motor1_measure.real_current ;
     
      
      if(motor1_measure.ecd - motor1_measure.last_ecd > 4096)
      {
        motor1_measure.total_round--;
      }
      else if(motor1_measure.ecd - motor1_measure.last_ecd < -4096)
      {
        motor1_measure.total_round++;
      }
      motor1_measure.total_angle = motor1_measure.total_round * 360.0f + motor1_measure.angle_single_round;

      return;
    }
  }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CANFIFOxCallback(hcan, CAN_RX_FIFO0);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CANFIFOxCallback(hcan, CAN_RX_FIFO1);
}

void MotorInit(void)
{
  HAL_CAN_Start(&hcan1);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO1_MSG_PENDING);
  HAL_CAN_Start(&hcan2);
  HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
  HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO1_MSG_PENDING);

  motor1.txconf.StdId = 0x200;
  motor1.txconf.IDE = CAN_ID_STD;
  motor1.txconf.RTR = CAN_RTR_DATA;
  motor1.txconf.DLC = 8;
  motor1.can_handle = &hcan1;
  motor1.tx_id = 0x200;
  motor1.rx_id = 0x201;

 CAN_FilterTypeDef can_filter_conf;                                                                   // 定义过滤器配置结构体
static uint8_t can1_filter_idx = 0,can2_filter_idx = 14;                                              // 静态变量，记录CAN1/CAN2当前可用的过滤器Bank索引
can_filter_conf.FilterMode = CAN_FILTERMODE_IDLIST;                                                   // 设置为列表模式，仅接收完全匹配的ID
can_filter_conf.FilterScale = CAN_FILTERSCALE_16BIT;                                                  // 设置为16位宽，每个Bank可存2个标准帧ID
can_filter_conf.FilterFIFOAssignment = (motor1.tx_id & 1) ? CAN_RX_FIFO0 : CAN_RX_FIFO1;              // 根据ID奇偶性分配FIFO，实现接收负载均衡
can_filter_conf.SlaveStartFilterBank = 14;                                                            // 设定从属CAN2过滤器的起始Bank号为14
can_filter_conf.FilterIdLow = motor1.rx_id << 5;                                                      // 设置匹配ID（标准帧ID需左移5位对齐）
can_filter_conf.FilterBank = motor1.can_handle == &hcan1 ? (can1_filter_idx++) : (can2_filter_idx++); // 根据句柄自动分配并递增当前Bank号
can_filter_conf.FilterActivation = CAN_FILTER_ENABLE;                                                 // 激活该过滤器
HAL_CAN_ConfigFilter(motor1.can_handle , &can_filter_conf);                                           // 调用HAL库应用上述配置


}

void MotorCurrentSend(int16_t current)
{
if(HAL_CAN_GetTxMailboxesFreeLevel(motor1.can_handle) == 0);
else
    {
      motor1.tx_buff[0] = (uint8_t)(current >> 8);
      motor1.tx_buff[1] = (uint8_t)(current & 0x00ff);
      motor1.tx_buff[2] = 0;
      motor1.tx_buff[3] = 0;
      motor1.tx_buff[4] = 0;
      motor1.tx_buff[5] = 0;
      motor1.tx_buff[6] = 0;
      motor1.tx_buff[7] = 0;
      HAL_CAN_AddTxMessage(motor1.can_handle,&motor1.txconf,motor1.tx_buff,&motor1.tx_mailbox);
    }
}   