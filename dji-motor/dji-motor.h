#ifndef _DJI-MOTOR_H_
#define _DJI-MOTOR_H_

#include "main.h"

typedef struct
{
  CAN_HandleTypeDef *can_handle;  // can句柄
  CAN_TxHeaderTypeDef txconf;     // CAN报文发送配置
  uint32_t tx_id;                 // 发送id
  uint32_t tx_mailbox;            // CAN消息填入的邮箱号
  uint8_t  tx_buff[8];            // 发送缓存,发送消息长度可以通过CANSetDLC()设定,最大为8
  uint8_t  rx_buff[8];            // 接收缓存,最大消息长度为8
  uint32_t rx_id;                 // 接收id
  uint8_t  rx_len;                // 接收长度,可能为0-8
}CANInstance;

typedef struct
{
  uint16_t ecd;                   // 0-8191,刻度总共有8192格
  int16_t speed_rpm;              // 转速,单位为rpm
  int16_t real_current;           // 实际电流
  uint8_t temperature;            // 温度 Celsius

  int16_t real_current_handle;    // 处理后的电流
  float speed_aps;                // 角速度,单位为:度/秒
  uint16_t last_ecd;              // 上一次读取的编码器值
  float angle_single_round;       // 单圈角度
  float total_angle;              // 总角度,注意方向
  int32_t total_round;            // 总圈数,注意方向
}DJI_Motor_Measure_s;

extern CANInstance motor1;
extern DJI_Motor_Measure_s motor1_measure;

void MotorInit(void);
void MotorCurrentSend(int16_t current)
#endif