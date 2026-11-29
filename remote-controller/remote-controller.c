#include "remote-controller.h"
#include "usart.h"

RC_ctrl_t rc_data;

uint8_t rx_buffer[256];
int16_t CH[16];
uint8_t start_byte;
uint8_t flag_byte;
uint8_t stop_byte;


void RemoteControllerInit(void)
{
    HAL_UARTEx_ReceiveToIdle_DMA_(&huart3,rx_buffer,25);
    __HAL_DMA_DISABLE_IT(huart3.hdmarx,DMA_IT_HT);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if(huart == &huart3)
  {
    start_byte = rx_buffer[0];
    CH[0] = (((uint16_t)rx_buffer[1] >> 0 | ((uint16_t)rx_buffer[2] << 8)) & 0x07FF) - 1024;
    CH[1] = (((uint16_t)rx_buffer[2] >> 3 | ((uint16_t)rx_buffer[3] << 5)) & 0x07FF) - 1024;
    CH[2] = (((uint16_t)rx_buffer[3] >> 6 | ((uint16_t)rx_buffer[4] << 2) | ((uint16_t)rx_buffer[5] << 10)) & 0x07FF) - 1024;
    CH[3] = (((uint16_t)rx_buffer[4] >> 1 | ((uint16_t)rx_buffer[6] << 7)) & 0x07FF) - 1024;
    CH[4] = (((uint16_t)rx_buffer[5] >> 4 | ((uint16_t)rx_buffer[6] << 4)) & 0x07FF) - 1024;
    CH[5] = (((uint16_t)rx_buffer[6] >> 7 | ((uint16_t)rx_buffer[7] << 1) | ((uint16_t)rx_buffer[8] << 9)) & 0x07FF) - 1024;
    CH[6] = (((uint16_t)rx_buffer[7] >> 2 | ((uint16_t)rx_buffer[8] << 6)) & 0x07FF) - 1024;
    CH[7] = (((uint16_t)rx_buffer[8] >> 5 | ((uint16_t)rx_buffer[9] << 3)) & 0x07FF) - 1024;
    CH[8] = (((uint16_t)rx_buffer[9] >> 0 | ((uint16_t)rx_buffer[10] << 8)) & 0x07FF) - 1024;
    CH[9] = (((uint16_t)rx_buffer[10] >> 3 | ((uint16_t)rx_buffer[11] << 5)) & 0x07FF) - 1024;

    // BufToChannel();

    flag_byte = rx_buffer[23];
    stop_byte = rx_buffer[24];

    rc_data.rocker_lx = CH[0];
    rc_data.rocker_ly = CH[1];
    rc_data.rocker_rx = CH[2];
    rc_data.rocker_ry = CH[3];
    rc_data.SWA = CH[4];
    rc_data.SWB = CH[5];
    rc_data.SWC = CH[6];
    rc_data.SWD = CH[7];
    rc_data.VRA = CH[8];
    rc_data.VRB = CH[9];
    rc_data.error_protect = (flag_byte >> 3) & 0x01;
    rc_data.byte_lose = (stop_byte >> 2) & 0x01;

    HAL_UARTEx_ReceiveToIdle_DMA(&huart3,rx_buffer, 25);
    __HAL_DMA_DISABLE_IT(huart3.hdmarx,DMA_IT_HT);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if(huart == &huart3)
  {
    HAL_UARTEx_ReceiveToIdle_DMA(&huart3,rx_buffer, 25);
    __HAL_DMA_DISABLE_IT(huart3.hdmarx,DMA_IT_HT);
  }
}