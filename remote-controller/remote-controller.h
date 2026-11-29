#ifndef _REMOTE-CONTROLLER_H_
#define _REMOTE-CONTROLLER_H_

#include "main.h"

typedef struct
{
  int16_t rocker_lx;
  int16_t rocker_ly;
  int16_t rocker_rx;
  int16_t rocker_ry;

  int16_t SWA;
  int16_t SWB;
  int16_t SWC;
  int16_t SWD;

  int16_t VRA;
  int16_t VRB;

  uint8_t error_protect;
  uint8_t byte_lose;

} RC_ctrl_t;

extern RC_ctrl_t rc_data;

void RemoteControllerInit(void);

#endif