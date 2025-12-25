#ifndef CANARD_DRIVER_H
#define CANARD_DRIVER_H

#include "main.h"
#include "canard.h" 


void FDCAN_Config_Filter(void);

int16_t FDCAN_Transmit(const CanardCANFrame* frame);

int16_t FDCAN_Receive(CanardCANFrame* out_frame);

#endif