#ifndef __VOFA_Upload_H
#define __VOFA_Upload_H

#include "main.h"

HAL_StatusTypeDef VOFA_Upload_JustFloat(float *ArrayUpload, uint8_t ArrayLength);
void VOFA_SineWave_Init(float amplitude, float offset);
HAL_StatusTypeDef VOFA_Send_SineWave(float frequency, float amplitude, float offset);

#endif /* __VOFA_Upload_H */
