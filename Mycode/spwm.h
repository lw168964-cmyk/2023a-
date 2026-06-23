#ifndef __SPWM_H
#define __SPWM_H
#include "main.h"
#define  PointMax 200
extern float youxiaozhi_V;
extern float youxiaozhi_I;
extern float sinData[PointMax];
void get_sin_tab11( uint16_t point, float maxnum);
#endif
