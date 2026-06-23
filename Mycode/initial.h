#ifndef __INITIAL_H
#define __INITIAL_H
#include "suanfa.h"

typedef float fp32;
typedef double fp64;

extern ST_PID I_d_PID;
extern ST_PID I_q_PID;
extern ST_PID U_d_PID;
extern ST_PID U_q_PID;
extern ST_PID PLL_PID;

extern ST_PID U_RMS_PID;
extern ST_PID I_PID;
extern ST_PID U_PID;
extern ST_PID Ua_PID;
extern ST_PID Uc_PID;

extern ST_PR U_PR_PID;
extern ST_PR I_PR_PID;
extern ST_PR U_PR_PID_one;
extern ST_PR I_PR_PID_one;


#endif


