#include "spwm.h"
#include "tim.h"
#include "hrtim.h"
#include "arm_math.h"
#include "suanfa.h"
#include "stdio.h"
#include "sample.h"
#include "control.h"
#include "OLED.h"
#include "oledui.h"
#include "initial.h"


float sinData[PointMax]={0};//正弦函数码表    
extern ST_ELEC_OBS shujv;
float youxiaozhi_V=0;
float youxiaozhi_I=0;
extern uint16_t ADC1_Value[2];
 void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)  //中断回调 10k
{
	
	if(htim==&htim6)
	{
		float D=fixed_angle_update(&dianjiaodu);
		if(work_mode==0) //空载模式 坐标变换
		{
		   youxiaozhi_V = Calculate_ACVoltage_RMS_V(&shujv);
			 youxiaozhi_I = Calculate_ACCurrent_RMS_I(&shujv);

			 g_single_U0 = youxiaozhi_V;
			 g_single_I0 = youxiaozhi_I;
		   Volt_Current_Loop_Control(g_single_Uref*SQRT2 ,dianjiaodu.theta);
		}
		else if(work_mode==1)//带载 双PR控制
		{
			 youxiaozhi_V = Calculate_ACVoltage_RMS_V(&shujv);
			 youxiaozhi_I = Calculate_ACCurrent_RMS_I(&shujv);

			 g_single_U0 = youxiaozhi_V;
			 g_single_I0 = youxiaozhi_I;
		   Volt_Current_Loop_Control_one(g_parallel_U,dianjiaodu.theta);
		}
		else if(work_mode==2)//并网
		{
			 youxiaozhi_V = Calculate_ACVoltage_RMS_V(&shujv);
			 youxiaozhi_I = Calculate_ACCurrent_RMS_I(&shujv);
			 g_bingwang_U0 = youxiaozhi_V;
			 g_bingwang_I01 = youxiaozhi_I;
			 Current_Loop_Control(g_bingwang_I0);
		}
		
		

	}
 
}

void get_sin_tab11( uint16_t point, float maxnum)		//获取正弦码表
{
    uint16_t i = 0;
    float hd = 0.0;        	//采样点数
    hd = 2 * PI / point;        	
    for( i = 0; i < point; i++ )
    {
     sinData[i] = (float)(maxnum * arm_sin_f32( hd * i));
			  
    }
}

/* USER CODE END PV */

