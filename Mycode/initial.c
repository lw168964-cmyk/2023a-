#include "initial.h"
#include "main.h"

#define idmax 100
#define iqmax 100
#define uqmax 100
#define udmax 100

ST_PID I_d_PID={.fpDes=0,.fpFB= 0,						 /*Des, FB*/
						  .fpKp=2,.fpKi= 0, .fpKd=0,					 /*Kp, Ki, Kd*/
						  .fpUp=0,.fpUi= 0,.fpUd= 0,					 /*Up, Ui, Ud*/
						  .fpE=0, .fpPreE=0,.fpSumE= 0,.fpU= 0,				 /*E, PreE, SumE, U*/
						  .fpUMax=idmax,.fpEpMax=idmax, .fpEiMax_p=idmax,.fpEiMax_n= -idmax,.fpEdMax= idmax,.fpEMin= 0,
						  .fpUiMax=0, .fpDt=CTRL_DT};	

ST_PID I_q_PID={.fpDes=0,.fpFB= 0,						 /*Des, FB*/
						  .fpKp=2,.fpKi=0, .fpKd=0,					 /*Kp, Ki, Kd*/
						  .fpUp=0,.fpUi= 0,.fpUd= 0,					 /*Up, Ui, Ud*/
						  .fpE=0, .fpPreE=0,.fpSumE= 0,.fpU= 0,				 /*E, PreE, SumE, U*/
						  .fpUMax=iqmax,.fpEpMax=iqmax, .fpEiMax_p=iqmax,.fpEiMax_n= -iqmax,.fpEdMax= iqmax,.fpEMin= 0,
						  .fpUiMax=0, .fpDt=CTRL_DT};	
			

ST_PID U_q_PID={.fpDes=0,.fpFB= 0,						 /*Des, FB*/
						  .fpKp=0.2,.fpKi= 3.5, .fpKd=0,					 /*Kp, Ki, Kd*/
						  .fpUp=0,.fpUi= 0,.fpUd= 0,					 /*Up, Ui, Ud*/
						  .fpE=0, .fpPreE=0,.fpSumE= 0,.fpU= 0,				 /*E, PreE, SumE, U*/
						  .fpUMax=uqmax,.fpEpMax=uqmax, .fpEiMax_p=uqmax,.fpEiMax_n= -uqmax,.fpEdMax= uqmax,.fpEMin= 0,
						  .fpUiMax=0, .fpDt=CTRL_DT};	

ST_PID U_d_PID={.fpDes=0,.fpFB= 0,						 /*Des, FB*/
						  .fpKp=0.2,.fpKi= 3.5, .fpKd=0,					 /*Kp, Ki, Kd*/
						  .fpUp=0,.fpUi= 0,.fpUd= 0,					 /*Up, Ui, Ud*/
						  .fpE=0, .fpPreE=0,.fpSumE= 0,.fpU= 0,				 /*E, PreE, SumE, U*/
						  .fpUMax=udmax,.fpEpMax=udmax, .fpEiMax_p=udmax,.fpEiMax_n= -udmax,.fpEdMax= udmax,.fpEMin= 0,
						  .fpUiMax=0, .fpDt=CTRL_DT};	

ST_PID PLL_PID={.fpDes=0,.fpFB= 0,						 /*Des, FB*/
						  .fpKp=0.3,.fpKi=3.5, .fpKd=0,					 /*Kp, Ki, Kd*/
						  .fpUp=0,.fpUi= 0,.fpUd= 0,					 /*Up, Ui, Ud*/
						  .fpE=0, .fpPreE=0,.fpSumE= 0,.fpU= 0,				 /*E, PreE, SumE, U*/
						  .fpUMax=8,.fpEpMax=udmax , .fpEiMax_p=udmax,.fpEiMax_n= udmax,.fpEdMax= udmax,.fpEMin= 0,
						  .fpUiMax=0, .fpDt=CTRL_DT};					 /*Dt*/

ST_PID I_PID={.fpDes=0,.fpFB= 0,						 /*Des, FB*/
						  .fpKp=25,.fpKi= 0, .fpKd=0,					 /*Kp, Ki, Kd*/
						  .fpUp=0,.fpUi= 0,.fpUd= 0,					 /*Up, Ui, Ud*/
						  .fpE=0, .fpPreE=0,.fpSumE= 0,.fpU= 0,				 /*E, PreE, SumE, U*/
						  .fpUMax=udmax,.fpEpMax=udmax , .fpEiMax_p=udmax,.fpEiMax_n= udmax,.fpEdMax= udmax,.fpEMin= 0,
						  .fpUiMax=0, .fpDt=CTRL_DT};					 /*Dt*/
ST_PR I_PR_PID={.fpE=0,.fpPreE=0,.fpPre_PreE=0,.fpSumE=0,
			 .fpU=0,.pre_fpU=0,.pre_pre_fpU=0,
			 .omiga_c=6.28,.omiga_0=314,.fpDt=0.0001,.Kp=2,.Kr=20
			};

ST_PR U_PR_PID_one={.fpE=0,.fpPreE=0,.fpPre_PreE=0,.fpSumE=0,
			 .fpU=0,.pre_fpU=0,.pre_pre_fpU=0,
			 .omiga_c=6.28,.omiga_0=314,.fpDt=0.0001,.Kp=1,.Kr=50
			};
ST_PR I_PR_PID_one={.fpE=0,.fpPreE=0,.fpPre_PreE=0,.fpSumE=0,
			 .fpU=0,.pre_fpU=0,.pre_pre_fpU=0,
			 .omiga_c=6.28,.omiga_0=314,.fpDt=0.0001,.Kp=2,.Kr=20
			};
ST_PR U_PR_PID={.fpE=0,.fpPreE=0,.fpPre_PreE=0,.fpSumE=0,
			 .fpU=0,.pre_fpU=0,.pre_pre_fpU=0,
			 .fpUMax=7.5f,
			 .omiga_c=7.85f,.omiga_0=314.0f,.fpDt=0.0001f,.Kp=0.42f,.Kr=11.0f
			};
