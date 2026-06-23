#ifndef __SUANFA_H
#define __SUANFA_H

typedef float fp32;
typedef double fp64;


#define CTRL_FREQUENCY 10000   //控制频率
#define CTRL_DT (fp32)(1.0f / CTRL_FREQUENCY)//控制周期


/*PR控制器结构体*/
typedef struct
{
	fp32 fpDes; //控制变量目标值
	fp32 fpFB;	//控制变量反馈值
  

	fp32 fpE;	 //本次偏差
	fp32 fpPreE; //上次偏差
	fp32 fpPre_PreE;//上上次偏差
	
	fp32 fpSumE; //总偏差
	
	fp32 fpU;	 //本次PID运算结果
  fp32 pre_fpU;//上次的输出
	fp32 pre_pre_fpU;//上上次的输出
	
	fp32 fpUMax;	//PID运算后输出最大值及做遇限削弱时的上限值
	
	fp32 fpEMin;	//积分上限

  fp32 omiga_c;
	fp32 omiga_0;
	fp32 Kp;
	fp32 Kr;
	fp32 fpDt; //控制周期
	
  fp32 n0;
	fp32 n1;
	fp32 n2;
	fp32 d1;
	fp32 d2;
	
}ST_PR;

/*PID控制器结构体*/
typedef struct
{
	fp32 fpDes; 				//控制变量目标值
	fp32 fpFB;					//控制变量反馈值
                      
	fp32 fpKp; 					//比例系数Kp
	fp32 fpKi; 					//积分系数Ki
	fp32 fpKd; 					//微分系数Kd
                      
	fp32 fpUp; 					//比例输出
	fp32 fpUi;				  //积分输出
	fp32 fpUd; 					//微分输出
                      
	fp32 fpE;	 					//本次偏差
	fp32 fpPreE; 				//上次偏差
	fp32 fpSumE; 				//总偏差
	fp32 fpU;	 					//本次PID运算结果
                      
	fp32 fpUMax;				//PID运算后输出最大值及做遇限削弱时的上限值
	fp32 fpEpMax;				//比例项输出最大值
	fp32 fpEiMax_p;		 	//积分项输出最大值//positive > 0
	fp32 fpEiMax_n; 		//积分项输出最大值//negative < 0
	fp32 fpEdMax;				//微分项输出最大值
	fp32 fpEMin;				//积分上限

	fp32 fpUiMax;

	fp32 fpDt;				 //控制周期
}ST_PID;

/* Park Transform */
typedef struct    	//park变换参数结构体
{
    float alpha;
    float beta;
    float ud;
    float uq;
    float theta;
} PARK_STRUCT;


typedef struct    	//广义二阶积分参数结构体
{
    // 输入
    fp32 fpU;     	// 当前输入值
    fp32 fpU_1;   	// 上一次输入值
    fp32 fpU_2;   	// 上上次输入值
                    
    // d轴输出
    fp32 fpd;     	// d轴当前输出（同相分量）
    fp32 fpd_1;   	// d轴上一次输出
    fp32 fpd_2;   	// d轴上上次输出
			              
    // q轴输出
    fp32 fpq;     	// q轴当前输出（正交分量）
    fp32 fpq_1;   	// q轴上一次输出
    fp32 fpq_2;   	// q轴上上次输出
                    
    // 滤波器系数
    fp32 fpa;     	// 系数a
    fp32 fplam;   	// 系数λ
    fp32 fpb;     	// 系数b
    fp32 fpc;     	// 系数c
    
    // 中间变量
    fp32 fpx;				
    fp32 fpy;				
    
    // 控制参数
    fp32 frequence; // 目标频率
    float Vac_q;
    float theta;
} CHM_SIGNAL;


typedef struct   		//电角度结构体
{
	
	float theta;   		//电角度
	float w;       		//角频率
	float Ts;      		//采样时间

} FixedangleGenerator ;

extern FixedangleGenerator dianjiaodu;
extern ST_PR U_PR_PID;
extern float k;

void fixed_angle_init(FixedangleGenerator *angle_gen,float Hz,float sample_rate);                 //电角度结构体初始化
float fixed_angle_update(FixedangleGenerator *angle_gen);                                         //电角度结构体更新
void fixed_angle_update_1(FixedangleGenerator *angle_gen);
void Electric_Angle_Update(FixedangleGenerator *angle_gen);   // 电角度更新（控制算法接口）
void SOGI(volatile CHM_SIGNAL*pll);                                              				          //广义二阶积分
void Park_Init(PARK_STRUCT *p);                                                  				          //park变换结构体初始化
void Park_Func(PARK_STRUCT *p, float alpha, float beta, float sinf,float cosf, int park_sele);		//park变换
void iPark_Func(PARK_STRUCT *p, float ud, float uq, float sinf,float cosf, int park_sele); 				//反park变换
void PI_Controller(ST_PID *pstPid);                                              				          //PI控制器
float my_clip(float fpValue, float fpMin, float fpMax);                          				          //限幅
void PLL_Control(CHM_SIGNAL*signal);																															//PLL锁相环
void PR_Controller(ST_PR *pstPid);                                                                //PR控制器
void PR_Init(ST_PR *pstPid);																																			//PR控制器公式实现
#endif
