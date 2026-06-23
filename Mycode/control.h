#ifndef __CONTROL_H
#define __CONTROL_H

#include "initial.h"
#include "hrtim.h"
typedef float fp32;
typedef double fp64;

#define  PointMax 	200 


#define PI	3.14159265358979f 
#define SQRT2	1.41421356237309F
#define CTRL_FREQUENCY 10000//10K   //控制频率
#define dianrong 0.000013     //滤波器电容
#define diangan 0.002        //滤波器电感

#define CTRL_DT (fp32)(1.0f / CTRL_FREQUENCY)//控制周期
#define FULLDUTY 15500     //计数最大值

#define V_BUS_DC 50  //直流母线电压

/* 控制算法参数 */
#define U_RMS_Target      24.0f    // 交流电压有效值目标（Vrms）
#define U_RMS_TRIM_KI     0.0020f  // 空载有效值修正积分系数，压低空载24.3V漂高
#define U_RMS_TRIM_DEADBAND 0.006f // 24V附近小死区，保证空载/带载电压差小于0.04V
#define U_RMS_FILTER_ALPHA 0.20f   // 有效值慢环低通系数，兼顾响应和显示抖动
#define U_RMS_TRIM_PERIOD 1        // 空载每个工频周期修正，避免长时间停在24.3V
#define U_RMS_TRIM_MAX_STEP 0.00080f // 空载前馈修正最大步进，防止过冲和THD回升
#define U_RMS_LOAD_KI      0.0006f // 带载/大误差时的有效值修正积分系数
#define U_RMS_LOAD_DEADBAND 0.02f  // 带载时死区更小，改善稳态负载调整率
#define U_RMS_LOAD_PERIOD  1       // 带载时每个工频周期修正，改善接近24V时的响应
#define U_RMS_LOAD_MIN_STEP 0.00012f // 带载接近目标时的最小前馈修正步进
#define U_RMS_LOAD_MAX_STEP 0.00060f // 带载前馈修正最大步进，避免过冲和THD上升
#define U_RMS_FAST_ERR     0.80f   // 电压误差超过该值时进入快速修正
#define I_RMS_LOAD_TH      0.20f   // 判断带载的电流有效值阈值
#define U_FF_K_MAX        1.40f    // 前馈系数上限，留出19V校正到24V所需增益
#define U_FF_K_MIN        0.70f    // 前馈系数下限
#define I_Feedback_K      1.0f     // 电流反馈缩放系数
#define U_PR_OUT_MAX      3.0f     // 电压PR瞬时补偿限幅，防止过补偿造成THD上升
#define I_DAMPING_K       0.02f    // 空载/轻载电流阻尼系数，过大会放大采样噪声并抬高THD
#define U_HARMONIC_COMP_ENABLE 1    // 只在离网电压外环中启用3/5次谐波选择性补偿
#define U_PR_3RD_OUT_MAX  0.80f    // 3次谐波补偿限幅(V)，过大容易反向注入谐波
#define U_PR_5TH_OUT_MAX  0.60f    // 5次谐波补偿限幅(V)，先保守压低THD
#define U_PR_3RD_KR       3.2f     // 3次谐波PR谐振增益
#define U_PR_5TH_KR       2.4f     // 5次谐波PR谐振增益
#define U_PR_HARMONIC_OMEGA_C (2.0f * PI) // 谐波补偿带宽，兼顾频偏和噪声

/* 并网电流环参数 */
#define GRID_IREF_MAX_RMS       3.0f      // 并网电流有效值上限，先保守限制，避免误设过流
#define GRID_IREF_SLEW_STEP     0.0005f   // 10kHz下约5A/s的电流参考斜坡，减小并网瞬态冲击
#define GRID_IREF_GAIN          1.12f     // 电流幅值校正，补偿L滤波和阻尼造成的有效值偏低
#define GRID_PLL_PHASE_COMP     0.105f    // 电流参考相位超前(rad)，补偿采样/滤波/PWM延时
#define GRID_I_FB_LPF_ALPHA     0.22f     // 电流反馈一阶低通系数，抑制L滤波下的开关纹波
#define GRID_V_FF_K             1.00f     // 电网电压前馈系数
#define GRID_L_FF_K             0.95f     // 电感电压前馈系数，补偿L*dIref/dt
#define GRID_L_FF_OUT_MAX       3.0f      // 电感前馈限幅(V)，避免相位补偿过量
#define GRID_I_RIPPLE_DAMP_K    1.2f      // 高频电流纹波阻尼(V/A)，只作用于raw-lpf部分
#define GRID_PR_KP              0.42f     // 并网电流PR比例增益，L滤波时避免追开关纹波
#define GRID_PR_KR              11.0f     // 并网电流PR谐振增益，保留基波跟踪
#define GRID_PR_OMEGA_C         (2.5f * PI)
#define GRID_PR_OUT_MAX         7.5f      // 电流环补偿电压限幅(V)
#define GRID_MOD_MAX            0.92f     // 最终调制限幅，给电压前馈和死区留裕量

void SPWM_control(float U);
void SPWM_Update(float ref_norm);   // SPWM更新（归一化参考值输入）
void Volt_Current_Loop_Control(float des,float sita);
void Current_Loop_Control(float Iref_RMS); //并联或并网
void PI_Controller(ST_PID *pstPid);
void Volt_Current_Loop_Control_one(float des,float sita);//电压PR + 电流PR
extern float sinData[PointMax];

/* 控制算法全局变量 */
extern float U_Feedforward_K;
extern FixedangleGenerator Electric_Angle;
extern ST_PR Voltage_PR;
extern ST_PR Voltage_PR_3rd;
extern ST_PR Voltage_PR_5th;
extern ST_PID Current_PI;

#endif


