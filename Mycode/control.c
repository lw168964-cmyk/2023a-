#include "control.h"
#include "main.h"
#include "math.h"
#include "sample.h"
#include "arm_math.h"
#include "suanfa.h"
#include "initial.h"


extern ST_ELEC_OBS shujv;
extern ST_PR U_PR_PID;
//fp32 dataA,dataB;//这个是用来调试方便观察变量

void SPWM_control(float U)
{

	if(U>V_BUS_DC){U=V_BUS_DC;}
	else if(U<=-V_BUS_DC){U=-V_BUS_DC;}

//	dataA = FULLDUTY*U/V_BUS_DC;
//	dataB = 0.5f*FULLDUTY + 0.5f*FULLDUTY*U/V_BUS_DC;
	hhrtim1.Instance->sTimerxRegs[0].CMP1xR = (U/V_BUS_DC)*FULLDUTY ;
	hhrtim1.Instance->sTimerxRegs[1].CMP1xR = 17000+(U/V_BUS_DC)*FULLDUTY;

}

/* SPWM更新——接收归一化参考值（已除以V_BUS_DC） */
void SPWM_Update(float ref_norm)
{
    if (ref_norm > 1.0f)  { ref_norm = 1.0f; }
    else if (ref_norm < -1.0f) { ref_norm = -1.0f; }

    hhrtim1.Instance->sTimerxRegs[0].CMP1xR = ref_norm * FULLDUTY;
    hhrtim1.Instance->sTimerxRegs[1].CMP1xR = 17000 + ref_norm * FULLDUTY;
}

float U_d_feedback=0;
float U_q_feedback=0;
float I_d_feedback=0;
float I_q_feedback=0;
float U_alpha1=0;     //独立运行
float U_alpha2=0;     //并联或并网
float U_alpha3=0;     //并联
float tiaozhibi = 1.0f/50.0f;
float sinF=0;
float cosF=0;
float cd=0;
float cq=0;
float ud=0;
float uq=0;


CHM_SIGNAL input_volt1={.frequence=50,.fpd=0,.fpd_1=0,.fpd_2=0,.fpU=0,.fpU_1=0,.fpU_2=0,.fpq=0,.fpq_1=0,.fpq_2=0,.theta=0};   //独立电压环参数结构体
CHM_SIGNAL input_current1={.frequence=50,.fpd=0,.fpd_1=0,.fpd_2=0,.fpU=0,.fpU_1=0,.fpU_2=0,.fpq=0,.fpq_1=0,.fpq_2=0,.theta=0};//独立电流环参数结构体
	
CHM_SIGNAL input_volt2={.frequence=50,.fpd=0,.fpd_1=0,.fpd_2=0,.fpU=0,.fpU_1=0,.fpU_2=0,.fpq=0,.fpq_1=0,.fpq_2=0,.theta=0};   //并联或并网电压环参数结构体
CHM_SIGNAL input_current2={.frequence=50,.fpd=0,.fpd_1=0,.fpd_2=0,.fpU=0,.fpU_1=0,.fpU_2=0,.fpq=0,.fpq_1=0,.fpq_2=0,.theta=0};//并联或并网独立电流环参数结构体
	
CHM_SIGNAL input_volt3={.frequence=50,.fpd=0,.fpd_1=0,.fpd_2=0,.fpU=0,.fpU_1=0,.fpU_2=0,.fpq=0,.fpq_1=0,.fpq_2=0,.theta=0};   //并联或并网电压环参数结构体
CHM_SIGNAL input_current3={.frequence=50,.fpd=0,.fpd_1=0,.fpd_2=0,.fpU=0,.fpU_1=0,.fpU_2=0,.fpq=0,.fpq_1=0,.fpq_2=0,.theta=0};//并联或并网独立电流环参数结构体
	
PARK_STRUCT input_park_V={.alpha=0,.beta=0,.theta=0,.ud=0,.uq=0};//独立电压park变换参数结构体
PARK_STRUCT input_park_I={.alpha=0,.beta=0,.theta=0,.ud=0,.uq=0};//独立电流park变换参数结构体

/* 控制算法全局变量定义 */
float U_Feedforward_K = 1.00f;   // 电压前馈系数，按实测有效值慢环修正

FixedangleGenerator Electric_Angle = {
    .theta = 0,
    .w = 314.159265f,   // 2*PI*50Hz
    .Ts = 0.0001f       // 1/10000
};

// 基波电压PR控制器（50Hz）：负责修正瞬时电压误差，输出只作为小幅补偿量。
ST_PR Voltage_PR = {
    .fpE = 0, .fpPreE = 0, .fpPre_PreE = 0, .fpSumE = 0,
    .fpU = 0, .pre_fpU = 0, .pre_pre_fpU = 0,
    .fpUMax = U_PR_OUT_MAX,
    .omiga_c = PI, .omiga_0 = 100.0f * PI,
    .fpDt = CTRL_DT, .Kp = 0.004f, .Kr = 9.0f
};

// 3次谐波电压PR控制器（150Hz）：目标为0，用于压低输出电压中的3次谐波。
ST_PR Voltage_PR_3rd = {
    .fpE = 0, .fpPreE = 0, .fpPre_PreE = 0, .fpSumE = 0,
    .fpU = 0, .pre_fpU = 0, .pre_pre_fpU = 0,
    .fpUMax = U_PR_3RD_OUT_MAX,
    .omiga_c = U_PR_HARMONIC_OMEGA_C, .omiga_0 = 300.0f * PI,
    .fpDt = CTRL_DT, .Kp = 0.0f, .Kr = U_PR_3RD_KR
};

// 5次谐波电压PR控制器（250Hz）：目标为0，用于压低输出电压中的5次谐波。
ST_PR Voltage_PR_5th = {
    .fpE = 0, .fpPreE = 0, .fpPre_PreE = 0, .fpSumE = 0,
    .fpU = 0, .pre_fpU = 0, .pre_pre_fpU = 0,
    .fpUMax = U_PR_5TH_OUT_MAX,
    .omiga_c = U_PR_HARMONIC_OMEGA_C, .omiga_0 = 500.0f * PI,
    .fpDt = CTRL_DT, .Kp = 0.0f, .Kr = U_PR_5TH_KR
};

// 电流PI内环控制器预留。当前离网稳定版本没有直接调用PI内环，而是采用小电流阻尼抑制LC振荡。
ST_PID Current_PI = {
    .fpDes = 0, .fpFB = 0,
    .fpKp = 2.0f, .fpKi = 0.0f, .fpKd = 0.0f,
    .fpUp = 0, .fpUi = 0, .fpUd = 0,
    .fpE = 0, .fpPreE = 0, .fpSumE = 0, .fpU = 0,
    .fpUMax = 100.0f, .fpEpMax = 100.0f,
    .fpEiMax_p = 100.0f, .fpEiMax_n = -100.0f,
    .fpEdMax = 100.0f, .fpEMin = 0,
    .fpUiMax = 0, .fpDt = CTRL_DT
};


/*
 * 离网单相逆变控制主环：
 * 1) 电压给定以前馈正弦为主，保证输出波形基准干净；
 * 2) RMS慢环只微调前馈系数U_Feedforward_K，用于补偿空载/带载有效值差；
 * 3) 基波PR只做瞬时电压小补偿，避免PR过度参与导致THD升高；
 * 4) 3/5次谐波PR以0为目标，选择性抵消低次谐波；
 * 5) 电流通道当前只保留虚拟阻尼，不放大成电流参考，减小空载噪声影响。
 */
void Volt_Current_Loop_Control(float des,float sita)//电压+电流环控制,独立运行控制 ，离网独立运行
{
 
        // 1. 采样换算：把ADC原始值换算为控制器使用的实际电压、电流值。
        //    shujv用于原始采样换算，Sample_Value用于后续控制计算。
        Cal_ACVolt_V(&shujv);
        Cal_ACVolt_I(&shujv);
        Sample_Value.ACvoltage = shujv.fpVolt;
        Sample_Value.ACcurrent = shujv.fpCrt;
        Cal_DCVolt(&Sample_Value);
        Cal_DCCurrent(&Sample_Value);

        // 2. 更新有效值。U_RMS用于电压闭环校正，I_RMS用于判断是否进入带载快速修正。
        //    RMS窗口为一个工频周期，适合做慢速幅值校准。
        U_RMS = RMS_Update(&U_RMS_Calculator, Sample_Value.ACvoltage);
        I_RMS = RMS_Update(&I_RMS_Calculator, Sample_Value.ACcurrent);

        static uint8_t pr_is_initialized = 0;
        if (!pr_is_initialized)
        {
            // PR系数只初始化一次；参数在control.h中定义，避免运行中重复计算系数。
            PR_Init(&Voltage_PR);
            PR_Init(&Voltage_PR_3rd);
            PR_Init(&Voltage_PR_5th);
            pr_is_initialized = 1;
        }

        // 调用处传入的是峰值（spwm.c: g_single_Uref * SQRT2）。
        // voltage_ref_peak用于瞬时正弦给定，voltage_ref_rms用于RMS慢环比较。
        float voltage_ref_peak = des;
        if (voltage_ref_peak <= 0.0f)
        {
            voltage_ref_peak = U_RMS_Target * SQRT2;
        }
        float voltage_ref_rms = voltage_ref_peak / SQRT2;

        // 3. 有效值慢环：微调前馈系数，使空载/带载都收敛到目标Vrms。
        //    这个环只改U_Feedforward_K，不直接叠加瞬时控制输出，因此对THD影响较小。
        static uint16_t rms_trim_count = 0;
        static uint8_t rms_filter_ready = 0;
        static float filtered_u_rms = 0.0f;
        if (U_RMS_Calculator.isBufferFull)
        {
            rms_trim_count++;
            if (!rms_filter_ready)
            {
                filtered_u_rms = U_RMS;
                rms_filter_ready = 1;
            }
            else
            {
                filtered_u_rms += U_RMS_FILTER_ALPHA * (U_RMS - filtered_u_rms);
            }

            // filtered_u_rms降低RMS计算抖动，raw_rms_error为目标有效值与实测有效值的差。
            float raw_rms_error = voltage_ref_rms - filtered_u_rms;
            uint8_t fast_trim = 0;
            if ((I_RMS > I_RMS_LOAD_TH) ||
                (raw_rms_error > U_RMS_FAST_ERR) ||
                (raw_rms_error < -U_RMS_FAST_ERR))
            {
                fast_trim = 1;
            }

            // 带载或误差较大时用快速参数；空载小误差时用空载参数，减小过冲和THD变化。
            uint16_t trim_period = fast_trim ? U_RMS_LOAD_PERIOD : U_RMS_TRIM_PERIOD;
            if (rms_trim_count >= (RMS_SAMPLE_COUNT * trim_period))
            {
                float trim_deadband = fast_trim ? U_RMS_LOAD_DEADBAND : U_RMS_TRIM_DEADBAND;
                float trim_ki = fast_trim ? U_RMS_LOAD_KI : U_RMS_TRIM_KI;
                float rms_error = raw_rms_error;

                // 死区内不调节，避免24V附近来回抖动；死区外扣除死区，保证调节连续。
                if (rms_error > trim_deadband)
                {
                    rms_error -= trim_deadband;
                }
                else if (rms_error < -trim_deadband)
                {
                    rms_error += trim_deadband;
                }
                else
                {
                    rms_error = 0.0f;
                }

                // trim_step为本次前馈系数修正量。正值升压，负值降压。
                float trim_step = trim_ki * rms_error;
                float trim_max_step = fast_trim ? U_RMS_LOAD_MAX_STEP : U_RMS_TRIM_MAX_STEP;
                if (fast_trim && (trim_step != 0.0f))
                {
                    // 带载时设置最小步进，避免负载突变后修正过慢。
                    if ((trim_step > 0.0f) && (trim_step < U_RMS_LOAD_MIN_STEP))
                    {
                        trim_step = U_RMS_LOAD_MIN_STEP;
                    }
                    else if ((trim_step < 0.0f) && (trim_step > -U_RMS_LOAD_MIN_STEP))
                    {
                        trim_step = -U_RMS_LOAD_MIN_STEP;
                    }
                }

                if (trim_step > trim_max_step)
                {
                    trim_step = trim_max_step;
                }
                else if (trim_step < -trim_max_step)
                {
                    trim_step = -trim_max_step;
                }

                // 前馈系数是幅值主调节量，最终作用在正弦参考上。
                U_Feedforward_K += trim_step;

                if (U_Feedforward_K > U_FF_K_MAX)
                {
                    U_Feedforward_K = U_FF_K_MAX;
                }
                else if (U_Feedforward_K < U_FF_K_MIN)
                {
                    U_Feedforward_K = U_FF_K_MIN;
                }

                rms_trim_count = 0;
            }
        }

       // 4. 生成50Hz瞬时电压参考值。相位直接使用中断里传入的sita，避免双角度源造成相位偏差。
       //    该正弦量是输出电压的主体，后续PR/阻尼只是在它上面做小幅修正。
       Electric_Angle.theta = sita;
       float voltage_ref = voltage_ref_peak * arm_sin_f32(sita);

       // 5. 基波电压PR外环：只做小幅瞬时电压补偿，幅值主要由正弦前馈和RMS慢环决定。
       //    fpDes为当前正弦电压目标，fpFB为采样到的交流侧电压瞬时值。
       Voltage_PR.fpDes = voltage_ref;
       Voltage_PR.fpFB = Sample_Value.ACvoltage;
       PR_Controller(&Voltage_PR);
       if (Voltage_PR.fpU > U_PR_OUT_MAX)
       {
           Voltage_PR.fpU = U_PR_OUT_MAX;
           Voltage_PR.pre_fpU = U_PR_OUT_MAX;
       }
       else if (Voltage_PR.fpU < -U_PR_OUT_MAX)
       {
           Voltage_PR.fpU = -U_PR_OUT_MAX;
           Voltage_PR.pre_fpU = -U_PR_OUT_MAX;
       }
       float voltage_comp = Voltage_PR.fpU;

       // 6. 3次、5次谐波选择性补偿：目标为0，只提取并抵消输出电压中的低次谐波。
       //    这部分只在U_HARMONIC_COMP_ENABLE开启时参与，限幅较小，避免反向注入谐波。
       float harmonic_comp = 0.0f;
#if U_HARMONIC_COMP_ENABLE
       Voltage_PR_3rd.fpDes = 0.0f;
       Voltage_PR_3rd.fpFB = Sample_Value.ACvoltage;
       PR_Controller(&Voltage_PR_3rd);
       Voltage_PR_3rd.fpU = my_clip(Voltage_PR_3rd.fpU, -U_PR_3RD_OUT_MAX, U_PR_3RD_OUT_MAX);
       Voltage_PR_3rd.pre_fpU = Voltage_PR_3rd.fpU;

       Voltage_PR_5th.fpDes = 0.0f;
       Voltage_PR_5th.fpFB = Sample_Value.ACvoltage;
       PR_Controller(&Voltage_PR_5th);
       Voltage_PR_5th.fpU = my_clip(Voltage_PR_5th.fpU, -U_PR_5TH_OUT_MAX, U_PR_5TH_OUT_MAX);
       Voltage_PR_5th.pre_fpU = Voltage_PR_5th.fpU;

       // 谐波PR输出与基波补偿一起叠加到调制参考中，用于降低THD。
       harmonic_comp = Voltage_PR_3rd.fpU + Voltage_PR_5th.fpU;
#else
       Voltage_PR_3rd.fpE = 0.0f;
       Voltage_PR_3rd.fpPreE = 0.0f;
       Voltage_PR_3rd.fpPre_PreE = 0.0f;
       Voltage_PR_3rd.fpU = 0.0f;
       Voltage_PR_3rd.pre_fpU = 0.0f;
       Voltage_PR_3rd.pre_pre_fpU = 0.0f;
       Voltage_PR_5th.fpE = 0.0f;
       Voltage_PR_5th.fpPreE = 0.0f;
       Voltage_PR_5th.fpPre_PreE = 0.0f;
       Voltage_PR_5th.fpU = 0.0f;
       Voltage_PR_5th.pre_fpU = 0.0f;
       Voltage_PR_5th.pre_pre_fpU = 0.0f;
#endif

       // 7. 电流虚拟阻尼：空载时电流采样噪声占比高，不再把电压PR变成电流参考放大。
       //    这里只保留很小的负反馈阻尼，抑制LC振荡和负载切换瞬态。
       float current_damping = -I_DAMPING_K * I_Feedback_K * Sample_Value.ACcurrent;

       // 8. 最终调制量：
       //    正弦前馈负责主体幅值，基波PR修正瞬时误差，谐波PR压低低次谐波，电流阻尼抑制振荡。
       //    除以V_BUS_DC后得到归一化SPWM参考，并限制在0.95以内给母线波动和死区留裕量。
       float ref_norm = (U_Feedforward_K * voltage_ref + voltage_comp + harmonic_comp + current_damping) / V_BUS_DC;
       ref_norm = my_clip(ref_norm, -0.95f, 0.95f);

        SPWM_Update(ref_norm);
}

void Volt_Current_Loop_Control_one(float des,float sita)//并网测试
{
    static ST_PID grid_one_pll_pid = {
        .fpDes = 0.0f, .fpFB = 0.0f,
        .fpKp = 0.30f, .fpKi = 3.5f, .fpKd = 0.0f,
        .fpUp = 0.0f, .fpUi = 0.0f, .fpUd = 0.0f,
        .fpE = 0.0f, .fpPreE = 0.0f, .fpSumE = 0.0f, .fpU = 0.0f,
        .fpUMax = 8.0f, .fpEpMax = 100.0f,
        .fpEiMax_p = 100.0f, .fpEiMax_n = -100.0f,
        .fpEdMax = 100.0f, .fpEMin = 0.0f,
        .fpUiMax = 0.0f, .fpDt = CTRL_DT
    };
    static ST_PID grid_one_id_pid = {
        .fpDes = 0.0f, .fpFB = 0.0f,
        .fpKp = 3.0f, .fpKi = 450.0f, .fpKd = 0.0f,
        .fpUp = 0.0f, .fpUi = 0.0f, .fpUd = 0.0f,
        .fpE = 0.0f, .fpPreE = 0.0f, .fpSumE = 0.0f, .fpU = 0.0f,
        .fpUMax = 8.0f, .fpEpMax = 8.0f,
        .fpEiMax_p = 8.0f, .fpEiMax_n = -8.0f,
        .fpEdMax = 8.0f, .fpEMin = 0.0f,
        .fpUiMax = 0.0f, .fpDt = CTRL_DT
    };
    static ST_PID grid_one_iq_pid = {
        .fpDes = 0.0f, .fpFB = 0.0f,
        .fpKp = 3.0f, .fpKi = 450.0f, .fpKd = 0.0f,
        .fpUp = 0.0f, .fpUi = 0.0f, .fpUd = 0.0f,
        .fpE = 0.0f, .fpPreE = 0.0f, .fpSumE = 0.0f, .fpU = 0.0f,
        .fpUMax = 8.0f, .fpEpMax = 8.0f,
        .fpEiMax_p = 8.0f, .fpEiMax_n = -8.0f,
        .fpEdMax = 8.0f, .fpEMin = 0.0f,
        .fpUiMax = 0.0f, .fpDt = CTRL_DT
    };
    static uint8_t grid_one_pll_locked = 0;
    static uint8_t grid_one_pwm_started = 0;
    static uint16_t pll_lock_count = 0;
    static uint16_t pll_unlock_count = 0;
    static float iref_ramp_rms = 0.0f;
    static float grid_mag_lpf = 0.0f;

    const float GRID_ONE_IREF_RMS = 2.0f;      // 单台向电网送2A有效值
    const float GRID_ONE_IREF_GAIN = 1.00f;    // dq轴目标为峰值，先按2A有效值给定
    const float GRID_ONE_IREF_POLARITY = 1.0f; // 若实际为吸收功率，改为-1.0f
    const float GRID_ONE_V_FF_K = 1.00f;
    const float GRID_ONE_L_DECOUPLE_K = 0.80f;
    const float GRID_ONE_MOD_MAX = 0.90f;
    const float GRID_ONE_LOCK_MAG_MIN = 5.0f;
    const float GRID_ONE_LOCK_Q_MAX = 2.5f;

    (void)des;
    (void)sita;

    Cal_ACVolt_V(&shujv);
    Cal_ACVolt_I(&shujv);
    input_volt3.fpU = shujv.fpVolt;
    input_current3.fpU = shujv.fpCrt;
    Sample_Value.ACvoltage = input_volt3.fpU;
    Sample_Value.ACcurrent = input_current3.fpU;

    SOGI(&input_volt3);
    input_current3.frequence = input_volt3.frequence;
    SOGI(&input_current3);

    float pll_alpha = input_volt3.fpd;
    float pll_beta = input_volt3.fpq;
    float theta_dq = input_volt3.theta + PI / 2.0f;
    float cos_dq = arm_cos_f32(theta_dq);
    float sin_dq = arm_sin_f32(theta_dq);
    float pll_q = -sin_dq * pll_alpha + cos_dq * pll_beta;

    grid_one_pll_pid.fpDes = 0.0f;
    grid_one_pll_pid.fpFB = pll_q;
    PI_Controller(&grid_one_pll_pid);

    float pll_omega = 100.0f * PI + grid_one_pll_pid.fpU;
    input_volt3.frequence = pll_omega / (2.0f * PI);
    input_volt3.theta += pll_omega * CTRL_DT;
    while (input_volt3.theta > 2.0f * PI)
    {
        input_volt3.theta -= 2.0f * PI;
    }
    while (input_volt3.theta < 0.0f)
    {
        input_volt3.theta += 2.0f * PI;
    }

    float grid_mag = sqrtf(input_volt3.fpd * input_volt3.fpd + input_volt3.fpq * input_volt3.fpq);
    if (grid_mag_lpf <= 0.1f)
    {
        grid_mag_lpf = grid_mag;
    }
    else
    {
        grid_mag_lpf += 0.02f * (grid_mag - grid_mag_lpf);
    }

    float v_grid_d = cos_dq * input_volt3.fpd + sin_dq * input_volt3.fpq;
    float v_grid_q = -sin_dq * input_volt3.fpd + cos_dq * input_volt3.fpq;
    float i_grid_d = cos_dq * input_current3.fpd + sin_dq * input_current3.fpq;
    float i_grid_q = -sin_dq * input_current3.fpd + cos_dq * input_current3.fpq;

    U_d_feedback = v_grid_d;
    U_q_feedback = v_grid_q;
    I_d_feedback = i_grid_d;
    I_q_feedback = i_grid_q;

    float pll_abs_q = (pll_q >= 0.0f) ? pll_q : -pll_q;
    uint8_t pll_now_ok = 0;
    if ((grid_mag > GRID_ONE_LOCK_MAG_MIN) &&
        (input_volt3.frequence > 45.0f) &&
        (input_volt3.frequence < 55.0f) &&
        (pll_abs_q < GRID_ONE_LOCK_Q_MAX))
    {
        pll_now_ok = 1;
    }

    if (pll_now_ok)
    {
        if (pll_lock_count < 2000)
        {
            pll_lock_count++;
        }
        pll_unlock_count = 0;
    }
    else
    {
        pll_lock_count = 0;
        if (pll_unlock_count < 300)
        {
            pll_unlock_count++;
        }
    }

    if ((!grid_one_pll_locked) && (pll_lock_count >= 2000))
    {
        grid_one_pll_locked = 1;
    }
    else if (grid_one_pll_locked && (pll_unlock_count >= 300))
    {
        grid_one_pll_locked = 0;
        grid_one_pwm_started = 0;
    }

    if (!grid_one_pll_locked)
    {
        iref_ramp_rms = 0.0f;
        grid_mag_lpf = 0.0f;
        grid_one_id_pid.fpSumE = 0.0f;
        grid_one_iq_pid.fpSumE = 0.0f;
        grid_one_id_pid.fpU = 0.0f;
        grid_one_iq_pid.fpU = 0.0f;
        U_alpha3 = 0.0f;
        SPWM_Update(0.0f);
        HAL_HRTIM_WaveformOutputStop(&hhrtim1, HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2);
        HAL_HRTIM_WaveformOutputStop(&hhrtim1, HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2);
        return;
    }

    if (!grid_one_pwm_started)
    {
        SPWM_Update(0.0f);
        HAL_HRTIM_WaveformCounterStart(&hhrtim1, HRTIM_TIMERID_MASTER);
        HAL_HRTIM_WaveformCounterStart(&hhrtim1, HRTIM_TIMERID_TIMER_A);
        HAL_HRTIM_WaveformCounterStart(&hhrtim1, HRTIM_TIMERID_TIMER_B);
        HAL_HRTIM_WaveformOutputStart(&hhrtim1, HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2);
        HAL_HRTIM_SimplePWMStart(&hhrtim1, HRTIM_TIMERINDEX_TIMER_A, HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2);
        HAL_HRTIM_WaveformOutputStart(&hhrtim1, HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2);
        HAL_HRTIM_SimplePWMStart(&hhrtim1, HRTIM_TIMERINDEX_TIMER_B, HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2);
        grid_one_pwm_started = 1;
    }

    float target_iref_rms = my_clip(GRID_ONE_IREF_RMS, 0.0f, GRID_IREF_MAX_RMS);
    if (iref_ramp_rms < target_iref_rms)
    {
        iref_ramp_rms += GRID_IREF_SLEW_STEP;
        if (iref_ramp_rms > target_iref_rms)
        {
            iref_ramp_rms = target_iref_rms;
        }
    }
    else if (iref_ramp_rms > target_iref_rms)
    {
        iref_ramp_rms -= GRID_IREF_SLEW_STEP;
        if (iref_ramp_rms < target_iref_rms)
        {
            iref_ramp_rms = target_iref_rms;
        }
    }

    float id_ref = GRID_ONE_IREF_POLARITY * SQRT2 * iref_ramp_rms * GRID_ONE_IREF_GAIN;
    float iq_ref = 0.0f;

    grid_one_id_pid.fpDes = id_ref;
    grid_one_id_pid.fpFB = i_grid_d;
    PI_Controller(&grid_one_id_pid);

    grid_one_iq_pid.fpDes = iq_ref;
    grid_one_iq_pid.fpFB = i_grid_q;
    PI_Controller(&grid_one_iq_pid);

    float omega_grid = 2.0f * PI * input_volt3.frequence;
    float vd_decouple = -GRID_ONE_L_DECOUPLE_K * omega_grid * diangan * i_grid_q;
    float vq_decouple = GRID_ONE_L_DECOUPLE_K * omega_grid * diangan * i_grid_d;
    float v_inv_d = GRID_ONE_V_FF_K * v_grid_d + grid_one_id_pid.fpU + vd_decouple;
    float v_inv_q = GRID_ONE_V_FF_K * v_grid_q + grid_one_iq_pid.fpU + vq_decouple;

    v_inv_d = my_clip(v_inv_d, -V_BUS_DC * GRID_ONE_MOD_MAX, V_BUS_DC * GRID_ONE_MOD_MAX);
    v_inv_q = my_clip(v_inv_q, -V_BUS_DC * GRID_ONE_MOD_MAX, V_BUS_DC * GRID_ONE_MOD_MAX);

    U_alpha3 = cos_dq * v_inv_d - sin_dq * v_inv_q;
    float ref_norm = U_alpha3 / V_BUS_DC;
    ref_norm = my_clip(ref_norm, -GRID_ONE_MOD_MAX, GRID_ONE_MOD_MAX);
    SPWM_Update(ref_norm);

}

void Current_Loop_Control(float Iref_RMS) //并联或并网
{
    static uint8_t grid_pr_initialized = 0;
    static float iref_ramp_rms = 0.0f;
    static float current_fb_lpf = 0.0f;
    static uint8_t grid_pll_locked = 0;
    static uint8_t grid_pwm_started = 0;
    static uint16_t pll_lock_count = 0;
    static uint16_t pll_unlock_count = 0;

    Cal_ACVolt_V(&shujv);
    Cal_ACVolt_I(&shujv);
	input_volt2.fpU=shujv.fpVolt;//电压瞬时值
	input_current2.fpU=shujv.fpCrt;//电流瞬时值
    current_fb_lpf += GRID_I_FB_LPF_ALPHA * (input_current2.fpU - current_fb_lpf);
	SOGI(&input_volt2);          //对电压进行广义二阶积分
	PLL_Control(&input_volt2);   //进行锁相

    if (!grid_pr_initialized)
    {
        U_PR_PID.fpE = 0.0f;
        U_PR_PID.fpPreE = 0.0f;
        U_PR_PID.fpPre_PreE = 0.0f;
        U_PR_PID.fpU = 0.0f;
        U_PR_PID.pre_fpU = 0.0f;
        U_PR_PID.pre_pre_fpU = 0.0f;
        U_PR_PID.fpUMax = GRID_PR_OUT_MAX;
        U_PR_PID.omiga_c = GRID_PR_OMEGA_C;
        U_PR_PID.omiga_0 = 100.0f * PI;
        U_PR_PID.fpDt = CTRL_DT;
        U_PR_PID.Kp = GRID_PR_KP;
        U_PR_PID.Kr = GRID_PR_KR;
        PR_Init(&U_PR_PID);
        grid_pr_initialized = 1;
    }

    float pll_q_error = PLL_PID.fpFB;
    float pll_abs_q = (pll_q_error >= 0.0f) ? pll_q_error : -pll_q_error;
    float grid_mag = sqrtf(input_volt2.fpd * input_volt2.fpd + input_volt2.fpq * input_volt2.fpq);
    uint8_t pll_now_ok = 0;

    if ((grid_mag > 5.0f) &&
        (input_volt2.frequence > 45.0f) &&
        (input_volt2.frequence < 55.0f) &&
        (pll_abs_q < 2.0f))
    {
        pll_now_ok = 1;
    }

    if (pll_now_ok)
    {
        if (pll_lock_count < 2000)
        {
            pll_lock_count++;
        }
        pll_unlock_count = 0;
    }
    else
    {
        pll_lock_count = 0;
        if (pll_unlock_count < 300)
        {
            pll_unlock_count++;
        }
    }

    if ((!grid_pll_locked) && (pll_lock_count >= 2000))
    {
        grid_pll_locked = 1;
    }
    else if (grid_pll_locked && (pll_unlock_count >= 300))
    {
        grid_pll_locked = 0;
        grid_pwm_started = 0;
    }

    if (!grid_pll_locked)
    {
        iref_ramp_rms = 0.0f;
        U_PR_PID.fpE = 0.0f;
        U_PR_PID.fpPreE = 0.0f;
        U_PR_PID.fpPre_PreE = 0.0f;
        U_PR_PID.fpU = 0.0f;
        U_PR_PID.pre_fpU = 0.0f;
        U_PR_PID.pre_pre_fpU = 0.0f;
        U_alpha2 = 0.0f;
        SPWM_Update(0.0f);
        HAL_HRTIM_WaveformOutputStop(&hhrtim1, HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2);
        HAL_HRTIM_WaveformOutputStop(&hhrtim1, HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2);
        return;
    }

    if (!grid_pwm_started)
    {
        SPWM_Update(0.0f);
        HAL_HRTIM_WaveformCounterStart(&hhrtim1, HRTIM_TIMERID_MASTER);
        HAL_HRTIM_WaveformCounterStart(&hhrtim1, HRTIM_TIMERID_TIMER_A);
        HAL_HRTIM_WaveformCounterStart(&hhrtim1, HRTIM_TIMERID_TIMER_B);
        HAL_HRTIM_WaveformOutputStart(&hhrtim1, HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2);
        HAL_HRTIM_SimplePWMStart(&hhrtim1, HRTIM_TIMERINDEX_TIMER_A, HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2);
        HAL_HRTIM_WaveformOutputStart(&hhrtim1, HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2);
        HAL_HRTIM_SimplePWMStart(&hhrtim1, HRTIM_TIMERINDEX_TIMER_B, HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2);
        grid_pwm_started = 1;
    }

    Iref_RMS = my_clip(Iref_RMS, 0.0f, GRID_IREF_MAX_RMS);
    if (iref_ramp_rms < Iref_RMS)
    {
        iref_ramp_rms += GRID_IREF_SLEW_STEP;
        if (iref_ramp_rms > Iref_RMS)
        {
            iref_ramp_rms = Iref_RMS;
        }
    }
    else if (iref_ramp_rms > Iref_RMS)
    {
        iref_ramp_rms -= GRID_IREF_SLEW_STEP;
        if (iref_ramp_rms < Iref_RMS)
        {
            iref_ramp_rms = Iref_RMS;
        }
    }

    float grid_theta = input_volt2.theta + GRID_PLL_PHASE_COMP;
    float iref_peak = SQRT2 * iref_ramp_rms * GRID_IREF_GAIN;
	U_PR_PID.fpDes = iref_peak * arm_sin_f32(grid_theta);
	U_PR_PID.fpFB = current_fb_lpf;
	PR_Controller(&U_PR_PID);
    U_PR_PID.fpU = my_clip(U_PR_PID.fpU, -GRID_PR_OUT_MAX, GRID_PR_OUT_MAX);
    U_PR_PID.pre_fpU = U_PR_PID.fpU;

    float omega_grid = 2.0f * PI * input_volt2.frequence;
    float inductor_ff = GRID_L_FF_K * diangan * omega_grid * iref_peak * arm_cos_f32(grid_theta);
    inductor_ff = my_clip(inductor_ff, -GRID_L_FF_OUT_MAX, GRID_L_FF_OUT_MAX);
    float ripple_damping = -GRID_I_RIPPLE_DAMP_K * (input_current2.fpU - current_fb_lpf);
    float grid_voltage_ff = GRID_V_FF_K * input_volt2.fpd;

	U_alpha2 = grid_voltage_ff + inductor_ff + U_PR_PID.fpU + ripple_damping;//电压前馈+电感前馈+电流PR
    float ref_norm = U_alpha2 / V_BUS_DC;
    ref_norm = my_clip(ref_norm, -GRID_MOD_MAX, GRID_MOD_MAX);
	SPWM_Update(ref_norm);
	
}





