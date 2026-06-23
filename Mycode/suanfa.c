#include "suanfa.h"
#include "main.h"
#include "arm_math.h"
#include "initial.h"


extern FixedangleGenerator dianjiaodu;

/*输出钳位*/
float my_clip(float fpValue, float fpMin, float fpMax)   
{
	if (fpValue <= fpMin)
	{
		return fpMin;
	}
	else if (fpValue >= fpMax)
	{
		return fpMax;
	}
	else
	{
		return fpValue;
	}
}
/*结构体初始化：1.结构体类型 2.基波频率 3.采样频率*/
void fixed_angle_init(FixedangleGenerator *angle_gen,float Hz,float sample_rate)   
{
	 angle_gen->theta=0;
	 angle_gen->Ts=1.0f/sample_rate;
	 angle_gen->w=2*PI*Hz;
}

/*更新结构体，并返回该结构体*/
float fixed_angle_update(FixedangleGenerator *angle_gen)
{
	//更新电角度
	angle_gen->theta+= angle_gen->w*angle_gen->Ts;
	
	//角度归一化
	if(angle_gen->theta>=2*PI)
	{
		angle_gen->theta-=2*PI ;
	}
	return angle_gen->theta ;
}
/*更新结构体*/
void fixed_angle_update_1(FixedangleGenerator *angle_gen)
{
	//更新电角度
	angle_gen->theta+= angle_gen->w*angle_gen->Ts;

	//角度归一化
	if(angle_gen->theta>=2*PI)
	{
		angle_gen->theta-=2*PI ;
	}
}

/* 电角度更新——控制算法统一接口 */
void Electric_Angle_Update(FixedangleGenerator *angle_gen)
{
    fixed_angle_update_1(angle_gen);
}

/* 广义二阶积分 */
void SOGI(volatile CHM_SIGNAL*pll)
{

	float omi=2*PI*pll->frequence;//工作频率
	pll->fpx = 2*k*omi*CTRL_DT;
	pll->fpy = omi*omi*CTRL_DT*CTRL_DT;
	pll->fplam = 0.5f*omi*CTRL_DT;
	pll->fpa = pll->fpx/(pll->fpx+pll->fpy+4);
	pll->fpb = (8-2*pll->fpy)/(pll->fpx+pll->fpy+4);
	pll->fpc = (pll->fpx-pll->fpy-4)/(pll->fpx+pll->fpy+4);

	pll->fpd = pll->fpa * pll->fpU - pll->fpa * pll->fpU_2 + pll->fpb * pll->fpd_1 + pll->fpc * pll->fpd_2;
	pll->fpq = pll->fpb * pll->fpq_1 + pll->fpc * pll->fpq_2 + pll->fplam * pll->fpa * (pll->fpU + 2*pll->fpU_1 + pll->fpU_2);
	pll->fpU_2 = pll->fpU_1;
	pll->fpU_1 = pll->fpU;
	pll->fpd_2 = pll->fpd_1;
	pll->fpd_1 = pll->fpd;
	pll->fpq_2 = pll->fpq_1;
	pll->fpq_1 = pll->fpq;

}

/* park变换参数结构体初始化 */
void Park_Init(PARK_STRUCT *p)
{
    p->alpha = 0;
    p->beta = 0;
    p->theta = 0;
    p->ud = 0;
    p->uq = 0;
}

//park变换
/* alpha beta 0 to dq0 */
void Park_Func(PARK_STRUCT *p, float alpha, float beta, float sinf,float cosf, int park_sele)
{

//    float p_cos = arm_cos_f32(theta);
//    float p_sin = arm_sin_f32(theta);
    if (park_sele == 1)
    {
        /* cos */
        p->ud = cosf * alpha + sinf * beta;
        p->uq = cosf * beta - sinf * alpha;
    }
    else
    {
        /* sin */
        p->ud = sinf * alpha - cosf * beta;
        p->uq = cosf * alpha + sinf * beta;
    }
}

//反park变换
/* dq0 to alpha beta 0 */
void iPark_Func(PARK_STRUCT *p, float ud, float uq, float sinf,float cosf, int park_sele)
{
//    float p_cos = arm_cos_f32(theta);
//    float p_sin = arm_sin_f32(theta);
    if (park_sele == 1)
    {
        /* cos */
        p->alpha = cosf * ud - sinf * uq;
        p->beta = sinf * ud + cosf * uq;
    }
    else
    {
        /* sin */
        p->alpha = sinf * ud + cosf * uq;
        p->beta = -cosf * ud + sinf * uq;
    }
}
/*PI控制器*/
void PI_Controller(ST_PID *pstPid)
{
	pstPid->fpE = pstPid->fpDes - pstPid->fpFB; //计算当前偏差	
	pstPid->fpSumE += pstPid->fpE; //计算偏差累积
	pstPid->fpUi = pstPid->fpKi * pstPid->fpDt * pstPid->fpSumE;
	pstPid->fpUp = my_clip(pstPid->fpKp * pstPid->fpE, -pstPid->fpEpMax, pstPid->fpEpMax);
	pstPid->fpU = pstPid->fpUp + pstPid->fpUi;
	pstPid->fpPreE = pstPid->fpE; //保存本次偏差

	/*输出限幅*/
	pstPid->fpU = my_clip(pstPid->fpU, -pstPid->fpUMax, pstPid->fpUMax);
}

void PLL_Control(CHM_SIGNAL*signal)
{
    // 假设fpd = alpha, fpq = beta (从SOGI输出)
    float alpha = signal->fpd;
    float beta = signal->fpq;
    
    // d轴滞后α轴90度的Park变换：变换角度 = theta + PI/2
    float theta_dq = signal->theta + PI / 2.0f;
    float cos_dq = arm_cos_f32(theta_dq);
    float sin_dq = arm_sin_f32(theta_dq);
    
    // Park变换
    float d = cos_dq * alpha + sin_dq * beta;
    float q = -sin_dq * alpha + cos_dq * beta;
    
    // 控制q轴为0
    PLL_PID.fpDes = 0.0f;
    PLL_PID.fpFB = q;
    PI_Controller(&PLL_PID);
    
    // 前馈 + PI输出得到角频率
    float omega =100.0f * PI + PLL_PID.fpU;
    signal->frequence = omega / (2.0f * PI);
    
    // 积分得到角度
    signal->theta += omega * CTRL_DT;
    
    // 角度归一化
    while (signal->theta > 2.0f * PI)
    {
        signal->theta -= 2.0f * PI;
    }
    while (signal->theta < 0.0f)
    {
        signal->theta += 2.0f * PI;
    }
}

void PR_Init(ST_PR *pstPid)//PR控制器公式实现
{
	pstPid->n0=((4+4*pstPid->fpDt*pstPid->omiga_c+pstPid->omiga_0*pstPid->omiga_0*pstPid->fpDt*pstPid->fpDt)*pstPid->Kp+4*pstPid->Kr*pstPid->fpDt*pstPid->omiga_c)/(4+4*pstPid->fpDt*pstPid->omiga_c+pstPid->omiga_0*pstPid->omiga_0*pstPid->fpDt*pstPid->fpDt);
	pstPid->n1=pstPid->Kp*(2*pstPid->omiga_0*pstPid->omiga_0*pstPid->fpDt*pstPid->fpDt-8)/(4+4*pstPid->fpDt*pstPid->omiga_c+pstPid->omiga_0*pstPid->omiga_0*pstPid->fpDt*pstPid->fpDt);
	pstPid->n2=((4-4*pstPid->fpDt*pstPid->omiga_c+pstPid->omiga_0*pstPid->omiga_0*pstPid->fpDt*pstPid->fpDt)*pstPid->Kp-4*pstPid->Kr*pstPid->fpDt*pstPid->omiga_c)/(4+4*pstPid->fpDt*pstPid->omiga_c+pstPid->omiga_0*pstPid->omiga_0*pstPid->fpDt*pstPid->fpDt);
	pstPid->d1=(2*pstPid->omiga_0*pstPid->omiga_0*pstPid->fpDt*pstPid->fpDt-8)/(4+4*pstPid->fpDt*pstPid->omiga_c+pstPid->omiga_0*pstPid->omiga_0*pstPid->fpDt*pstPid->fpDt);
	pstPid->d2=(4-4*pstPid->fpDt*pstPid->omiga_c+pstPid->omiga_0*pstPid->omiga_0*pstPid->fpDt*pstPid->fpDt)/(4+4*pstPid->fpDt*pstPid->omiga_c+pstPid->omiga_0*pstPid->omiga_0*pstPid->fpDt*pstPid->fpDt);
}
	
void PR_Controller(ST_PR *pstPid)
{
	pstPid->fpE = pstPid->fpDes - pstPid->fpFB;
	pstPid->fpU=pstPid->n0*pstPid->fpE+pstPid->n1*pstPid->fpPreE+pstPid->n2*pstPid->fpPre_PreE-pstPid->d1*pstPid->pre_fpU-pstPid->d2*pstPid->pre_pre_fpU;
	
	pstPid->fpPre_PreE=pstPid->fpPreE;//迭代结果
	pstPid->fpPreE = pstPid->fpE; //保存本次偏差
	
	
	
	pstPid->pre_pre_fpU=pstPid->pre_fpU;
	pstPid->pre_fpU=pstPid->fpU;
	//pstPid->fpU = my_clip(pstPid->fpU, -pstPid->fpUMax, pstPid->fpUMax);
}
