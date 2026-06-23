#ifndef __OLEDUI_H
#define __OLEDUI_H
#include "stm32g4xx_hal.h"
#include "OLED.h"
#include "key.h"
#include "hrtim.h"
#include "suanfa.h"
#include "tim.h"

// -------------------------- UI状态枚举 --------------------------
typedef enum {
    UI_START = 0,        // 开始界面（选择单网/并网）
    UI_SINGLE_SET,       // 单网模式-参数设定界面
    UI_SINGLE_MEASURE,   // 单网模式-测量显示界面
    UI_PARALLEL_SET,     // 并网模式-参数设定界面
    UI_PARALLEL_MEASURE,  // 并网模式-测量显示界面
    UI_BINGWANG_SET,     // 空载模式-参数设定界面
    UI_BINGWANG_MEASURE,  // 空载模式-测量显示界面
} UI_State;

// -------------------------- 全局变量声明 --------------------------
extern UI_State g_current_ui;  // 当前UI界面状态
extern float g_single_U0;      // 单网模式-输出电压（示例值：24.01V）
extern float g_single_I0;    // 单网模式-基准电流（默认2A，可调节）
extern float g_single_f0;    // 单网模式-频率（默认50Hz）
extern float g_parallel_I0;  // 并网模式-基准电流（默认4A，可调节）
extern float g_parallel_U0;    // 并网模式-输出电压
extern float g_parallel_I01;   // 并网模式-分路电流1
extern float g_parallel_I02;   // 并网模式-分路电流2
extern float g_parallel_K;
extern float g_parallel_Uref;
extern float g_bingwang_I0;
extern float g_bingwang_U0;
extern uint8_t work_mode ;
extern float	g_single_Uref;
extern float g_parallel_U;
extern float g_bingwang_I01;    //实际测量电流有效值

// -------------------------- 函数声明 --------------------------
/**
 * @brief 初始化OLED UI系统
 * @note 初始化UI状态、默认参数，显示开始界面
 */
void OLEDUI_Init(void);

/**
 * @brief UI界面刷新函数
 * @note 根据当前UI状态，调用对应界面的显示逻辑
 */
void OLEDUI_Refresh(void);

/**
 * @brief UI按键处理函数
 * @note 读取按键状态，根据当前UI状态执行对应操作（切换界面/调节参数）
 */
void OLEDUI_Key_Handle(void);

#endif /* __OLEDUI_H */
