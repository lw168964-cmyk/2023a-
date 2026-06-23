#include "oledui.h"
#include "sample.h"
#include "main.h"
//                               按键位置
//
//                       |PB6|               |PB4|               
//                       确认              增加/上选
//
//                       |PB5|                 |PB3|
//                       返回              减小/下选
//
//parallel为并联 single为单网 bingwang为并网
// -------------------------- 全局变量定义 --------------------------
UI_State g_current_ui = UI_START;                   // 默认初始界面为"开始界面"
uint8_t work_mode = 0;                              // 开始界面选中项 0=单网 1=并网 2=空载（默认选单网）

extern uint16_t ADC1_Value[]; // ADC采样值数组，已在main.c中定义
// 空载模式参数（I0=2A，U0=24.01V，f0=50Hz）
float g_single_U0 = 24.01f;                         // 输出电压（测量值）
float g_single_I0 = 0.00f;                              // I0干路电流（默认0A，调节范围0~2A）
float g_single_f0 = 50.00f;                           // 频率（默认50Hz，固定值）
float	g_single_Uref = 24.00f;                          //目标参考值（有效值）
// 带载模式参数（I0=4A可调节，U0/I01/I02待测量）
float g_parallel_I0 = 2.00f;                            // 基准电流（默认4A，调节范围1~20A）
float g_parallel_U = 24.00f;                           //目标电压（有效值）
float g_parallel_U0 = 0.0f;                   // 输出电压（初始0，后续需对接测量模块）
float g_parallel_I01 = 0.00f;                       // 分路电流1（初始0，后续需对接测量模块）
float g_parallel_I02 = 0.00f;                       // 分路电流2（初始0，后续需对接测量模块）
float g_parallel_K = 0.00f; 												//I01和I02的比例


// 新！！！并网模式参数（I0=4A可调节，U0/I01/I02待测量）
float g_bingwang_I0 = 2.00f;     //并网目标电流（有效值）
float g_bingwang_U0 = 0.00f;     //实际测量电压有效值
float g_bingwang_I01 = 0.00f;    //实际测量电流有效值


// -------------------------- 私有函数声明--------------------------------
static void UI_Show_Start(void);                    // 显示"开始界面"
static void UI_Show_Single_Set(void);               // 显示"单网参数设定界面"
static void UI_Show_Single_Measure(void);           // 显示"单网测量界面"
static void UI_Show_Parallel_Set(void);             // 显示"并网参数设定界面"
static void UI_Show_Parallel_Measure(void);         // 显示"并网测量界面"
static void UI_Show_Bingwang_Set(void); 
static void UI_Show_Bingwang_Measure(void); 
static void Parallel_Calc_K(void);                  //并网时K值的计算公式

// -------------------------- UI初始化函数 -------------------------------
void OLEDUI_Init(void) {
    OLED_Init();          // 初始化OLED
    OLED_Clear();         // 清屏防止花屏
    g_current_ui = UI_START; // 初始化为开始界面
    OLEDUI_Refresh();     // 刷新显示初始界面
}

// -------------------------- UI刷新核心函数 -----------------------------
void OLEDUI_Refresh(void) {
    OLED_Clear();  // 每次刷新前清屏（避免界面残留）
    
    // 根据当前UI状态，调用对应界面的显示函数
    switch (g_current_ui) {
        case UI_START:
            UI_Show_Start();
            break;
        case UI_SINGLE_SET:
            UI_Show_Single_Set();
            break;
        case UI_SINGLE_MEASURE:
            UI_Show_Single_Measure();
            break;
        case UI_PARALLEL_SET:
            UI_Show_Parallel_Set();
            break;
        case UI_PARALLEL_MEASURE:
            UI_Show_Parallel_Measure();
            break;
        case UI_BINGWANG_SET:
            UI_Show_Bingwang_Set();
            break;
        case UI_BINGWANG_MEASURE:
            UI_Show_Bingwang_Measure();
            break;
        default:
            g_current_ui = UI_START; // 异常状态下返回开始界面
            UI_Show_Start();
            break;
    }
    
    OLED_Update(); // 更新OLED显存到屏幕
}

// -------------------------- 按键处理核心函数 --------------------------
void OLEDUI_Key_Handle(void) {
    // 读取按键状态（使用已有Key驱动的单次触发函数，避免长按重复触发）
    uint8_t key_up = Key_Get_Single_Click(KEY2);    // PB4（KEY2）= 增加/上移
    uint8_t key_down = Key_Get_Single_Click(KEY1);  // PB3（KEY1）= 减少/下移
    uint8_t key_ok = Key_Get_Single_Click(KEY4);    // PB6（KEY4）= 确认
    uint8_t key_back = Key_Get_Single_Click(KEY3);  // PB5（KEY3）= 返回

    // 根据当前UI状态，处理按键逻辑
    switch (g_current_ui) {
        // -------------------------- 1. 开始界面按键逻辑 --------------------------
        case UI_START:
            if (key_up && work_mode > 0) {          // 上移：选中"单网"（默认选中第一个）
                work_mode = work_mode - 1;
                if(work_mode == 0){
                  OLED_ShowString(112,20,"<-",OLED_8X16);
                  OLED_ShowString(112,35,"  ",OLED_8X16);
                  OLED_ShowString(112,50,"  ",OLED_8X16);
                  OLED_UpdateArea(112, 20, 16, 16); // 局部更新选中标记
                  OLED_UpdateArea(112, 40, 16, 16); // 局部更新选中标记
                }
                else if(work_mode == 1){
                  OLED_ShowString(112,20,"  ",OLED_8X16);
                  OLED_ShowString(112,35,"<-",OLED_8X16);
                  OLED_ShowString(112,50,"  ",OLED_8X16);
                  OLED_UpdateArea(112, 40, 16, 16); // 局部更新选中标记
                  OLED_UpdateArea(112, 20, 16, 16); // 局部更新选中标记
                }
                else if(work_mode == 2){
                  OLED_ShowString(112,20,"  ",OLED_8X16);
                  OLED_ShowString(112,35,"  ",OLED_8X16);
                  OLED_ShowString(112,50,"<-",OLED_8X16);
                  OLED_UpdateArea(112, 40, 16, 16); // 局部更新选中标记
                  OLED_UpdateArea(112, 20, 16, 16); // 局部更新选中标记
                }
                
            }
            if (key_down && work_mode < 2) {        // 下移
                work_mode = work_mode + 1;
                if(work_mode == 0){
                  OLED_ShowString(112,20,"<-",OLED_8X16);
                  OLED_ShowString(112,35,"  ",OLED_8X16);
                  OLED_ShowString(112,50,"  ",OLED_8X16);
                  OLED_UpdateArea(112, 20, 16, 16); // 局部更新选中标记
                  OLED_UpdateArea(112, 40, 16, 16); // 局部更新选中标记
                  work_mode = work_mode - 1;
                }
                else if(work_mode == 1){
                  OLED_ShowString(112,20,"  ",OLED_8X16);
                  OLED_ShowString(112,35,"<-",OLED_8X16);
                  OLED_ShowString(112,50,"  ",OLED_8X16);
                  OLED_UpdateArea(112, 40, 16, 16); // 局部更新选中标记
                  OLED_UpdateArea(112, 20, 16, 16); // 局部更新选中标记
                }
                else if(work_mode == 2){
                  OLED_ShowString(112,20,"  ",OLED_8X16);
                  OLED_ShowString(112,35,"  ",OLED_8X16);
                  OLED_ShowString(112,50,"<-",OLED_8X16);
                  OLED_UpdateArea(112, 40, 16, 16); // 局部更新选中标记
                  OLED_UpdateArea(112, 20, 16, 16); // 局部更新选中标记
                }
            }
            if (key_ok) {          // 确认：根据选中项进入对应参数设定界面
                if (work_mode == 0) { // 若选中"空载"
                    g_current_ui = UI_SINGLE_SET;
                } 
                else if (work_mode == 1) { // 若选中"带载"
                    g_current_ui = UI_PARALLEL_SET;
                }
                else if (work_mode == 2) { // 若选中"并网"
                    g_current_ui = UI_BINGWANG_SET;
                }
                OLEDUI_Refresh(); // 刷新到参数设定界面
            }
            break;

        // -------------------------- 2. 空载参数设定界面按键逻辑 --------------------------
        case UI_SINGLE_SET:
							HAL_TIM_Base_Stop_IT(&htim6);
							HAL_HRTIM_WaveformCounterStop(&hhrtim1,HRTIM_TIMERID_MASTER);
							HAL_HRTIM_WaveformCounterStop(&hhrtim1,HRTIM_TIMERID_TIMER_A);
							HAL_HRTIM_WaveformCounterStop(&hhrtim1,HRTIM_TIMERID_TIMER_B);
							HAL_HRTIM_WaveformOutputStop(&hhrtim1,HRTIM_OUTPUT_TB1|HRTIM_OUTPUT_TB2);
							HAL_HRTIM_WaveformOutputStop(&hhrtim1,HRTIM_OUTPUT_TA1|HRTIM_OUTPUT_TA2);
            if (key_up && g_single_Uref < 50.00f) {  
                g_single_Uref = g_single_Uref + 1.00f;
                OLEDUI_Refresh(); // 刷新参数显示
            }
						
            if (key_down && g_single_Uref > 0.00f) { 
                g_single_Uref = g_single_Uref - 1.00f;
                OLEDUI_Refresh(); // 刷新参数显示
            }
            if (key_ok) {          // 确认：进入空载测量界面
                g_current_ui = UI_SINGLE_MEASURE;
                OLEDUI_Refresh();
            }
            if (key_back) {        // 返回：回到开始界面
                g_current_ui = UI_START;
                work_mode = 0;
                OLEDUI_Refresh();
            }
            break;

        // -------------------------- 3. 空载测量界面按键逻辑 --------------------------
        case UI_SINGLE_MEASURE:
					      OLEDUI_Refresh();
            if (key_ok) {          // 确认：重新测量（可对接实际测量模块）
                // 此处可添加"读取ADC测量U0/I0/f0"的代码，示例用固定值
//                g_single_U0 = 24.00f;
								fixed_angle_init(&dianjiaodu,g_single_f0,10000);//初始化电角度结构体
								HAL_TIM_Base_Start_IT(&htim6);//开启定时中断
							
								HAL_HRTIM_WaveformCounterStart(&hhrtim1,HRTIM_TIMERID_MASTER);//开启通道输出
								HAL_HRTIM_WaveformCounterStart(&hhrtim1,HRTIM_TIMERID_TIMER_A);
								HAL_HRTIM_WaveformOutputStart(&hhrtim1,HRTIM_OUTPUT_TA1|HRTIM_OUTPUT_TA2);
								HAL_HRTIM_SimplePWMStart(&hhrtim1,HRTIM_TIMERINDEX_TIMER_A,HRTIM_OUTPUT_TA1|HRTIM_OUTPUT_TA2);


								HAL_HRTIM_WaveformCounterStart(&hhrtim1,HRTIM_TIMERID_TIMER_B);
								HAL_HRTIM_WaveformOutputStart(&hhrtim1,HRTIM_OUTPUT_TB1|HRTIM_OUTPUT_TB2);
								HAL_HRTIM_SimplePWMStart(&hhrtim1,HRTIM_TIMERINDEX_TIMER_B,HRTIM_OUTPUT_TB1|HRTIM_OUTPUT_TB2);
               
            }
            if (key_back) {        // 返回：回到单网参数设定界面
                g_current_ui = UI_SINGLE_SET;
                OLEDUI_Refresh();//刷新
            }
            break;

        // -------------------------- 4. 带载参数设定界面按键逻辑 --------------------------
        case UI_PARALLEL_SET:
							OLEDUI_Refresh();
					    HAL_TIM_Base_Stop_IT(&htim6);
							HAL_HRTIM_WaveformCounterStop(&hhrtim1,HRTIM_TIMERID_MASTER);
							HAL_HRTIM_WaveformCounterStop(&hhrtim1,HRTIM_TIMERID_TIMER_A);
							HAL_HRTIM_WaveformCounterStop(&hhrtim1,HRTIM_TIMERID_TIMER_B);
							HAL_HRTIM_WaveformOutputStop(&hhrtim1,HRTIM_OUTPUT_TB1|HRTIM_OUTPUT_TB2);
							HAL_HRTIM_WaveformOutputStop(&hhrtim1,HRTIM_OUTPUT_TA1|HRTIM_OUTPUT_TA2);
            if (key_up && g_parallel_U < 30) { // 增加：基准电流+0.2（上限20A）
                g_parallel_U = g_parallel_U+1.0f;
                OLEDUI_Refresh();
            }
            if (key_down && g_parallel_U > 0) { // 减少：基准电流-0.2（下限1A）
                g_parallel_U = g_parallel_U-1.0f;
                OLEDUI_Refresh();
            }
            if (key_ok) {          // 确认：进入带载测量界面
                g_current_ui = UI_PARALLEL_MEASURE;
                OLEDUI_Refresh();
            }
            if (key_back) {        // 返回：回到开始界面
                g_current_ui = UI_START;
                work_mode = 0;
                OLEDUI_Refresh();
            }
            break;

        // -------------------------- 5. 带载测量界面按键逻辑 --------------------------
        case UI_PARALLEL_MEASURE:
								OLEDUI_Refresh();
            if (key_ok) {          // 确认：重新测量（可对接实际测量模块）
							  fixed_angle_init(&dianjiaodu,g_single_f0,10000);//初始化电角度结构体
								HAL_TIM_Base_Start_IT(&htim6);//开启定时中断
							
								HAL_HRTIM_WaveformCounterStart(&hhrtim1,HRTIM_TIMERID_MASTER);//开启通道输出
								HAL_HRTIM_WaveformCounterStart(&hhrtim1,HRTIM_TIMERID_TIMER_A);
								HAL_HRTIM_WaveformOutputStart(&hhrtim1,HRTIM_OUTPUT_TA1|HRTIM_OUTPUT_TA2);
								HAL_HRTIM_SimplePWMStart(&hhrtim1,HRTIM_TIMERINDEX_TIMER_A,HRTIM_OUTPUT_TA1|HRTIM_OUTPUT_TA2);


								HAL_HRTIM_WaveformCounterStart(&hhrtim1,HRTIM_TIMERID_TIMER_B);
								HAL_HRTIM_WaveformOutputStart(&hhrtim1,HRTIM_OUTPUT_TB1|HRTIM_OUTPUT_TB2);
								HAL_HRTIM_SimplePWMStart(&hhrtim1,HRTIM_TIMERINDEX_TIMER_B,HRTIM_OUTPUT_TB1|HRTIM_OUTPUT_TB2);
                // 此处可添加"读取ADC测量U0/I01/I02"的代码，示例用0.00占位
//                g_parallel_U0 = 23.98f;  // 示例测量值
//                g_parallel_I01 = 1.95f;  // 示例分路1电
                OLEDUI_Refresh();
            }
            if (key_back) {        // 返回：回到并网参数设定界面
                g_current_ui = UI_PARALLEL_SET;
                OLEDUI_Refresh();
            }
            break;
        // -------------------------- 6. 并网参数设定界面按键逻辑 --------------------------
        case UI_BINGWANG_SET:
							OLEDUI_Refresh();
        
        
        
            if (key_up && g_bingwang_I0 < 5) { // 增加：基准电流+0.2（上限20A）
                g_bingwang_I0 = g_bingwang_I0+0.1f;
                OLEDUI_Refresh();
            }
            if (key_down && g_bingwang_I0 > 0) { // 减少：基准电流-0.2（下限1A）
                g_bingwang_I0 = g_bingwang_I0-0.1f;
                OLEDUI_Refresh();
            }
            if (key_ok) {          // 确认：进入并网测量界面
                g_current_ui = UI_BINGWANG_MEASURE;
                OLEDUI_Refresh();
            }
            if (key_back) {        // 返回：回到开始界面
                g_current_ui = UI_START;
                work_mode = 0;
                OLEDUI_Refresh();
            }
            break;

        // -------------------------- 7. 并网测量界面按键逻辑 --------------------------
        case UI_BINGWANG_MEASURE:
								OLEDUI_Refresh();
            if (key_ok) {          // 确认：重新测量（可对接实际测量模块）
								fixed_angle_init(&dianjiaodu,g_single_f0,10000);//初始化电角度结构体
								HAL_TIM_Base_Start_IT(&htim6);//开启定时中断
							
								HAL_HRTIM_WaveformCounterStart(&hhrtim1,HRTIM_TIMERID_MASTER);//开启通道输出
								HAL_HRTIM_WaveformCounterStart(&hhrtim1,HRTIM_TIMERID_TIMER_A);
								HAL_HRTIM_WaveformOutputStart(&hhrtim1,HRTIM_OUTPUT_TA1|HRTIM_OUTPUT_TA2);
								HAL_HRTIM_SimplePWMStart(&hhrtim1,HRTIM_TIMERINDEX_TIMER_A,HRTIM_OUTPUT_TA1|HRTIM_OUTPUT_TA2);


								HAL_HRTIM_WaveformCounterStart(&hhrtim1,HRTIM_TIMERID_TIMER_B);
								HAL_HRTIM_WaveformOutputStart(&hhrtim1,HRTIM_OUTPUT_TB1|HRTIM_OUTPUT_TB2);
								HAL_HRTIM_SimplePWMStart(&hhrtim1,HRTIM_TIMERINDEX_TIMER_B,HRTIM_OUTPUT_TB1|HRTIM_OUTPUT_TB2);
              
              
                OLEDUI_Refresh();
            }
            if (key_back) {        // 返回：回到并网参数设定界面
                g_current_ui = UI_BINGWANG_SET;
                OLEDUI_Refresh();
            }
            break;

        default:
            break;
    }
}

// -------------------------- 私有界面显示函数-------------------------------------------
/**
 * 显示开始界面：选择"单网"或"并网"
 * 界面布局：
 * - 标题："Select Mode"
 * - 选项1："单网"
 * - 选项2："并网"
 */
static void UI_Show_Start(void) {
    // 显示标题
    OLED_ShowString(20, 0, "Select Mode", OLED_8X16);
    // 显示单网选项（默认选中，绘制选中标记）
    OLED_ShowString(15, 16, "Kong zai", OLED_8X16);
//    OLED_ShowString(112,20,"<-",OLED_8X16);
    // 显示并网选项
    OLED_ShowString(15, 32, "Dai zai", OLED_8X16);
    OLED_ShowString(15, 48, "Bing wang", OLED_8X16);
    OLED_ShowString(112,20,"<-",OLED_8X16);
    OLED_ShowString(112,35,"  ",OLED_8X16);
    OLED_ShowString(112,50,"  ",OLED_8X16);

}

/**
 * 显示空载参数设定界面：调节基准电压Uref
 * 界面布局：
 * - 标题："Single Grid Set"（X=20,Y=0）
 * - 参数："Base Current I0: 2 A"（X=10,Y=20）
 * - 提示："Up(KEY2) Down(KEY1)"
 */
static void UI_Show_Single_Set(void) {
    // 显示标题
    OLED_ShowString(20, 0, "KONGZAI Set", OLED_8X16);
    // 显示基准电流
    OLED_ShowString(0, 20, "Uref:", OLED_8X16);
    OLED_ShowFloatNum(40, 20, g_single_Uref, 2, 2, OLED_8X16);
    OLED_ShowString(90, 20, "V", OLED_8X16);
    OLED_ShowString(16, 40, "f0:", OLED_8X16);
    OLED_ShowFloatNum(40, 40, g_single_f0, 2, 2, OLED_8X16);
    OLED_ShowString(90, 40, "Hz", OLED_8X16);	
    // 显示操作提示
    OLED_DrawRectangle(1,0,129,64,OLED_UNFILLED);

}

/**
 * 显示空载测量界面：显示U0/I0/f0
 * 界面布局：
 * - 标题："Single Data"
 * - 数据1："U0: 24.01 V"
 * - 数据2："I0: 2 A"
 * - 数据3："f0: 50 Hz"
 */
static void UI_Show_Single_Measure(void) {
    // 显示标题
    OLED_ShowString(20, 0, "KONGZAI Data", OLED_8X16);
    // 显示输出电压（浮点型，整数位2位，小数位2位）
    OLED_ShowString(0, 16, "U0", OLED_8X16);
    OLED_ShowFloatNum(20, 16, g_single_U0, 2, 2, OLED_8X16);
    OLED_ShowString(70, 16, "V", OLED_8X16);
    // 显示基准电流
    OLED_ShowString(0, 32, "I0:", OLED_8X16);
    OLED_ShowFloatNum(20, 32, g_single_I0, 1, 2 , OLED_8X16);
    OLED_ShowString(70, 32, "A", OLED_8X16);
    // 显示频率
    OLED_ShowString(0, 48, "f0:", OLED_8X16);
    OLED_ShowFloatNum(20, 48, g_single_f0, 2, 2 , OLED_8X16);
    OLED_ShowString(70, 48, "Hz", OLED_8X16);
    OLED_DrawRectangle(1,0,129,64,OLED_UNFILLED);
}

/**
 * 显示带载参数设定界面：调节基准电压Uref
 * 界面布局：
 * - 标题："Parallel Grid Set"（X=20,Y=0）
 * - 参数："Base Current I0: 4 A"（X=10,Y=20）
 * - 提示："Up(KEY2) Down(KEY1)"
 */
static void UI_Show_Parallel_Set(void) {
    // 显示标题
    OLED_ShowString(20, 0, "DAIZAI Set", OLED_8X16);
    // 显示基准电流
    OLED_ShowString(5, 20, "Uref:", OLED_8X16);
    OLED_ShowFloatNum(45, 20, g_parallel_U, 2, 2, OLED_8X16);
    OLED_ShowString(95, 20, "V", OLED_8X16);
    OLED_DrawRectangle(1,0,129,64,OLED_UNFILLED);

}

/**
 * 显示带载测量界面：显示U0/I0/I01/I02
 * 界面布局：
 * - 标题："Parallel Data"
 * - 数据1："Output U0: 23.98 V"
 * - 数据2："Base I0: 4 A"
 * - 数据3："Branch I01: 1.95 A"
 * - 数据4："Branch I02: 1.98 A"
 */
static void UI_Show_Parallel_Measure(void) {
    // 显示标题
    OLED_ShowString(20, 0, "DAIZAI Data", OLED_8X16);
    // 显示输出电压
    OLED_ShowFloatNum(17, 20, g_single_U0, 2, 2, OLED_8X16);
    OLED_ShowString(0, 20, "U0:", OLED_8X16);
    OLED_ShowString(65, 20, "V", OLED_8X16);
    // 显示输出电流
    OLED_ShowFloatNum(17, 40, g_single_I0, 1, 2, OLED_8X16);
    OLED_ShowString(0, 40, "I0:", OLED_8X16);
    OLED_ShowString(60, 40, "A", OLED_8X16);
    OLED_DrawRectangle(1,0,129,64,OLED_UNFILLED);
}

static void UI_Show_Bingwang_Set(void) {
    // 显示标题
    OLED_ShowString(20, 0, "BINGWANG Set", OLED_8X16);
    // 显示基准电流
    OLED_ShowString(0, 20, "I0:", OLED_8X16);
    OLED_ShowFloatNum(30, 20, g_bingwang_I0, 1, 1, OLED_8X16);
    OLED_ShowString(65, 20, "A", OLED_8X16);
    OLED_DrawRectangle(1,0,129,64,OLED_UNFILLED);
}

/**
 * 显示并网测量界面：显示U0/I0/I01/I02
 * 界面布局：
 * - 标题："Parallel Data"
 * - 数据1："Output U0: 23.98 V"
 * - 数据2："Base I0: 4 A"
 * - 数据3："Branch I01: 1.95 A"
 * - 数据4："Branch I02: 1.98 A"
 */
static void UI_Show_Bingwang_Measure(void) {
    // 显示标题
    OLED_ShowString(20, 0, "BINGWANG Data", OLED_8X16);
    // 显示输出电压
    OLED_ShowFloatNum(17, 20, g_bingwang_U0, 2, 2, OLED_8X16);
    OLED_ShowString(0, 20, "U0:", OLED_8X16);
    OLED_ShowString(65, 20, "V", OLED_8X16);
    // 显示输出电流
    OLED_ShowFloatNum(17, 40, g_bingwang_I01, 1, 2, OLED_8X16);
    OLED_ShowString(0, 40, "I0:", OLED_8X16);
    OLED_ShowString(60, 40, "A", OLED_8X16);
    OLED_DrawRectangle(1,0,129,64,OLED_UNFILLED);
}
//static void Parallel_Calc_K(void) {
//    // 核心校验：I02不能为0，且不能小于最小有效值（避免除零/过大值）
//    // 最小有效值设为0.01A（可根据你的测量精度调整，如0.001A）
//    if (g_parallel_I02 > 0.01f) {
//        // K = (I0 - I02)/I02 = I01/I02
//        g_parallel_K = (g_parallel_I0 - g_parallel_I02) / g_parallel_I02;
//    } else {
//        // 异常情况：I02为0/过小，重置K为0.00f（避免无穷大/乱码）
//        g_parallel_K = 0.00f;
//    }
//}
