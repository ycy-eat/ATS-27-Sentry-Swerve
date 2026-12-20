#include "chassis_task.h"
#include "referee_lib.h"
#include "cmsis_os.h"
#include "user_lib.h"
#include "arm_math.h"
#include "pid.h"
#include "remote_control.h"
#include "CAN_receive.h"
#include "INS_task.h"
#include "chassis_power_control.h"
#include "bsp_buzzer.h"
#include "cap_control.h"
#include "referee.h"
#include "usart.h"
#include <stdbool.h>

/* Minimal placeholder definitions to satisfy builds for the Chassis target.
    These are neutral placeholders. Replace with tuned/central definitions if present
    in another translation unit in your final build.
*/

/* Chassis global state */
ChasisData_t ChassisData;

/* PID globals */
pid_type_def GM3508_Speed[4];
pid_type_def GM3508_Speed_ALL;
pid_type_def GM6020_Angle[4];

pid_type_def GM6020_Angle_4;

pid_type_def GM6020_Speed[4];
extern pid_type_def givecurrent_limt[4];
pid_type_def ChassisFollow_PID;

/* PID parameter arrays used by PID_init calls (basic defaults from chassis_task.h macros) */
fp32 ALL_GM3508_Speed[3] = {ALL_M3508_MOTOR_SPEED_PID_KP, ALL_M3508_MOTOR_SPEED_PID_KI, ALL_M3508_MOTOR_SPEED_PID_KD};
fp32 ALL_GM6020_Angle_PID[3] = {ALL_GM6020_ANGLE_PID_KP, ALL_GM6020_ANGLE_PID_KI, ALL_GM6020_ANGLE_PID_KD};
fp32 ALL_GM6020_Speed_PID[3] = {ALL_GM6020_SPEED_PID_KP, ALL_GM6020_SPEED_PID_KI, ALL_GM6020_SPEED_PID_KD};
fp32 FollowGaible_PID[3] = {CHASSIS_FOLLOW_GIMBAL_PID_KP, CHASSIS_FOLLOW_GIMBAL_PID_KI, CHASSIS_FOLLOW_GIMBAL_PID_KD};
fp32 Chassis_Power[3] = {0.0f, 0.0f, 0.0f};
fp32 GM6020_Angle_PID[3]={GM6020_ANGLE_PID_KP, GM6020_ANGLE_PID_KI, GM6020_ANGLE_PID_KD};
fp32 GM6020_Speed_PID[3]={GM6020_SPEED_PID_KP, GM6020_SPEED_PID_KI, GM6020_SPEED_PID_KD};
/* Ramp structures */
ramp_function_source_t wx_set, wy_set, wz_set;

/* Other shared globals */
float SPEED_TOP = 0.0f;
float Change_TOP = 0.0f;
// AUTO 模式标志：0 = 关闭自动模式，1 = 自动模式开启
int AUTO = 0;
// 外部 UI/指示用标志（原代码中使用 add_YN 表示是否进入自动模式的额外动作）
int add_YN = 0;

uint8_t Vision_state = 0;


/* Small compatibility definitions used but not declared elsewhere in this TU */
/* Make rc_deadband_limit a macro like in the gimbal TUs so existing call-sites that
   expect an lvalue "output" variable work without changing call syntax. */
#define rc_deadband_limit(input, output, dealine)        \
    do {                                                \
        if ((input) > (dealine) || (input) < -(dealine)) \
        {                                               \
            (output) = (input);                         \
        }                                               \
        else                                            \
        {                                               \
            (output) = 0;                               \
        }                                               \
    } while (0)

/* If FreeRTOS stack high-water tracking is enabled, provide the chassis variable */
#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t chassis_high_water;
#endif

/* angle_set is defined in some other build variants; provide a neutral default here */
float angle_set = 0.0f;
static void RefreshRudderDisableStateOnNonFollow(void);

/**
 * @brief 对输入信号应用死区限制的宏定义。
 *
 * 如果输入信号的绝对值大于给定的死区阈值（dealine），则输出信号等于输入信号，
 * 否则输出信号为零。用于防止小幅度的输入波动对系统产生不必要的响应。
 *
 * @param input 输入信号。
 * @param pvParameters 任务参数（在这种情况下未使用）。
 */
void chassis_task(void const *pvParameters)
{
    // 延迟 10 毫秒，以便其他任务初始化
    osDelay(1);
    B_Music();
    // 初始化底盘
    ChassisInit();
    //cap_state_init();
    // 主任务循环
    while (1)
    {
        // 更新底盘数据
        ChassisDataUpdate();
        RefreshRudderDisableStateOnNonFollow();

        // 根据当前底盘模式执行相应的操作
        switch (ChassisData.ChassisMode)
        {
			//底盘停止模式	
			case CHASSIS_STOP:
				ChassisStop();
				break;
			
			// 底盘跟随底盘航向模式
			case CHASSIS_FOLLOW_CHASSIS_YAW:
				ChassisFollowChassis();
				break;

			// 底盘跟随云台航向模式
			case CHASSIS_FOLLOW_GIMBAL_YAW:
				ChassisFollowGimbal();
				break;

			// 底盘旋转模式
			case CHASSIS_TOP:
				ChassisTop();
				break;
			
			//底盘导航模式（此处有两种，按需选择，区别不大）	
			case CHASSIS_AUTO :
				Chassis_auto();
				break;
			case CHASSIS_AUTO_TOP :						
				Chassis_auto_top();
				break;
			
			// 默认情况下停止底盘
			default:
				ChassisStop();

				break;
        }

        // 引入一个小延迟，以控制任务执行的频率
        osDelay(1);

        // 可选：跟踪任务的堆栈高水位标记
#if INCLUDE_uxTaskGetStackHighWaterMark
        chassis_high_water = uxTaskGetStackHighWaterMark(NULL);
#endif
    }
}
extern vision_state_t vision_statee;

uint16_t CHASSIS_S_T = 0;
uint16_t CHASSIS_GIMBAL_T = 1;
uint32_t CHASSIS_CHASSIS_T = 0;
uint16_t CHASSIS_T_T = 0;
static uint16_t prev_chassis_key = 0;
uint8_t red_outpost, blue_outpost;
uint8_t aa=0;
/* 上升沿检测：按键从未按->按下 */
static inline bool key_rising(uint16_t cur, uint16_t prev, uint16_t mask)
{
    return ((cur & mask) && !(prev & mask));
}

/**
 * @brief 底盘模式切换函数（重构）。
 *
 * 保持原有行为：检测按键上升沿切换内部标志，并根据拨杆组合返回当前底盘模式。
 */
uint8_t GetChassisMode(void)
{
    uint8_t mode = 0;
    uint16_t cur_key = ChassisData.RCData->key.v;

    /* 按键上升沿切换对应标志（互斥） */
    if (key_rising(cur_key, prev_chassis_key, CHASSIS_S))
    {
        CHASSIS_S_T = !CHASSIS_S_T;
        CHASSIS_CHASSIS_T = 0;
        CHASSIS_GIMBAL_T = 0;
        CHASSIS_T_T = 0;
    }

    if (key_rising(cur_key, prev_chassis_key, CHASSIS_CHASSIS))
    {
        CHASSIS_CHASSIS_T = !CHASSIS_CHASSIS_T;
        CHASSIS_S_T = 0;
        CHASSIS_GIMBAL_T = 0;
        CHASSIS_T_T = 0;
    }

    if (key_rising(cur_key, prev_chassis_key, CHASSIS_GIMBAL))
    {
        CHASSIS_GIMBAL_T = !CHASSIS_GIMBAL_T;
        CHASSIS_S_T = 0;
        CHASSIS_CHASSIS_T = 0;
        CHASSIS_T_T = 0;
    }

    if (key_rising(cur_key, prev_chassis_key, CHASSIS_T))
    {
        CHASSIS_T_T = !CHASSIS_T_T;
        CHASSIS_S_T = 0;
        CHASSIS_CHASSIS_T = 0;
        CHASSIS_GIMBAL_T = 0;
    }

    /* 若全部标志为 0，则回退为默认跟随云台 */
    if (CHASSIS_T_T == 0 && CHASSIS_S_T == 0 && CHASSIS_CHASSIS_T == 0 && CHASSIS_GIMBAL_T == 0)
    {
        CHASSIS_GIMBAL_T = 1;
    }

    /* 保存按键状态，供下一次上升沿检测 */
    prev_chassis_key = cur_key;

    /* 读取拨杆状态，按优先级选择底盘模式 */
    bool right_down = switch_is_down(ChassisData.RCData->rc.s[RC_Right]);
    bool right_mid  = switch_is_mid(ChassisData.RCData->rc.s[RC_Right]);
    bool right_up   = switch_is_up(ChassisData.RCData->rc.s[RC_Right]);
    bool left_down  = switch_is_down(ChassisData.RCData->rc.s[RC_Left]);
    bool left_mid   = switch_is_mid(ChassisData.RCData->rc.s[RC_Left]);

    /* 检测是否有移动输入（遥控摇杆超死区或键盘移动按键）——移动优先级高 */
    bool movement_present = false;
    if (ABS(ChassisData.RCData->rc.ch[CHASSIS_X_CHANNEL]) > CHASSIS_RC_DEADLINE ||
        ABS(ChassisData.RCData->rc.ch[CHASSIS_Y_CHANNEL]) > CHASSIS_RC_DEADLINE ||
        (ChassisData.RCData->key.v & (CHASSIS_FRONT_KEY | CHASSIS_BACK_KEY | CHASSIS_LEFT_KEY | CHASSIS_RIGHT_KEY)))
    {
        movement_present = true;
    }

    /* 右摇杆 down + 左摇杆 mid 的组合：原为 STOP（静止），但需要支持 AUTO */
    if (right_down && left_mid)//左中右下
    {
        if (AUTO == 1)
        {
            /* 进入自动模式：设置指示标志并返回自动模式 */
            add_YN = 1;
            mode = CHASSIS_AUTO;			
//			if(robot_state.current_HP<400)
//			{
//				mode = CHASSIS_TOP;
//			}
        }
        else
        {
            /* 非自动时，若有移动输入则移动优先，否则保持停止 */
            add_YN = 0;
            if (movement_present)
				 mode = CHASSIS_AUTO;
//                mode = CHASSIS_FOLLOW_GIMBAL_YAW;
            else
				mode = CHASSIS_AUTO;
//                mode = CHASSIS_AUTO;
        }
//		if(aa==1)
//		{
//			mode = CHASSIS_AUTO_TOP;
//		}	
    }
	//左中右中
    else if (right_mid && left_mid&& !CHASSIS_S_T && !CHASSIS_T_T && !CHASSIS_CHASSIS_T && CHASSIS_GIMBAL_T)
    {
        add_YN = 0;
				mode=CHASSIS_STOP;
       // mode = CHASSIS_FOLLOW_GIMBAL_YAW;
//	    mode = CHASSIS_TOP;
//  	mode = CHASSIS_AUTO;

    }
	//左下右中
    else if (right_mid && left_down)
    {
        add_YN = 0;
        mode = CHASSIS_FOLLOW_CHASSIS_YAW;
//		mode = CHASSIS_AUTO;
    }
	//左中右上
    else if (left_mid && right_up)
    {
        add_YN = 0; 
        mode = CHASSIS_TOP;
    }
	//左中右下
 	else if (right_down && left_mid&&vision_statee.vision_state!=0)
	{	
	   mode = CHASSIS_AUTO ;
	}
		
    return mode;
}


/**
 * @brief 角度限制函数。
 *
 * 该函数用于限制给定角度在指定范围内。如果角度超过最大值，则从最大值中减去；如果角度为负数，则加上最大值。
 *
 * @param angle 待限制的角度。
 * @param max 允许的最大角度。
 * @return 限制后的角度。
 */
float Angle_Limit(float angle, float max)
{
    if (angle >= max)
        angle -= max;
    if (angle <= 0)
        angle += max;
    return angle;
}



/**
 * @brief 底盘初始化函数。
 *
 * 该函数用于初始化底盘数据结构、遥控器数据、以及底盘相关的传感器和电机。
 */
void ChassisInit(void)
{
    // 初始化底盘数据结构
    ChassisData.ChassisMode = CHASSIS_STOP;
    ChassisData.RCData = Get_Rcdata();
    ChassisData.chassis_INS_angle = get_INS_angle_point();
    ramp_init(&wx_set, 0.1, 10.0f, -10.0f  , 0.7f,0.7f);
    ramp_init(&wy_set, 0.1, 10.0f, -10.0f,0.7f,0.7f);
    ramp_init(&wz_set, 0.1, 10.0f, -10.0f ,0.7f,0.7f);

    // 初始化底盘电机
    for (uint8_t i = 0; i < 4; i++)
    {
        ChassisData.GetMotorRudder[i] = get_chassis_Ruddermotor__point(i);
        ChassisData.GetMotorWheel[i] = get_chassis_Wheelmotor_point(i);
    }

    // 初始化底盘PID控制器
    ChassisPIDInit();
}

/**
 * @brief 底盘PID初始化函数。
 *
 * 该函数用于初始化底盘所使用的PID控制器。
 */
void ChassisPIDInit(void)
{
    // GM3508电机速度PID初始化
    PID_init(&GM3508_Speed[0], PID_POSITION, ALL_GM3508_Speed, GM3508_MOTOR_SPEED_PID_MAX_OUT, GM3508_MOTOR_SPEED_PID_MAX_IOUT);
    PID_init(&GM3508_Speed[1], PID_POSITION, ALL_GM3508_Speed, GM3508_MOTOR_SPEED_PID_MAX_OUT, GM3508_MOTOR_SPEED_PID_MAX_IOUT);
    PID_init(&GM3508_Speed[2], PID_POSITION, ALL_GM3508_Speed, GM3508_MOTOR_SPEED_PID_MAX_OUT, GM3508_MOTOR_SPEED_PID_MAX_IOUT);
    PID_init(&GM3508_Speed[3], PID_POSITION, ALL_GM3508_Speed, GM3508_MOTOR_SPEED_PID_MAX_OUT, GM3508_MOTOR_SPEED_PID_MAX_IOUT);
    PID_init(&GM3508_Speed_ALL, PID_POSITION, ALL_GM3508_Speed,    GM3508_MOTOR_SPEED_PID_MAX_OUT, GM3508_MOTOR_SPEED_PID_MAX_IOUT);

    // GM6020电机速度和角度PID初始化
    PID_init(&GM6020_Angle[0], PID_POSITION, ALL_GM6020_Angle_PID, GM6020ANGLE_PID_MAX_OUT, GM6020ANGLE_PID_MAX_IOUT);
		PID_init(&GM6020_Angle[1], PID_POSITION, ALL_GM6020_Angle_PID, GM6020ANGLE_PID_MAX_OUT, GM6020ANGLE_PID_MAX_IOUT);
    PID_init(&GM6020_Angle[2], PID_POSITION, ALL_GM6020_Angle_PID, GM6020ANGLE_PID_MAX_OUT, GM6020ANGLE_PID_MAX_IOUT);
    //PID_init(&GM6020_Angle[3], PID_POSITION, ALL_GM6020_Angle_PID, GM6020ANGLE_PID_MAX_OUT, GM6020ANGLE_PID_MAX_IOUT);
		PID_init(&GM6020_Angle[3], PID_POSITION, GM6020_Angle_PID, GM6020ANGLE_PID_MAX_OUT, GM6020ANGLE_PID_MAX_IOUT);
	
		PID_init(&GM6020_Speed[0], PID_POSITION, ALL_GM6020_Speed_PID, GM6020_SPEED_PID_MAX_OUT, GM6020_SPEED_PID_MAX_IOUT);
    PID_init(&GM6020_Speed[1], PID_POSITION, ALL_GM6020_Speed_PID, GM6020_SPEED_PID_MAX_OUT, GM6020_SPEED_PID_MAX_IOUT);
		PID_init(&GM6020_Speed[2], PID_POSITION, ALL_GM6020_Speed_PID, GM6020_SPEED_PID_MAX_OUT, GM6020_SPEED_PID_MAX_IOUT);
		//PID_init(&GM6020_Speed[3], PID_POSITION, ALL_GM6020_Speed_PID, GM6020_SPEED_PID_MAX_OUT, GM6020_SPEED_PID_MAX_IOUT);
		PID_init(&GM6020_Speed[3], PID_POSITION, GM6020_Speed_PID, GM6020_SPEED_PID_MAX_OUT, GM6020_SPEED_PID_MAX_IOUT);


    // 底盘跟随云台PID初始化
    PID_init(&ChassisFollow_PID, PID_POSITION, FollowGaible_PID, CHASSIS_FOLLOW_GIMBAL_PID_MAX_OUT, CHASSIS_FOLLOW_GIMBAL_PID_MAX_IOUT);
	
    //电流环初始化	
	
	PID_init(&givecurrent_limt[0],PID_POSITION,Chassis_Power,GM3508_MOTOR_SPEED_PID_MAX_OUT,30000);
	PID_init(&givecurrent_limt[1],PID_POSITION,Chassis_Power,GM3508_MOTOR_SPEED_PID_MAX_OUT,30000);
	PID_init(&givecurrent_limt[2],PID_POSITION,Chassis_Power,GM3508_MOTOR_SPEED_PID_MAX_OUT,30000);
	PID_init(&givecurrent_limt[3],PID_POSITION,Chassis_Power,GM3508_MOTOR_SPEED_PID_MAX_OUT,30000);
}

/**
 * @brief 更新底盘数据函数。
 *
 * 该函数用于更新底盘的传感器数据、遥控器数据以及当前底盘模式。
 */
int Change_power;

float Change_AUTO_TOP;
uint32_t Cup_control = 0;

/**
 * @brief 更新底盘电机数据
 * 获取所有电机的最新状态
 */
static void UpdateMotorData(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        ChassisData.GetMotorRudder[i] = get_chassis_Ruddermotor__point(i);
        ChassisData.GetMotorWheel[i] = get_chassis_Wheelmotor_point(i);
    }
}

/**
 * @brief 更新底盘IMU数据
 * 获取陀螺仪、加速度计等传感器数据
 */
static void UpdateIMUData(void)
{
    const fp32 *ins_angle = get_INS_angle_point();
    const fp32 *ins_angle_speed = get_gyro_data_point();
    const fp32 *ins_accel = get_accel_data_point();

    ChassisData.chassis_INS_angle_speed = ins_angle_speed;
    ChassisData.chassis_INS_angle = ins_angle;
    ChassisData.chassis_INS_accel = ins_accel;

    // 更新欧拉角
    ChassisData.chassis_yaw = -(rad_format(ins_angle[INS_YAW_ADDRESS_OFFSET]));
    ChassisData.chassis_pitch = (rad_format(ins_angle[INS_PITCH_ADDRESS_OFFSET]));
    ChassisData.chassis_roll = -(ins_angle[INS_ROLL_ADDRESS_OFFSET]);

    // 更新角速度
    ChassisData.chassis_yaw_speed = ins_angle_speed[INS_ROLL_ADDRESS_OFFSET];
    ChassisData.chassis_pitch_speed = ins_angle_speed[INS_YAW_ADDRESS_OFFSET];
    ChassisData.chassis_roll_speed = -(ins_angle_speed[INS_PITCH_ADDRESS_OFFSET]);

    // 更新加速度
    ChassisData.chassis_x_acc = ins_accel[INS_YAW_ADDRESS_OFFSET];
    ChassisData.chassis_y_acc = ins_accel[INS_PITCH_ADDRESS_OFFSET];
}

/**
 * @brief 更新运动控制参数
 * 基于遥控器输入更新速度和控制参数
 */
static void UpdateControlParams(void)
{
    // 设置基础参数
    Change_power = 40;
    Change_AUTO_TOP = 0.5f;
    SPEED_TOP = 0.5f;

    // 检查遥控器输入或按键状态，更新控制参数
    const Rcdata_t *rc = ChassisData.RCData;
    if ((ABS(rc->rc.ch[0]) > 50) || 
        (ABS(rc->rc.ch[1]) > 50) || 
        (rc->key.v & (CHASSIS_FRONT_KEY | CHASSIS_BACK_KEY | 
                     CHASSIS_LEFT_KEY | CHASSIS_RIGHT_KEY)))
    {
        Change_TOP = 0.800f;
        SPEED_TOP = 0.05f;
    }
}

void ChassisDataUpdate(void)
{
    // 1. 更新底盘电机数据
    UpdateMotorData();

    // 2. 更新IMU数据
    UpdateIMUData();

    // 3. 更新遥控数据，并先执行通信超时保护
    ChassisData.RCData = Get_Rcdata();

    /* CAN 遥控或云台状态超过 100 ms 未更新时，底盘必须进入可控的安全状态。 */
    if (rc_basic_last_tick == 0 || (HAL_GetTick() - rc_basic_last_tick) > 100u)
    {
        RCData.rc.ch[0] = 0;
        RCData.rc.ch[1] = 0;
        RCData.rc.ch[2] = 0;
        RCData.rc.s[0] = RC_SW_DOWN;
        RCData.rc.s[1] = RC_SW_DOWN;
    }
    if (rc_aux_last_tick == 0 || (HAL_GetTick() - rc_aux_last_tick) > 100u)
    {
        RCData.rc.ch[4] = 0;
        RCData.key.v = 0;
    }
    if (gimbal_state_last_tick == 0 || (HAL_GetTick() - gimbal_state_last_tick) > 100u)
    {
        RCData.gimbal_angle = 0;
        RCData.yaw_ecd = 0;
    }

    /* 超时保护必须先于模式判断，否则本周期仍可能使用上一帧的危险输入。 */
    ChassisData.ChassisMode = GetChassisMode();

    // 4. 自动模式处理
    #if AUTO_MODE
        AUTO_Mode();
    #endif

    // 5. 更新运动控制参数
    UpdateControlParams();

}



fp64 atan_angle[4];
fp32 WheelSpeed[4];
fp32 WheelAngle[4];
fp32 test_WheelAngle[4];

int8_t dirt[4] = {1, 1, -1, -1};

/* ----------------- anti-reposition (rudder disable) state ----------------- */
/* bitmask: bit0->rudder0, bit1->rudder1, bit2->rudder2, bit3->rudder3
   1 = disabled (do not reposition 6020), 0 = enabled */
static volatile uint8_t rudder_disable_mask = 0;
/* 非阻塞的掩码过期时间（ms） */
static uint32_t rudder_disable_until_ms = 0;
/* store previous rc channel values to detect positive->zero or negative->zero */
static int16_t prev_rc_ch0 = 0;
static int16_t prev_rc_ch1 = 0;
static bool prev_keyboard_move = false;

/* refresh rudder disable state when not following the gimbal */
static void RefreshRudderDisableStateOnNonFollow(void)
{
    if (ChassisData.ChassisMode == CHASSIS_FOLLOW_GIMBAL_YAW)
    {
        return;
    }

    const Rcdata_t *rc = ChassisData.RCData;
    prev_rc_ch0 = rc->rc.ch[CHASSIS_X_CHANNEL];
    prev_rc_ch1 = rc->rc.ch[CHASSIS_Y_CHANNEL];
    prev_keyboard_move = (rc->key.v & (CHASSIS_FRONT_KEY | CHASSIS_BACK_KEY |
                                       CHASSIS_LEFT_KEY  | CHASSIS_RIGHT_KEY)) != 0;
    rudder_disable_mask     = 0;
    rudder_disable_until_ms = HAL_GetTick();
}


/* 移除原有的全局 dirt 初始化，改为在函数内基于 base_dirt 计算 */
// int8_t dirt[4] = {1, 1, -1, -1};  // 删除这一行

/**
 * @brief 按照PPT就近转位算法计算舵轮目标角度及转向方向(中科大方法)
 * @param vx_set 期望x向速度（云台坐标系）
 * @param vy_set 期望y向速度（云台坐标系）
 * @param wz_set 期望旋转速度
 * @param wheel_angle[4] 输出：每个舵轮的目标编码器值（0~8191）
 */
void ChassisAngleCtrl(fp32 vx_set, fp32 vy_set, fp32 wz_set, fp32 wheel_angle[4])
{
    const float ENCODER_SCALE = 22.76f;   // 角度（°） → 编码器值
    const float HALF_CIRCLE    = 4096.0f; // 半圈对应编码器值（＝π rad）
    const float QUARTER_CIRCLE = 2048.0f; // 90°对应编码器值（＝π/2 rad）

    // 基础转向方向，与机械安装有关（不反转时的符号）
    static const int8_t base_dirt[4] = {1, 1, -1, 1};

    // 四个舵轮的中位编码器值（轮朝正前方时的初始值）
    static const fp32 base_offsets[4] = {GM6020_FR_ANGLE, GM6020_FL_ANGLE,
										GM6020_BL_ANGLE, GM6020_BR_ANGLE};

    // 坐标系旋转（保持与原实现一致）
    fp32 vx_in = vx_set;
    vx_set = vy_set;
    vy_set = -vx_in;

    // 只在输入不全为0时重新计算运动学角度（静止时保持上次目标）
    if (!(vx_set == 0.0f && vy_set == 0.0f && wz_set == 0.0f))
    {
        const float SQRT2_DIV2 = 0.70710678f;
        fp32 wz_r = wz_set * Radius * SQRT2_DIV2;

        atan_angle[0] = atan2f((vx_set + wz_r), (vy_set + wz_r)) * 180.0f / PI;
        atan_angle[1] = atan2f((vx_set - wz_r), (vy_set + wz_r)) * 180.0f / PI;
        atan_angle[2] = atan2f((vx_set - wz_r), (vy_set - wz_r)) * 180.0f / PI;
        atan_angle[3] = atan2f((vx_set + wz_r), (vy_set - wz_r)) * 180.0f / PI;
    }

    // 根据就近原则计算每个舵轮的最终目标角度和转向方向
    for (uint8_t i = 0; i < 4; ++i)
    {
        // 1. 由运动学得到的原始目标编码器值（绝对角度）
        float raw_target = base_offsets[i] + atan_angle[i] * ENCODER_SCALE;
        // 限制在 0~8191 内（便于后续计算）
        raw_target = Angle_Limit(raw_target, 8192.0f);

        // 2. 当前舵机实际编码器值
        float current = (fp32)MotorRudder[i].ecd;

        // 3. 计算误差并归化到 (-π, π]，即 (-4096, 4096]
        float error = raw_target - current;
        while (error >  HALF_CIRCLE) error -= 2.0f * HALF_CIRCLE;
        while (error <= -HALF_CIRCLE) error += 2.0f * HALF_CIRCLE;

        // 4. 判断误差区间，决定是否反转轮子并偏移半圈
        if (error > QUARTER_CIRCLE && error <= HALF_CIRCLE)
        {
            // 需要反转：轮子反转，目标角度 = 当前值 + error - π
            dirt[i] = -base_dirt[i];                     // 反转轮子转向
            wheel_angle[i] = current + error - HALF_CIRCLE;
        }
        else if (error >= -HALF_CIRCLE && error < -QUARTER_CIRCLE)
        {
            // 需要反转：轮子反转，目标角度 = 当前值 + error + π
            dirt[i] = -base_dirt[i];
            wheel_angle[i] = current + error + HALF_CIRCLE;
        }
        else
        {
            // 正常模式，不反转轮子
            dirt[i] = base_dirt[i];
            wheel_angle[i] = current + error;// 即 raw_target 就近后的值
        }

        // 5. 最终目标角度规范到 0~8191
        wheel_angle[i] = Angle_Limit(wheel_angle[i], 8192.0f);
    }
}

/**
 * @brief 底盘速度控制函数。
 *
 * 该函数用于根据给定的底盘速度和角速度，计算并控制底盘电机的转速。
 *
 * @param vx_set 期望底盘x轴方向的速度。
 * @param vy_set 期望底盘y轴方向的速度。
 * @param wz_set 期望底盘的角速度。
 * @param wheel_speed 底盘电机的转速数组（输出参数）。
 */
 
#define LF_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RF_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE - CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define LB_CENTER ((HALF_TRACK_WIDTH + CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)
#define RB_CENTER ((HALF_TRACK_WIDTH - CENTER_GIMBAL_OFFSET_X + HALF_WHEEL_BASE + CENTER_GIMBAL_OFFSET_Y) * DEGREE_2_RAD)

void ChassisSpeedCtrl(fp32 vx_set, fp32 vy_set, fp32 wz_set, fp32 wheel_speed[4])
{
    fp32 vx_in = vx_set;
    vx_set = vy_set;
    vy_set = -vx_in;

    const fp32 SQRT2_DIV2 = 0.70710678f;
    const fp32 wheel_rpm_ratio =  60.0f / WHEEL_PERIMETER * M3508_RATIO ;
    const fp32 wz_r = wz_set * Radius * SQRT2_DIV2;

    /* 按索引顺序对应：0=RF,1=LF,2=LB,3=RB */
    fp32 vx_wz[4];
    fp32 vy_wz[4];

    vx_wz[0] = vx_set + wz_r; vy_wz[0] = vy_set + wz_r; // RF
    vx_wz[1] = vx_set - wz_r; vy_wz[1] = vy_set + wz_r; // LF
    vx_wz[2] = vx_set - wz_r; vy_wz[2] = vy_set - wz_r; // LB
    vx_wz[3] = vx_set + wz_r; vy_wz[3] = vy_set - wz_r; // RB

    for (int i = 0; i < 4; ++i)
    {
        wheel_speed[i] = dirt[i] * hypotf(vx_wz[i], vy_wz[i]);
    }
}

fp32 PID_GM6020SpeedCur[4];
fp32 wheel_rpm_ratio;
fp32 speed_set[4];
/**
 * @brief 底盘PID计算函数。
 *该代码已将输出单位转换成国际单位m/s,与上位机发来的数值单位一致
 * 该函数用于计算底盘电机和舵机的PID控制器输出，并更新电机电流值。
 */
void ChassisPIDcalc(void)
{
      wheel_rpm_ratio =  (60.0f / WHEEL_PERIMETER) * M3508_RATIO ;

    // 计算底盘电机电流              
    for (uint8_t i = 0; i < 4; i++)
    {
        speed_set[i]=WheelSpeed[i]*wheel_rpm_ratio;
        ChassisData.give_wheelCurrent[i] = PID_calc(&GM3508_Speed[i], MotorWheel[i].speed_rpm, speed_set[i]);
    }
 
    // 计算舵机电机电流
    for (uint8_t j = 0; j < 4; j++)
    {
        /* 如果该舵机被标记为失能，跳过角度/速度 PID 并把给定电流置 0，避免重定位 */
        if (rudder_disable_mask & (1 << j))
        {
            PID_GM6020SpeedCur[j] = 0.0f;
            ChassisData.give_RudderCurrent[j] = 0.0f;
        }
        else
        {
            /* GM6020电机角度PID计算 */
            PID_GM6020SpeedCur[j] = PID_Calc_Ecd(&GM6020_Angle[j], MotorRudder[j].ecd, WheelAngle[j], 8191);
            /* GM6020电机速度PID计算 */
            ChassisData.give_RudderCurrent[j] = PID_calc(&GM6020_Speed[j], MotorRudder[j].speed_rpm, PID_GM6020SpeedCur[j]);
        }
    }
}   



void update_velocity(void)
{
    static uint32_t last_time = 0;
    uint32_t now_time = HAL_GetTick();
    float delta_t = (now_time - last_time) / 1000.0f;
    last_time = now_time;

	float acc_sin_yaw = sin(ChassisData.chassis_yaw);
	float acc_cos_yaw = cos(ChassisData.chassis_yaw);
	
	float world_acc_x = ChassisData.chassis_x_acc * acc_cos_yaw - ChassisData.chassis_y_acc * acc_sin_yaw;
	float world_acc_y = ChassisData.chassis_x_acc * acc_sin_yaw + ChassisData.chassis_y_acc * acc_cos_yaw;
	
	ChassisData.velocity_x += world_acc_x * delta_t;
	ChassisData.velocity_y += world_acc_y * delta_t;
}


/**
 * @brief 底盘停止函数。
 *
 * 该函数用于将底盘速度和角速度设置为零，并发送停止指令给底盘电机。
 */
uint16_t LAST_MUSIC, NOW_MUSIC;
void ChassisStop(void)
{
	for (uint8_t i = 0 ; i < 4 ; i++)
	{
		ChassisData.give_RudderCurrent[i] = 0;
		ChassisData.give_wheelCurrent[i] = 0;
	}
}


/**
 * @brief 控制底盘运动的旋转函数。
 *
 * 该函数根据遥控器输入和键盘按键状态，控制底盘的运动。
 *
 * @note 该函数考虑了遥控器和键盘的输入，以及底盘与云台之间的同步关系。
 */
int16_t rc_vx_preview, rc_vy_preview;

void ChassisTop(void)
{
	rudder_disable_mask = 0; 
    const fp32 V_CTRL_SCALE = CHASSIS_RC_SEN ;
    const fp32 v_k = 1.0f; // 补偿系数，用于构造 yaw_comp = follow_angle + Wzset * v_k（中科大）

    int16_t vx_channel = 0, vy_channel = 0;

    NOW_MUSIC = 4;
    if (NOW_MUSIC == 4 && LAST_MUSIC != NOW_MUSIC)
    {
        B_Music();
    }
    LAST_MUSIC = NOW_MUSIC;

    /* 读取遥控器通道并应用死区 */
    rc_deadband_limit(ChassisData.RCData->rc.ch[CHASSIS_Y_CHANNEL], vx_channel, CHASSIS_RC_DEADLINE);
    rc_deadband_limit(ChassisData.RCData->rc.ch[CHASSIS_X_CHANNEL], vy_channel, CHASSIS_RC_DEADLINE);
//CHASSIS_X_CHANNEL
	//	CHASSIS_Y_CHANNEL；
    /* 转为浮点并缩放为期望速度（单位与原实现一致） */
    fp32 vx_cmd = (fp32)(-vx_channel) * V_CTRL_SCALE;
    fp32 vy_cmd = (fp32)(-vy_channel)* V_CTRL_SCALE;

    /* 键盘按键覆盖遥控输入（优先级高） */
    if (ChassisData.RCData->key.v & CHASSIS_FRONT_KEY)
        vx_cmd = -KEYBOARD_SPEED_MAX;
    else if (ChassisData.RCData->key.v & CHASSIS_BACK_KEY)
        vx_cmd = KEYBOARD_SPEED_MAX;

    if (ChassisData.RCData->key.v & CHASSIS_LEFT_KEY)
        vy_cmd = -KEYBOARD_SPEED_MAX;
    else if (ChassisData.RCData->key.v & CHASSIS_RIGHT_KEY)
        vy_cmd = KEYBOARD_SPEED_MAX;

    /* 计算云台相对角度并根据摇杆第5通道设定旋转方向 */
    ChassisData.ChassisFollowGimbalAngle = motor_ecd_to_angle_change(ChassisData.RCData->yaw_ecd, ChassisData.RCData->gimbal_angle);
    ChassisData.Wzset = -10.0f;
  
    /* 旋转补偿角度 -> 应用于线速度的旋转变换 */
    fp32 yaw_comp = ChassisData.ChassisFollowGimbalAngle + ChassisData.Wzset * v_k;
    fp32 sin_yaw = arm_sin_f32(yaw_comp);
    fp32 cos_yaw = arm_cos_f32(yaw_comp);

    /* 将遥控指令从云台坐标系转换到底盘坐标系 */
    ChassisData.VxSet = cos_yaw * vx_cmd - sin_yaw * vy_cmd;
    ChassisData.Vyset = sin_yaw * vx_cmd + cos_yaw * vy_cmd;

    /* 角度与速度闭环计算并限幅 */
    ChassisAngleCtrl(ChassisData.VxSet, ChassisData.Vyset, ChassisData.Wzset, WheelAngle);
    ChassisSpeedCtrl(ChassisData.VxSet, ChassisData.Vyset, ChassisData.Wzset, WheelSpeed);

    ChassisPIDcalc();
    Chassis_PowerLimit_T();
}


fp32 wheel_angle[4] = {0};  // 舵轮角度（单位编码器值）
fp32 wheel_speed[4] = {0};  // 舵轮速度（单位 rpm）
fp32 vx, vy, wz;
fp32 lh=2.0f;
void ChassisFollowChassis(void)
{
	rudder_disable_mask = 0; 
    /* 常量提取，便于调参 */

    const fp32 SCALE_WZ = CHASSIS_RC_SEN * 0.005f;
    int16_t vx_ch = 0, vy_ch = 0, vz_ch = 0;

    /* 读取遥控器通道并做死区处理 */
    rc_deadband_limit(ChassisData.RCData->rc.ch[CHASSIS_X_CHANNEL], vx_ch, CHASSIS_RC_DEADLINE);
    rc_deadband_limit(ChassisData.RCData->rc.ch[CHASSIS_Y_CHANNEL], vy_ch, CHASSIS_RC_DEADLINE);
    rc_deadband_limit(ChassisData.RCData->rc.ch[CHASSIS_WZ_CHANNEL], vz_ch, CHASSIS_RC_DEADLINE);

    /* 将遥控量映射到速度输入并通过 ramp 平滑 */
    wx_set.input = (fp32)vx_ch *  CHASSIS_RC_SEN;
    wy_set.input = -(fp32)vy_ch *  CHASSIS_RC_SEN;
    wz_set.input = -(fp32)vz_ch * CHASSIS_RC_SEN;

    ramp_calc(&wx_set);
    ramp_calc(&wy_set);
    ramp_calc(&wz_set);

    ChassisData.VxSet = wx_set.out;
    ChassisData.Vyset = wy_set.out;
    ChassisData.Wzset = wz_set.out*10;

    /* 键盘覆盖：优先级高于遥控 */
    if (ChassisData.RCData->key.v & CHASSIS_FRONT_KEY)     ChassisData.VxSet = -KEYBOARD_SPEED_MAX;
    else if (ChassisData.RCData->key.v & CHASSIS_BACK_KEY) ChassisData.VxSet =  KEYBOARD_SPEED_MAX;

    if (ChassisData.RCData->key.v & CHASSIS_LEFT_KEY)      ChassisData.Vyset =  KEYBOARD_SPEED_MAX;
    else if (ChassisData.RCData->key.v & CHASSIS_RIGHT_KEY)ChassisData.Vyset = -KEYBOARD_SPEED_MAX;

    /* 计算舵轮角度与轮速（复用全局 WheelAngle/ WheelSpeed） */
    ChassisAngleCtrl(ChassisData.VxSet, ChassisData.Vyset, ChassisData.Wzset, WheelAngle);
    ChassisSpeedCtrl(ChassisData.VxSet, ChassisData.Vyset, ChassisData.Wzset, WheelSpeed);

    /* PID、限功率和速度积分更新 */
    ChassisPIDcalc();
    Chassis_PowerLimit_T();
    update_velocity();
}




/**
 * @brief 底盘跟随云台运动控制函数。
 *
 * 该函数根据遥控器输入和键盘按键状态，控制底盘跟随云台运动。
 *
 * @note 该函数假设底盘和云台之间存在同步关系，即云台角度对应底盘运动。
 */
fp32 kd;

fp32 vx, vy, wz,vz;
void ChassisFollowGimbal(void)
{
    int16_t vx_ch = 0, vy_ch = 0;
    fp32 sin_yaw = 0.0f, cos_yaw = 0.0f;

    NOW_MUSIC = 3;

    /* 读取遥控器通道并应用死区 */
    rc_deadband_limit(ChassisData.RCData->rc.ch[CHASSIS_X_CHANNEL], vx_ch, CHASSIS_RC_DEADLINE);
    rc_deadband_limit(ChassisData.RCData->rc.ch[CHASSIS_Y_CHANNEL], vy_ch, CHASSIS_RC_DEADLINE);

    /* 遥控输入 -> 速度命令（带缩放）*/
    fp32 vx_cmd = (fp32)vx_ch * CHASSIS_RC_SEN;
    fp32 vy_cmd = -(fp32)vy_ch * CHASSIS_RC_SEN;

    /* 计算云台相对底盘角度并算 sin/cos */
    ChassisData.ChassisFollowGimbalAngle = motor_ecd_to_angle_change(ChassisData.RCData->yaw_ecd, ChassisData.RCData->gimbal_angle);
    sin_yaw = arm_sin_f32(ChassisData.ChassisFollowGimbalAngle);
    cos_yaw = arm_cos_f32(ChassisData.ChassisFollowGimbalAngle);

    /* 从云台坐标系变换到底盘命令（旋转补偿） */
    fp32 wx_in =  cos_yaw * vx_cmd + sin_yaw * vy_cmd;
    fp32 wy_in = -sin_yaw * vx_cmd + cos_yaw * vy_cmd;

    /* 键盘覆盖（优先），保留原 climbing 行为 */
    const int keyv = ChassisData.RCData->key.v;
    if (keyv & CHASSIS_FRONT_KEY)
    {
        wx_in = KEYBOARD_SPEED_MAX;
        if (keyv & CLIMBING) wx_in = -KEYBOARD_SPEED_MIN;
    }
    else if (keyv & CHASSIS_BACK_KEY)
    {
        wx_in = -KEYBOARD_SPEED_MAX;
        if (keyv & CLIMBING) wx_in = KEYBOARD_SPEED_MIN;
    }

    if (keyv & CHASSIS_LEFT_KEY)
    {
        wy_in = KEYBOARD_SPEED_MAX;
        if (keyv & CLIMBING) wy_in = -KEYBOARD_SPEED_MIN;
    }
    else if (keyv & CHASSIS_RIGHT_KEY)
    {
        wy_in = -KEYBOARD_SPEED_MAX;
        if (keyv & CLIMBING) wy_in = KEYBOARD_SPEED_MIN;
    }

    /* 设置 ramp 输入 */
    wx_set.input = wx_in;
    wy_set.input = wy_in;

    /* 底盘跟随角度目标（全局 angle_set） */
    ChassisData.chassis_angle_set = rad_format(angle_set);

    /* 跟随 PID 计算角速度（保持原逻辑：负号兼容原实现） */
//ChassisData.Wzset = -PID_calc(&ChassisFollow_PID, ChassisData.ChassisFollowGimbalAngle, ChassisData.chassis_angle_set);
//ChassisData.Wzset=0;
	vz= -PID_calc(&ChassisFollow_PID, ChassisData.ChassisFollowGimbalAngle, ChassisData.chassis_angle_set);
    /* 平滑输出并写回最终速度设定 */
    ramp_calc(&wx_set);
    ramp_calc(&wy_set);
    ramp_calc(&wz_set);

    ChassisData.VxSet = wx_set.out*lh;
    ChassisData.Vyset = wy_set.out*lh;
	ChassisData.Wzset=vz*400;//w_z需根据实际情况乘以一个系数
    /* 计算舵轮角度与轮速并执行 PID 与功率限制 */
    ChassisAngleCtrl(ChassisData.VxSet, ChassisData.Vyset, ChassisData.Wzset, WheelAngle);
    ChassisSpeedCtrl(ChassisData.VxSet, ChassisData.Vyset, ChassisData.Wzset, WheelSpeed);

    ChassisPIDcalc();
    Chassis_PowerLimit_T();

    update_velocity();
}


/**
 * @brief 获取底盘数据指针的函数。
 *
 * 该函数返回指向底盘数据结构 ChasisData_t 的指针，用于访问底盘的各项数据。
 *
 * @return ChasisData_t 结构的指针，指向底盘数据。
 */
ChasisData_t *GetChassisData(void)
{
    // 返回底盘数据结构的指针
    return &ChassisData;
}

/**
 * @brief 控制底盘运动的旋转函数。
 *
 * 该函数根据遥控器输入和键盘按键状态，控制底盘的运动。
 *
 * @note 该函数考虑了遥控器和键盘的输入，以及底盘与云台之间的同步关系。
 */

int8_t LAST_KEYBOARD = 0;
int8_t vision_align_flag = 0; 
extern Current_HP_t Current_HP;
uint16_t last_hp=0;
uint16_t hp=0;
fp32 nav_x=0;
fp32 nav_y=0;
fp32 nav_wz=0;

void Chassis_auto(void)
{
    const fp32 YAW_COMP_K = 0.15f;      // yaw 补偿系数（原 v_k）
    const fp32 NAV_SCALE_LINEAR = 2.0f; // 原乘以 2 的缩放因子
	hp=Current_HP.current_Hp;
    fp32 sin_yaw = 0.0f, cos_yaw = 0.0f;
	NOW_MUSIC = 4;
    if (NOW_MUSIC == 4 && LAST_MUSIC != NOW_MUSIC)
    B_Music();
    LAST_MUSIC = NOW_MUSIC;

//	if(last_hp -hp>=10)
//	{
//		aa=1;
//	}	

// 根据 Navigation_Data 的碰撞/受伤标志选择是否持续给定小角速度
//  ChassisData.Wzset = (Navigation_Data.robot_hurting == 1) ? -0.05f : 0.0f;
//	ChassisData.Wzset = -80.0f;
//	ChassisData.Wzset = 0.00f;
		
    // 计算用于坐标变换的偏航补偿（包含小角速度对 yaw 的微调）
    fp32 yaw_comp = ChassisData.chassis_yaw;
	
//	//判断是否处于自瞄状态
//	bool aiming=(vision_statee.vision_state!=0);
//	
//	//自瞄时使用0，非自瞄时使用云台相对角度
//	fp32 transform_angle=aiming?0.0f:yaw_comp;
    sin_yaw = arm_sin_f32(yaw_comp);
    cos_yaw = arm_cos_f32(yaw_comp);

    // 将导航量解码并归一（保持原 int16_to_float 的映射范围）
     nav_x = int16_to_float(Navigation_Data.int_linear_x, 32000, -32000, 2.0f, -2.0f);
     nav_y = int16_to_float(Navigation_Data.int_linear_y, 32000, -32000, 2.0f, -2.0f);
     nav_wz = int16_to_float(Navigation_Data.int_angular_z, 32000, -32000, 2.0f, -2.0f);

    // 视觉对齐逻辑
    // if (nav_wz >= 0.8f && nav_wz <= 1.2f)q
    // {
    //     vision_align_flag = 1;
    //     if (vision_statee.vision_state) { ChassisData.VxSet = 1.5f; }
    // }
    // else
    // {
    //     vision_align_flag = 0;
    // }
	
    // 将导航速度从云台坐标系变换到底盘坐标系并应用缩放
    wx_set.input = cos_yaw * nav_x*NAV_SCALE_LINEAR - sin_yaw * nav_y*NAV_SCALE_LINEAR;
    wy_set.input = sin_yaw * nav_x*NAV_SCALE_LINEAR  + cos_yaw * nav_y*NAV_SCALE_LINEAR;
	
	ramp_calc(&wx_set);
	ramp_calc(&wy_set);
	
    ChassisData.VxSet = wx_set.out ;
    ChassisData.Vyset = wy_set.out;
	//旋转角速度为导航的wz
//	ChassisData.Wzset=aiming?(nav_wz * NAV_SCALE_LINEAR):0.0f;

if(Current_HP.vwz==1)
{
	ChassisData.Wzset=-3.0f;
}
else if(Current_HP.vwz==0)
{
	ChassisData.Wzset=0.0f;
}	
// 计算舵轮角度与轮速，执行 PID 与功率限制（行为与原代码一致）
    ChassisAngleCtrl(ChassisData.VxSet, ChassisData.Vyset, ChassisData.Wzset, WheelAngle);
    ChassisSpeedCtrl(ChassisData.VxSet, ChassisData.Vyset, ChassisData.Wzset, WheelSpeed);

//	ChassisData.VxSet = Navigation_Data.linear_x*3;
//	ChassisData.Vyset = Navigation_Data.linear_y*3;   
	
    ChassisPIDcalc();
    Chassis_PowerLimit_T();
	
//	last_hp =hp;
}

void Chassis_auto_top(void)
{
    const fp32 YAW_COMP_K = 0.15f;      // yaw 补偿系数（原 v_k）
    const fp32 NAV_SCALE_LINEAR = 3.0f; // 原乘以 2 的缩放因子
//	hp=Current_HP.current_Hp;
    fp32 sin_yaw = 0.0f, cos_yaw = 0.0f;
	NOW_MUSIC = 4;
    if (NOW_MUSIC == 4 && LAST_MUSIC != NOW_MUSIC)
    B_Music();
    LAST_MUSIC = NOW_MUSIC;

//	if(last_hp -hp>=10)
//	{
//		aa=1;
//	}	
    // 更新云台/底盘相对角度
    ChassisData.ChassisFollowGimbalAngle = motor_ecd_to_angle_change(
	ChassisData.RCData->yaw_ecd, ChassisData.RCData->gimbal_angle);

// 根据 Navigation_Data 的碰撞/受伤标志选择是否持续给定小角速度
//  ChassisData.Wzset = (Navigation_Data.robot_hurting == 1) ? -0.05f : 0.0f;
//	ChassisData.Wzset = -0.05f;
//	ChassisData.Wzset = 0.05f;
	
    // 计算用于坐标变换的偏航补偿（包含小角速度对 yaw 的微调）
    fp32 yaw_comp = ChassisData.ChassisFollowGimbalAngle + ChassisData.Wzset * YAW_COMP_K;
//       fp32 yaw_comp = ChassisData.chassis_yaw;

	//判断是否处于自瞄状态
	bool aiming=(vision_statee.vision_state!=0);
	
	//自瞄时使用0，非自瞄时使用云台相对角度
	fp32 transform_angle=aiming?0.0f:yaw_comp;
    sin_yaw = arm_sin_f32(transform_angle);
    cos_yaw = arm_cos_f32(transform_angle);
	
    // 将导航量解码并归一（保持原 int16_to_float 的映射范围）
    fp32 nav_x = int16_to_float(Navigation_Data.int_linear_x, 32000, -32000, 2.0f, -2.0f);
    fp32 nav_y = int16_to_float(Navigation_Data.int_linear_y, 32000, -32000, 2.0f, -2.0f);
    fp32 nav_wz = int16_to_float(Navigation_Data.int_angular_z, 32000, -32000, 6.0f, -6.0f);

    // 视觉对齐逻辑
    // if (nav_wz >= 0.8f && nav_wz <= 1.2f)
    // {
    //     vision_align_flag = 1;
    //     if (vision_statee.vision_state) { ChassisData.VxSet = 1.5f; }
    // }
    // else
    // {
    //     vision_align_flag = 0;
    // }

    // 将导航速度从云台坐标系变换到底盘坐标系并应用缩放
    ChassisData.VxSet = cos_yaw * nav_x * NAV_SCALE_LINEAR - sin_yaw * nav_y * NAV_SCALE_LINEAR;
    ChassisData.Vyset = sin_yaw * nav_x * NAV_SCALE_LINEAR + cos_yaw * nav_y * NAV_SCALE_LINEAR;
	//旋转角速度为导航的wz
//	ChassisData.Wzset=aiming?(nav_wz * NAV_SCALE_LINEAR):0.0f;
	ChassisData.Wzset=nav_wz;
    // 计算舵轮角度与轮速，执行 PID 与功率限制（行为与原代码一致）
    ChassisSpeedCtrl(ChassisData.VxSet, ChassisData.Vyset, ChassisData.Wzset, WheelSpeed);
    ChassisAngleCtrl(ChassisData.VxSet, ChassisData.Vyset, ChassisData.Wzset, WheelAngle);

//	ChassisData.VxSet = Navigation_Data.linear_x*3;
//	ChassisData.Vyset = Navigation_Data.linear_y*3;   
	
    ChassisPIDcalc();
    Chassis_PowerLimit_T();
	
//	last_hp =hp;
}

void AUTO_Mode(void)
{

    if(ChassisData.RCData->rc.ch[0] > 500 && ChassisData.RCData->rc.ch[2] < -500) 
    {
        AUTO = 1;
    }

    else if((ChassisData.RCData->rc.ch[0] <-500&&ChassisData.RCData->rc.ch[2] >500)||(ChassisData.RCData->rc.s[0] != 2))
		{
			AUTO=0;
		}

}





