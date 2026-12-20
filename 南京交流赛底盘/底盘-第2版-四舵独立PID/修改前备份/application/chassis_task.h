#ifndef __CHASSIS_TASK_H
#define __CHASSIS_TASK_H

#include "main.h"
#include "struct_typedef.h"
#include "cmsis_os.h"
#include "CAN_receive.h"
#include "remote_control.h"
#include "arm_math.h"
#include "user_lib.h"


/***************************************新老车*********************************************/
#define NEW_CHASSIS 1
/***************************************新老车*********************************************/
/***************************************哨兵*********************************************/
#define AUTO_MODE 1



/***************************************哨兵*********************************************/
extern uint32_t  Cup_control;
extern uint32_t  frictiongear;
/*底盘任务控制间隔 0.002s*/
#define CHASSIS_CONTROL_TIME 0.002f
/***************************************算法参数START*********************************************/
/*斜坡函数*/
#define CHASSIS_ACCEL_X_NUM 0.3333333333f
#define CHASSIS_ACCEL_Y_NUM 0.3333333333f 
#define CHASSIS_ACCEL_W_NUM 0.3333333333f 
/***************************************END**********************************************************/

#define CHASSIS_CONTROL_TIME 0.002f
/*遥控器值缩放*/
#define CHASSIS_RC_SEN1 0.02f
#define CHASSIS_RC_SEN 0.02f

/*遥控器死区*/
#define CHASSIS_RC_DEADLINE 80
/*遥控器通道控制世界坐标系下X、Y轴运动*/
#define CHASSIS_X_CHANNEL 1
#define CHASSIS_Y_CHANNEL 0
#define CHASSIS_WZ_CHANNEL 2

/*车辆底盘信息*/
#define Motor_Ecd_to_Rad 0.000766990394f // 2 * PI / 8192
#define WHEEL_PERIMETER 0.37698f          // 车轮周长 (轮子直径 * PI 再转换成mm)
#define M3508_RATIO 13.3f                   // 电机减速比
#define Radius 0.25597                        // 底盘中心到轮组的距离
#define Radius_m 0.60                        // 轮径m

#if NEW_CHASSIS
//四个驱动电机朝向前方时 转向电机初始编码值
#define GM6020_FR_ANGLE  360//1号电机
#define GM6020_FL_ANGLE  3098//2号电机
#define GM6020_BL_ANGLE  315//3号电机
#define GM6020_BR_ANGLE  1361//4号电机

#else
////四个驱动电机朝向前方时 转向电机初始编码值
//#define GM6020_FR_ANGLE  6502
//#define GM6020_BR_ANGLE  2410
//#define GM6020_BL_ANGLE  3085
//#define GM6020_FL_ANGLE  332
//#else
//老四个驱动电机朝向前方时 转向电机初始编码值

#define GM6020_FL_ANGLE  1317
#define GM6020_FR_ANGLE  6153
#define GM6020_BL_ANGLE  346
#define GM6020_BR_ANGLE  4136                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                      
#endif

/*舵电机PID参数*/
#define LF_GM6020_SPEED_PID_KP        40.0f
#define LF_GM6020_SPEED_PID_KI        0.0f
#define LF_GM6020_SPEED_PID_KD        0.1f

#define RF_GM6020_SPEED_PID_KP        40.0f
#define RF_GM6020_SPEED_PID_KI        0.0f
#define RF_GM6020_SPEED_PID_KD        0.1f

#define LB_GM6020_SPEED_PID_KP        40.0f
#define LB_GM6020_SPEED_PID_KI        0.0f
#define LB_GM6020_SPEED_PID_KD        0.1f

#define RB_GM6020_SPEED_PID_KP        40.0f
#define RB_GM6020_SPEED_PID_KI        0.0f
#define RB_GM6020_SPEED_PID_KD        0.1f

#define GM6020_SPEED_PID_MAX_OUT   16384.0f
#define GM6020_SPEED_PID_MAX_IOUT  3000.0f

#define ALL_GM6020_SPEED_PID_KP        40.0f
#define ALL_GM6020_SPEED_PID_KI        0.0f
#define ALL_GM6020_SPEED_PID_KD        0.1f



#define GM6020_SPEED_PID_KP        40.0f
#define GM6020_SPEED_PID_KI        0.0f
#define GM6020_SPEED_PID_KD        0.1f




#define LF_GM6020_ANGLE_PID_KP        0.4f
#define LF_GM6020_ANGLE_PID_KI        0.0f
#define LF_GM6020_ANGLE_PID_KD        0.0f

#define RF_GM6020_ANGLE_PID_KP        0.4f
#define RF_GM6020_ANGLE_PID_KI        0.0f
#define RF_GM6020_ANGLE_PID_KD        0.0f

#define LB_GM6020_ANGLE_PID_KP        0.4f
#define LB_GM6020_ANGLE_PID_KI        0.0f
#define LB_GM6020_ANGLE_PID_KD        0.0f

#define RB_GM6020_ANGLE_PID_KP        0.4f
#define RB_GM6020_ANGLE_PID_KI        0.0f
#define RB_GM6020_ANGLE_PID_KD        0.0f

#define GM6020ANGLE_PID_MAX_OUT   16384.0f
#define GM6020ANGLE_PID_MAX_IOUT  3000.0f

#define ALL_GM6020_ANGLE_PID_KP        0.28f
#define ALL_GM6020_ANGLE_PID_KI        0.0f
#define ALL_GM6020_ANGLE_PID_KD        0.1f

#define GM6020_ANGLE_PID_KP           0.50f
#define GM6020_ANGLE_PID_KI           0.0f
#define GM6020_ANGLE_PID_KD           0.1f

/*轮电机PID参数*/
#define LF_M3508_MOTOR_SPEED_PID_KP 1.5f  //5.0f
#define LF_M3508_MOTOR_SPEED_PID_KI 0.0f
#define LF_M3508_MOTOR_SPEED_PID_KD 0.01f

#define RF_M3508_MOTOR_SPEED_PID_KP 1.5f  //5.0f
#define RF_M3508_MOTOR_SPEED_PID_KI 0.0f
#define RF_M3508_MOTOR_SPEED_PID_KD 0.01f

#define LB_M3508_MOTOR_SPEED_PID_KP 1.5f  //5.0f
#define LB_M3508_MOTOR_SPEED_PID_KI 0.0f
#define LB_M3508_MOTOR_SPEED_PID_KD 0.01f

#define RB_M3508_MOTOR_SPEED_PID_KP 1.5f  //5.0f
#define RB_M3508_MOTOR_SPEED_PID_KI 0.0f
#define RB_M3508_MOTOR_SPEED_PID_KD 0.01f

#define ALL_M3508_MOTOR_SPEED_PID_KP 1.5f  //5.0f
#define ALL_M3508_MOTOR_SPEED_PID_KI 0.0f
#define ALL_M3508_MOTOR_SPEED_PID_KD 0.01f





#define GM3508_MOTOR_SPEED_PID_MAX_OUT 16000.0f
#define GM3508_MOTOR_SPEED_PID_MAX_IOUT 2000.0f



#define CHASSIS_FOLLOW_GIMBAL_PID_KP 0.015f
#define CHASSIS_FOLLOW_GIMBAL_PID_KI 0.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_KD 0.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_MAX_OUT 1.0f
#define CHASSIS_FOLLOW_GIMBAL_PID_MAX_IOUT 0.0f
/*键盘控制时最大速度*/ 
#define KEYBOARD_SPEED_MAX 10.0f
#define KEYBOARD_SPEED_MIN 1.0f
/*W,A,S,D,Z,Q*/ 
#define CHASSIS_FRONT_KEY KEY_PRESSED_OFFSET_W
#define CHASSIS_BACK_KEY KEY_PRESSED_OFFSET_S
#define CHASSIS_LEFT_KEY KEY_PRESSED_OFFSET_A
#define CHASSIS_RIGHT_KEY KEY_PRESSED_OFFSET_D
#define CHASSIS_CHASSIS KEY_PRESSED_OFFSET_Z//底盘跟随底盘
#define TURN_HEARD KEY_PRESSED_OFFSET_C//掉头
#define CHASSIS_GIMBAL KEY_PRESSED_OFFSET_Q//底盘跟随云台
#define CHASSIS_S KEY_PRESSED_OFFSET_X//底盘跟底盘
#define CHASSIS_T KEY_PRESSED_OFFSET_F//小陀螺
#define CLIMBING KEY_PRESSED_OFFSET_CTRL	
#define CHASSIS_TWO_POINT KEY_PRESSED_OFFSET_B
#define CHASSIS_GG KEY_PRESSED_OFFSET_G
/*键盘控制时最大速度*/ 

extern uint32_t CHASSIS_CHASSIS_T;


typedef enum
{
    CHASSIS_STOP = 0,
    CHASSIS_TOP,
    CHASSIS_NO_FOLLOW_YAW,  
    CHASSIS_FOLLOW_GIMBAL_YAW,
    CHASSIS_FOLLOW_CHASSIS_YAW,
		CHASSIS_AUTO,
	CHASSIS_AUTO_TOP,
} Chassis_mode_e;

//typedef struct
//{
//  const motor_measure_t *chassis_motor_measure;
//  fp32 accel;
//  fp32 speed;
//  fp32 speed_set;
//  int16_t give_current;
//} chassis_motor_t;

typedef struct
{
	
    uint8_t ChassisMode;
    const Rcdata_t *RCData;
    const motor_measure_t *GetMotorWheel[4];
    const motor_measure_t *GetMotorRudder[4];
    const motor_measure_t *GetMotorYaw;
    const fp32 *chassis_INS_angle;
		const fp32 *chassis_INS_angle_speed;
		const fp32 *chassis_INS_accel;
    fp32 ChassisFollowGimbalAngle;
    int16_t give_wheelCurrent[4];
    int16_t give_RudderCurrent[4];
    fp32 chassis_angle_set;
    fp32 VxSet;
    fp32 Vyset;
    fp32 Wzset;
		fp32 chassis_yaw;		  
		fp32 chassis_pitch;		  
		fp32 chassis_roll;		 
		fp32 chassis_yaw_speed;	  
		fp32 chassis_pitch_speed; 
		fp32 chassis_roll_speed;  
		fp32 chassis_x_acc;		  
		fp32 chassis_y_acc;		 
		fp32 chassis_z_acc;		  
		fp32 velocity_x;
		fp32 velocity_y;

	
}ChasisData_t;
 void chassis_vector_to_mecanum_wheel_speed(const fp32 vx_set, const fp32 vy_set, const fp32 wz_set, fp32 wheel_speed[4]);

extern uint16_t LAST_MODE_CHASSIS_MODE;
/*函数声明*/
/**
 * @brief 停止底盘，将速度和旋转速度设为零。
 */
void ChassisStop(void);

/**
 * @brief 在指定范围内限制输入角度。
 * 
 * @param angle 要限制的输入角度。
 * @param max 角度的最大值。
 * @return 限制后的角度。
 */
float Angle_Limit(float angle, float max);

/**
 * @brief 计算底盘电机的PID控制器输出，并更新电机电流值。
 */
void ChassisPIDcalc(void);

/**
 * @brief 根据指定的速度和旋转速度控制底盘角度。
 * 
 * @param vx_set x方向的目标速度。
 * @param vy_set y方向的目标速度。
 * @param wz_set 目标旋转速度。
 * @param wheel_angle 用于存储计算得到的轮子角度的数组。
 */
void ChassisAngleCtrl(fp32 vx_set, fp32 vy_set, fp32 wz_set, fp32 wheel_angle[4]);

/**
 * @brief 根据指定的速度和旋转速度控制底盘速度。
 * 
 * @param vx_set x方向的目标速度。
 * @param vy_set y方向的目标速度。
 * @param wz_set 目标旋转速度。
 * @param wheel_speed 用于存储计算得到的轮子速度的数组。
 */
void ChassisSpeedCtrl(fp32 vx_set, fp32 vy_set, fp32 wz_set, fp32 wheel_speed[4]);

/**
 * @brief 计算底盘电机的PID控制器输出，并更新电机电流值。
 */
void ChassisPIDcalc(void);

/**
 * @brief 初始化底盘PID控制器。
 */
void ChassisPIDInit(void);

/**
 * @brief 初始化底盘，设置初始值并初始化PID控制器。
 */
void ChassisInit(void);

/**
 * @brief 更新底盘数据，包括电机位置、角度和遥控器数据。
 */
void ChassisDataUpdate(void);

/**
 * @brief 获取当前底盘模式。
 * 
 * @return 当前底盘模式。
 */
uint8_t GetChassisMode(void);

/**
 * @brief 控制底盘以跟随底盘运动。
 */
void ChassisFollowChassis(void);

/**
 * @brief 控制底盘运动到指定位置。
 */
void ChassisTop(void);
/**
 * @brief 控制底盘跟随云台运动。
 */
//void update_velocity(void);
void ChassisFollowGimbal(void);
//void ChassisSmartStop(void);
void Chassis_auto(void);
void Chassis_auto_top(void);
void AUTO_Mode(void);
void Chassis_PowerLimit_T(void);
extern ChasisData_t ChassisData;
/*RTOS*/
extern void chassis_task(void const * argument);
extern  ChasisData_t *GetChassisData(void);
#endif
