#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H
#include "referee.h"
#include "struct_typedef.h"
#include "cap_control.h"
#define CHASSIS_CAN hcan1
#define Board_CAN hcan1
#define CAP_CAN  hcan2

/* ----------------------- RC Switch Definition----------------------------- */
#define RC_Left 1
#define RC_Right 0
#define RC_SW_UP                ((uint16_t)1)
#define RC_SW_MID               ((uint16_t)3)
#define RC_SW_DOWN              ((uint16_t)2)
#define switch_is_down(s)       (s == RC_SW_DOWN)
#define switch_is_mid(s)        (s == RC_SW_MID)
#define switch_is_up(s)         (s == RC_SW_UP)

/* CAN send and receive ID */
typedef enum
{
  CAN_Wheel_ALL_ID = 0x200,
  CAN_Rudder_ALL_ID = 0x1FE,
  /*can1*/
	//3508电机
  CAN_3508_M1_ID = 0x201,
  CAN_3508_M2_ID = 0x202,
  CAN_3508_M3_ID = 0x203,
  CAN_3508_M4_ID = 0x204,
	CAN_6020_M1_ID = 0x205,
  CAN_6020_M2_ID = 0x206,
	CAN_6020_M3_ID = 0x207,
  CAN_6020_M4_ID = 0x208,
	
     /*can2*/
		//双板通信
	CAN_Board_ID = 0x111,
	CAN_Board2_ID = 0x112,
  CAN_Board3_ID	= 0x113,
	CAN_Board4_ID = 0x114,
		CAN_Board5_ID = 0x115,
	CAN_Board6_ID = 0x116,
	CAN_Board7_ID = 0x117,
	CAN_Board8_ID = 0x118,
	CAN_RC_MOUSE_ID = 0x120,
	CAN_GIMBAL_STATE_ID = 0x121,
	CAN_CHASSIS_YAW_ID = 0x122,

} can_msg_id_e;

// rm motor data
typedef struct
{
  uint16_t ecd;
  int16_t speed_rpm;
  int16_t given_current;
  uint8_t temperate;
  int16_t last_ecd;
  int32_t total_angle;
  int32_t round_cnt;

} motor_measure_t;

typedef struct
{
  int16_t gimbal_angle;
  uint16_t yaw_ecd;
  struct
  {
    int16_t ch[5];
    char s[2];
  } rc;
  struct
  {
    uint16_t v;
  } key;

} Rcdata_t;

typedef union
{
  uint8_t byte[4];
  float f_data;
} CharUFloat_t;

typedef struct
{
  uint8_t header;
  float linear_x;
  float linear_y;
  float linear_z;
  float angular_x;
  float angular_y;
  float angular_z;
  int16_t int_linear_x;
  int16_t int_linear_y;
  int16_t int_angular_z;
  uint16_t YGH;
  uint8_t robot_hurting;	
  uint16_t checksum;
} __attribute__((packed)) ReceivedPacketTwist_s;

typedef struct
{
    uint8_t game_progress : 4;
} game_state_t;

typedef struct
{
    uint8_t vision_state;
} vision_state_t;

typedef struct
{
    uint16_t current_Hp;
	uint8_t game_progress : 4;//比赛状态进程
	uint16_t shooter_barrel_cooling_value;
	uint8_t vwz;
} Current_HP_t;

extern float chassis_power;
extern uint16_t buffer_energy;
extern uint16_t chassis_power_limit;
extern void CAN_cmd_chassis_reset_ID(void);
extern void CAN2_Cmd6020(int16_t motor4);
extern void CAN_Cmd6020(int16_t motor1,int16_t motor2,int16_t motor3 ,int16_t motor4);
extern void CAN_Cmd3508(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);
extern void CAN2_Cmd6020_3(int16_t motor3,int16_t motor4);
extern void CAN_CmdBoard(int16_t data1, uint8_t data2, uint16_t data3 , uint16_t data4, uint8_t data5);

/* CAN2 接收的遥控缓存由中断更新，超时保护需要直接清零它。 */
extern Rcdata_t RCData;
extern const Rcdata_t *Get_Rcdata(void);
extern volatile uint32_t rc_basic_last_tick;
extern volatile uint32_t rc_aux_last_tick;
extern volatile uint32_t gimbal_state_last_tick;

extern const motor_measure_t *get_chassis_Wheelmotor_point(uint8_t i);
extern const motor_measure_t *get_chassis_Ruddermotor__point(uint8_t i);
extern motor_measure_t MotorWheel[4];
extern motor_measure_t MotorRudder[4];
extern ReceivedPacketTwist_s Navigation_Data;

extern const motor_measure_t *get_gimbal_yaw__point(void);
extern game_state_t game_statee;

extern cap_measure_t cap_measure;
extern void CAN_cmd_cap_powerbuff(uint16_t chassis_power_buffer);
extern void CAN_cmd_cap_control(uint16_t chassis_power_limit, int16_t output_power_limit, int16_t input_power_limit, int16_t cap_control);
extern void CAN_CmdBoard5(int8_t az);

void CAN_SendChassisYaw(float yaw_rad);

#endif

