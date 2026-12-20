#include "CAN_receive.h"
#include "cmsis_os.h"
#include "main.h"
#include "bsp_rng.h"
#include "cap_control.h"
#include <string.h>

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;

#define get_motor_measure(ptr, data)                                 \
  {                                                                  \
    (ptr)->last_ecd = (ptr)->ecd;                                    \
    (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);             \
    (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);       \
    (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);   \
    (ptr)->temperate = (data)[6];                                    \
    if ((ptr)->ecd - (ptr)->last_ecd > 4096)                         \
      (ptr)->round_cnt--;                                            \
    else if ((ptr)->ecd - (ptr)->last_ecd < -4096)                   \
      (ptr)->round_cnt++;                                            \
    (ptr)->total_angle = ((ptr)->round_cnt + 1) * 8192 + (ptr)->ecd; \
  }
	#define get_navigation_data(ptr, data)                             \
  {                                                           \
    (ptr)->int_linear_x = (int16_t)((data)[0] << 8 | (data)[1]); \
    (ptr)->int_linear_y = (int16_t)((data)[2] << 8 | (data)[3]); \
    (ptr)->int_angular_z = (int16_t)((data)[4] << 8 | (data)[5]); \
    (ptr)->robot_hurting = (uint8_t)((data)[6]);                  \
  }
	
	#define get_board_power_data(ptr, data)                             \
  {                                                           \
    (ptr)->int_chassis_power = (int16_t)((data)[0] << 8 | (data)[1]); \
    (ptr)->buffer_energy = (uint16_t)((data)[2] << 8 | (data)[3]); \
    (ptr)->chassis_power_limit = (uint16_t)((data)[4] << 8 | (data)[5]); \
  }
#define get_board_data(ptr, data)                             \
  {                                                           \
    (ptr)->rc.ch[0] = (int16_t)((uint16_t)((data)[0] << 8 | (data)[1])); \
    (ptr)->rc.ch[1] = (int16_t)((uint16_t)((data)[2] << 8 | (data)[3])); \
    (ptr)->rc.ch[2] = (int16_t)((uint16_t)((data)[4] << 8 | (data)[5])); \
    (ptr)->rc.s[1] = (data)[6];                               \
    (ptr)->rc.s[0] = (data)[7];                               \
  }

#define get_board2_data(ptr, data)                                \
  {                                                               \
    (ptr)->rc.ch[4] = (int16_t)((uint16_t)((data)[0] << 8 | (data)[1])); \
    (ptr)->key.v = (uint16_t)((data)[2] << 8 | (data)[3]);        \
  }

#define get_gimbal_state_data(ptr, data)                           \
  {                                                               \
    (ptr)->gimbal_angle = (int16_t)((uint16_t)((data)[0] << 8 | (data)[1])); \
    (ptr)->yaw_ecd = (uint16_t)((data)[2] << 8 | (data)[3]);      \
  }
	
#define get_cap_measure(ptr, data)    							\
{                                 								  \
	(ptr)->voltage = (data)[0] << 8 | (data)[1];  \
	(ptr)->current = (data)[2] << 8 | (data)[3];  \
	(ptr)->state_code.state  =  (data)[4] << 8 | (data)[5]; \
}
  
#define get_rm_pro(ptr, data)                                \
  {                                                               \
    	(ptr)->game_progress = (data)[0];  													\
  }

	#define get_vision_pro(ptr, data)                                \
  {                                                               \
    	(ptr)->vision_state = (data)[0];  													\
  }
//#define get_Current_HP(ptr, data)                                \
//  {                                                               \
//    	(ptr)->current_Hp = (uint16_t)((data)[0]<<8|(data)[1]);  \
//  }  
  #define get_progress_data(ptr, data)                        \
  {                                                        \
				(ptr)->current_Hp = (uint16_t)((data)[0]<<8|(data)[1]);\
				(ptr)->game_progress = (uint8_t)((data)[2]);\
				(ptr)->shooter_barrel_cooling_value=(uint16_t)((data)[3]<<8|(data)[4]);\
				(ptr)->vwz=(uint8_t)((data)[5]);\
  }	  
vision_state_t vision_statee;
Current_HP_t Current_HP;
game_state_t game_statee;
motor_measure_t MotorWheel[4];
motor_measure_t MotorRudder[4];
motor_measure_t MotorYaw;
 cap_measure_t cap_measure;
ReceivedPacketTwist_s Navigation_Data;
Rcdata_t RCData;
volatile uint32_t rc_basic_last_tick = 0;
volatile uint32_t rc_aux_last_tick = 0;
volatile uint32_t gimbal_state_last_tick = 0;
int16_t nav_receive_data[3];
  uint8_t YGH[40];

CharUFloat_t CharUFloat;
static CAN_TxHeaderTypeDef chassis_tx_message;
static CAN_TxHeaderTypeDef cap_tx_message;
static uint8_t chassis_can_send_data[8];
static uint8_t chassis_GM3508_send_data[8];
static uint8_t chassis_GM6020_send_data[8];
static uint8_t cap_can_send_data[8];
static uint8_t board_send_data[8];
static CAN_TxHeaderTypeDef board_tx_message;

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{

  CAN_RxHeaderTypeDef rx_header;
  uint8_t rx_data[8];
  HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
  if (hcan->Instance == CAN1)
  {
    switch (rx_header.StdId)
    {
			
    case CAN_3508_M1_ID:
    case CAN_3508_M2_ID:
    case CAN_3508_M3_ID:
    case CAN_3508_M4_ID:
    {
      static uint8_t i = 0;
      i = rx_header.StdId - CAN_3508_M1_ID;
      get_motor_measure(&MotorWheel[i], rx_data);
      break;
    }
		
		case CAN_6020_M1_ID:
      get_motor_measure(&MotorRudder[0], rx_data);
      break;
		case CAN_6020_M2_ID:
      get_motor_measure(&MotorRudder[1], rx_data);
      break;
		case CAN_6020_M3_ID:
      get_motor_measure(&MotorRudder[2], rx_data);
      break;
		case CAN_6020_M4_ID:
      get_motor_measure(&MotorRudder[3], rx_data);
      break;		
    default:
    {
      break;
    }
    }
  }
  else
  {
    switch (rx_header.StdId)
    {

					 case CAN_Board_ID:
      if (rx_header.DLC == 8) { get_board_data(&RCData, rx_data); rc_basic_last_tick = HAL_GetTick(); }
      break;
				 	case CAN_Board2_ID:
      if (rx_header.DLC == 8) { get_board2_data(&RCData, rx_data); rc_aux_last_tick = HAL_GetTick(); }
      break;
					case CAN_GIMBAL_STATE_ID:
						if (rx_header.DLC == 8) { get_gimbal_state_data(&RCData, rx_data); gimbal_state_last_tick = HAL_GetTick(); }
						break;
					case CAN_Board3_ID:
      get_navigation_data(&Navigation_Data, rx_data);	
			break;
//					case CAN_Board5_ID:
//      get_rm_pro(&game_statee, rx_data);
//			break;
					case CAN_Board5_ID:
      get_vision_pro(&vision_statee, rx_data);
			break;
				case CAN_Board8_ID:
	  get_progress_data(&Current_HP,rx_data);
			break;			
	       default:
				 {
				 		break;

				 }
	 }

  }
}

void CAN_cmd_chassis_reset_ID(void)
{
  uint32_t send_mail_box;
  chassis_tx_message.StdId = 0x700;
  chassis_tx_message.IDE = CAN_ID_STD;
  chassis_tx_message.RTR = CAN_RTR_DATA;
  chassis_tx_message.DLC = 0x08;
  chassis_can_send_data[0] = 0;
  chassis_can_send_data[1] = 0;
  chassis_can_send_data[2] = 0;
  chassis_can_send_data[3] = 0;
  chassis_can_send_data[4] = 0;
  chassis_can_send_data[5] = 0;
  chassis_can_send_data[6] = 0;
  chassis_can_send_data[7] = 0;

  //HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}

void CAN_Cmd3508(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
  uint32_t send_mail_box;
  chassis_tx_message.StdId = CAN_Wheel_ALL_ID;
  chassis_tx_message.IDE = CAN_ID_STD;
  chassis_tx_message.RTR = CAN_RTR_DATA;
  chassis_tx_message.DLC = 0x08;
  chassis_GM3508_send_data[0] = motor1 >> 8;
  chassis_GM3508_send_data[1] = motor1;
  chassis_GM3508_send_data[2] = motor2 >> 8;
  chassis_GM3508_send_data[3] = motor2;
  chassis_GM3508_send_data[4] = motor3 >> 8;
  chassis_GM3508_send_data[5] = motor3;
  chassis_GM3508_send_data[6] = motor4 >> 8;
  chassis_GM3508_send_data[7] = motor4;

  HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_GM3508_send_data, &send_mail_box);
}

void CAN_Cmd6020(int16_t motor1,int16_t motor2,int16_t motor3 ,int16_t motor4)
{
  uint32_t send_mail_box;
  chassis_tx_message.StdId = CAN_Rudder_ALL_ID;
  chassis_tx_message.IDE = CAN_ID_STD;
  chassis_tx_message.RTR = CAN_RTR_DATA;
  chassis_tx_message.DLC = 0x08;
  chassis_GM6020_send_data[0] = motor1 >> 8;
  chassis_GM6020_send_data[1] = motor1;
	chassis_GM6020_send_data[2] = motor2 >> 8;
  chassis_GM6020_send_data[3] = motor2;
  chassis_GM6020_send_data[4] = motor3 >> 8;
  chassis_GM6020_send_data[5] = motor3;
  chassis_GM6020_send_data[6] = motor4 >> 8;
  chassis_GM6020_send_data[7] = motor4;

 HAL_CAN_AddTxMessage(&hcan1, &chassis_tx_message, chassis_GM6020_send_data, &send_mail_box);
}


void CAN_Cmd6020_2(int16_t motor2,int16_t motor3)
{
  uint32_t send_mail_box;
  chassis_tx_message.StdId = CAN_Rudder_ALL_ID;
  chassis_tx_message.IDE = CAN_ID_STD;
  chassis_tx_message.RTR = CAN_RTR_DATA;
  chassis_tx_message.DLC = 0x08;
  HAL_CAN_AddTxMessage(&hcan1, &chassis_tx_message, chassis_GM6020_send_data, &send_mail_box);
}

void CAN_cmd_cap_powerbuff( uint16_t chassis_power_buffer)
{
  uint32_t send_mail_box;
  cap_tx_message.StdId = 0x2E;
  cap_tx_message.IDE = CAN_ID_STD;
  cap_tx_message.RTR = CAN_RTR_DATA;
  cap_tx_message.DLC = 0x08;
  cap_can_send_data[0] = chassis_power_buffer>>8 ;
  cap_can_send_data[1] = chassis_power_buffer;
  cap_can_send_data[2] = 0;
  cap_can_send_data[3] = 0;
  cap_can_send_data[4] = 0;
  cap_can_send_data[5] = 0;
  cap_can_send_data[6] = 0;
  cap_can_send_data[7] = 0;

 // HAL_CAN_AddTxMessage(&CAP_CAN, &cap_tx_message, cap_can_send_data, &send_mail_box);
}
void CAN_cmd_cap_control( uint16_t chassis_power_limit, int16_t output_power_limit, int16_t input_power_limit, int16_t cap_control)
{
  uint32_t send_mail_box;
  cap_tx_message.StdId = 0x2F;
  cap_tx_message.IDE = CAN_ID_STD;
  cap_tx_message.RTR = CAN_RTR_DATA;
  cap_tx_message.DLC = 0x08;
  cap_can_send_data[0] = chassis_power_limit>>8 ;
  cap_can_send_data[1] = chassis_power_limit;
  cap_can_send_data[2] = output_power_limit>>8;
  cap_can_send_data[3] = output_power_limit;
  cap_can_send_data[4] = input_power_limit>>8;
  cap_can_send_data[5] = input_power_limit;
  cap_can_send_data[6] = cap_control>>8;
  cap_can_send_data[7] = cap_control;

  //HAL_CAN_AddTxMessage(&CAP_CAN, &cap_tx_message, cap_can_send_data, &send_mail_box);
}

void CAN_CmdBoard5(int8_t az)
{
  uint32_t send_mail_box;
  board_tx_message.StdId = CAN_Board6_ID;
  board_tx_message.IDE = CAN_ID_STD;
  board_tx_message.RTR = CAN_RTR_DATA;
  board_tx_message.DLC = 0x08;
  board_send_data[0] = az ;
 
  HAL_CAN_AddTxMessage(&hcan2, &board_tx_message, board_send_data, &send_mail_box);
}

void CAN_SendChassisYaw(float yaw_rad)
{
    CAN_TxHeaderTypeDef header = {0};
    uint8_t data[8];
    uint32_t mailbox;
    uint32_t tick = HAL_GetTick();

    header.StdId = CAN_CHASSIS_YAW_ID;
    header.IDE = CAN_ID_STD;
    header.RTR = CAN_RTR_DATA;
    header.DLC = 8U;
    header.TransmitGlobalTime = DISABLE;

    memcpy(&data[0], &yaw_rad, sizeof(yaw_rad));
    memcpy(&data[4], &tick, sizeof(tick));

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) != 0U)
    {
        (void)HAL_CAN_AddTxMessage(&hcan2, &header, data, &mailbox);
    }
}



//void CAN_ChassisSpeed()
const motor_measure_t *get_chassis_Wheelmotor_point(uint8_t i)
{
  return &MotorWheel[i];
}

const motor_measure_t *get_chassis_Ruddermotor__point(uint8_t i)
{
  return &MotorRudder[i];
}

const Rcdata_t *Get_Rcdata(void)
{
  return &RCData;
}

const motor_measure_t *get_gimbal_yaw__point(void)
{
  return &MotorYaw;
}




