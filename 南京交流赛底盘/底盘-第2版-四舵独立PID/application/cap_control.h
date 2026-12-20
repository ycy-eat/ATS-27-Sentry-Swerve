#ifndef CAP_CONTROL_H
#define CAP_CONTROL_H
#include "struct_typedef.h"
#include "remote_control.h"
#include "CAN_receive.h"
#define CAP_OPEN_KEY KEY_PRESSED_OFFSET_SHIFT
#define CAP_OFF_KEY KEY_PRESSED_OFFSET_R
typedef  union
{
    uint16_t state;
    struct
    {
        uint16_t warning : 1;   //报警
        uint16_t cap_v_over : 1;    //电容过压
        uint16_t cap_i_over : 1;    //电容过流
        uint16_t cap_v_low : 1;     //电容欠压
        uint16_t bat_v_low : 1;     //裁判系统欠压
        uint16_t can_receive_miss : 1;    //未读到CAN通信数据
    }bit;
}cap_state_t;

typedef struct
{
	  float input; 
	  fp32 chassis_max_power;
    int16_t chassis_power_buffer;  //底盘功率缓冲
    uint16_t chassis_power_limit;   //机器人底盘功率限制上限
    int16_t output_power_limit;     //电容放电功率限制
    int16_t input_power_limit;     //电容充电功率限制
	  fp32 voltage;
	  fp32 current;
	  int16_t cap_voltage;
	  int16_t cap_current;
	  cap_state_t  state_code;
    int16_t state;
	  uint16_t cap_buff;
    union{
        uint16_t all;
        struct
        {
            uint16_t cap_switch : 1;    //电容开关
            uint16_t cap_record : 1;    //记录功能开关
        }bit;
				}cap_control;
}cap_measure_t;

extern void cap_state_init(void);

extern void cap_feedback_update(void);

extern void cap_control_loop(void);

extern float int16_to_float(int16_t a, int16_t a_max, int16_t a_min, float b_max, float b_min);

#endif

