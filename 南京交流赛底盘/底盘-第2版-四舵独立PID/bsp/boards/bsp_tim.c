#include "bsp_tim.h"
#include "referee.h"

int8_t Vision_ID;
uint16_t frequent = 0;
uint16_t frequent_2 = 0;
SystemCtrl_t SystemData;
extern uint8_t add_YN;
extern int8_t  aaaz ;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{

	//TIM2 1khz
    if (htim->Instance == TIM2)
    {
			
				frequent++;
				
				if(frequent % 2  == 0)
			{
				SystemData.ChassisData = GetChassisData();
				CAN_Cmd3508(ChassisData.give_wheelCurrent[0], ChassisData.give_wheelCurrent[1], ChassisData.give_wheelCurrent[2], ChassisData.give_wheelCurrent[3]);
				CAN_Cmd6020(SystemData.ChassisData->give_RudderCurrent[0],SystemData.ChassisData->give_RudderCurrent[1],SystemData.ChassisData->give_RudderCurrent[2],SystemData.ChassisData->give_RudderCurrent[3]);
			}
				if(frequent >= 10)
			{
				frequent = 0;
				CAN_SendChassisYaw(ChassisData.chassis_yaw);
			}
  
	}
}



