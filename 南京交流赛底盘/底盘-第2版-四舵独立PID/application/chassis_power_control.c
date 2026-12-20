#include "chassis_power_control.h"
#include "referee.h"
#include "referee_lib.h"
#include "arm_math.h"
#include "pid.h"
#include "Filter.h"
#include "remote_control.h"
#include "cap_control.h"
#include "CAN_receive.h"
#include "chassis_task.h"
float ChassisPower = 0.0f;
float ChassisPowerBuff = 0.0f;
float Chassis_PowerLimit = 0.0f;
fp32 WheelSet[4];
fp32 a;
fp32 b;
fp32 c;
float HG;
float HAO;
float FSH[4];
uint16_t key_power;
extern int Change_power;
ChassisPowerControl_t ChassisPowerLMT;
pid_type_def Power_Limit;
pid_type_def givecurrent_limt[4];
extern cap_measure_t cap_measure;
float Power_Limit_PID[3] = {1.5, 0.0, 0.0};
extern pid_type_def GM3508_Speed[4];
fp32 temp1;
fp32 temp2;
fp32 power_set;
fp32 chassis_max_power = 0;
float input_power = 0;
float WhichPower = 0.;
//uint32_t Power_UI=15;
int A=0;
fp32 wheel_speed_yu[4];
#define M3508_MOTOR_RPM_TO_VECTOR 0.000415809748903494517209f

void Chassis_PowerLimit_T(void)
{ 				
	float powerWeight_Error[4];
	float sumError = 0.0f;
	float error[4];
   	float initial_give_power[4];
    float initial_6020_power[4];
    float scaled_give_power[4];
    float initial_total_power = 0;
	fp32 power_scale[4];
    //Pin=Pm+k1w*w+k2*out*out+a  功率输出公式
    fp32 toque_coefficient = 1.99688994e-6f; // (20/16384)*(0.3)*(187/3591)/9.55  Pm=toque_coefficient*W 转速单位RPM
    fp32 a = 1.23e-07;						 // k1
    fp32 k1 = 1.453e-07;					 // k2
    fp32 constant = 4.081f;
	float addinitial_total_power = cap_measure.chassis_max_power;

    PID_init(&Power_Limit, PID_POSITION, Power_Limit_PID, 10000, 0);
    ChassisPowerLMT.ChassisData_L  = GetChassisData();
    for (uint8_t i = 0; i < 4; i++)
    {
        ChassisPowerLMT.ChassisData_L->GetMotorWheel[i] = get_chassis_Wheelmotor_point(i);
    }
    get_chassis_power_and_buffer(&ChassisPower, &ChassisPowerBuff, &Chassis_PowerLimit);
    ChassisSpeedCtrl(ChassisPowerLMT.ChassisData_L->VxSet, ChassisPowerLMT.ChassisData_L->Vyset, ChassisPowerLMT.ChassisData_L->Wzset, WheelSet);
	
    for (uint8_t i = 0; i < 4; i++)
    {
//      PID_calc(&GM3508_Speed[i], MotorWheel[i].speed_rpm, WheelSet[i]);
	  sumError+=fabs(GM3508_Speed[i].error[0]);
    }
						
    //缓冲能量利用
    PID_calc(&Power_Limit, 60, 60);

//    input_power = Chassis_PowerLimit - Power_Limit.out-10;
	input_power = 80;
	cap_measure.input=input_power;
	if (cap_measure.cap_voltage >=14)//最低工作电压
	{
			
		 if (cap_measure.state == 0 )
		  {
				cap_measure.chassis_max_power = input_power + 5; 	//略大于最大功率，避免电容一直充满，提高能量利用率
	  	}
			 
	    else
	   	{
				cap_measure.chassis_max_power = input_power + 150;//合适的电容伪缓冲能量
			}
			
	}
	else
		{
				cap_measure.chassis_max_power = input_power + 5;
		}
		if(key_power==1)
			 {
				ChassisPower=Chassis_PowerLimit-40;
			 }

    for (uint8_t i = 0; i < 4; i++)
    {
        initial_give_power[i] = GM3508_Speed[i].out * toque_coefficient * ChassisPowerLMT.ChassisData_L->GetMotorWheel[i]->speed_rpm +
                                k1 * ChassisPowerLMT.ChassisData_L->GetMotorWheel[i]->speed_rpm * ChassisPowerLMT.ChassisData_L->GetMotorWheel[i]->speed_rpm +
                                a * GM3508_Speed[i].out * GM3508_Speed[i].out + constant;
//	   initial_6020_power[i]=
        if (initial_give_power < 0) // negative power not included (transitory)不含负电（暂态）
				continue;
		initial_total_power += initial_give_power[i];
								
    }

    //最大功率如何确定的问题，在不添加超级电容的情况下确定最大功率限制的逻辑
    if (initial_total_power > cap_measure.chassis_max_power) // determine if larger than max power确定是否大于最大功率
    {
			      
					 float errorConfidence;

		if(sumError>error_powerDistribution_set)
		{
			  errorConfidence = 1.0f;
		}
		else if(sumError>prop_powerDistribution_set)
		{
			errorConfidence=(sumError-prop_powerDistribution_set)/(error_powerDistribution_set-prop_powerDistribution_set);
		}
		else
		{
			errorConfidence=0.0f;
		}
			HG=errorConfidence;
        for (uint8_t i = 0; i < 4; i++)
        { 
					 powerWeight_Error[i]=fabs(fabs(GM3508_Speed[i].error[0])/sumError);
					 fp32 power =  cap_measure.chassis_max_power / initial_total_power;
            scaled_give_power[i]=power*initial_give_power[i];
					 power_scale[i] = errorConfidence * powerWeight_Error[i]*cap_measure.chassis_max_power + (1.0f - errorConfidence) * scaled_give_power[i];	
							HAO=sumError;
						FSH[i]=power_scale[i];
            if (scaled_give_power[i] < 0)
            {
                continue;
            }
//            WhichPower = scaled_give_power[0];
					
            fp32 b = toque_coefficient * ChassisPowerLMT.ChassisData_L->GetMotorWheel[i]->speed_rpm ;
            fp32 c = k1 * ChassisPowerLMT.ChassisData_L->GetMotorWheel[i]->speed_rpm  * ChassisPowerLMT.ChassisData_L->GetMotorWheel[i]->speed_rpm  - power_scale[i] + constant;
            if (GM3508_Speed[i].out > 0) // Selection of the calculation formula according to the direction of the original moment
                //根据原弯矩方向选择计算公式
            {
                temp1 = (-b + sqrt(b * b - 4 * a * c)) / (2 * a);//得到力矩电流
                //广工算出的值为缩放比例系数K
                if (temp1 > 16000)//发送力矩电流控制值比较
                {
                    GM3508_Speed[i].out = 16000;
                }
                else
                    GM3508_Speed[i].out = temp1;
            }
            else
            {
                temp2 = (-b - sqrt(b * b - 4 * a * c)) / (2 * a);
                if (temp2 < -16000)
                {
                    GM3508_Speed[i].out = -16000;
                }
                else
                    GM3508_Speed[i].out = temp2;
            }
        }
    }

    for (uint8_t i = 0; i < 4; i++)
    {
        ChassisData.give_wheelCurrent[i] = (int16_t)(GM3508_Speed[i].out);
    }

}
