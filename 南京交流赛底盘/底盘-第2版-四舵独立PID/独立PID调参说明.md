# 四个GM6020舵电机独立PID

本项目来自桌面当前“通信版\底盘-第2版”，仅修改application/chassis_task.h和application/chassis_task.c；这两个文件也已同步修改桌面原工程。

在application/chassis_task.h按电机编号修改对应宏，ANGLE是角度环，SPEED是速度环，每组KP/KI/KD。

| 电机 | 宏前缀 | 角度环Kp/Ki/Kd | 速度环Kp/Ki/Kd |
| --- | --- | --- | --- |
| 1号，右前，下标0 | RF_GM6020 | 0.28 / 0 / 0.1 | 40 / 0 / 0.1 |
| 2号，左前，下标1 | LF_GM6020 | 0.28 / 0 / 0.1 | 40 / 0 / 0.1 |
| 3号，左后，下标2 | LB_GM6020 | 0.28 / 0 / 0.1 | 40 / 0 / 0.1 |
| 4号，右后，下标3 | RB_GM6020 | 0.50 / 0 / 0.1 | 40 / 0 / 0.1 |

初始化按RF、LF、LB、RB读取4行独立参数。原来的ALL_GM6020参数宏和4号专用无前缀宏已移除，以免继续改到不生效的参数。

初始值与修改前实际生效值逐项一致；机械零点、3508驱动轮PID和控制限幅保持原值。

Keil临时调参对象仍为GM6020_Angle[0..3].Kp/Ki/Kd与GM6020_Speed[0..3].Kp/Ki/Kd。复位会恢复源码初值。源码宏修改后需编译下载才作用于控制板。

已用D:\Keil\UV4\UV4.exe编译MDK-ARM\PROJECT.uvprojx，结果0 Error(s), 61 Warning(s)，输出MDK-ARM\OBJ\PROJECT.hex；未进行下载或实机验证。完整构建输出见MDK-ARM\independent_pid_build.log。

修改前的两个源文件保存在“修改前备份\application”。原有D:\code-ai\底盘-第2版项目未被覆盖。
