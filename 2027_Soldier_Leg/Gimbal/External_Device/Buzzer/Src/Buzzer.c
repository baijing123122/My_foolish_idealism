#include "Buzzer.h"

//全局变量定义部分
bool Ready_Buzzer_Flag;

/*******************************************************************************************************
机器人初始化完成提示音(底盘响两声)
********************************************************************************************************/
void Ready_Buzzer(void)
{
	static int Ready_Buzzer_Time = 0;
	
	if(Ready_Buzzer_Flag == 0)
	{
		if(Ready_Buzzer_Time == 0 || Ready_Buzzer_Time == 650)
		{
			Buzzer_On(1, 30000);		
		}
		else if(Ready_Buzzer_Time == 350)
		{
			Buzzer_Off();
		}
		
		Ready_Buzzer_Time++;

		if(Ready_Buzzer_Time>=1000)
		{
			Ready_Buzzer_Flag = 1;
			Ready_Buzzer_Time = 0;
			
			Buzzer_Off();
		}
	}
}




