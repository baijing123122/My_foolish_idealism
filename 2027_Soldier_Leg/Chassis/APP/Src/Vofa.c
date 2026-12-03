#include "Vofa.h"

#include "Ins_Task.h"

void Float_to_Byte(float f,unsigned char byte[])
{
    FloatLongType fl;
    fl.fdata=f;
    byte[0]=(unsigned char)fl.ldata;
    byte[1]=(unsigned char)(fl.ldata>>8);
    byte[2]=(unsigned char)(fl.ldata>>16);
    byte[3]=(unsigned char)(fl.ldata>>24);
}


void VOFA_Send_Message(UART_HandleTypeDef *huart)
{
	float ch[10];
	
	uint8_t byte[4]={0};		
	uint8_t tail[4]={0x00, 0x00, 0x80, 0x7f};
	
//	ch[0] = Flag.fall_flag;
//	ch[1] = Leg[1].abs_leg_theta;
//	ch[2] = Self_Rescue.goal_pos[1];
//	ch[3] = Self_Rescue.step[1][2];
	
//	ch[0] = Max_Output(Joint_Motor_Status[0].T_A , 40);
//	ch[1] = Max_Output(Joint_Motor_Status[0].T_E , 40);
//	ch[2] = Max_Output(Joint_Motor_Status[1].T_E , 40);
//	ch[3] = Max_Output(Joint_Motor_Status[1].T_A , 40);
	
ch[0] = BMI088.Gyro[0];
ch[1] = BMI088.Gyro[1];
ch[2] = BMI088.Gyro[2];
ch[3] = BMI088.TempWhenCali;
ch[4] = BMI088.Temperature;

	
	for (uint8_t i = 0; i < 5 ;i++)
	{
		Float_to_Byte(ch[i],byte);
		HAL_UART_Transmit(huart,byte,4,50);	
	}
		
	HAL_UART_Transmit(huart,tail,4,50);
}





