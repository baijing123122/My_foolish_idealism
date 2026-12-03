#include "Ref_Task.h"

// INCLUDE部分
#include "Super_Cap.h"
#include "Chassis_Task.h"
#include "Can_Feedback.h"
#include "DT7.h"
#include "Parameter.h"
#include "VT03.h"
#include "DT7.h"

// EXTERN部分
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;
// 全局变量定义部分
fifo_s_t Referee_FIFO; // 裁判系统接收数据队列
uint8_t Referee_FIFO_Buffer[REFEREE_FIFO_BUF_LENGTH];

unpack_data_t Referee_Unpack_OBJ; // protocol解析包结构体

uint8_t Referee_Buffer[2][REFEREE_USART_RX_BUF_LENGHT] __attribute__((at(0x30001000))); // 裁判系统串口双缓冲区

bool ref_ready_flag; // 当前线程初始化完成标志

/*******************************************************************************************************
Ref任务初始化
********************************************************************************************************/
void Ref_Init(void)
{
	Referee_StructInit();

	fifo_s_init(&Referee_FIFO, Referee_FIFO_Buffer, REFEREE_FIFO_BUF_LENGTH);
	
	Referee_UARTInit(Referee_Buffer[0], Referee_Buffer[1], REFEREE_USART_RX_BUF_LENGHT);

	ref_ready_flag = 1;

	// 等待
	while (!all_ready_flag)
	{
		osDelay(1);
	}
}

/*******************************************************************************************************
Ref任务
********************************************************************************************************/
void Ref_Task(void)
{
	static int cnt = 0;

	Referee_UnpackFifoData(&Referee_Unpack_OBJ, &Referee_FIFO);

	uint16_t is_vt13_z = VT03_crtl.key & KEY_PRESSED_OFFSET_Z;
	uint16_t is_dt7_z = DT7_crtl.key.v & KEY_PRESSED_OFFSET_Z;

	if (is_vt13_z || is_dt7_z)
	{
		switch (cnt)
		{
		case 1:
			Show_Fire();
			break; 
		case 2:
			Show_Gyro();
			break;
		case 3:
			Show_Autoaim();
			break;
		case 4:
			Show_Shift();
			break;
		case 5:
			Crosshair_show();
			break;
		case 6:
			Status_static_show();
			break;
		case 7:
			Direction_static_show();
			break;
		case 8:
			Status_static_show1();
			break;
		case 9:
			Show_Fall();
			break;
		case 10:
			Show_Dog();
			break;
		case 11:
			Show_Sinple();
			break;
		default:
			cnt = 0;
			break;
		}
	}
	else
	{
		switch (cnt)
		{
		case 1:
			Status_flash_show();
			break;
		case 2:
			Direction_flash_show();
			break;
		case 3:
			Status_flash_show1();
			break;
		case 4:
			Aim_flash_show();
			break;
		default:
			cnt = 0;
			break;
		}
	}

	cnt++;
	osDelay(34); // 1s / 30Hz = 33.3ms
}

void Show_Fire(void)
{
	memset(UI_String.String.stringdata, ' ', 30);
	UI_Draw_String(&UI_String.String, "001", UI_Graph_Add, 2, UI_Color_Pink, 25, 4, 5, 768, 750+50, "Fire");
	UI_PushUp_String(&UI_String, Robot_ID_Current);
}

void Show_Gyro(void)
{
	memset(UI_String.String.stringdata, ' ', 30);
	UI_Draw_String(&UI_String.String, "002", UI_Graph_Add, 2, UI_Color_Pink, 25, 4, 5, 1106, 750+50, "Gyro");
	UI_PushUp_String(&UI_String, Robot_ID_Current);
}

void Show_Autoaim(void)
{
	memset(UI_String.String.stringdata, ' ', 30);
	UI_Draw_String(&UI_String.String, "003", UI_Graph_Add, 2, UI_Color_Pink, 25, 6, 5, 225, 600, "Single");
	UI_PushUp_String(&UI_String, Robot_ID_Current);
}

void Show_Shift(void)
{
	memset(UI_String.String.stringdata, ' ', 30);
	UI_Draw_String(&UI_String.String, "004", UI_Graph_Add, 2, UI_Color_Pink, 25, 5, 5, 65, 600, "Shift");
	UI_PushUp_String(&UI_String, Robot_ID_Current);
}

void Show_Fall(void)
{
	memset(UI_String.String.stringdata, ' ', 30);
	UI_Draw_String(&UI_String.String, "005", UI_Graph_Add, 2, UI_Color_Pink, 25, 4, 5, 1510, 750, "Fall");
	UI_PushUp_String(&UI_String, Robot_ID_Current);
}

void Show_Dog(void)
{
	memset(UI_String.String.stringdata, ' ', 30);
	UI_Draw_String(&UI_String.String, "006", UI_Graph_Add, 2, UI_Color_Pink, 25, 3, 5, 1660, 750, "Dog");
	UI_PushUp_String(&UI_String, Robot_ID_Current);
}

void Show_Sinple(void)
{
	memset(UI_String.String.stringdata, ' ', 30);
	UI_Draw_String(&UI_String.String, "007", UI_Graph_Add, 2, UI_Color_Purple, 50, 6, 5, 1500, 650, "Sinple");
	UI_PushUp_String(&UI_String, Robot_ID_Current);
}

void Crosshair_show(void)
{
	UI_Draw_Line(&UI_Graph5.Graphic[0], "10", UI_Graph_Add, 0, UI_Color_Pink, 5, 955, 495, 959, 495); // 远准心
	UI_Draw_Line(&UI_Graph5.Graphic[1], "21", UI_Graph_Add, 0, UI_Color_Pink, 5, 955, 450, 959, 450); // 近准心
	UI_Draw_Ellipse(&UI_Graph5.Graphic[2], "22", UI_Graph_Add, 0, UI_Color_Green, 1, 957, 495, 15, 10);
	UI_Draw_Ellipse(&UI_Graph5.Graphic[3], "23", UI_Graph_Add, 0, UI_Color_Green, 1, 957, 450, 15, 10);
	UI_Draw_Ellipse(&UI_Graph5.Graphic[4], "24", UI_Graph_Add, 0, UI_Color_Green, 5, 957, 450, 0, 0);
	UI_PushUp_Graphs(5, &UI_Graph5, Robot_ID_Current);
}

void Direction_static_show(void)
{
	UI_Draw_Arc(&UI_Graph1.Graphic[0], "18", UI_Graph_Add, 1, UI_Color_Orange, 330, 30, 5, 960, 540, 100, 100); // 灯条位置

	UI_PushUp_Graphs(1, &UI_Graph1, Robot_ID_Current);
}

void Status_static_show(void)
{
	UI_Draw_Float(&UI_Graph7.Graphic[0], "11", UI_Graph_Add, 0, UI_Color_Green, 30, 6, 3, 980, 800, Goal_Setting.Target_L0); // 腿长
	UI_Draw_Rectangle(&UI_Graph7.Graphic[1], "12", UI_Graph_Add, 1, UI_Color_Green, 5, 1084, 760+50, 1217, 715+50);				  // 陀螺状态
	UI_Draw_Rectangle(&UI_Graph7.Graphic[2], "13", UI_Graph_Add, 1, UI_Color_Green, 5, 755, 760+50, 865, 715+50);					  // 开火状态
	UI_Draw_Rectangle(&UI_Graph7.Graphic[3], "14", UI_Graph_Add, 1, UI_Color_Green, 30, 100, 640, 100, 770);				        // 超电能量条
	UI_Draw_Rectangle(&UI_Graph7.Graphic[4], "15", UI_Graph_Add, 1, UI_Color_Green, 5,  1640, 710, 1760, 760);         //小狗模式
	UI_Draw_Rectangle(&UI_Graph7.Graphic[5], "16", UI_Graph_Add, 1, UI_Color_Green, 8, 43, 610, 155, 565);             //Shift加速
	UI_Draw_Rectangle(&UI_Graph7.Graphic[6], "17", UI_Graph_Add, 1, UI_Color_Green, 7, 430, 565, 530, 565);					  // 单发状态

	UI_PushUp_Graphs(7, &UI_Graph7, Robot_ID_Current);
}

//初始化的框
void Status_static_show1(void)
{
	UI_Draw_Rectangle(&UI_Graph5.Graphic[0], "19", UI_Graph_Add, 1, UI_Color_Green, 5, 900, 850, 1060, 730); //磕二级台阶
	
	UI_Draw_Rectangle(&UI_Graph5.Graphic[1], "20", UI_Graph_Add, 1, UI_Color_Green, 5, 1500, 710, 1620, 760); // 翻倒状态

	UI_Draw_Rectangle(&UI_Graph5.Graphic[2], "26", UI_Graph_Add, 1, UI_Color_Pink,  6, 660+45, 340, 1260-45, 740); // 自瞄框
	                        	
	UI_PushUp_Graphs(5, &UI_Graph5, Robot_ID_Current);                                
}

void Status_flash_show(void)
{
	static int v_cap = 0;

	if (Goal_Setting.Target_L0 == DOWN_LEG_LENGTH)
		UI_Draw_Float(&UI_Graph7.Graphic[0], "11", UI_Graph_Change, 0, UI_Color_Green, 30, 6, 3, 980, 800, 1);
	else if (Goal_Setting.Target_L0 == MID_LEG_LENGTH)
		UI_Draw_Float(&UI_Graph7.Graphic[0], "11", UI_Graph_Change, 0, UI_Color_Green, 30, 6, 3, 980, 800, 2);
	else if (Goal_Setting.Target_L0 == UP_LEG_LENGTH)
		UI_Draw_Float(&UI_Graph7.Graphic[0], "11", UI_Graph_Change, 0, UI_Color_Green, 30, 6, 3, 980, 800, 3);

	if (Flag.spinning_flag)
		UI_Draw_Rectangle(&UI_Graph7.Graphic[1], "12", UI_Graph_Change, 1, UI_Color_Green, 8, 1084, 760+50, 1217, 715+50);
	else
		UI_Draw_Rectangle(&UI_Graph7.Graphic[1], "12", UI_Graph_Change, 1, UI_Color_Green, 0, 1084, 760+50, 1217, 715+50);

	if (Up_Cboard_Info.Friction_Status)
		UI_Draw_Rectangle(&UI_Graph7.Graphic[2], "13", UI_Graph_Change, 1, UI_Color_Green, 8, 755, 760+50, 865, 715+50);
	else
		UI_Draw_Rectangle(&UI_Graph7.Graphic[2], "13", UI_Graph_Change, 1, UI_Color_Green, 0, 755, 760+50, 865, 715+50);

	v_cap = pm_od.v_out - 1500;

	if (v_cap <= 0)
		v_cap = 0;

	if (v_cap >= 100)
	{
		UI_Draw_Rectangle(&UI_Graph7.Graphic[3], "14", UI_Graph_Change, 1, UI_Color_Green, 30, 100,  640,  100, 770 - (int)(130 * ((550 - v_cap) / 550.0f)));	}
	else
	{
		UI_Draw_Rectangle(&UI_Graph7.Graphic[3], "14", UI_Graph_Change, 1, UI_Color_Yellow, 30,  100, 640,  100, 770 - (int)(130 * ((550 - v_cap) / 550.0f)));	}
				
	if (Flag.shift_flag)	
	{
		UI_Draw_Rectangle(&UI_Graph7.Graphic[5], "16", UI_Graph_Change, 1, UI_Color_Green, 8, 43, 610, 155, 565);
	}	
	else	
	{
		UI_Draw_Rectangle(&UI_Graph7.Graphic[5], "16", UI_Graph_Change, 0, UI_Color_Green, 0, 43, 610, 155, 565);
	}
		
	if (Up_Cboard_Info.Single_Flag)
		UI_Draw_Rectangle(&UI_Graph7.Graphic[6], "17", UI_Graph_Change, 1, UI_Color_Green, 8, 200, 610, 430, 565);
	else
		UI_Draw_Rectangle(&UI_Graph7.Graphic[6], "17", UI_Graph_Change, 1, UI_Color_Green, 0, 200, 610, 430, 565);

	UI_PushUp_Graphs(7, &UI_Graph7, Robot_ID_Current);
}

void Status_flash_show1(void)
{
	if (Flag.fall_flag)
		UI_Draw_Rectangle(&UI_Graph1.Graphic[0], "20", UI_Graph_Change, 1, UI_Color_Green, 5, 1500, 710, 1620, 760);
	else
		UI_Draw_Rectangle(&UI_Graph1.Graphic[0], "20", UI_Graph_Change, 1, UI_Color_Green, 0, 1500, 710, 1620, 760);

	UI_PushUp_Graphs(1, &UI_Graph1, Robot_ID_Current);
}

void Direction_flash_show(void)
{
	static int flow_angle = 0;

	flow_angle = (int)(Find_Min_RADIAN(Body.abs_yaw, -1.50885439f) * 57.2957805f);
	if (flow_angle < 0)
		flow_angle = (180 + flow_angle) + 180;
	flow_angle = 360 - flow_angle;
	UI_Draw_Arc(&UI_Graph1.Graphic[0], "18", UI_Graph_Change, 1, UI_Color_Orange, Whole_Circle_ANGLE(flow_angle - 30), Whole_Circle_ANGLE(flow_angle + 30), 5, 960, 540, 100, 100);

	UI_PushUp_Graphs(1, &UI_Graph1, Robot_ID_Current);
}


//自瞄，小狗，磕二级台阶
void Aim_flash_show(void)
{

	if (Up_Cboard_Info.Auto_Aim_Flag)
		UI_Draw_Rectangle(&UI_Graph5.Graphic[0], "26", UI_Graph_Change, 1, UI_Color_Green,  6, 660+45, 340, 1260-45, 740); // 自瞄框
	else
		UI_Draw_Rectangle(&UI_Graph5.Graphic[0], "26", UI_Graph_Change, 1, UI_Color_Pink,  6, 660+45, 340, 1260-45, 740); // 自瞄框
	
	//磕二级台阶
	if(Flag.double_bump_flag)
	{
		UI_Draw_Rectangle(&UI_Graph5.Graphic[1], "19", UI_Graph_Change, 1, UI_Color_Green, 5, 900, 850, 1060, 730);
	}
	else
	{
		UI_Draw_Rectangle(&UI_Graph5.Graphic[1], "19",UI_Graph_Change, 1, UI_Color_Green, 0,900, 850, 1060, 730);
	}
	
	//小狗模式
	if(Up_Cboard_Info.Break_Chassis_Flag)
	{
		UI_Draw_Rectangle(&UI_Graph5.Graphic[2], "15", UI_Graph_Change, 1, UI_Color_Green, 5,  1640, 710, 1760, 760);
	}
	else
	{
		UI_Draw_Rectangle(&UI_Graph5.Graphic[2], "15",UI_Graph_Change, 1, UI_Color_Green, 0, 1640, 710, 1760, 760);
	}
	
	UI_PushUp_Graphs(5, &UI_Graph5, Robot_ID_Current);
}
/*******************************************************************************************************
USART1_IRQHandler初始化
********************************************************************************************************/
void Referee_USART1_IRQHandler(void)
{
    DMA_Stream_TypeDef *stream = (DMA_Stream_TypeDef *)hdma_usart1_rx.Instance;
    uint16_t length;
    uint8_t completed;
    if (!__HAL_UART_GET_FLAG(&huart1, UART_FLAG_IDLE) ||
        !__HAL_UART_GET_IT_SOURCE(&huart1, UART_IT_IDLE)) return;
    __HAL_UART_CLEAR_IDLEFLAG(&huart1);
    __HAL_DMA_DISABLE(&hdma_usart1_rx);
    while ((stream->CR & DMA_SxCR_EN) != 0u) { }
    completed = (stream->CR & DMA_SxCR_CT) ? 1u : 0u;
    length = REFEREE_USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);
    __HAL_DMA_SET_COUNTER(&hdma_usart1_rx, REFEREE_USART_RX_BUF_LENGHT);
    stream->CR ^= DMA_SxCR_CT;
    __HAL_DMA_CLEAR_FLAG(&hdma_usart1_rx, __HAL_DMA_GET_TC_FLAG_INDEX(&hdma_usart1_rx) |
                         __HAL_DMA_GET_HT_FLAG_INDEX(&hdma_usart1_rx));
    __HAL_DMA_ENABLE(&hdma_usart1_rx);
    if (length != 0u) fifo_s_puts(&Referee_FIFO, (char *)Referee_Buffer[completed], length);
}
