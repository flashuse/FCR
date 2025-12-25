#include "hardware.h"

#define Battery_Min 22.2f
#define Battery_Max 26.2f

struct board_state board;

uint16_t ADC1_DATA[20];
uint16_t ADC3_DATA[20];


void board_init()
{
	board.run_time = 0;
	board.battery_voltage = 0 ;
	board.temperature = 0;
}


void board_printf()
{
	printf("Temperature =|%6f| , Battery =|%6f|\r\n",board.temperature,board.battery_voltage);
}


//void board_LED(uint16_t R ,uint16_t G , uint16_t B)
//{
//		__HAL_TIM_SetCompare(&htim3, TIM_CHANNEL_4, R);
//		__HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_3, G);
//		__HAL_TIM_SetCompare(&htim2, TIM_CHANNEL_4, B);
//}


//void board_LED_Signal()
//{
//	if(board.battery_voltage <Battery_Min)
//	{
//		if(board.run_time - board.last_run_time_led <200)
//		{
//			board_LED(Low_Volatge);
//		}
//		else
//		{
//			board_LED(Close);
//		}
//	}
//	else
//	board_LED(System_Normal);
//}


void All_Init()
{
//***********************************************************Board_Init*****************************************************************//
	board_init();
//***********************************************************UART_Init*****************************************************************//
	
	__HAL_UART_ENABLE_IT(&huart1,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart1,uart1_dma.rx_buffer,BUFFER_SIZE);  // TX-PA9-M7,RX-PA10-M8
    
    __HAL_UART_ENABLE_IT(&huart2,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart2,uart2_dma.rx_buffer,BUFFER_SIZE);
	
	__HAL_UART_ENABLE_IT(&huart3,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart3,uart3_dma.rx_buffer,BUFFER_SIZE);
	
	__HAL_UART_ENABLE_IT(&huart4,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart4,uart4_dma.rx_buffer,BUFFER_SIZE);

	__HAL_UART_ENABLE_IT(&huart6,UART_IT_IDLE);
	HAL_UART_Receive_DMA(&huart6,uart6_dma.rx_buffer,BUFFER_SIZE);
//***********************************************************Can_Init*****************************************************************//
	can_filter_init();
//***********************************************************Timer_Init*****************************************************************//
    HAL_TIM_Base_Start_IT(&htim6);
    HAL_TIM_Base_Start_IT(&htim7);
//***********************************************************ADC_Init*****************************************************************//
    HAL_ADC_Start_DMA(&hadc1,(uint32_t *)ADC1_DATA,20);
    HAL_ADC_Start_DMA(&hadc3,(uint32_t *)ADC3_DATA,20);
//***********************************************************Function_Init*****************************************************************//
    // PWM舵机初始化
    HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_3);    // SCL
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_4);    // SDA
    PWM_Servo_Init(&RotorSpinServo[0],&htim2,TIM_CHANNEL_4,0,180,1);
	PWM_Servo_Init(&RotorSpinServo[1],&htim2,TIM_CHANNEL_3,0,180,-1);
	
    // 旋翼电机初始化
    ESC_Init(&Rotor_ESC[0],&htim4,TIM_CHANNEL_1);   // M2
	ESC_Init(&Rotor_ESC[1],&htim3,TIM_CHANNEL_1);   // M4
    ESC_Init(&Rotor_ESC[2],&htim4,TIM_CHANNEL_2);	
	ESC_Init(&Rotor_ESC[3],&htim4,TIM_CHANNEL_3);
	
    // 总线舵机初始化
	FeetechServoUartInit(&huart2);  // RS485-AB信号/TTL-data信号
}





