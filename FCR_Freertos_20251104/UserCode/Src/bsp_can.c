#include "bsp_can.h"

void can_filter_init(void)
{
    CAN_FilterTypeDef can_filter_st;
    can_filter_st.FilterActivation = ENABLE;
    can_filter_st.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter_st.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter_st.FilterIdHigh = 0x0000;
    can_filter_st.FilterIdLow = 0x0000;
    can_filter_st.FilterMaskIdHigh = 0x0000;
    can_filter_st.FilterMaskIdLow = 0x0000;
    can_filter_st.FilterBank = 0;
    can_filter_st.FilterFIFOAssignment = CAN_RX_FIFO0;
    HAL_CAN_ConfigFilter(&hcan1, &can_filter_st);
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);

    can_filter_st.SlaveStartFilterBank = 14;
    can_filter_st.FilterBank = 14;
}


/**
  * @brief          hal库CAN回调函数,接收电机数据
  * @param[in]      hcan:CAN句柄指针
  * @retval         none
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &rx_header, rx_data);
		//printf("RxCallBack");
    switch (rx_header.StdId)
    {
        case CAN_3508_M1_ID:
        case CAN_3508_M2_ID:
        case CAN_3508_M3_ID:
        case CAN_3508_M4_ID:
        {
            static uint8_t Motor_ID = 0;
   
            Motor_ID = rx_header.StdId - CAN_3508_M1_ID;
//					printf("%d\r\n",Motor_ID);
            Motor_measure(&Motor[Motor_ID], rx_data);
						Motor_total_angle_read(&Motor[Motor_ID]);
					//break;
        }
        default:
        {
            break;
        }
    }
}


void CAN2_transmit(uint16_t can_id,uint8_t *pData,uint16_t DataLen)
{
	CAN_TxHeaderTypeDef  transmit_message;
    uint32_t send_mail_box;
    transmit_message.StdId = can_id;
    transmit_message.IDE = CAN_ID_STD;
    transmit_message.RTR = CAN_RTR_DATA;
    transmit_message.DLC = 0x08;
	//while( HAL_CAN_GetTxMailboxesFreeLevel(&hcan1 )==0){};
    HAL_CAN_AddTxMessage(&hcan1, &transmit_message, pData, &send_mail_box);
	osDelay(1);	
}














