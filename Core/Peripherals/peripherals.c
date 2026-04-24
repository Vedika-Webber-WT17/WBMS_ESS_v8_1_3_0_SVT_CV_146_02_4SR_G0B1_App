/*
 * peripherals.c
 *
 *  Created on: 06-May-2021
 *      Author: Admin
 */

#include "board_defines.h"
#include "peripherals.h"
#include "bms_config.h"
#include "bms_serial_can_communication_update.h"

#define VREF_BUFF_BASE_POINTER	VREFBUF

/******RTC related global symbols start******/
volatile RTC_TimeTypeDef RTC_Time;		/*Written by @HAL_TIM_PeriodElapsedCallback and read by @terminalPrintFunction, @HAL_TIM_PeriodElapsedCallback*/
volatile RTC_DateTypeDef RTC_Date;		/*written by @HAL_TIM_PeriodElapsedCallback, @SD_Card_DataUpdate*/
volatile int32_t RTC_PreviousSec = 0;
volatile uint32_t RTC_TimeAccumulator;	/*Written by @HAL_TIM_PeriodElapsedCallback and read by @terminalPrintFunction, @HAL_TIM_PeriodElapsedCallback, @send_BMS_DataToClientThrough_CAN*/

volatile Struct_RTC_Data_From_SerialPort RTC_DataFromSerialPort;
/******RTC related global symbols end******/

VREFBUF_TypeDef vRefBuffConfig =
{
		.CSR = 0x00000005
};

/*It is used to provide reference voltage to ADC*/
void VREF_BUFF_Initialization(void)
{
	  VREF_BUFF_BASE_POINTER->CSR = vRefBuffConfig.CSR;
	  while((VREFBUF_CSR_VRR & VREF_BUFF_BASE_POINTER->CSR )  == 0)
	  {
		  ;
	  }
}

extern ADC_HandleTypeDef hadc1;
void select_ADC_Channel(uint32_t channel, uint32_t rank)
{
	ADC_ChannelConfTypeDef sConfig = {0};

	/* Configure Regular Channel*/
	sConfig.Channel = channel;
	sConfig.Rank = rank;
	sConfig.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;
	HAL_ADC_ConfigChannel(&hadc1, &sConfig);
}

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

void Timer_Initialize(void)
{
	HAL_TIM_Base_Start_IT(&htim1);	/*2 mSec timer*/
	HAL_TIM_Base_Start_IT(&htim4);	/*100 mSec timer*/

	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)0);	/*PWM OFF during initialization*/

	RTC_DataFromSerialPort.Hour_Format = HOURFORMAT_24;		/*Default 24 hour format*/
}

#if (CAN_PROTOCOL_FEATURE_STATUS == FEATURE_ENABLE)

/*Main CAN Initialization section start*/
extern FDCAN_HandleTypeDef hfdcan2;
FDCAN_HandleTypeDef * HAL_CAN = &hfdcan2;

static FDCAN_FilterTypeDef canFilterConfig;
volatile FDCAN_TxHeaderTypeDef TxHeader;

static FDCAN_FilterTypeDef STD_canFilterConfig;
volatile FDCAN_TxHeaderTypeDef STD_TxHeader;

void CAN_Initialization(void)
{
	HAL_FDCAN_ConfigGlobalFilter(HAL_CAN, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);

	HAL_FDCAN_Start(HAL_CAN);

	canFilterConfig.FilterConfig 	= FDCAN_FILTER_TO_RXFIFO0;
	canFilterConfig.FilterID1 		= EXTD_FILTER_ID;			/*Extended filter ID*/
	canFilterConfig.FilterID2 		= 0x1FFFFFFF;
	canFilterConfig.FilterIndex 	= 1;
	canFilterConfig.FilterType 		= FDCAN_FILTER_RANGE;
	canFilterConfig.IdType 			= FDCAN_EXTENDED_ID;

	HAL_FDCAN_ActivateNotification(HAL_CAN, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);

	HAL_FDCAN_ConfigFilter(HAL_CAN, &canFilterConfig);

	TxHeader.DataLength 			= FDCAN_DLC_BYTES_8;
	TxHeader.BitRateSwitch 			= FDCAN_BRS_OFF;
	TxHeader.ErrorStateIndicator 	= FDCAN_ESI_ACTIVE;
	TxHeader.FDFormat 				= FDCAN_CLASSIC_CAN;
	TxHeader.IdType 				= FDCAN_EXTENDED_ID;
	TxHeader.Identifier 			= EXTD_TX_ID;			/*Extended transmit ID*/
	TxHeader.MessageMarker 			= 0;
	TxHeader.TxEventFifoControl 	= FDCAN_NO_TX_EVENTS;
	TxHeader.TxFrameType 			= FDCAN_DATA_FRAME;

	/******Standard CAN ID Section Start******/
	STD_canFilterConfig.FilterConfig 	= FDCAN_FILTER_TO_RXFIFO0;
	STD_canFilterConfig.FilterID1 		= STD_FILTER_ID;			/*Standard filter ID*/
	STD_canFilterConfig.FilterID2 		= 0x7FF;
	STD_canFilterConfig.FilterIndex 	= 1;
	STD_canFilterConfig.FilterType 		= FDCAN_FILTER_RANGE;
	STD_canFilterConfig.IdType 			= FDCAN_STANDARD_ID;

	HAL_FDCAN_ActivateNotification(HAL_CAN, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);

	HAL_FDCAN_ConfigFilter(HAL_CAN, &STD_canFilterConfig);

	STD_TxHeader.DataLength 			= FDCAN_DLC_BYTES_8;
	STD_TxHeader.BitRateSwitch 			= FDCAN_BRS_OFF;
	STD_TxHeader.ErrorStateIndicator 	= FDCAN_ESI_ACTIVE;
	STD_TxHeader.FDFormat 				= FDCAN_CLASSIC_CAN;
	STD_TxHeader.IdType 				= FDCAN_STANDARD_ID;
	STD_TxHeader.Identifier 			= STD_TX_ID;			/*Standard transmit ID*/
	STD_TxHeader.MessageMarker 			= 0;
	STD_TxHeader.TxEventFifoControl 	= FDCAN_NO_TX_EVENTS;
	STD_TxHeader.TxFrameType 			= FDCAN_DATA_FRAME;
	/******Standard CAN ID Section End******/
}
/*Main CAN Initialization section end*/

/*second CAN Initialization section start*/
extern FDCAN_HandleTypeDef hfdcan1;
FDCAN_HandleTypeDef * HAL_CAN_2 = &hfdcan1;

static FDCAN_FilterTypeDef canFilterConfig_2;
volatile FDCAN_TxHeaderTypeDef TxHeader_2;

void CAN_2_Initialization(void)
{
	HAL_FDCAN_ConfigGlobalFilter(HAL_CAN_2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);

	HAL_FDCAN_Start(HAL_CAN_2);

	canFilterConfig_2.FilterConfig 	= FDCAN_FILTER_TO_RXFIFO1;
	canFilterConfig_2.FilterID1 	= EXTD_FILTER_ID;			/*Extended filter ID*/
	canFilterConfig_2.FilterID2 	= 0x1FFFFFFF;
	canFilterConfig_2.FilterIndex 	= 1;
	canFilterConfig_2.FilterType 	= FDCAN_FILTER_RANGE;
	canFilterConfig_2.IdType 		= FDCAN_EXTENDED_ID;

	HAL_FDCAN_ActivateNotification(HAL_CAN_2, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);

	HAL_FDCAN_ConfigFilter(HAL_CAN_2, &canFilterConfig_2);

	TxHeader_2.DataLength 			= FDCAN_DLC_BYTES_8;
	TxHeader_2.BitRateSwitch 		= FDCAN_BRS_OFF;
	TxHeader_2.ErrorStateIndicator 	= FDCAN_ESI_ACTIVE;
	TxHeader_2.FDFormat 			= FDCAN_CLASSIC_CAN;
	TxHeader_2.IdType 				= FDCAN_EXTENDED_ID;
	TxHeader_2.Identifier 			= EXTD_TX_ID;			/*Extended transmit ID*/
	TxHeader_2.MessageMarker 		= 0;
	TxHeader_2.TxEventFifoControl 	= FDCAN_NO_TX_EVENTS;
	TxHeader_2.TxFrameType 			= FDCAN_DATA_FRAME;
}
/*second CAN Initialization section end*/

extern volatile uint8_t perviousDate;
void update_System_RTC(void)
{
	uint8_t minutesDifference = 0;

	/*Time update request from Serial Port*/
	if((RTC_DataFromSerialPort.dateUpdateStatus == 1) && (RTC_DataFromSerialPort.timeUpdateStatus == 1))
	{
		if(((RTC_Time.Minutes == 59) && (RTC_DataFromSerialPort.minutes == 1)) || ((RTC_Time.Minutes == 1) && (RTC_DataFromSerialPort.minutes == 59)))
		{
			minutesDifference = 1;
		}
		else
		{
			if(RTC_Time.Minutes > RTC_DataFromSerialPort.minutes)
			{
				minutesDifference = RTC_Time.Minutes - RTC_DataFromSerialPort.minutes;
			}
			else
			{
				minutesDifference = RTC_DataFromSerialPort.minutes - RTC_Time.Minutes;
			}
		}

		/*If time difference is detected, then the actual RTC is updated*/
		if((RTC_Date.Date != RTC_DataFromSerialPort.date) || (RTC_Date.Month != RTC_DataFromSerialPort.month) || (RTC_Date.Year != (RTC_DataFromSerialPort.year % 100)) ||
				(RTC_Time.Hours != RTC_DataFromSerialPort.hour) || ((RTC_Time.Minutes != RTC_DataFromSerialPort.minutes) && (minutesDifference >= 2)))
		{
			RTC_DataFromSerialPort.system_RTC_UpdateStatus = RTC_UPDATE_ALLOWED;
		}

		if(RTC_DataFromSerialPort.system_RTC_UpdateStatus == RTC_UPDATE_ALLOWED)
		{
			RTC_Time.Hours 		= RTC_DataFromSerialPort.hour;
			RTC_Time.Minutes 	= RTC_DataFromSerialPort.minutes;
			RTC_Time.Seconds 	= RTC_DataFromSerialPort.seconds;

			RTC_Date.Date 		= RTC_DataFromSerialPort.date;
			RTC_Date.Month 		= RTC_DataFromSerialPort.month;
			RTC_Date.Year 		= RTC_DataFromSerialPort.year % 100;
			RTC_Date.WeekDay 	= RTC_DataFromSerialPort.weekDay;

			HAL_RTC_SetTime(&hrtc, (RTC_TimeTypeDef *)&RTC_Time, RTC_FORMAT_BIN);
			HAL_RTC_SetDate(&hrtc, (RTC_DateTypeDef *)&RTC_Date, RTC_FORMAT_BIN);

			perviousDate = RTC_Date.Date;

			RTC_DataFromSerialPort.system_RTC_UpdateStatus = RTC_UPDATED;
		}

		RTC_DataFromSerialPort.dateUpdateStatus = 0;
		RTC_DataFromSerialPort.timeUpdateStatus = 0;
	}
}
#endif /*CAN_PROTOCOL_FEATURE_STATUS*/
