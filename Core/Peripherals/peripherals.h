/*
 * peripherals.h
 *
 *  Created on: 06-May-2021
 *      Author: Admin
 */

#ifndef PERIPHERALS_H_
#define PERIPHERALS_H_

#include "main.h"

/******RTC related global symbols start******/
extern RTC_HandleTypeDef hrtc;
extern volatile RTC_TimeTypeDef RTC_Time;
extern volatile RTC_DateTypeDef RTC_Date;
extern volatile int32_t RTC_PreviousSec;
extern volatile uint32_t RTC_TimeAccumulator;
/******RTC related global symbols end******/

typedef enum
{
	RTC_NOT_UPDATED,
	RTC_UPDATE_ALLOWED,
	RTC_UPDATED
}Enum_RTC_Update_Status;

typedef enum
{
	HOURFORMAT_12 = 1,
	HOURFORMAT_24
}Enum_RTC_Hour_Format;

typedef struct
{
	uint16_t year;
	uint8_t month;
	uint8_t date;
	uint8_t weekDay;
	uint8_t dateUpdateStatus;

	uint8_t hour;
	uint8_t minutes;
	uint8_t seconds;
	uint8_t Hour_Format;
	uint16_t mSeconds;
	uint8_t timeUpdateStatus;

	Enum_RTC_Update_Status system_RTC_UpdateStatus;
}Struct_RTC_Data_From_SerialPort;

void VREF_BUFF_Initialization(void);
void select_ADC_Channel(uint32_t channel, uint32_t rank);
void Timer_Initialize(void);
void CAN_Initialization(void);
void CAN_2_Initialization(void);

void update_System_RTC(void);

#endif /* PERIPHERALS_H_ */
