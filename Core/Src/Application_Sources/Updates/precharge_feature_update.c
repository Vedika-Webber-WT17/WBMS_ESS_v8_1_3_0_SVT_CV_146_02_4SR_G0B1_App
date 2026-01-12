/*
 * precharge_feature_update.c
 *
 *  Created on: 01-Oct-2025
 *      Author: DELL
 */

#include <stdint.h>

#include "main.h"
#include "bms_config.h"
#include "board_defines.h"

#include "bq769xx.h"

#include "precharge_feature_update.h"

Struct_Precharge_PI_Data precharge_PI_Data =
		{
				.signalSetValue		= PRECHARGE_MAX_CURRENT_THRESHOLD,
				.constant_KI		= PRECHARGE_PWM_KI_CONSTANT,
				.constant_KP		= PRECHARGE_PWM_KP_CONSTANT
		};

volatile uint8_t PCHGFET_AllowFlag;
volatile uint8_t CHGFET_AllowFlag;
volatile uint32_t PCHG_DutyCycle;
volatile int32_t PCHG_LoopSpeedAccumulator = -1;

volatile Enum_PCHG_Event_Status PCHG_Event_Status;

/*Once the control comes to current limiting circuit, it should control till timeout mentioned.
 * This logic is to protect, surge current load to the main CMOS*/
static int32_t PCHG_StateHoldAccumulator = -1;
static uint8_t PCHG_StateFlag = 0;

volatile int32_t CC2_Current = 0;

/*Extern section start*/
extern TIM_HandleTypeDef htim2;
extern volatile uint8_t NON_CAN_ChargerAllowFlag;
extern volatile Struct_BMS_CellVolt_And_Current cellVoltageAndCurrent;
extern volatile int32_t parallelNodeMaxVoltge;
extern volatile uint8_t chargerConnectionStatus;
extern volatile Struct_BQ769xx_Faults BQ_Faults;
extern volatile uint8_t thermalRunawayStatus;
extern volatile uint8_t highTemperatureAlarmStatus;
extern volatile uint8_t chargerDetectionFlag;
/*Extern section end*/

void PCHG_HW_Control(void)
{
	if(PCHGFET_AllowFlag == 1)
	{
		PCHG_DutyCycle = (precharge_PI_Data.finalSignalOutput * PRECHARGE_PWM_FULL_DUTY_CYCLE) / precharge_PI_Data.signalSetValue;

		if(PCHG_DutyCycle > PRECHARGE_PWM_FULL_DUTY_CYCLE)
		{
			PCHG_DutyCycle = PRECHARGE_PWM_FULL_DUTY_CYCLE;
		}
		else if(PCHG_DutyCycle < 0)
		{
			PCHG_DutyCycle = 0;
		}
	}
	else
	{
		PCHG_DutyCycle = 0;
	}

	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, PCHG_DutyCycle);
}

int32_t PI_LoopAnalysis(int32_t inputSignal, int32_t loopSpeed)
{
	precharge_PI_Data.error = precharge_PI_Data.signalSetValue - inputSignal;

	if(precharge_PI_Data.error <= -1500)
	{
		precharge_PI_Data.constant_KI = 1.00f;
	}
	else
	{
		precharge_PI_Data.constant_KI = PRECHARGE_PWM_KI_CONSTANT;
	}

	precharge_PI_Data.integralError += precharge_PI_Data.error * (loopSpeed / 1000.0f);

	if(precharge_PI_Data.integralError > (precharge_PI_Data.signalSetValue / precharge_PI_Data.constant_KI))
	{
		precharge_PI_Data.integralError = precharge_PI_Data.signalSetValue / (precharge_PI_Data.constant_KI);
	}
	else if(precharge_PI_Data.integralError < 0)
	{
		precharge_PI_Data.integralError = 0;
	}

	precharge_PI_Data.PI_LoopOutputValue = ((precharge_PI_Data.constant_KP * precharge_PI_Data.error)) +
													(precharge_PI_Data.constant_KI * precharge_PI_Data.integralError);

	if(precharge_PI_Data.PI_LoopOutputValue >= precharge_PI_Data.signalSetValue)
	{
		precharge_PI_Data.finalSignalOutput = precharge_PI_Data.signalSetValue;
	}
	else if(precharge_PI_Data.PI_LoopOutputValue < (int32_t)0)
	{
		precharge_PI_Data.finalSignalOutput = 0;
	}
	else
	{
		precharge_PI_Data.finalSignalOutput = precharge_PI_Data.PI_LoopOutputValue;
	}

	return precharge_PI_Data.finalSignalOutput;
}

void prechargeAnalysis(int32_t inputSignal, int32_t loopSpeed)
{
	uint8_t temporaryBuffer[2];
	int16_t tempCurrent_16_bitRead = 0;

	PCHG_LoopSpeedAccumulator = 0;

	readWithDirectCommand(CC2_CURRENT, temporaryBuffer, 2);
    tempCurrent_16_bitRead = (int16_t)((int16_t)temporaryBuffer[0] /*In LSB*/ | ( ((int16_t)temporaryBuffer[ 1]) << 8 ) /*In MSB*/);
    CC2_Current = (int32_t)tempCurrent_16_bitRead * 10;

	PI_LoopAnalysis(CC2_Current, loopSpeed);

	if((NON_CAN_ChargerAllowFlag == 1) && (BQ_Faults.PermanentFail == 0) && ((chargerDetectionFlag == 1) || (chargerConnectionStatus == 1)))
	{
		if((BQ_Faults.POV_Fault == 1) || (BQ_Faults.COV_Fault == 1) || (BQ_Faults.OTC_Fault == 1) || (BQ_Faults.OTF_Fault == 1) || (BQ_Faults.UTF_Fault == 1) ||
				(BQ_Faults.UTC_Fault == 1) || (thermalRunawayStatus == 1) || (highTemperatureAlarmStatus == 1) || (BQ_Faults.reverseCurrentFault == 1))
		{
			PCHGFET_AllowFlag 	= 0;
			CHGFET_AllowFlag 	= 0;

			PCHG_StateFlag = 0;
			PCHG_StateHoldAccumulator = -1;
		}
		else
		{
#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
			if(((autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED) && (cellVoltageAndCurrent.stackVoltage >= (parallelNodeMaxVoltge - PRECHARGE_START_BAT_VOLT_DELTA))) ||
					((autoAddressNodeData.autoAddressingState = ADDRESSING_INIT) && ((cellVoltageAndCurrent.stackVoltage >= (cellVoltageAndCurrent.PACK_PinVoltage - PRECHARGE_START_BAT_VOLT_DELTA)) && (BQ_Faults.OCC_Fault == 0)))

#else
			if((cellVoltageAndCurrent.stackVoltage >= (cellVoltageAndCurrent.PACK_PinVoltage - PRECHARGE_START_BAT_VOLT_DELTA)) && (BQ_Faults.OCC_Fault == 0) && (PCHG_StateFlag == 0))
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/
			{
				PCHGFET_AllowFlag 	= 0;
				CHGFET_AllowFlag 	= 1;
			}
			else
			{
				PCHGFET_AllowFlag 	= 1;
				CHGFET_AllowFlag 	= 0;

				if(PCHG_StateFlag == 0)
				{
					PCHG_StateFlag = 1;
					PCHG_StateHoldAccumulator = -1;
				}
			}

			/*Once the control comes to PCHG, it will hold the state for mentioned time duration*/
			if((PCHGFET_AllowFlag == 1) && (PCHG_StateFlag == 1))
			{
				PCHG_StateHoldAccumulator += (PCHG_StateHoldAccumulator == -1) ? 1 : loopSpeed;

				if(PCHG_StateHoldAccumulator >= PRECHARGE_STATE_RELEASE_ACCUMULATOR)
				{
					PCHG_StateFlag = 0;
					PCHG_StateHoldAccumulator = -1;
				}
			}
			else
			{
				PCHG_StateFlag = 0;
				PCHG_StateHoldAccumulator = -1;
			}
		}
	}
	else
	{
		PCHGFET_AllowFlag 	= 0;
		CHGFET_AllowFlag 	= 0;

		PCHG_StateFlag = 0;
		PCHG_StateHoldAccumulator = -1;
	}

	PCHG_HW_Control();
	//SF_LED_Toggle();
	PCHG_Event_Status = PCHG_PENDING_ALLOW;
}

