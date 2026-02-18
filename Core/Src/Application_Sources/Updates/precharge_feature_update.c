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
//#include "bms_auto_addressing.h"

#include "precharge_feature_update.h"
#include "temperature_sensor_update.h"

volatile Struct_Precharge_PI_Data precharge_PI_Data = {
		.signalSetValue		= PRECHARGE_MAX_CURRENT_THRESHOLD,
		.constant_KI		= PRECHARGE_PWM_KI_CONSTANT,
		.constant_KP		= PRECHARGE_PWM_KP_CONSTANT
};

volatile Struct_PCHG_Control_Data PCHG_Control_Data = {
		.CHG_TransitionAccumulator 	= -1,
		.PCHG_LoopSpeedAccumulator 	= -1,
		.PCHG_StateHoldAccumulator 	= -1,
		.PCHG_TransitionAccumulator = -1
};

volatile Struct_PCHG_DutyLimitDuringNoCurrent PCHG_DutyLimitData;

static int32_t CC2_Current = 0;

/******Extern section start******/
extern TIM_HandleTypeDef htim2;
//extern volatile uint8_t NON_CAN_ChargerAllowFlag;
extern volatile Struct_BMS_CellVolt_And_Current cellVoltageAndCurrent;
extern volatile uint8_t chargerConnectionStatus;
extern volatile Struct_BQ769xx_Faults BQ_Faults;
extern volatile uint8_t thermalRunawayStatus;
extern volatile uint8_t highTemperatureAlarmStatus;
extern volatile uint8_t chargerDetectionFlag;

//#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
//extern volatile Struct_Auto_Address_Node_Data	autoAddressNodeData;
//#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/
extern volatile int16_t AFE_CC3_Current;
extern uint8_t buffer[];
extern volatile Struct_Tempearature_In_Celsius temperatureInCelsius;
/******Extern section end******/

void PCHG_HW_Control(int32_t loopSpeed)
{
	if(PCHG_Control_Data.PCHGFET_AllowFlag == 1)
	{
		PCHG_Control_Data.PCHG_DutyCycle = (precharge_PI_Data.finalSignalOutput * PRECHARGE_PWM_FULL_DUTY_CYCLE) / precharge_PI_Data.signalSetValue;

		if(PCHG_Control_Data.PCHG_DutyCycle > PRECHARGE_PWM_FULL_DUTY_CYCLE)
		{
			PCHG_Control_Data.PCHG_DutyCycle = PRECHARGE_PWM_FULL_DUTY_CYCLE;
		}
		else if(PCHG_Control_Data.PCHG_DutyCycle < 0)
		{
			PCHG_Control_Data.PCHG_DutyCycle = 0;
		}

		/*Logic is to protect the PCHG circuit from surge current.
		 * If PCSH circuit is turned ON & no current is flowing, duty is reduced till 30%, so that if any high voltage battery is connected then current surge can be avoided*/
		if(PCHG_DutyLimitData.dutyLimitFlag == 0)
		{
			if(CC2_Current < 250)
			{
				PCHG_DutyLimitData.timeAccumulator += (PCHG_DutyLimitData.timeAccumulator == -1) ? 1 : loopSpeed;

				if(PCHG_DutyLimitData.timeAccumulator >= 10000)
				{
					PCHG_DutyLimitData.dutyLimitFlag = 1;
					PCHG_DutyLimitData.timeAccumulator = -1;
				}
			}
			else
			{
				PCHG_DutyLimitData.timeAccumulator = -1;
			}
		}
		else
		{
			if((CC2_Current >= 250) || (cellVoltageAndCurrent.PACK_PinVoltage >= (cellVoltageAndCurrent.stackVoltage + PRECHARGE_START_BAT_VOLT_DELTA)))
			{
				PCHG_DutyLimitData.timeAccumulator += (PCHG_DutyLimitData.timeAccumulator == -1) ? 1 : loopSpeed;

				if(PCHG_DutyLimitData.timeAccumulator >= 10000)
				{
					PCHG_DutyLimitData.dutyLimitFlag = 0;
					PCHG_DutyLimitData.timeAccumulator = -1;
				}
			}
			else
			{
				PCHG_DutyLimitData.timeAccumulator = -1;
			}
		}
	}
	else
	{
		PCHG_Control_Data.PCHG_DutyCycle = 0;

		if(PCHG_DutyLimitData.dutyLimitFlag == 1)
		{
			PCHG_DutyLimitData.dutyLimitFlag = 0;
			PCHG_DutyLimitData.timeAccumulator = -1;
		}
	}

	if((PCHG_DutyLimitData.dutyLimitFlag == 1) && (PCHG_Control_Data.PCHG_DutyCycle >= (PRECHARGE_PWM_FULL_DUTY_CYCLE * 0.30f)))
	{
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, (PRECHARGE_PWM_FULL_DUTY_CYCLE * 0.30f));
	}
	else
	{
		__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, PCHG_Control_Data.PCHG_DutyCycle);
	}

}

void PI_LoopSetPointControl(int32_t loopSpeed)
{
	int32_t signalValue;
	int16_t temperature;

	if(temperatureInCelsius.controller_TS4_Temp < 70)
	{
		temperature = 70;
	}
	else if(temperatureInCelsius.controller_TS4_Temp > 88)
	{
		temperature = 88;
	}
	else
	{
		temperature = temperatureInCelsius.controller_TS4_Temp;
	}

	/* -166.66666666667x + 16666.666666667. (70 degree, 5000 mA), (88 degree, 2000 mA)*/
	signalValue = (-166.66666666667 * temperature) + 16666.666666667;

	if(signalValue > PRECHARGE_MAX_CURRENT_THRESHOLD)
	{
		signalValue = PRECHARGE_MAX_CURRENT_THRESHOLD;
	}
	else if(signalValue < 2000)
	{
		signalValue = 2000;
	}

	precharge_PI_Data.signalSetValue = signalValue;
}

int32_t PI_LoopAnalysis(int32_t inputSignal, int32_t loopSpeed)
{
	PI_LoopSetPointControl(loopSpeed);

	precharge_PI_Data.error = precharge_PI_Data.signalSetValue - inputSignal;

	if(precharge_PI_Data.error <= -7000)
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
//	uint8_t temporaryBuffer[2];
//	int16_t tempCurrent_16_bitRead = 0;
	uint8_t faultStatus = 0;


	faultStatus = (BQ_Faults.POV_Fault == 1) || (BQ_Faults.COV_Fault == 1) || (BQ_Faults.OTC_Fault == 1) || (BQ_Faults.OTF_Fault == 1) || (BQ_Faults.UTF_Fault == 1) ||
			(BQ_Faults.UTC_Fault == 1) || (thermalRunawayStatus == 1) || (highTemperatureAlarmStatus == 1) || (BQ_Faults.reverseCurrentFault == 1);

	PCHG_Control_Data.PCHG_LoopSpeedAccumulator = 0;

//	readWithDirectCommand(CC2_CURRENT, temporaryBuffer, 2);
//    tempCurrent_16_bitRead = (int16_t)((int16_t)temporaryBuffer[0] /*In LSB*/ | ( ((int16_t)temporaryBuffer[ 1]) << 8 ) /*In MSB*/);
//    CC2_Current = (int32_t)tempCurrent_16_bitRead * 10;

    getDataFromSubCommand(DASTATUS5, buffer, 22);
    AFE_CC3_Current = (int16_t)((int16_t)buffer[20] | ((int16_t)buffer[21] << 8));

    CC2_Current = AFE_CC3_Current * 10;

    //analyse_ADC_BasedPackVoltage();

	PI_LoopAnalysis(CC2_Current, loopSpeed);

	if(/*(NON_CAN_ChargerAllowFlag == 1) &&*/(faultStatus == 0) && (BQ_Faults.PermanentFail == 0) && ((chargerDetectionFlag == 1) || (chargerConnectionStatus == 1)))
	{
//#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
//		if((((autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED) && (cellVoltageAndCurrent.stackVoltage >= (autoAddressNodeData.nodeSummary.max_BAT_Voltge - PRECHARGE_START_BAT_VOLT_DELTA))) ||
//				((autoAddressNodeData.autoAddressingState == ADDRESSING_INIT) && (cellVoltageAndCurrent.stackVoltage >= (cellVoltageAndCurrent.PACK_PinVoltage - PRECHARGE_START_BAT_VOLT_DELTA)))) &&
//				(BQ_Faults.OCC_Fault == 0) && (PCHG_Control_Data.PCHG_StateFlag == 0))
//
//#else
		if((cellVoltageAndCurrent.stackVoltage >= (cellVoltageAndCurrent.PACK_PinVoltage - PRECHARGE_START_BAT_VOLT_DELTA)) && (BQ_Faults.OCC_Fault == 0) && (PCHG_Control_Data.PCHG_StateFlag == 0))
//#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/
		{
			if(PCHG_Control_Data.CHGFET_AllowFlag == 0)
			{
				PCHG_Control_Data.CHG_TransitionAccumulator += (PCHG_Control_Data.CHG_TransitionAccumulator == -1) ? 1 : loopSpeed;

				if(PCHG_Control_Data.CHG_TransitionAccumulator >= PRECHARGE_CONTROL_TRANSITION_ACCUMULATOR)
				{
					PCHG_Control_Data.PCHGFET_AllowFlag 			= 0;
					PCHG_Control_Data.CHGFET_AllowFlag 				= 1;

					PCHG_Control_Data.CHG_TransitionAccumulator 	= -1;
					PCHG_Control_Data.PCHG_TransitionAccumulator 	= -1;
				}
			}
		}
		else
		{
			if(PCHG_Control_Data.PCHGFET_AllowFlag == 0)
			{
				PCHG_Control_Data.PCHG_TransitionAccumulator += (PCHG_Control_Data.PCHG_TransitionAccumulator == -1) ? 1 : loopSpeed;

				if(PCHG_Control_Data.PCHG_TransitionAccumulator >= PRECHARGE_CONTROL_TRANSITION_ACCUMULATOR)
				{
					PCHG_Control_Data.PCHGFET_AllowFlag 			= 1;
					PCHG_Control_Data.CHGFET_AllowFlag 				= 0;

					PCHG_Control_Data.CHG_TransitionAccumulator 	= -1;
					PCHG_Control_Data.PCHG_TransitionAccumulator 	= -1;
				}
			}

			if(PCHG_Control_Data.PCHG_StateFlag == 0)
			{
				PCHG_Control_Data.PCHG_StateFlag 			= 1;
				PCHG_Control_Data.PCHG_StateHoldAccumulator = -1;
			}
		}

		/*Once the control comes to PCHG, it will hold the state for mentioned time duration*/
		if((PCHG_Control_Data.PCHGFET_AllowFlag == 1) && (PCHG_Control_Data.PCHG_StateFlag == 1))
		{
			PCHG_Control_Data.PCHG_StateHoldAccumulator += (PCHG_Control_Data.PCHG_StateHoldAccumulator == -1) ? 1 : loopSpeed;

			if(PCHG_Control_Data.PCHG_StateHoldAccumulator >= PRECHARGE_STATE_RELEASE_ACCUMULATOR)
			{
				PCHG_Control_Data.PCHG_StateFlag 			= 0;
				PCHG_Control_Data.PCHG_StateHoldAccumulator = -1;
			}
		}
		else
		{
			PCHG_Control_Data.PCHG_StateFlag 			= 0;
			PCHG_Control_Data.PCHG_StateHoldAccumulator = -1;
		}
	}
	else
	{
		PCHG_Control_Data.PCHGFET_AllowFlag 			= 0;
		PCHG_Control_Data.CHGFET_AllowFlag 				= 0;

		PCHG_Control_Data.PCHG_StateFlag 				= 0;
		PCHG_Control_Data.PCHG_StateHoldAccumulator 	= -1;
		PCHG_Control_Data.CHG_TransitionAccumulator 	= -1;
		PCHG_Control_Data.PCHG_TransitionAccumulator 	= -1;
	}

	PCHG_HW_Control(loopSpeed);
	PCHG_Control_Data.PCHG_Event_Status = PCHG_PENDING_ALLOW;
}

