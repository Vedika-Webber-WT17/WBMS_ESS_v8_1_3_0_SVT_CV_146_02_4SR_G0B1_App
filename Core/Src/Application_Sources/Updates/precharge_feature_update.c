/*
 * precharge_feature_update.c
 *
 *  Created on: 01-Oct-2025
 *      Author: DELL
 */

#include <stdint.h>

#include "main.h"
#include "bms_config.h"

#include "bq769xx.h"

#define PRECHARGE_START_BAT_VOLT_DELTA			500				/*In mVolt*/
#define PRECHARGE_MAX_CURRENT_THRESHOLD			5000			/*In mAmp*/
#define PRECHARGE_PWM_FULL_DUTY_CYCLE			(100 - 1)		/*Duty cycle*/
#define PRECHARGE_PWM_KI_CONSTANT				0.1f
#define PRECHARGE_PWM_KP_CONSTANT				0.5f

typedef struct
{
	int32_t signalSetValue;
    float constant_KI;
    float constant_KP;

    int32_t error;
    float integralError;
    int32_t PI_LoopOutputValue;
    int32_t finalSignalOutput;
}Struct_Precharge_PI_Data;

Struct_Precharge_PI_Data precharge_PI_Data =
		{
				.signalSetValue		= PRECHARGE_MAX_CURRENT_THRESHOLD,
				.constant_KI		= PRECHARGE_PWM_KI_CONSTANT,
				.constant_KP		= PRECHARGE_PWM_KP_CONSTANT
		};

extern TIM_HandleTypeDef htim2;
extern volatile uint8_t NON_CAN_ChargerAllowFlag;
extern volatile Struct_BMS_CellVolt_And_Current cellVoltageAndCurrent;
extern volatile int32_t parallelNodeMaxVoltge;

volatile uint8_t PCHGFET_AllowFlag;
volatile uint8_t CHGFET_AllowFlag;
volatile uint32_t PCHG_DutyCycle;

void PCHG_HW_Control(void)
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

	__HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, PCHG_DutyCycle);
}

int32_t PI_LoopAnalysis(int32_t inputSignal, int32_t loopSpeed)
{
	/*float loopFrequency = (float)1000 / loopSpeed;*/ /*Conversion of time to frequency*/

	precharge_PI_Data.error = precharge_PI_Data.signalSetValue - inputSignal;

	/*precharge_PI_Data.integralError += precharge_PI_Data.error;*/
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
		precharge_PI_Data.finalSignalOutput = 0; /*In mAmp*/
	}
	else
	{
		precharge_PI_Data.finalSignalOutput = precharge_PI_Data.PI_LoopOutputValue;
	}

	return precharge_PI_Data.finalSignalOutput;
}

void prechargeAnalysis(int32_t inputSignal, int32_t loopSpeed)
{
	PI_LoopAnalysis(inputSignal, loopSpeed);

	if(NON_CAN_ChargerAllowFlag == 1)
	{
		if(cellVoltageAndCurrent.stackVoltage >= (parallelNodeMaxVoltge - PRECHARGE_START_BAT_VOLT_DELTA))
		{
			PCHGFET_AllowFlag 	= 0;
			CHGFET_AllowFlag 	= 1;
		}
		else
		{
			PCHGFET_AllowFlag 	= 1;
			CHGFET_AllowFlag 	= 0;
		}
	}
	else
	{
		PCHGFET_AllowFlag 	= 0;
		CHGFET_AllowFlag 	= 0;
	}

	PCHG_HW_Control();
}

