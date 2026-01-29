/*
 * precharge_feature_update.h
 *
 *  Created on: Dec 31, 2025
 *      Author: DELL
 */

#ifndef INC_APPLICATION_HEADERS_UPDATES_PRECHARGE_FEATURE_UPDATE_H_
#define INC_APPLICATION_HEADERS_UPDATES_PRECHARGE_FEATURE_UPDATE_H_

#define PRECHARGE_START_BAT_VOLT_DELTA				2000				/*In mVolt*/
#define PRECHARGE_MAX_CURRENT_THRESHOLD				5000				/*In mAmp*/
#define PRECHARGE_PWM_FULL_DUTY_CYCLE				(356 - 1)			/*(400 - 1) is 100%, we need 89% of the full duty*/		/*Duty cycle*/
#define PRECHARGE_PWM_KI_CONSTANT					0.15f				//1f was initial value
#define PRECHARGE_PWM_KP_CONSTANT					0.00002007143		//0.00000407143 was initial value
#define PRECHARGE_STATE_RELEASE_ACCUMULATOR			300000				/*In mSec*/
#define PRECHARGE_CONTROL_TRANSITION_ACCUMULATOR	500					/*In mSec*/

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

typedef enum
{
	PCHG_HOLD_STATE,
	PCHG_PENDING_ALLOW,
	PCHG_PENDING_DONE
}Enum_PCHG_Event_Status;

typedef struct
{
	uint8_t PCHGFET_AllowFlag;
	uint8_t CHGFET_AllowFlag;
	uint32_t PCHG_DutyCycle;
	int32_t PCHG_LoopSpeedAccumulator;
	int32_t PCHG_TransitionAccumulator;
	int32_t CHG_TransitionAccumulator;

	/*Once the control comes to current limiting circuit, it should control till timeout mentioned.
	 * This logic is to protect, surge current load to the main CMOS*/
	int32_t PCHG_StateHoldAccumulator;
	uint8_t PCHG_StateFlag;

	Enum_PCHG_Event_Status PCHG_Event_Status;
}Struct_PCHG_Control_Data;

typedef struct
{
	int32_t timeAccumulator;
	uint32_t dutyLimitValue;
	uint8_t dutyLimitFlag;
}Struct_PCHG_DutyLimitDuringNoCurrent;

void PCHG_HW_Control(int32_t loopSpeed);
int32_t PI_LoopAnalysis(int32_t inputSignal, int32_t loopSpeed);

#endif /* INC_APPLICATION_HEADERS_UPDATES_PRECHARGE_FEATURE_UPDATE_H_ */
