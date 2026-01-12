/*
 * precharge_feature_update.h
 *
 *  Created on: Dec 31, 2025
 *      Author: DELL
 */

#ifndef INC_APPLICATION_HEADERS_UPDATES_PRECHARGE_FEATURE_UPDATE_H_
#define INC_APPLICATION_HEADERS_UPDATES_PRECHARGE_FEATURE_UPDATE_H_

#define PRECHARGE_START_BAT_VOLT_DELTA			2000//500				/*In mVolt*/
#define PRECHARGE_MAX_CURRENT_THRESHOLD			5000			/*In mAmp*/
#define PRECHARGE_PWM_FULL_DUTY_CYCLE			(356 - 1)		/*(400 - 1) 80% of the full duty*/		/*Duty cycle*/
#define PRECHARGE_PWM_KI_CONSTANT				0.15f//0.45f			//1f
#define PRECHARGE_PWM_KP_CONSTANT				0.00002007143//0.00000057143	//0.00000407143
#define PRECHARGE_STATE_RELEASE_ACCUMULATOR		300000			/*In mSec*/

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

void PCHG_HW_Control(void);

#endif /* INC_APPLICATION_HEADERS_UPDATES_PRECHARGE_FEATURE_UPDATE_H_ */
