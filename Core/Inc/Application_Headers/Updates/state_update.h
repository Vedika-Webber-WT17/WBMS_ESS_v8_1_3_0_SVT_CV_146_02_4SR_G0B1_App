/*
 * LTC6813_1_ControlAndStatusDriver.h
 *
 *  Created on: 15-Apr-2021
 *      Author: Admin
 */

#ifndef STATE_UPADTE_H_
#define STATE_UPADTE_H_

#include "wec_std_library.h"

#include "cellbalancing_update.h"
#include "fault_and_recovery.h"

typedef struct
{
	uint8_t maxCellCapacity;
	uint8_t totalNumberOfCellsUsed;
	uint32_t activeCells; 					/*Every bit of the @activeCells indicate  respective cells are used,
	 	 	 	 	 	 	 	 			if bit value '1' : indicate respective cell number is connected.
	 	 	 	    				   	   	   bit value '0' : indicate respective cell number is  not connected*/
}Struct_Present_Active_Cells;

/* Each bit of @switchState indicate by below enumeration */
typedef enum
{
	COV_FAULT 					= 0,
	OTC_FAULT					= 1,
	OTD_FAULT					= 2,
	OTF_FAULT					= 3,
	UTC_FAULT					= 4,
	UTD_FAULT					= 5,
	OCD_FAULT					= 6,
	SWTCH_STATE_IDLE 			= 7,
	SWTCH_STATE_CHARGE 			= 8,
	SWTCH_STATE_DISCHARGE		= 9,
	SWTCH_STATE_IDLE_AFTER_CHG	= 10,
    CUV_FAULT                   = 11,
	OCC_FAULT					= 12,
	HW_SWITCH_STATE 			= 13,
	CHG_FET_BODY_DIODE_PROT 	= 14,
	DSG_FET_BODY_DIODE_PROT		= 15,
	POV_FAULT					= 16,
	PUV_FAULT					= 17,
	UTF_FAULT					= 18,
    REGENERATION_ALLOW			= 19,
    USER_CONFIG_UPDATE_MODE_REQUEST = 20,
	CHG_DETECTION               = 21,
	REVERSE_CURRENT_FLOW		= 22,
	ALERT_FAULT_STATUS			= 23,
	CHARGE_ALLOW				= 24,
	THERMAL_RUNAWAY				= 25,
	SWITCH_STATE_TRANSITION		= 26,
	CFET_FAIL					= 27
} Enum_Switch_State_BitFields;

/*below enumeration indicate BMS present state*/
typedef enum
{
	IDLE_STATE				= 0,
	CHARGE_STATE			= 1,
	DISCHARGE_STATE			= 2,
	IDLE_AFTER_CHG_STATE	= 3					/* this state will come after charge termination condition met */

}Enum_BMS_Present_State_Indication;

typedef enum
{
	TIMEOUT_NOT_TRIGGERED				= 0,
	TIMEOUT_TRIGGERED_CELL_BALANCE_ON	= 1,
	TIMEOUT_TRIGGERED_CELL_BALANCE_OFF	= 2

} Enum_Idle_After_Charge_Cell_Balance_Status;

typedef struct
{
	int16_t stateChangeLoopCount;
	int32_t dischargeCurrentThreshold;
	int32_t chargeCurrentThreshold;
	int16_t idleAfterChargeToIdleBasedOnVoltThreshold;

	int32_t idleCellBalance_OFF_TimeoutDelay;				/*If the current does not flow for @chargeAfterRelaxationToIdleStateWait time change the state from @chargeAfterRelaxationState to @idleState.*/
	int32_t chargeToIdleStateTimeoutDelay;					/*If the current does not flow for @ChargingToIdleStateWait time change the state from charging to idle state.*/
	int32_t idleAfterChargeToIdleBasedOnTimeDelay;


}Struct_BMS_Present_State_Config;

typedef struct
{
	uint8_t presentStateStatus;
	uint8_t idleBalancingTimeoutStatus;	/*This status is used to turn OFF cell balance after timeout of @IDLE_AFTER_CHG timeout.
	 	 	 	 	 	 	 	 	 								It is cleared in every state change of BMS*/

}Struct_BMS_Present_State_Status;

typedef struct
{
	int16_t idleStateAccumulator;
	int16_t chargeStateAccumulator;
	int16_t dischargeStateAccumulator;
	int16_t idleAfterChargeStateAccumulator;

	int32_t idleCellBalance_OFF_TimeoutAccumulator;
	int32_t chargeToIdleStateTimeoutAccumulator;

	int32_t idleAfterChargeToIdleBasedOnTimeAccumulator;
}Struct_BMS_Present_State_Accumulator;

/*when state change, send the structure to set to default value of all its member */
typedef struct
{
	Struct_Cell_Balance_Status 		* cellBalanceStatusPointer;
	/*Struct_Cell_Balance_Config 		* cellBalanceConfigPointer;*/

} Struct_Variables_Reinitialize_Pointer;

extern volatile Struct_BMS_Present_State_Status BMS_PresentStateStatus;

extern volatile Struct_Present_Active_Cells activeCells;

/*The function below checks is there any state change condition met, if state change occurred then update the state*/
void BMS_PresentStateCheckAndUpdate(int32_t, int16_t, Struct_Variables_Reinitialize_Pointer *, int32_t);

#endif /* STATE_UPADTE_H_ */
