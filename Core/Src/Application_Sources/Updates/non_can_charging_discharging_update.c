/*
 * non_can_charging_logic_update.c
 *
 *  Created on: 07-Aug-2025
 *      Author: DELL
 */

#include <stdint.h>

#include "bms_config.h"

#include "bq769xx.h"
#include "bms_auto_addressing.h"

#include "state_update.h"
#if 0
#define NON_CAN_CHARGE_ALLOW_DURATION			5000		/*mSec*/
#define NON_CAN_CHARGE_RESTRICT_DURATION		5000		/*mSec*/

volatile uint8_t NON_CAN_ChargerAllowFlag = 1;

/*******************Auto Addressing Section Start********************/

#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
static int32_t  NON_CAN_ChargerAllowAccumulator = -1;
static int32_t  NON_CAN_ChargerRestrictAccumulator = -1;

#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
extern volatile Struct_Auto_Address_Unassigned_Rx_Data autoAddressUnassigned_Rx_Data;
extern volatile Struct_Auto_Address_Node_Data	autoAddressNodeData;
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/

extern volatile Struct_BMS_CellVolt_And_Current cellVoltageAndCurrent;
extern volatile uint8_t chargerConnectionStatus;
extern volatile uint8_t chargeRelatedFaultStatus;
extern volatile uint8_t dischargeRelatedFaultStatus;
extern volatile uint8_t chargeTerminationStatus;
extern volatile int32_t controllerAccumulatedCharge;
extern volatile int16_t SOC_ChargePercentage;

void NON_CAN_ChargerLogicAnalysis(int32_t loopSpeed)
{
	/*If CAN charger is connected*/
	if((chargerConnectionStatus == 1) || (chargeTerminationStatus == 1) || (autoAddressNodeData.autoAddressingState == ADDRESSING_PROCESS))
	{
		NON_CAN_ChargerAllowFlag = 0;
		NON_CAN_ChargerAllowAccumulator = -1;
		NON_CAN_ChargerRestrictAccumulator = -1;
	}
	else if(NON_CAN_ChargerAllowFlag == 0)
	{
		/*Idle state case*/
		if((cellVoltageAndCurrent.stackVoltage >= autoAddressNodeData.nodeSummary.max_BAT_Voltge) &&
			(cellVoltageAndCurrent.CC2_Current >= DISCHARGE_CURRENT_THRESHOLD) && (cellVoltageAndCurrent.CC2_Current <= CHARGE_CURRENT_THRESHOLD) &&
			(autoAddressNodeData.nodeSummary.max_BAT_Current >= DISCHARGE_CURRENT_THRESHOLD) && (autoAddressNodeData.nodeSummary.max_BAT_Current <= CHARGE_CURRENT_THRESHOLD) && (chargeRelatedFaultStatus == 0))
		{
			NON_CAN_ChargerAllowAccumulator += (NON_CAN_ChargerAllowAccumulator == -1) ? 1 : loopSpeed;
		}
		else if((cellVoltageAndCurrent.stackVoltage <= autoAddressNodeData.nodeSummary.max_BAT_Voltge) &&
			(cellVoltageAndCurrent.CC2_Current >= DISCHARGE_CURRENT_THRESHOLD) && (cellVoltageAndCurrent.CC2_Current <= CHARGE_CURRENT_THRESHOLD) &&
			(autoAddressNodeData.nodeSummary.max_BAT_Current >= CHARGE_CURRENT_THRESHOLD) && (chargeRelatedFaultStatus == 0))
		{
			NON_CAN_ChargerAllowAccumulator += (NON_CAN_ChargerAllowAccumulator == -1) ? 1 : loopSpeed;
		}
		else if((cellVoltageAndCurrent.stackVoltage <= autoAddressNodeData.nodeSummary.max_BAT_Voltge) && (autoAddressNodeData.nodeSummary.CMOS_FlagSummary == 1) &&
			(cellVoltageAndCurrent.PACK_PinVoltage > autoAddressNodeData.nodeSummary.max_BAT_Voltge) && (chargeRelatedFaultStatus == 0))
		{
			NON_CAN_ChargerAllowAccumulator += (NON_CAN_ChargerAllowAccumulator == -1) ? 1 : loopSpeed;
		}
		else
		{
			NON_CAN_ChargerAllowAccumulator -= (NON_CAN_ChargerAllowAccumulator > loopSpeed) ? loopSpeed : (NON_CAN_ChargerAllowAccumulator + 1);
		}

		if(NON_CAN_ChargerAllowAccumulator >= NON_CAN_CHARGE_ALLOW_DURATION)
		{
			NON_CAN_ChargerAllowFlag = 1;
			NON_CAN_ChargerAllowAccumulator = -1;
			NON_CAN_ChargerRestrictAccumulator = -1;
		}
	}
	else if(NON_CAN_ChargerAllowFlag == 1)
	{
		if(chargeRelatedFaultStatus == 1)
		{
			NON_CAN_ChargerAllowFlag = 0;
			NON_CAN_ChargerAllowAccumulator = -1;
			NON_CAN_ChargerRestrictAccumulator = -1;
		}
		else if((cellVoltageAndCurrent.CC2_Current <= DISCHARGE_CURRENT_THRESHOLD) && (cellVoltageAndCurrent.stackVoltage < autoAddressNodeData.nodeSummary.max_BAT_Voltge))
		{
			NON_CAN_ChargerRestrictAccumulator += (NON_CAN_ChargerRestrictAccumulator == -1) ? 1 : loopSpeed;

			if(NON_CAN_ChargerRestrictAccumulator >= NON_CAN_CHARGE_RESTRICT_DURATION)
			{
				NON_CAN_ChargerAllowFlag = 0;
				NON_CAN_ChargerAllowAccumulator = -1;
				NON_CAN_ChargerRestrictAccumulator = -1;
			}
		}
//		else if((cellVoltageAndCurrent.stackVoltage <= autoAddressNodeData.nodeSummary.max_BAT_Voltge) && (cellVoltageAndCurrent.CC2_Current >= CHARGE_CURRENT_THRESHOLD) && (autoAddressNodeData.nodeSummary.min_BAT_Current <= DISCHARGE_CURRENT_THRESHOLD))
//		{
//			NON_CAN_ChargerRestrictAccumulator += (NON_CAN_ChargerRestrictAccumulator == -1) ? 1 : loopSpeed;
//
//			if(NON_CAN_ChargerRestrictAccumulator >= 2000)
//			{
//				NON_CAN_ChargerAllowFlag = 0;
//				NON_CAN_ChargerAllowAccumulator = -1;
//				NON_CAN_ChargerRestrictAccumulator = -1;
//			}
//		}
		else if((cellVoltageAndCurrent.stackVoltage <= autoAddressNodeData.nodeSummary.max_BAT_Voltge) && (cellVoltageAndCurrent.CC2_Current == 0) && (autoAddressNodeData.nodeSummary.max_BAT_Current == 0) && (autoAddressNodeData.nodeSummary.min_BAT_Current == 0))
		{
			NON_CAN_ChargerRestrictAccumulator += (NON_CAN_ChargerRestrictAccumulator == -1) ? 1 : loopSpeed;

			if(NON_CAN_ChargerRestrictAccumulator >= NON_CAN_CHARGE_RESTRICT_DURATION)
			{
				NON_CAN_ChargerAllowFlag = 0;
				NON_CAN_ChargerAllowAccumulator = -1;
				NON_CAN_ChargerRestrictAccumulator = -1;
			}
		}
	}
}
/*******************Auto Addressing Section End********************/
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/
#endif
