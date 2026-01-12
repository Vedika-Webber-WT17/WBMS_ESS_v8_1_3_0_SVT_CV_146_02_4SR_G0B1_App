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

#define NON_CAN_CHARGE_ALLOW_DURATION			5000		/*mSec*/
#define NON_CAN_CHARGE_RESTRICT_DURATION		5000		/*mSec*/

volatile uint8_t NON_CAN_ChargerAllowFlag = 1;

/*******************Auto Addressing Section Start********************/
volatile int32_t parallelNodeMaxVoltge;
volatile int32_t parallelNodeMinVoltge;
volatile int32_t parallelNodeMaxCurrent;
volatile int32_t parallelNodeMinCurrent;
volatile uint8_t parallelNode_CMOS_Flag;
volatile uint8_t parallelNode_DMOS_Flag;

volatile int32_t parallelNodeVoltge;
volatile int32_t parallelNodeCurrent;
volatile int32_t parallelNodeCapacity;
volatile uint8_t parallelNode_SOC;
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

void BMS_NodeDataSummary(void)
{
	if(autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED)
	{
		parallelNodeMaxVoltge 	= 0;
		parallelNodeMinVoltge 	= autoAddressUnassigned_Rx_Data.node_BAT_Voltage[0];

		parallelNodeMaxCurrent 	= autoAddressUnassigned_Rx_Data.nodeCurrent[0];
		parallelNodeMinCurrent 	= autoAddressUnassigned_Rx_Data.nodeCurrent[0];

		parallelNode_CMOS_Flag 	= 0;
		parallelNode_DMOS_Flag 	= 0;

		parallelNodeVoltge 		= 0;
		parallelNodeCurrent 	= 0;
		parallelNodeCapacity	= 0;
		parallelNode_SOC		= 0;

		for(volatile uint8_t counter = 0; counter < AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT; counter++)
		{
			if(autoAddressUnassigned_Rx_Data.nodeConnectionFlag[counter] == 0x1)
			{
				if((parallelNodeMaxVoltge < autoAddressUnassigned_Rx_Data.node_BAT_Voltage[counter]) &&
						(autoAddressUnassigned_Rx_Data.node_CMOS_Status[counter] == 1))
				{
					parallelNodeMaxVoltge = autoAddressUnassigned_Rx_Data.node_BAT_Voltage[counter];
				}
				if(parallelNodeMinVoltge > autoAddressUnassigned_Rx_Data.node_BAT_Voltage[counter])
				{
					parallelNodeMinVoltge = autoAddressUnassigned_Rx_Data.node_BAT_Voltage[counter];
				}

				if(parallelNodeMaxCurrent < autoAddressUnassigned_Rx_Data.nodeCurrent[counter])
				{
					parallelNodeMaxCurrent = autoAddressUnassigned_Rx_Data.nodeCurrent[counter];
				}
				if(parallelNodeMinCurrent > autoAddressUnassigned_Rx_Data.nodeCurrent[counter])
				{
					parallelNodeMinCurrent = autoAddressUnassigned_Rx_Data.nodeCurrent[counter];
				}

				parallelNodeVoltge 		+= autoAddressUnassigned_Rx_Data.node_BAT_Voltage[counter];
				parallelNodeCurrent 	+= autoAddressUnassigned_Rx_Data.nodeCurrent[counter];
				parallelNodeCapacity 	+= autoAddressUnassigned_Rx_Data.nodeCapacity[counter];
				parallelNode_SOC 		+= autoAddressUnassigned_Rx_Data.node_SOC[counter];
			}

			parallelNode_CMOS_Flag |= autoAddressUnassigned_Rx_Data.node_CMOS_Status[counter];
			parallelNode_DMOS_Flag |= autoAddressUnassigned_Rx_Data.node_DMOS_Status[counter];

		}

		parallelNodeVoltge 		= (parallelNodeVoltge + cellVoltageAndCurrent.stackVoltage) / (autoAddressUnassigned_Rx_Data.nodeCount + 1);
		parallelNodeCurrent 	= (parallelNodeCurrent + cellVoltageAndCurrent.CC2_Current) / (autoAddressUnassigned_Rx_Data.nodeCount + 1);
		parallelNodeCapacity 	= (parallelNodeCapacity + controllerAccumulatedCharge) / (autoAddressUnassigned_Rx_Data.nodeCount + 1);
		parallelNode_SOC 		= (parallelNode_SOC + SOC_ChargePercentage) / (autoAddressUnassigned_Rx_Data.nodeCount + 1);
	}
	else
	{
		parallelNodeMaxVoltge = 0;
		parallelNodeMinVoltge = 0;

		parallelNodeMaxCurrent = 0;
		parallelNodeMinCurrent = 0;

		parallelNode_CMOS_Flag = 0;
		parallelNode_DMOS_Flag = 0;

		parallelNodeVoltge 		= cellVoltageAndCurrent.stackVoltage;
		parallelNodeCurrent 	= cellVoltageAndCurrent.CC2_Current;
		parallelNodeCapacity 	= controllerAccumulatedCharge;
		parallelNode_SOC 		= SOC_ChargePercentage;
	}
}

void NON_CAN_ChargerLogicAnalysis(int32_t loopSpeed)
{
	BMS_NodeDataSummary();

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
		if((cellVoltageAndCurrent.stackVoltage >= parallelNodeMaxVoltge) &&
			(cellVoltageAndCurrent.CC2_Current >= DISCHARGE_CURRENT_THRESHOLD) && (cellVoltageAndCurrent.CC2_Current <= CHARGE_CURRENT_THRESHOLD) &&
			(parallelNodeMaxCurrent >= DISCHARGE_CURRENT_THRESHOLD) && (parallelNodeMaxCurrent <= CHARGE_CURRENT_THRESHOLD) && (chargeRelatedFaultStatus == 0))
		{
			NON_CAN_ChargerAllowAccumulator += (NON_CAN_ChargerAllowAccumulator == -1) ? 1 : loopSpeed;
		}
		else if((cellVoltageAndCurrent.stackVoltage <= parallelNodeMaxVoltge) &&
			(cellVoltageAndCurrent.CC2_Current >= DISCHARGE_CURRENT_THRESHOLD) && (cellVoltageAndCurrent.CC2_Current <= CHARGE_CURRENT_THRESHOLD) &&
			(parallelNodeMaxCurrent >= CHARGE_CURRENT_THRESHOLD) && (chargeRelatedFaultStatus == 0))
		{
			NON_CAN_ChargerAllowAccumulator += (NON_CAN_ChargerAllowAccumulator == -1) ? 1 : loopSpeed;
		}
		else if((cellVoltageAndCurrent.stackVoltage <= parallelNodeMaxVoltge) && (parallelNode_CMOS_Flag == 1) &&
			(cellVoltageAndCurrent.PACK_PinVoltage > parallelNodeMaxVoltge) && (chargeRelatedFaultStatus == 0))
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
		else if((cellVoltageAndCurrent.CC2_Current <= DISCHARGE_CURRENT_THRESHOLD) && (cellVoltageAndCurrent.stackVoltage < parallelNodeMaxVoltge))
		{
			NON_CAN_ChargerRestrictAccumulator += (NON_CAN_ChargerRestrictAccumulator == -1) ? 1 : loopSpeed;

			if(NON_CAN_ChargerRestrictAccumulator >= NON_CAN_CHARGE_RESTRICT_DURATION)
			{
				NON_CAN_ChargerAllowFlag = 0;
				NON_CAN_ChargerAllowAccumulator = -1;
				NON_CAN_ChargerRestrictAccumulator = -1;
			}
		}
//		else if((cellVoltageAndCurrent.stackVoltage <= parallelNodeMaxVoltge) && (cellVoltageAndCurrent.CC2_Current >= CHARGE_CURRENT_THRESHOLD) && (parallelNodeMinCurrent <= DISCHARGE_CURRENT_THRESHOLD))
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
		else if((cellVoltageAndCurrent.stackVoltage <= parallelNodeMaxVoltge) && (cellVoltageAndCurrent.CC2_Current == 0) && (parallelNodeMaxCurrent == 0) && (parallelNodeMinCurrent == 0))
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

