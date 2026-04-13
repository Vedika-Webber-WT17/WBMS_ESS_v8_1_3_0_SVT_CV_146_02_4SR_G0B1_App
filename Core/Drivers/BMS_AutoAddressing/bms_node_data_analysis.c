/*
 * bms_node_data_analysis.c
 *
 *  Created on: Jan 21, 2026
 *      Author: DELL
 */

#include "main.h"
#include "wec_std_library.h"

#include "bms_config.h"
#include "board_defines.h"

#include "bq769xx.h"
#include "bms_auto_addressing.h"

#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
volatile Struct_Auto_Address_Generic_CAN_Data autoAddressGeneric_CAN_Data =
	{
			.dataAnalysisTimeout = -1
	};

volatile uint32_t highVolt_BMS_SerialNumber;
volatile uint8_t highVolt_BMS_SerialNumberFlag;
volatile uint8_t broadcast_ID_Enable;

/*Extern section start*/
extern volatile Struct_Auto_Address_Unassigned_Rx_Data autoAddressUnassigned_Rx_Data;
extern volatile Struct_Auto_Address_Node_Data	autoAddressNodeData;
extern volatile Struct_BMS_CellVolt_And_Current cellVoltageAndCurrent;
extern volatile int32_t controllerAccumulatedCharge;
extern volatile int16_t SOC_ChargePercentage;

extern volatile uint8_t IgnitionKeyStatus;
extern volatile uint8_t chargerDetectionFlag;
extern volatile uint8_t CAN_IgnitionKeySignal;
extern volatile uint8_t ignitionControlSignalSource;
extern volatile uint8_t CAN_ChargeDetectSignal;
extern volatile uint8_t chargeControlSignalSource;
extern volatile uint8_t CAN_Based_ShutdownCommandFlag;
extern volatile uint32_t user_BMS_SerialNumber;
/*Extern section end*/

/*Function section start*/
static void checkAndUpdateData(Struct_Auto_Address_CAN_Data_Buffer CAN_Data)
{
	uint8_t nodeIndex = 0;
	uint16_t temp_BMS_Address;

	/*In the structured data, logic is responsible to find the node index location to store data in respective position.
	 * 0th index: is for master i.e. 0x1A ID (Master stores the data from index 0 but slave stores another slave data from index 1, as oth is fixed for master data)
	 * 1th index: is for slave 1, i.e. 0x01 ID
	 * 2nd index: is for slave 1, i.e. 0x02 ID & so on.*/
	temp_BMS_Address = (CAN_Data.CAN_ID >> 12) & 0xFF;

	if((autoAddressNodeData.masterNodeFlag == 1) && (temp_BMS_Address > 0) && (temp_BMS_Address <= AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT))
	{
		nodeIndex = temp_BMS_Address - 1;
	}
	else if((autoAddressNodeData.masterNodeFlag == 0) && (temp_BMS_Address > 0) && (temp_BMS_Address <= AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT))
	{
		nodeIndex = temp_BMS_Address;
	}
	else if((autoAddressNodeData.masterNodeFlag == 0) && (autoAddressNodeData.autoAddressSlaveFlag == 1) && (temp_BMS_Address == 0x1A))
	{
		nodeIndex = 0;
	}
	/*****************/

	/*********Data filtering section start********/
	if((CAN_Data.CAN_ID & 0xFFF00FFF) == 0x180002F0)
	{
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].availableCapacity = (((int32_t)CAN_Data.data[7] << 24) | ((int32_t)CAN_Data.data[6] << 16) |
																				((int32_t)CAN_Data.data[5] << 8) | (int32_t)CAN_Data.data[4]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].BMS_SerialNumber = (((int32_t)CAN_Data.data[3] << 24) | ((int32_t)CAN_Data.data[2] << 16) |
																				((int32_t)CAN_Data.data[1] << 8) | (int32_t)CAN_Data.data[0]);
	}
	else if((CAN_Data.CAN_ID & 0xFFF00FFF) == 0x180002F1)
	{
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].BAT_Voltage 	= (((uint32_t)CAN_Data.data[1] << 8) | (uint32_t)CAN_Data.data[0]) * 10;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].current 		= (((uint32_t)CAN_Data.data[5] << 24) | ((uint32_t)CAN_Data.data[4] << 16) |
																			((uint32_t)CAN_Data.data[3] << 8) | (uint32_t)CAN_Data.data[2]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].SOC 			= CAN_Data.data[7];

	}
	else if((CAN_Data.CAN_ID & 0xFFF00FFF) == 0x180002F2)	/*0x1801A1F2*/
	{
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].maxCellVoltage 		= (((int16_t)CAN_Data.data[1] << 8) | (int16_t)CAN_Data.data[0]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].minCellVoltage 		= (((int16_t)CAN_Data.data[3] << 8) | (int16_t)CAN_Data.data[2]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].maxCellTemperature 	= CAN_Data.data[4];
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].minCellTemperature 	= CAN_Data.data[5];
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].AFE_Temperature 		= CAN_Data.data[6];
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].MOSFET_Temperature 	= CAN_Data.data[7];
	}
	else if((CAN_Data.CAN_ID & 0xFFF00FFF) == 0x180002F3)	/*0x1801A1F3*/
	{
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].CMOS_Status 				= (CAN_Data.data[0] >> 0) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].DMOS_Status 				= (CAN_Data.data[0] >> 1) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].ignitionKeyStatus 		= (CAN_Data.data[0] >> 2) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].chargeDetectStatus 		= (CAN_Data.data[0] >> 3) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].chargeTerminationStatus 	= (CAN_Data.data[0] >> 4) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultStatus 		= (CAN_Data.data[3] >> 2) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].permanentFaultStatus 		= (CAN_Data.data[3] >> 3) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits 			= (((int16_t)CAN_Data.data[5] << 8) | (int16_t)CAN_Data.data[4]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].permanentFaultBits 		= (((int16_t)CAN_Data.data[7] << 8) | (int16_t)CAN_Data.data[6]);

		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.COV_Fault 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 0) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.CUV_Fault 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 1) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.POV_Fault 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 2) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.PUV_Fault 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 3) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.OCC_Fault 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 4) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.OCD_Fault 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 5) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.SCD_Fault 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 6) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.OTC_Fault 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 7) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.OTD_Fault 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 8) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.OTF_Fault 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 9) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.OTINT_Fault 	= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 10) & 0x1;

		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.UTC_Fault 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 11) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.UTD_Fault 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 12) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.UTF_Fault 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 14) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.reverseCurrentFault = (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].safetyFaultBits >> 15) & 0x1;

		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.CFETF_PF 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].permanentFaultBits >> 0) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.DFETF_PF 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].permanentFaultBits >> 1) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.SOV_PF 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].permanentFaultBits >> 2) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.SUV_PF 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].permanentFaultBits >> 3) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.SCDL_PF 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].permanentFaultBits >> 5) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].nodeFaults.OCDL_PF 		= (autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].permanentFaultBits >> 6) & 0x1;

		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].thermalRunawayFlag 		= (CAN_Data.data[3] >> 0) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].highTemperatureFlag 		= (CAN_Data.data[3] >> 1) & 0x1;
	}
	else if((CAN_Data.CAN_ID & 0xFFF00FFF) == 0x180002F4)
	{
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[0]	= (((int16_t)CAN_Data.data[1] << 8) | (int16_t)CAN_Data.data[0]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[1]	= (((int16_t)CAN_Data.data[3] << 8) | (int16_t)CAN_Data.data[2]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[2]	= (((int16_t)CAN_Data.data[5] << 8) | (int16_t)CAN_Data.data[4]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[3]	= (((int16_t)CAN_Data.data[7] << 8) | (int16_t)CAN_Data.data[6]);
	}
	else if((CAN_Data.CAN_ID & 0xFFF00FFF) == 0x180002F5)
	{
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[4]	= (((int16_t)CAN_Data.data[1] << 8) | (int16_t)CAN_Data.data[0]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[5]	= (((int16_t)CAN_Data.data[3] << 8) | (int16_t)CAN_Data.data[2]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[6]	= (((int16_t)CAN_Data.data[5] << 8) | (int16_t)CAN_Data.data[4]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[7]	= (((int16_t)CAN_Data.data[7] << 8) | (int16_t)CAN_Data.data[6]);
	}
	else if((CAN_Data.CAN_ID & 0xFFF00FFF) == 0x180002F6)
	{
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[8]	= (((int16_t)CAN_Data.data[1] << 8) | (int16_t)CAN_Data.data[0]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[9]	= (((int16_t)CAN_Data.data[3] << 8) | (int16_t)CAN_Data.data[2]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[10]	= (((int16_t)CAN_Data.data[5] << 8) | (int16_t)CAN_Data.data[4]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[11]	= (((int16_t)CAN_Data.data[7] << 8) | (int16_t)CAN_Data.data[6]);
	}
	else if((CAN_Data.CAN_ID & 0xFFF00FFF) == 0x180002F7)
	{
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[12]	= (((int16_t)CAN_Data.data[1] << 8) | (int16_t)CAN_Data.data[0]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[13]	= (((int16_t)CAN_Data.data[3] << 8) | (int16_t)CAN_Data.data[2]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[14]	= (((int16_t)CAN_Data.data[5] << 8) | (int16_t)CAN_Data.data[4]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellVoltages[15]	= (((int16_t)CAN_Data.data[7] << 8) | (int16_t)CAN_Data.data[6]);
	}
	else if((CAN_Data.CAN_ID & 0xFFF00FFF) == 0x180002F8)
	{
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellTemperatureSensor[0]	= CAN_Data.data[0];
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellTemperatureSensor[1]	= CAN_Data.data[1];
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellTemperatureSensor[2]	= CAN_Data.data[2];
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellTemperatureSensor[3]	= CAN_Data.data[3];
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellTemperatureSensor[4]	= CAN_Data.data[4];
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellTemperatureSensor[5]	= CAN_Data.data[5];
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].balancingFlag				= (((uint16_t)CAN_Data.data[7] << 8) | (uint16_t)CAN_Data.data[6]);
	}
	else if((CAN_Data.CAN_ID & 0xFFF00FFF) == 0x180002F9)
	{
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].CV_Client_ID			= (((uint16_t)CAN_Data.data[1] << 8) | (uint16_t)CAN_Data.data[0]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].CV_Series				= CAN_Data.data[2];
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].CV_Updates			= (((uint16_t)CAN_Data.data[4] << 8) | (uint16_t)CAN_Data.data[3]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].CV_ConfigModifyCount	= CAN_Data.data[5];
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].CV_MinorUpdates		= CAN_Data.data[6];
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].numberCellsInSeries	= CAN_Data.data[7];
	}
	else if((CAN_Data.CAN_ID & 0xFFF00FFF) == 0x180002FA)
	{
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].restartCount			= (((uint16_t)CAN_Data.data[1] << 8) | (uint16_t)CAN_Data.data[0]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].BMS_Uptime			= (((int32_t)CAN_Data.data[5] << 24) | ((int32_t)CAN_Data.data[4] << 16) |
																						((int32_t)CAN_Data.data[3] << 8) | (int32_t)CAN_Data.data[2]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].averageCellVoltage	= (((int16_t)CAN_Data.data[7] << 8) | (int16_t)CAN_Data.data[6]);
	}
	else if((CAN_Data.CAN_ID & 0xFFF00FFF) == 0x180002FB)
	{
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cycleCount			= (((uint16_t)CAN_Data.data[1] << 8) | (uint16_t)CAN_Data.data[0]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].PCHGFET_AllowFlag 	= (CAN_Data.data[2] >> 0) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].dutyLimitFlag 		= (CAN_Data.data[2] >> 1) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].cellBalancingTimeout 	= (CAN_Data.data[2] >> 2) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].sleepStatus 			= (CAN_Data.data[2] >> 3) & 0x1;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].systemState 			= (CAN_Data.data[2] >> 4) & 0x3;
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].PCHG_DutyCycle		= CAN_Data.data[3];
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].PCHG_StateHoldAccumulator			= (((uint16_t)CAN_Data.data[5] << 8) | (uint16_t)CAN_Data.data[4]);
		autoAddressUnassigned_Rx_Data.nodeData[nodeIndex].SOH					= CAN_Data.data[6];
	}
	else if(CAN_Data.CAN_ID == 0x18100002U)
	{
		if(CAN_Data.data[0] == 2)
		{
			highVolt_BMS_SerialNumber = (((uint32_t)CAN_Data.data[7] << 24) | ((uint32_t)CAN_Data.data[6] << 16) | ((uint32_t)CAN_Data.data[5] << 8) | (uint32_t)CAN_Data.data[4]);

			if(highVolt_BMS_SerialNumber <= AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT)
			{
				highVolt_BMS_SerialNumberFlag = 1;
			}
		}
	}
	else if(CAN_Data.CAN_ID == 0x18010B79)
	{
		if(highVolt_BMS_SerialNumber != 0)
		{
			if((CAN_Data.data[4] == highVolt_BMS_SerialNumber) || (CAN_Data.data[4] == 0/*For all node*/))
			{
				broadcast_ID_Enable		= (CAN_Data.data[0] >> 0) & 0x1;
			}
		}
		else
		{
			if((CAN_Data.data[4] == user_BMS_SerialNumber) || (CAN_Data.data[4] == 0/*For all node*/))
			{
				broadcast_ID_Enable		= (CAN_Data.data[0] >> 0) & 0x1;
			}
		}

		/*Ignition Control*/
		if((CAN_Data.data[1] & 0x1) == 1)
		{
			ignitionControlSignalSource 		= SIGNAL_FROM_CAN_COMMAND;

			CAN_IgnitionKeySignal 				= (CAN_Data.data[1] >> 1) & 0x01;

#if (IGITION_ASSERT_ENABLE_FEATURE == FEATURE_ENABLE)
			IgnitionKeyStatus = (ignitionControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? !IGNITION_1_Get() : CAN_IgnitionKeySignal;
#else
			IgnitionKeyStatus = (ignitionControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? IGNITION_1_Get() : CAN_IgnitionKeySignal;
#endif	/*SIGNAL_CONTROL_THROUGH_SERIAL*/
		}

		/*Charge detect control*/
		if((CAN_Data.data[1] & 0x1) == 1)
		{
			chargeControlSignalSource 		= SIGNAL_FROM_CAN_COMMAND;
			CAN_ChargeDetectSignal 			= (CAN_Data.data[1] >> 2) & 0x01;

#if (IGITION_ASSERT_ENABLE_FEATURE == FEATURE_ENABLE)
			chargerDetectionFlag = (chargeControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? !CHG_DETECT_Get() : CAN_ChargeDetectSignal;
#else
			chargerDetectionFlag = (chargeControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? CHG_DETECT_Get() : CAN_ChargeDetectSignal;
#endif	/*SIGNAL_CONTROL_THROUGH_SERIAL*/
		}

		if(((CAN_Data.data[0] >> 2) & 0x1))
		{
			CAN_Based_ShutdownCommandFlag = 1;
		}
	}
	/*********Data filtering section end********/

	return;
}

static void updateNodeDataSummary(void)
{
	if(autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED)
	{
		/*Initialization of all data*/
		autoAddressNodeData.nodeSummary.max_BAT_Voltge 			= autoAddressUnassigned_Rx_Data.nodeData[0].BAT_Voltage;
		autoAddressNodeData.nodeSummary.min_BAT_Voltge 			= autoAddressUnassigned_Rx_Data.nodeData[0].BAT_Voltage;
		autoAddressNodeData.nodeSummary.max_BAT_Current 		= autoAddressUnassigned_Rx_Data.nodeData[0].current;
		autoAddressNodeData.nodeSummary.min_BAT_Current 		= autoAddressUnassigned_Rx_Data.nodeData[0].current;
		autoAddressNodeData.nodeSummary.maxCellVoltage			= autoAddressUnassigned_Rx_Data.nodeData[0].maxCellVoltage;
		autoAddressNodeData.nodeSummary.minCellVoltage			= autoAddressUnassigned_Rx_Data.nodeData[0].minCellVoltage;
		autoAddressNodeData.nodeSummary.chargeTerminationSummary = autoAddressUnassigned_Rx_Data.nodeData[0].chargeTerminationStatus;
		autoAddressNodeData.nodeSummary.max_AFE_Temperature		= 0;
		autoAddressNodeData.nodeSummary.max_MOSFET_Temperature	= 0;
		autoAddressNodeData.nodeSummary.CMOS_FlagSummary 		= 0;
		autoAddressNodeData.nodeSummary.DMOS_FlagSummary 		= 0;
		autoAddressNodeData.nodeSummary.allNodeSafetyFault		= autoAddressUnassigned_Rx_Data.nodeData[0].safetyFaultStatus;
		autoAddressNodeData.nodeSummary.anyNodepermanentFault	= 0;
		autoAddressNodeData.nodeSummary.maxCellTemperature		= autoAddressUnassigned_Rx_Data.nodeData[0].maxCellTemperature;
		autoAddressNodeData.nodeSummary.minCellTemperature		= autoAddressUnassigned_Rx_Data.nodeData[0].minCellTemperature;

		autoAddressNodeData.nodeSummary.average_BAT_Voltge		= 0;
		autoAddressNodeData.nodeSummary.sum_BAT_Current  	= 0;
		autoAddressNodeData.nodeSummary.averageCapacity			= 0;
		autoAddressNodeData.nodeSummary.average_SOC				= 0;

		/*default set to 1 (apart from PF faults), as it will be bitwise '&' with each node fault*/
		WEC_STD_Library_memset((void *)&autoAddressNodeData.nodeSummary.faults, 1, sizeof(autoAddressNodeData.nodeSummary.faults));
		autoAddressNodeData.nodeSummary.faults.CFETF_PF			= 0;
		autoAddressNodeData.nodeSummary.faults.DFETF_PF			= 0;
		autoAddressNodeData.nodeSummary.faults.SOV_PF			= 0;
		autoAddressNodeData.nodeSummary.faults.SUV_PF			= 0;
		autoAddressNodeData.nodeSummary.faults.SCDL_PF			= 0;
		autoAddressNodeData.nodeSummary.faults.OCDL_PF			= 0;
		autoAddressNodeData.nodeSummary.faults.OCDL_Fault		= 0;
		autoAddressNodeData.nodeSummary.faults.SCDL_Fault		= 0;
		autoAddressNodeData.nodeSummary.faults.UTINT_Fault		= 0;

		for(volatile uint8_t counter = 0; counter < AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT; counter++)
		{
			if(autoAddressUnassigned_Rx_Data.nodeConnectionFlag[counter] == 0x1)
			{
				/*Max & min BAT voltage*/
				if((autoAddressNodeData.nodeSummary.max_BAT_Voltge < autoAddressUnassigned_Rx_Data.nodeData[counter].BAT_Voltage) &&
						(autoAddressUnassigned_Rx_Data.nodeData[counter].CMOS_Status == 1))
				{
					autoAddressNodeData.nodeSummary.max_BAT_Voltge = autoAddressUnassigned_Rx_Data.nodeData[counter].BAT_Voltage;
				}
				if(autoAddressNodeData.nodeSummary.min_BAT_Voltge > autoAddressUnassigned_Rx_Data.nodeData[counter].BAT_Voltage)
				{
					autoAddressNodeData.nodeSummary.min_BAT_Voltge = autoAddressUnassigned_Rx_Data.nodeData[counter].BAT_Voltage;
				}

				/*Max & min BAT current*/
				if(autoAddressNodeData.nodeSummary.max_BAT_Current < autoAddressUnassigned_Rx_Data.nodeData[counter].current)
				{
					autoAddressNodeData.nodeSummary.max_BAT_Current = autoAddressUnassigned_Rx_Data.nodeData[counter].current;
				}
				if(autoAddressNodeData.nodeSummary.min_BAT_Current > autoAddressUnassigned_Rx_Data.nodeData[counter].current)
				{
					autoAddressNodeData.nodeSummary.min_BAT_Current = autoAddressUnassigned_Rx_Data.nodeData[counter].current;
				}

				/*Max & min cell voltage*/
				if(autoAddressNodeData.nodeSummary.maxCellVoltage < autoAddressUnassigned_Rx_Data.nodeData[counter].maxCellVoltage)
				{
					autoAddressNodeData.nodeSummary.maxCellVoltage = autoAddressUnassigned_Rx_Data.nodeData[counter].maxCellVoltage;
				}
				if(autoAddressNodeData.nodeSummary.minCellVoltage > autoAddressUnassigned_Rx_Data.nodeData[counter].minCellVoltage)
				{
					autoAddressNodeData.nodeSummary.minCellVoltage = autoAddressUnassigned_Rx_Data.nodeData[counter].minCellVoltage;
				}

				/*Max & min cell Temperature*/
				if(autoAddressNodeData.nodeSummary.maxCellTemperature < autoAddressUnassigned_Rx_Data.nodeData[counter].maxCellTemperature)
				{
					autoAddressNodeData.nodeSummary.maxCellTemperature = autoAddressUnassigned_Rx_Data.nodeData[counter].maxCellTemperature;
				}
				if(autoAddressNodeData.nodeSummary.minCellTemperature > autoAddressUnassigned_Rx_Data.nodeData[counter].minCellTemperature)
				{
					autoAddressNodeData.nodeSummary.minCellTemperature = autoAddressUnassigned_Rx_Data.nodeData[counter].minCellTemperature;
				}

				/*Max AFE & MOSFET temperature*/
				if(autoAddressNodeData.nodeSummary.max_AFE_Temperature < autoAddressUnassigned_Rx_Data.nodeData[counter].AFE_Temperature)
				{
					autoAddressNodeData.nodeSummary.max_AFE_Temperature = autoAddressUnassigned_Rx_Data.nodeData[counter].AFE_Temperature;
				}
				if(autoAddressNodeData.nodeSummary.max_MOSFET_Temperature < autoAddressUnassigned_Rx_Data.nodeData[counter].MOSFET_Temperature)
				{
					autoAddressNodeData.nodeSummary.max_MOSFET_Temperature = autoAddressUnassigned_Rx_Data.nodeData[counter].MOSFET_Temperature;
				}

				autoAddressNodeData.nodeSummary.chargeTerminationSummary &= autoAddressUnassigned_Rx_Data.nodeData[counter].chargeTerminationStatus;

				/*Average voltage, current, SOC & capacity*/
				autoAddressNodeData.nodeSummary.average_BAT_Voltge 		+= autoAddressUnassigned_Rx_Data.nodeData[counter].BAT_Voltage;
				autoAddressNodeData.nodeSummary.sum_BAT_Current 	+= autoAddressUnassigned_Rx_Data.nodeData[counter].current;
				autoAddressNodeData.nodeSummary.averageCapacity 		+= autoAddressUnassigned_Rx_Data.nodeData[counter].availableCapacity;
				autoAddressNodeData.nodeSummary.average_SOC 			+= autoAddressUnassigned_Rx_Data.nodeData[counter].SOC;

				/*Logic below will check if any node has CMOS or DMOS ON*/
				autoAddressNodeData.nodeSummary.CMOS_FlagSummary 		|= autoAddressUnassigned_Rx_Data.nodeData[counter].CMOS_Status;
				autoAddressNodeData.nodeSummary.DMOS_FlagSummary 		|= autoAddressUnassigned_Rx_Data.nodeData[counter].DMOS_Status;

				autoAddressNodeData.nodeSummary.allNodeSafetyFault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].safetyFaultStatus;
				autoAddressNodeData.nodeSummary.anyNodepermanentFault	|= autoAddressUnassigned_Rx_Data.nodeData[counter].permanentFaultStatus;

				autoAddressNodeData.nodeSummary.faults.COV_Fault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.COV_Fault;
				autoAddressNodeData.nodeSummary.faults.CUV_Fault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.CUV_Fault;
				autoAddressNodeData.nodeSummary.faults.POV_Fault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.POV_Fault;
				autoAddressNodeData.nodeSummary.faults.PUV_Fault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.PUV_Fault;
				autoAddressNodeData.nodeSummary.faults.OCC_Fault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.OCC_Fault;
				autoAddressNodeData.nodeSummary.faults.OCD_Fault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.OCD_Fault;
				autoAddressNodeData.nodeSummary.faults.SCD_Fault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.SCD_Fault;
				autoAddressNodeData.nodeSummary.faults.OTC_Fault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.OTC_Fault;
				autoAddressNodeData.nodeSummary.faults.OTD_Fault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.OTD_Fault;
				autoAddressNodeData.nodeSummary.faults.OTF_Fault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.OTF_Fault;
				autoAddressNodeData.nodeSummary.faults.OTINT_Fault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.OTINT_Fault;
				autoAddressNodeData.nodeSummary.faults.UTC_Fault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.UTC_Fault;
				autoAddressNodeData.nodeSummary.faults.UTD_Fault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.UTD_Fault;
				autoAddressNodeData.nodeSummary.faults.UTF_Fault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.UTF_Fault;
				autoAddressNodeData.nodeSummary.faults.reverseCurrentFault		&= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.reverseCurrentFault;

				autoAddressNodeData.nodeSummary.faults.CFETF_PF			|= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.CFETF_PF;
				autoAddressNodeData.nodeSummary.faults.DFETF_PF			|= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.DFETF_PF;
				autoAddressNodeData.nodeSummary.faults.SOV_PF			|= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.SOV_PF;
				autoAddressNodeData.nodeSummary.faults.SUV_PF			|= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.SUV_PF;
				autoAddressNodeData.nodeSummary.faults.SCDL_PF			|= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.SCDL_PF;
				autoAddressNodeData.nodeSummary.faults.OCDL_PF			|= autoAddressUnassigned_Rx_Data.nodeData[counter].nodeFaults.OCDL_PF;
			}
		}

		/*Average voltage, current, SOC & capacity*/
		autoAddressNodeData.nodeSummary.average_BAT_Voltge 		= (autoAddressNodeData.nodeSummary.average_BAT_Voltge + cellVoltageAndCurrent.stackVoltage) / (autoAddressUnassigned_Rx_Data.nodeCount + 1);
		autoAddressNodeData.nodeSummary.sum_BAT_Current 	= (autoAddressNodeData.nodeSummary.sum_BAT_Current + cellVoltageAndCurrent.CC2_Current)/* / (autoAddressUnassigned_Rx_Data.nodeCount + 1)*/;
		autoAddressNodeData.nodeSummary.averageCapacity 		= (autoAddressNodeData.nodeSummary.averageCapacity + controllerAccumulatedCharge) / (autoAddressUnassigned_Rx_Data.nodeCount + 1);
		autoAddressNodeData.nodeSummary.average_SOC 			= (autoAddressNodeData.nodeSummary.average_SOC  + SOC_ChargePercentage) / (autoAddressUnassigned_Rx_Data.nodeCount + 1);
	}
	else
	{
		autoAddressNodeData.nodeSummary.max_BAT_Voltge 			= 0;
		autoAddressNodeData.nodeSummary.min_BAT_Voltge 			= 0;
		autoAddressNodeData.nodeSummary.max_BAT_Current 		= 0;
		autoAddressNodeData.nodeSummary.min_BAT_Current 		= 0;
		autoAddressNodeData.nodeSummary.maxCellVoltage			= 0;
		autoAddressNodeData.nodeSummary.minCellVoltage			= 0;
		autoAddressNodeData.nodeSummary.max_AFE_Temperature		= 0;
		autoAddressNodeData.nodeSummary.max_MOSFET_Temperature	= 0;
		autoAddressNodeData.nodeSummary.CMOS_FlagSummary 		= 0;
		autoAddressNodeData.nodeSummary.DMOS_FlagSummary 		= 0;
		autoAddressNodeData.nodeSummary.allNodeSafetyFault		= 0;
		autoAddressNodeData.nodeSummary.anyNodepermanentFault	= 0;
		autoAddressNodeData.nodeSummary.maxCellTemperature		= 0;
		autoAddressNodeData.nodeSummary.minCellTemperature		= 0;

		WEC_STD_Library_memset((void *)&autoAddressNodeData.nodeSummary.faults, 0, sizeof(autoAddressNodeData.nodeSummary.faults));

		autoAddressNodeData.nodeSummary.average_BAT_Voltge 		= cellVoltageAndCurrent.stackVoltage;
		autoAddressNodeData.nodeSummary.sum_BAT_Current 		= cellVoltageAndCurrent.CC2_Current;
		autoAddressNodeData.nodeSummary.averageCapacity 		= controllerAccumulatedCharge;
		autoAddressNodeData.nodeSummary.average_SOC 			= SOC_ChargePercentage;
	}
}

void analyseGeneric_CAN_Data(int32_t loopSpeed)
{
	autoAddressGeneric_CAN_Data.dataAnalysisTimeout 	= -1;
	autoAddressUnassigned_Rx_Data.dataLockFlag 			= 1;

	if(autoAddressGeneric_CAN_Data.totalDataReceived != 0)
	{
		for(uint16_t count = 0; count <= TOTAL_GENERIC_CAN_DATA_BUFFER_LENGTH; count++)
		{
			checkAndUpdateData((Struct_Auto_Address_CAN_Data_Buffer)autoAddressGeneric_CAN_Data.CAN_DataBuffer[autoAddressGeneric_CAN_Data.transmitDataIndex]);

			autoAddressGeneric_CAN_Data.totalDataReceived -= (autoAddressGeneric_CAN_Data.totalDataReceived > 0) ? 1 : 0;
			(autoAddressGeneric_CAN_Data.transmitDataIndex < (TOTAL_GENERIC_CAN_DATA_BUFFER_LENGTH - 1)) ?
					autoAddressGeneric_CAN_Data.transmitDataIndex++ : (autoAddressGeneric_CAN_Data.transmitDataIndex = 0);

			if((autoAddressGeneric_CAN_Data.totalDataReceived == 0) || (autoAddressGeneric_CAN_Data.dataAnalysisTimeout >= AUTO_ADDRESS_GENERIC_DATA_ANALYSIS_TIMEOUT))
			{
				break;
			}
		}
	}

	autoAddressUnassigned_Rx_Data.dataLockFlag 			= 0;
	autoAddressGeneric_CAN_Data.dataAnalysisTimeout 	= -1;

	updateNodeDataSummary();

	return;
}
/*Function section end*/

#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/
