/*
 * bms_auto_addressing.h
 *
 *  Created on: 16-Jun-2025
 *      Author: DELL
 */

#ifndef DRIVERS_BMS_AUTOADDRESSING_BMS_AUTO_ADDRESSING_H_
#define DRIVERS_BMS_AUTOADDRESSING_BMS_AUTO_ADDRESSING_H_

#include <stdint.h>

#include "bms_config.h"

#define AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT			(20 - 1)		/*As itself is 1 node, so we need to exclude it in counting*/
#define AUTO_ADDRESS_STATE_CHANGE_DURATION			15000		/*In mSec*/

#define TOTAL_GENERIC_CAN_DATA_BUFFER_LENGTH		200			/*In count*/
#define AUTO_ADDRESS_GENERIC_DATA_ANALYSIS_TIMEOUT	50			/*In mSec*/

#ifndef __weak
#define __weak   __attribute__((weak))
#endif /* __weak */



typedef enum
{
	ADDRESSING_INIT,
	ADDRESSING_PROCESS,
	ADDRESSING_COMPLETED
}Enum_Auto_Addressing_State;

typedef struct
{
	uint8_t COV_Fault;
	uint8_t CUV_Fault;
	uint8_t OCD_Fault;
	uint8_t OCDL_Fault;
	uint8_t OCC_Fault;
	uint8_t SCD_Fault;
	uint8_t SCDL_Fault;

	uint8_t OTF_Fault;
	uint8_t UTF_Fault;
	uint8_t OTINT_Fault;
	uint8_t OTD_Fault;
	uint8_t OTC_Fault;
	uint8_t UTINT_Fault;
	uint8_t UTD_Fault;
	uint8_t UTC_Fault;
    uint8_t reverseCurrentFault;

	uint8_t SUV_PF;
	uint8_t SOV_PF;
	uint8_t CFETF_PF;
	uint8_t DFETF_PF;
	uint8_t SCDL_PF;
    uint8_t OCDL_PF;    /*Controller implemented permanent fail*/

    uint8_t POV_Fault;
    uint8_t PUV_Fault;

} Struct_Node_Faults;

typedef struct
{
	int32_t availableCapacity;
	uint32_t BMS_SerialNumber;

	int32_t BAT_Voltage;
	int32_t current;
	uint8_t SOC;

	int16_t maxCellVoltage;
	int16_t minCellVoltage;
	int16_t maxCellTemperature;
	int16_t minCellTemperature;
	int8_t AFE_Temperature;
	int8_t MOSFET_Temperature;

	uint8_t CMOS_Status				: 1;
	uint8_t DMOS_Status				: 1;
	uint8_t ignitionKeyStatus		: 1;
	uint8_t chargeDetectStatus		: 1;
	uint8_t chargeTerminationStatus	: 1;
	uint8_t SD_CardFlag				: 1;
	uint8_t safetyFaultStatus		: 1;
	uint8_t permanentFaultStatus	: 1;
	uint16_t safetyFaultBits;
	uint16_t permanentFaultBits;
	Struct_Node_Faults nodeFaults;
	uint8_t thermalRunawayFlag		: 1;
	uint8_t highTemperatureFlag		: 1;

	int16_t cellVoltages[BMS_MAX_CELL_CAPACITY];

	int8_t cellTemperatureSensor[TOTAL_TEMP_SENSOR - 1];
	uint16_t balancingFlag;

	uint16_t CV_Client_ID;
	uint16_t CV_Updates;
	uint8_t CV_Series;
	uint8_t CV_ConfigModifyCount;
	uint8_t CV_MinorUpdates;
	uint8_t numberCellsInSeries;

	uint32_t BMS_Uptime;
	uint16_t averageCellVoltage;
	uint16_t restartCount;

	uint16_t cycleCount;
	uint8_t SOH;
	uint8_t PCHGFET_AllowFlag		: 1;
	uint8_t dutyLimitFlag			: 1;
	uint8_t cellBalancingTimeout	: 1;
	uint8_t sleepStatus				: 1;
	uint8_t systemState				: 2;
	uint8_t PCHG_DutyCycle;
	int16_t PCHG_StateHoldAccumulator;
}Struct_NodeData;

typedef struct
{
	uint8_t remoteNodeRequestFlag;
	uint32_t tempNodeSerialNumber;

	uint8_t nodeCount;
	uint32_t nodeSerialNumber[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];

	uint8_t nodeConnectionFlag[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];
	int32_t nodeConnectionTimeout[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];

	Struct_NodeData nodeData[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];

	uint32_t autoAddressRequestMasterSerialNumber;
	uint8_t autoAddressRequestFromMasterFlag;
	uint8_t autoAddressRequestFromMasterValue;

	uint32_t autoAddressResponseSlaveSerialNumber;
	uint8_t autoAddressResponseFromSlaveAck;
	uint8_t autoAddressResponseFromSlaveValue;

	uint8_t dataLockFlag;
}Struct_Auto_Address_Unassigned_Rx_Data;

typedef struct
{
	int32_t averageCapacity;

	int32_t max_BAT_Voltge;
	int32_t min_BAT_Voltge;
	int32_t max_BAT_Current;
	int32_t min_BAT_Current;
	int32_t average_BAT_Voltge;
	int32_t sum_BAT_Current;

	int16_t maxCellVoltage;
	int16_t minCellVoltage;
	int32_t averageCellVoltage;

	uint16_t average_SOC;

	uint8_t chargeTerminationSummary;

	int8_t maxCellTemperature;
	int8_t minCellTemperature;
	int8_t max_AFE_Temperature;
	int8_t max_MOSFET_Temperature;

	uint8_t CMOS_FlagSummary;
	uint8_t DMOS_FlagSummary;

	Struct_Node_Faults faults;
	uint8_t allNodeSafetyFault;
	uint8_t anyNodepermanentFault;

	uint8_t thermalRunawayFlag;
	uint8_t highTemperatureFlag;
}Struct_NodeSummary;

typedef struct
{
	Enum_Auto_Addressing_State autoAddressingState;
	int32_t autoAddressingStateChangeAccumulator;

	uint8_t overloadNodeFlag;	/*More than @AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT nodes are detected*/
	uint8_t IdenticalNodeFlag;	/*Similar node is detected*/
	uint8_t masterNodeFlag;		/*If the BMS is considered as master node*/
	int32_t masterNodeAssignAccumulator;
	int32_t masterNodeRemoveAccumulator;

	uint8_t autoAddressSlaveFlag;
	uint8_t autoAddress_ID;

	//uint8_t ID_UpdateRequest[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];
	uint8_t ID_UpdateResponse[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];
	int32_t identicalNodeTimeoutAccumulator;

	uint8_t nodeDetectionFlag;

	Struct_NodeSummary nodeSummary;

}Struct_Auto_Address_Node_Data;

typedef struct
{
	uint32_t CAN_ID;
	uint8_t data[8];
	uint32_t timeStamp;
	uint8_t datalength;
}Struct_Auto_Address_CAN_Data_Buffer;

typedef struct
{
	Struct_Auto_Address_CAN_Data_Buffer  CAN_DataBuffer[TOTAL_GENERIC_CAN_DATA_BUFFER_LENGTH];
	uint16_t totalDataReceived;
	uint16_t receivedDataIndex;
	uint16_t transmitDataIndex;
	int32_t dataAnalysisTimeout;
}Struct_Auto_Address_Generic_CAN_Data;

typedef enum
{
	MASTER_NODE_DATA,
	ROTATIONAL_NODE_DATA,
	SPECIFIC_SLAVE_DATA
}Enum_BMS_Node_Type;

typedef struct
{
	Enum_BMS_Node_Type BMS_NodeType;
	uint32_t slaveNumber;
}Struct_BMS_Node_Data;

__weak void sendNodeChangeRequest(uint32_t BMS_Node_ID, uint8_t assigned_ID);
__weak void sendNodeChangeResponse(uint32_t BMS_Node_ID, uint8_t requested_ID, uint8_t response);

uint8_t BMS_InitialNodeDetect(int32_t loopSpeed);
uint8_t BMS_AddressInitizationControl(int32_t loopSpeed);
void masterNodeanalysis(int32_t loopSpeed);
void sort_BMS_NodesInAscendingOrder(void);
void NON_CAN_ChargerLogicAnalysis(int32_t loopSpeed);
void analyseGeneric_CAN_Data(int32_t loopSpeed);

void send_HV_MasterDataToSlave(uint8_t slaveNode_ID, uint8_t broadcastFlag, uint8_t signalControl);
#endif /* DRIVERS_BMS_AUTOADDRESSING_BMS_AUTO_ADDRESSING_H_ */
