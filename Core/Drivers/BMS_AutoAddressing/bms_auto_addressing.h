/*
 * bms_auto_addressing.h
 *
 *  Created on: 16-Jun-2025
 *      Author: DELL
 */

#ifndef DRIVERS_BMS_AUTOADDRESSING_BMS_AUTO_ADDRESSING_H_
#define DRIVERS_BMS_AUTOADDRESSING_BMS_AUTO_ADDRESSING_H_

#include <stdint.h>

#define AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT			4
#define AUTO_ADDRESS_STATE_CHANGE_DURATION			15000		/*In mSec*/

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
	uint8_t remoteNodeRequestFlag;
	uint32_t tempNodeSerialNumber;

	uint8_t nodeCount;
	uint32_t nodeSerialNumber[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];

	uint8_t nodeConnectionFlag[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];
	int32_t nodeConnectionTimeout[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];

	int32_t node_BAT_Voltage[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];
	int32_t nodeCurrent[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];
	uint8_t node_CMOS_Status[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];
	uint8_t node_DMOS_Status[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];

	int32_t nodeCapacity[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];
	uint8_t node_SOC[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];

	uint8_t autoAddressRequestMasterSerialNumber;
	uint8_t autoAddressRequestFromMasterFlag;
	uint8_t autoAddressRequestFromMasterValue;

	uint8_t autoAddressResponseSlaveSerialNumber;
	uint8_t autoAddressResponseFromSlaveAck;
	uint8_t autoAddressResponseFromSlaveValue;

	uint8_t dataLockFlag;
}Struct_Auto_Address_Unassigned_Rx_Data;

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

	uint8_t nodeDetectionFlag;

}Struct_Auto_Address_Node_Data;

__weak void sendNodeChangeRequest(uint32_t BMS_Node_ID, uint8_t assigned_ID);
__weak void sendNodeChangeResponse(uint32_t BMS_Node_ID, uint8_t requested_ID, uint8_t response);

uint8_t BMS_InitialNodeDetect(int32_t loopSpeed);
uint8_t BMS_AddressInitizationControl(int32_t loopSpeed);
void masterNodeanalysis(int32_t loopSpeed);
void sort_BMS_NodesInAscendingOrder(void);
void NON_CAN_ChargerLogicAnalysis(int32_t loopSpeed);

#endif /* DRIVERS_BMS_AUTOADDRESSING_BMS_AUTO_ADDRESSING_H_ */
