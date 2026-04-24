/*
 * bms_auto_addressing.c
 *
 *  Created on: 16-Jun-2025
 *      Author: DELL
 */

#include "main.h"
#include "wec_std_library.h"

#include "bms_config.h"
#include "bms_auto_addressing.h"

#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)

volatile Struct_Auto_Address_Unassigned_Rx_Data autoAddressUnassigned_Rx_Data =
		{
				.nodeCount		= 0,
				.nodeConnectionTimeout = {-1, -1, -1, -1/*, -1*/}
		};
volatile Struct_Auto_Address_Node_Data	autoAddressNodeData =
		{
				.autoAddressingStateChangeAccumulator 	= -1,
				.masterNodeAssignAccumulator			= -1,
				.masterNodeRemoveAccumulator			= -1
		};

/*Extern section start*/
extern volatile uint32_t highVolt_BMS_SerialNumber;
extern volatile uint32_t user_BMS_SerialNumber;

extern volatile uint32_t BMS_NodeAddressRingBuffer[];
extern volatile uint8_t BMS_NodeFlag[];
/*Extern section end*/

/*Function definition section start*/
static void analyseUnique_ID(void)
{
	uint32_t tempNodeSerialNumber = 0;

	if(highVolt_BMS_SerialNumber != 0)
	{
		tempNodeSerialNumber = highVolt_BMS_SerialNumber;
	}
	else
	{
		tempNodeSerialNumber = user_BMS_SerialNumber;
	}

	uint8_t ID_MatchFlag = 0;
	//uint8_t weakNodeDetectionFlag = 0;
	for(uint8_t count = 0; count < AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT + 2; count++)
	{
		ID_MatchFlag = 0;
		if(BMS_NodeFlag[count] == 1)
		{
			autoAddressUnassigned_Rx_Data.tempNodeSerialNumber = BMS_NodeAddressRingBuffer[count];
			autoAddressUnassigned_Rx_Data.remoteNodeRequestFlag = 1;

			/*Check for identical node*/
			if(tempNodeSerialNumber == autoAddressUnassigned_Rx_Data.tempNodeSerialNumber)
			{
				autoAddressNodeData.IdenticalNodeFlag = 1;
				autoAddressNodeData.identicalNodeTimeoutAccumulator = -1;
			}

			/*Check for existing node & discard*/
			for(uint8_t count2 = 0; count2 < AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT; count2++)
			{
				if((autoAddressUnassigned_Rx_Data.nodeSerialNumber[count2] == BMS_NodeAddressRingBuffer[count]) && (BMS_NodeAddressRingBuffer[count] != 0))
				{
					autoAddressUnassigned_Rx_Data.tempNodeSerialNumber 			= 0;
					autoAddressUnassigned_Rx_Data.remoteNodeRequestFlag 		= 0;
					autoAddressUnassigned_Rx_Data.nodeConnectionTimeout[count2] = -1;

					if(autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED)
					{
						autoAddressNodeData.autoAddressingStateChangeAccumulator 	= -1;
					}
					ID_MatchFlag = 1;
					break;
				}
			}

			BMS_NodeAddressRingBuffer[count] = 0;
			BMS_NodeFlag[count] = 0;

			/*If new unique node is detected*/
			if((autoAddressUnassigned_Rx_Data.tempNodeSerialNumber != 0) && (ID_MatchFlag == 0))
			{
				break;
			}
		}
	}

//	WEC_STD_Library_memset((void *)BMS_NodeAddressRingBuffer, 0, (AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT * 4));
//	WEC_STD_Library_memset((void *)BMS_NodeFlag, 0, AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT);
}

uint8_t BMS_InitialNodeDetect(int32_t loopSpeed)
{
//	/*Master node list default update in the 1st place for initialization*/
//	if(autoAddressUnassigned_Rx_Data.nodeCount == 1)
//	{
//		autoAddressUnassigned_Rx_Data.nodeSerialNumber[0] 	= highVolt_BMS_SerialNumber;
//		autoAddressUnassigned_Rx_Data.nodeConnectionFlag[0]	= 1;
//	}

	analyseUnique_ID();

	if(autoAddressNodeData.IdenticalNodeFlag == 1)
	{
		autoAddressNodeData.identicalNodeTimeoutAccumulator += (autoAddressNodeData.identicalNodeTimeoutAccumulator == -1) ? 1 : loopSpeed;

		if(autoAddressNodeData.identicalNodeTimeoutAccumulator >= AUTO_ADDRESS_STATE_CHANGE_DURATION)
		{
			autoAddressNodeData.IdenticalNodeFlag = 0;
			autoAddressNodeData.identicalNodeTimeoutAccumulator = -1;
		}
	}

//	/*Check for existing node & discard*/
//	if(autoAddressUnassigned_Rx_Data.remoteNodeRequestFlag == 1)
//	{
//		for(uint8_t count = 0; count < AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT; count++)
//		{
//			if(highVolt_BMS_SerialNumber == autoAddressUnassigned_Rx_Data.tempNodeSerialNumber)
//			{
//				autoAddressNodeData.IdenticalNodeFlag = 1;
//			}
//
//			if((autoAddressUnassigned_Rx_Data.nodeConnectionFlag[count] == 1) && (autoAddressUnassigned_Rx_Data.tempNodeSerialNumber == autoAddressUnassigned_Rx_Data.nodeSerialNumber[count]))
//			{
//				autoAddressUnassigned_Rx_Data.tempNodeSerialNumber 			= 0;
//				autoAddressUnassigned_Rx_Data.remoteNodeRequestFlag 		= 0;
//				autoAddressUnassigned_Rx_Data.nodeConnectionTimeout[count] 	= -1;
//
//				if(autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED)
//				{
//					autoAddressNodeData.autoAddressingStateChangeAccumulator 	= -1;
//				}
//
//				break;
//			}
//		}
//	}

	/*If new unique node is detected, then update it to the list*/
	if((autoAddressUnassigned_Rx_Data.remoteNodeRequestFlag == 1) && (autoAddressUnassigned_Rx_Data.tempNodeSerialNumber != 0))
	{
		if(autoAddressUnassigned_Rx_Data.nodeCount >= AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT)
		{
			autoAddressNodeData.overloadNodeFlag = 1;
		}
		else
		{
			autoAddressNodeData.autoAddressingState = ADDRESSING_PROCESS;
			autoAddressNodeData.autoAddressingStateChangeAccumulator = -1;

			for(uint8_t count = 0; count < AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT; count++)
			{
				if(autoAddressUnassigned_Rx_Data.nodeConnectionFlag[count] == 0)
				{
					autoAddressUnassigned_Rx_Data.nodeSerialNumber[count] 	= autoAddressUnassigned_Rx_Data.tempNodeSerialNumber;
					autoAddressUnassigned_Rx_Data.nodeConnectionFlag[count]	= 1;
					autoAddressUnassigned_Rx_Data.nodeCount++;

					sort_BMS_NodesInAscendingOrder();

					break;
				}
			}
		}

		autoAddressUnassigned_Rx_Data.tempNodeSerialNumber = 0;
		autoAddressUnassigned_Rx_Data.remoteNodeRequestFlag = 0;
	}

	if(autoAddressNodeData.autoAddressingState == ADDRESSING_PROCESS)
	{
		autoAddressNodeData.autoAddressingStateChangeAccumulator += (autoAddressNodeData.autoAddressingStateChangeAccumulator == -1) ? 1 : loopSpeed;

		if(autoAddressNodeData.autoAddressingStateChangeAccumulator >= AUTO_ADDRESS_STATE_CHANGE_DURATION)
		{
			masterNodeanalysis(loopSpeed);

			autoAddressNodeData.autoAddressingState = ADDRESSING_COMPLETED;
			autoAddressNodeData.autoAddressingStateChangeAccumulator = -1;
		}
	}
	else if(autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED)
	{
		/*Individual node is removed if communication is disconnected*/
		for(uint8_t count = 0; count < AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT; count++)
		{
			if(autoAddressUnassigned_Rx_Data.nodeConnectionFlag[count] == 1)
			{
				autoAddressUnassigned_Rx_Data.nodeConnectionTimeout[count] += (autoAddressUnassigned_Rx_Data.nodeConnectionTimeout[count] == -1) ? 1 : loopSpeed;

				if(autoAddressUnassigned_Rx_Data.nodeConnectionTimeout[count] >= AUTO_ADDRESS_STATE_CHANGE_DURATION)
				{
					autoAddressUnassigned_Rx_Data.nodeConnectionTimeout[count] 	= -1;
					autoAddressUnassigned_Rx_Data.nodeConnectionFlag[count] 	= 0;
					autoAddressUnassigned_Rx_Data.nodeSerialNumber[count] 		= 0;
					autoAddressUnassigned_Rx_Data.nodeCount--;
					autoAddressNodeData.ID_UpdateResponse[count] 				= 0;

					WEC_STD_Library_memset((void *)&autoAddressUnassigned_Rx_Data.nodeData[count], 0, sizeof(autoAddressUnassigned_Rx_Data.nodeData[count]));

					sort_BMS_NodesInAscendingOrder();
				}
			}
		}

		/*Check for node communication timeout*/
		autoAddressNodeData.autoAddressingStateChangeAccumulator += (autoAddressNodeData.autoAddressingStateChangeAccumulator == -1) ? 1 : loopSpeed;

		if(autoAddressNodeData.autoAddressingStateChangeAccumulator >= AUTO_ADDRESS_STATE_CHANGE_DURATION)
		{
			autoAddressNodeData.autoAddressingState 					= ADDRESSING_INIT;
			autoAddressNodeData.autoAddressingStateChangeAccumulator 	= -1;

			autoAddressNodeData.overloadNodeFlag 						= 0;
			autoAddressUnassigned_Rx_Data.nodeCount 					= 0;//1;
			autoAddressNodeData.IdenticalNodeFlag 						= 0;
			autoAddressNodeData.masterNodeFlag							= 0;
			autoAddressNodeData.masterNodeAssignAccumulator				= -1;
			autoAddressNodeData.masterNodeRemoveAccumulator 			= -1;
			autoAddressNodeData.autoAddressSlaveFlag 						= 0;
			autoAddressNodeData.autoAddress_ID 							= 0;

			autoAddressUnassigned_Rx_Data.autoAddressRequestMasterSerialNumber 	= 0;
			autoAddressUnassigned_Rx_Data.autoAddressRequestFromMasterFlag 		= 0;
			autoAddressUnassigned_Rx_Data.autoAddressRequestFromMasterValue		= 0;

			autoAddressUnassigned_Rx_Data.autoAddressResponseSlaveSerialNumber 	= 0;
			autoAddressUnassigned_Rx_Data.autoAddressResponseFromSlaveValue		= 0;
			autoAddressUnassigned_Rx_Data.autoAddressResponseFromSlaveAck		= 0;

			WEC_STD_Library_memset((void *)autoAddressUnassigned_Rx_Data.nodeConnectionTimeout, -1, sizeof(autoAddressUnassigned_Rx_Data.nodeConnectionTimeout));
			WEC_STD_Library_memset((void *)autoAddressUnassigned_Rx_Data.nodeConnectionFlag, 0, sizeof(autoAddressUnassigned_Rx_Data.nodeConnectionFlag));
			WEC_STD_Library_memset((void *)autoAddressUnassigned_Rx_Data.nodeSerialNumber, 0, sizeof(autoAddressUnassigned_Rx_Data.nodeSerialNumber));
			WEC_STD_Library_memset((void *)autoAddressNodeData.ID_UpdateResponse, 0, sizeof(autoAddressNodeData.ID_UpdateResponse));
			WEC_STD_Library_memset((void *)autoAddressUnassigned_Rx_Data.nodeData, 0, sizeof(autoAddressUnassigned_Rx_Data.nodeData));
		}
	}

	return 0;
}

//__weak void sendNodeChangeRequest(uint32_t BMS_Node_ID, uint8_t assigned_ID)
//{
//	(void)BMS_Node_ID;
//	(void)assigned_ID;
//}
//
//__weak void sendNodeChangeResponse(uint32_t BMS_Node_ID, uint8_t requested_ID, uint8_t response)
//{
//	(void)BMS_Node_ID;
//	(void)requested_ID;
//	(void)response;
//}

void sort_BMS_NodesInAscendingOrder(void)
{
	uint32_t tempData = 0;

	for(uint8_t count = 0; count < (AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT - 1); count++)
	{
		for(uint8_t count2 = 0; count2 < (AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT - count - 1); count2++)
		{
			if((autoAddressUnassigned_Rx_Data.nodeSerialNumber[count2] > autoAddressUnassigned_Rx_Data.nodeSerialNumber[count2 + 1]) &&
					(autoAddressUnassigned_Rx_Data.nodeConnectionFlag[count2] == 1) && (autoAddressUnassigned_Rx_Data.nodeConnectionFlag[count2 + 1] == 1))
			{
				tempData = autoAddressUnassigned_Rx_Data.nodeSerialNumber[count2];
				autoAddressUnassigned_Rx_Data.nodeSerialNumber[count2] = autoAddressUnassigned_Rx_Data.nodeSerialNumber[count2 + 1];
				autoAddressUnassigned_Rx_Data.nodeSerialNumber[count2 + 1] = tempData;
			}
			else if((autoAddressUnassigned_Rx_Data.nodeConnectionFlag[count2] == 0) && (autoAddressUnassigned_Rx_Data.nodeConnectionFlag[count2 + 1] == 1))
			{
				tempData = autoAddressUnassigned_Rx_Data.nodeSerialNumber[count2];
				autoAddressUnassigned_Rx_Data.nodeSerialNumber[count2] = autoAddressUnassigned_Rx_Data.nodeSerialNumber[count2 + 1];
				autoAddressUnassigned_Rx_Data.nodeSerialNumber[count2 + 1] = tempData;

				autoAddressUnassigned_Rx_Data.nodeConnectionFlag[count2] = 1;
				autoAddressUnassigned_Rx_Data.nodeConnectionFlag[count2 + 1] = 0;

				autoAddressUnassigned_Rx_Data.nodeConnectionTimeout[count2] = autoAddressUnassigned_Rx_Data.nodeConnectionTimeout[count2 + 1];
				autoAddressUnassigned_Rx_Data.nodeConnectionTimeout[count2 + 1] = -1;
			}
		}
	}

	WEC_STD_Library_memset((void *)autoAddressUnassigned_Rx_Data.nodeData, 0, sizeof(autoAddressUnassigned_Rx_Data.nodeData));

	WEC_STD_Library_memset((void *)autoAddressNodeData.ID_UpdateResponse, 0, sizeof(autoAddressNodeData.ID_UpdateResponse));
}

void masterNodeanalysis(int32_t loopSpeed)
{
	uint32_t tempNodeSerialNumber = 0;

	if(highVolt_BMS_SerialNumber != 0)
	{
		tempNodeSerialNumber = highVolt_BMS_SerialNumber;
	}
	else
	{
		tempNodeSerialNumber = user_BMS_SerialNumber;
	}

	for(uint8_t count = 0; count < AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT; count++)
	{
		if((tempNodeSerialNumber > autoAddressUnassigned_Rx_Data.nodeSerialNumber[count]) && (autoAddressUnassigned_Rx_Data.nodeConnectionFlag[count] == 1))
		{
			tempNodeSerialNumber = autoAddressUnassigned_Rx_Data.nodeSerialNumber[count];
		}
	}

	/*master node flag selection section*/
	if((tempNodeSerialNumber != 0) &&
			(((highVolt_BMS_SerialNumber != 0) && (tempNodeSerialNumber == highVolt_BMS_SerialNumber)) ||
			((highVolt_BMS_SerialNumber == 0) && (tempNodeSerialNumber == user_BMS_SerialNumber))))
	{
		if(autoAddressNodeData.masterNodeFlag == 0)
		{
			autoAddressNodeData.masterNodeAssignAccumulator += (autoAddressNodeData.masterNodeAssignAccumulator == -1) ? 1 : loopSpeed;

			if(autoAddressNodeData.masterNodeAssignAccumulator >= 5000)
			{
				autoAddressNodeData.masterNodeAssignAccumulator = -1;
				autoAddressNodeData.masterNodeRemoveAccumulator = -1;
				autoAddressNodeData.masterNodeFlag = 1;

				/*If previously it is considered as slave and ID is assigned*/
				if(autoAddressNodeData.autoAddressSlaveFlag == 1)
				{
					autoAddressNodeData.autoAddressSlaveFlag 	= 0;
					autoAddressNodeData.autoAddress_ID 		= 0;
				}
			}
		}
	}
	else if(autoAddressNodeData.masterNodeFlag == 1)
	{
		autoAddressNodeData.masterNodeRemoveAccumulator += (autoAddressNodeData.masterNodeRemoveAccumulator == -1) ? 1 : loopSpeed;

		if(autoAddressNodeData.masterNodeRemoveAccumulator >= 5000)
		{
			autoAddressNodeData.masterNodeAssignAccumulator = -1;
			autoAddressNodeData.masterNodeRemoveAccumulator = -1;
			autoAddressNodeData.masterNodeFlag = 0;
		}
	}
	else
	{
		autoAddressNodeData.masterNodeAssignAccumulator = -1;
		autoAddressNodeData.masterNodeRemoveAccumulator = -1;
		autoAddressNodeData.masterNodeFlag = 0;
	}
}

uint8_t BMS_AddressInitizationControl(int32_t loopSpeed)
{
	autoAddressUnassigned_Rx_Data.dataLockFlag = 1;

	BMS_InitialNodeDetect(loopSpeed);

	if(autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED)
	{
		masterNodeanalysis(loopSpeed);

		if(autoAddressNodeData.masterNodeFlag == 1)
		{
			/*Slave BMS Address Update*/
			for(uint8_t count = 0; count < AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT; count++)
			{
				if((autoAddressUnassigned_Rx_Data.nodeConnectionFlag[count] == 1) && (autoAddressNodeData.ID_UpdateResponse[count] == 0))
				{
					if((autoAddressUnassigned_Rx_Data.nodeSerialNumber[count] == autoAddressUnassigned_Rx_Data.autoAddressResponseSlaveSerialNumber) &&
							(autoAddressUnassigned_Rx_Data.autoAddressResponseFromSlaveAck == 1) && (autoAddressUnassigned_Rx_Data.autoAddressResponseFromSlaveValue == (count + 1)))
					{
						autoAddressNodeData.ID_UpdateResponse[count] = 1;
					}
					else
					{
						sendNodeChangeRequest(autoAddressUnassigned_Rx_Data.nodeSerialNumber[count], (count + 1));
						break;	/*It is used to close one node at a time, after getting response it will shift to next node.*/
					}

					autoAddressUnassigned_Rx_Data.autoAddressResponseSlaveSerialNumber 	= 0;
					autoAddressUnassigned_Rx_Data.autoAddressResponseFromSlaveValue		= 0;
					autoAddressUnassigned_Rx_Data.autoAddressResponseFromSlaveAck		= 0;
				}
			}
		}
		else	/*If slave BMS, then it responds to master auto address request*/
		{
			if((autoAddressUnassigned_Rx_Data.autoAddressRequestFromMasterFlag == 1) &&
					(((highVolt_BMS_SerialNumber != 0) && (autoAddressUnassigned_Rx_Data.autoAddressRequestMasterSerialNumber == highVolt_BMS_SerialNumber)) ||
					 ((highVolt_BMS_SerialNumber == 0) && (autoAddressUnassigned_Rx_Data.autoAddressRequestMasterSerialNumber == user_BMS_SerialNumber))))
			{
				sendNodeChangeResponse(autoAddressUnassigned_Rx_Data.autoAddressRequestMasterSerialNumber, autoAddressUnassigned_Rx_Data.autoAddressRequestFromMasterValue, 1);

				autoAddressNodeData.autoAddressSlaveFlag 	= 1;
				autoAddressNodeData.autoAddress_ID 		= autoAddressUnassigned_Rx_Data.autoAddressRequestFromMasterValue;

				autoAddressUnassigned_Rx_Data.autoAddressRequestMasterSerialNumber 	= 0;
				autoAddressUnassigned_Rx_Data.autoAddressRequestFromMasterFlag 	= 0;
				autoAddressUnassigned_Rx_Data.autoAddressRequestFromMasterValue	= 0;
			}
		}
	}

	autoAddressUnassigned_Rx_Data.dataLockFlag = 0;

	return 0;
}
/*Function definition section end*/

#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/
