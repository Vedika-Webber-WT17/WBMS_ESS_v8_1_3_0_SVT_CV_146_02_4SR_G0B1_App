/*
 * protocol_pylontech.c
 *
 *  Created on: Apr 8, 2026
 *      Author: Admin
 */
#include <stdio.h>

#include "main.h"
#include "wec_std_library.h"
#include "board_defines.h"
#include "peripherals.h"
#include "bq769xx.h"
#include "fault_and_recovery.h"
#include "peripherals.h"
#include "user_command_process_update.h"
#include "bq769xx_data_memory_config_update.h"
#include "cellbalancing_update.h"
#include "state_update.h"
#include "charge_termination_update.h"
#include "temperature_sensor_update.h"
#include "rs485_protocols.h"

extern UART_HandleTypeDef huart5;
extern volatile uint8_t RS485_RX_Buffer[];
extern volatile uint8_t RS485_Current_State;
extern volatile uint8_t RS485_Current_Protocol;
extern volatile uint16_t RS485_RX_Counter;

volatile uint8_t PylonTech_RS485_FrameStartingIndex = -1;
volatile Struct_PylonTech_Rx_Command PylonTech_RS485_Rx_Command;

extern Struct_BMS_CellVolt_And_Current cellVoltageAndCurrent;
extern volatile int8_t SOC_ChargePercentage;
extern volatile uint32_t BMS_CycleCount;
extern volatile uint16_t SOH_DropPercentage;
extern volatile int16_t maxCellVoltage, minCellVoltage, cellVoltDifference;
extern volatile int32_t averageCellVoltage;
extern volatile Struct_Tempearature_In_Celsius temperatureInCelsius;
extern volatile Struct_BQ769xx_Faults BQ_Faults;
extern volatile Struct_Fault_Parameters POV_FaultConfig;
extern volatile Struct_Fault_Parameters PUV_FaultConfig;
extern volatile Struct_Protection_OCD3 prot_OCD3;
extern volatile Struct_Protection_OCD1 prot_OCD1;
extern volatile Struct_Charge_Termination_Config chargeTerminationConfig;
extern volatile Struct_Protection_OCC prot_OCC;
extern volatile Struct_Fault_Parameters OCC_L1_FaultConfig;
extern volatile uint8_t chargeTerminationStatus;
extern volatile uint8_t BQ_ReedBack_CHGFET_Status, BQ_ReedBack_DSGFET_Status;
extern volatile int16_t maxCellTemperature, minCellTemperature;

void Filter_Pylontech_Rx_Command(void)
{
	PylonTech_RS485_Rx_Command.protocolVersion[0] = RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 1];
	PylonTech_RS485_Rx_Command.protocolVersion[1] = RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 2];

	PylonTech_RS485_Rx_Command.address[0] 		= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 3];
	PylonTech_RS485_Rx_Command.address[1] 		= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 4];

	PylonTech_RS485_Rx_Command.CID1[0] 			= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 5];
	PylonTech_RS485_Rx_Command.CID1[1] 			= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 6];

	PylonTech_RS485_Rx_Command.CID2[0] 			= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 7];
	PylonTech_RS485_Rx_Command.CID2[1] 			= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 8];

	PylonTech_RS485_Rx_Command.lengthData[0] 		= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 9];
	PylonTech_RS485_Rx_Command.lengthData[1] 		= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 10];
	PylonTech_RS485_Rx_Command.lengthData[2] 		= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 11];
	PylonTech_RS485_Rx_Command.lengthData[3] 		= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 12];

	PylonTech_RS485_Rx_Command.checkSum[0] 		= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 2];
	PylonTech_RS485_Rx_Command.checkSum[1] 		= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 3];
	PylonTech_RS485_Rx_Command.checkSum[2] 		= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 4];
	PylonTech_RS485_Rx_Command.checkSum[3] 		= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 5];

	PylonTech_RS485_Rx_Command.frame_Rx_Status = PYLONTECH_FRAME_RECEIVED_AT_ISR;
	PylonTech_RS485_FrameFilter();
}

/**********Pylon-Tech RS485 communication section start**************/
volatile Struct_PylonTech_Rx_Command_Converted PylonTech_RS485_Rx_Command_Converted;

extern volatile uint8_t Pylontech_Frame_Lock;
static Enum_PylonTech_Rx_Command_Error pylonTechRxCommandError;
static uint8_t pylontech_InverterAddress = 0x12;

static volatile uint8_t pylonTechRawData_Tx_Buffer[100];
static volatile uint8_t pylonTech_ASCII_TX_Buffer[200];
extern int16_t temperatureArray[];

uint32_t ASCII_To_Hex_32_bitConvertor(uint8_t ASCII_Data[], uint16_t length)
{
	uint32_t hexValue 		= 0;
	uint8_t frameFailFlag 	= 0;
	uint8_t baseValue;

	if((length < 1) || (length > 8))
	{
		frameFailFlag = 1;
	}

	for(uint8_t count = 0; count < length; count++)
	{
		if((ASCII_Data[count] >= '0') && (ASCII_Data[count] <= '9'))
		{
			baseValue = '0';
		}
		else if((ASCII_Data[count] >= 'A') && (ASCII_Data[count] <= 'F'))
		{
			baseValue = 'A' - 0xA;
		}
		else
		{
			frameFailFlag = 1;
		}

		if(frameFailFlag == 0)
		{
			hexValue |= (ASCII_Data[count] - baseValue) << ((length - count - 1) * 4);
		}
		else
		{
			hexValue = 0;
			break;
		}
	}

	return hexValue;
}

void Hex_32_bit_To_ASCII_Converter(uint32_t data, uint8_t ASCII_Data[], uint8_t byteCount)
{
	uint8_t nibbleData;
	uint8_t nibbleCount;

	if((byteCount < 1) || (byteCount > 4) || (ASCII_Data == NULL))
	{
		return;
	}
	nibbleCount = byteCount * 2;

	for(uint8_t count = 0; count < nibbleCount; count++)
	{
		nibbleData = data >> ((nibbleCount - count - 1) * 4) & 0x0F;

		if((nibbleData >= 0) && (nibbleData <= 9))
		{
			ASCII_Data[count] = nibbleData + '0';
		}
		else if((nibbleData >= 0xA) && (nibbleData <= 0xF))
		{
			ASCII_Data[count] = nibbleData - 0xA + 'A';
		}
	}

	return;
}

void frame_ASCII_ToHexConvertor(uint8_t ASCII_Frame[], uint8_t HexFrame[], uint8_t ASCII_FrameLength)
{
	uint8_t convertableNiblleCount = 0;
	uint8_t hexFrameIndexCount = 0;

	for(uint8_t count = 0; count < ASCII_FrameLength; count += convertableNiblleCount)
	{
		convertableNiblleCount = ((ASCII_FrameLength - count) >= 2) ? 2 : 1;
		HexFrame[hexFrameIndexCount] = ASCII_To_Hex_32_bitConvertor(&ASCII_Frame[count], convertableNiblleCount);

		hexFrameIndexCount++;
	}
}

void frameHexTo_ASCII_Convertor(uint8_t HexFrame[], uint8_t ASCII_Frame[], uint8_t HexFrameLength)
{
	uint8_t ASCII_FrameIndexCount = 0;

	for(uint8_t hexFrameIndexCount = 0; hexFrameIndexCount < HexFrameLength; hexFrameIndexCount++, ASCII_FrameIndexCount += 2)
	{
		Hex_32_bit_To_ASCII_Converter(HexFrame[hexFrameIndexCount], &ASCII_Frame[ASCII_FrameIndexCount], 1);
	}
}

uint8_t pylonTechLengthChecksum(uint16_t data)
{
	uint8_t lenChksum = 0;

	lenChksum = (~((((data >> 0) & 0xF) + ((data >> 4) & 0xF) + ((data >> 8) & 0xF)) % 16) + 1) & 0xF;

	return lenChksum;
}

uint16_t pylonTechFrameChecksum(uint8_t dataBuffer[], uint16_t length)
{
	uint16_t frameChksum = 0;
	uint16_t frameSumValue = 0;

	for(uint16_t count = 0; count < length; count++)
	{
		frameSumValue += dataBuffer[count];
	}

	frameChksum = (~(frameSumValue % 65535) + 1) & 0xFFFF;

	return frameChksum;
}

static uint16_t tempLength;

int16_t pylontechQueryResponse(void)
{
	uint16_t tempVar = 0;// tempLength = 0;

	if(PylonTech_RS485_Rx_Command_Converted.CID1 == 0x46)
	{
		pylonTechRawData_Tx_Buffer[0] = PYLONTECH_USER_CMD_START_BYTE;
		pylonTechRawData_Tx_Buffer[1] = PylonTech_RS485_Rx_Command_Converted.protocolVersion;
		pylonTechRawData_Tx_Buffer[2] = pylontech_InverterAddress;
		pylonTechRawData_Tx_Buffer[3] = PylonTech_RS485_Rx_Command_Converted.CID1;
		pylonTechRawData_Tx_Buffer[4] = pylonTechRxCommandError;

		if(PylonTech_RS485_Rx_Command_Converted.CID2 == 0x60)
		{
			/*Total Data Length*/
			tempVar = 23 * 2;
			tempVar |= (pylonTechLengthChecksum(tempVar) << 12);

			pylonTechRawData_Tx_Buffer[5] = (tempVar >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[6] = (tempVar >> 0) & 0xFF;

			pylonTechRawData_Tx_Buffer[7] = 0x46;//'F';
			pylonTechRawData_Tx_Buffer[8] = 0x6F;//'o';
			pylonTechRawData_Tx_Buffer[9] = 0x72;//'r';
			pylonTechRawData_Tx_Buffer[10] = 0x63;//'c';
			pylonTechRawData_Tx_Buffer[11] = 0x65;//'e';
			pylonTechRawData_Tx_Buffer[12] = 0x5F;//'_';
			pylonTechRawData_Tx_Buffer[13] = 0x4C;//'L';
			pylonTechRawData_Tx_Buffer[14] = 0x00;
			pylonTechRawData_Tx_Buffer[15] = 0x00;
			pylonTechRawData_Tx_Buffer[16] = 0x00;
			pylonTechRawData_Tx_Buffer[17] = 0x50;//'P';
			pylonTechRawData_Tx_Buffer[18] = 0x79;//'y';
			pylonTechRawData_Tx_Buffer[19] = 0x6C;//'l';
			pylonTechRawData_Tx_Buffer[20] = 0x6F;//'o';
			pylonTechRawData_Tx_Buffer[21] = 0x6E;//'n';
			pylonTechRawData_Tx_Buffer[22] = 0x00;
			pylonTechRawData_Tx_Buffer[23] = 0x00;
			pylonTechRawData_Tx_Buffer[24] = 0x00;
			pylonTechRawData_Tx_Buffer[25] = 0x00;
			pylonTechRawData_Tx_Buffer[26] = 0x00;
			pylonTechRawData_Tx_Buffer[27] = 0x00;
			pylonTechRawData_Tx_Buffer[28] = 0x00;
			pylonTechRawData_Tx_Buffer[29] = 0x00;
			pylonTechRawData_Tx_Buffer[30] = 0x00;
			pylonTechRawData_Tx_Buffer[31] = 0x00;
			pylonTechRawData_Tx_Buffer[32] = 0x00;
			pylonTechRawData_Tx_Buffer[33] = 0x00;
			pylonTechRawData_Tx_Buffer[34] = 0x00;
			pylonTechRawData_Tx_Buffer[35] = 0x00;
			pylonTechRawData_Tx_Buffer[36] = 0x00;
			pylonTechRawData_Tx_Buffer[37] = 0x09;
			pylonTechRawData_Tx_Buffer[38] = 0x01;
			pylonTechRawData_Tx_Buffer[39] = 0x02;
			pylonTechRawData_Tx_Buffer[40] = 0x03;
			pylonTechRawData_Tx_Buffer[41] = 0x04;
			pylonTechRawData_Tx_Buffer[42] = 0x05;
			pylonTechRawData_Tx_Buffer[43] = 0x06;
			pylonTechRawData_Tx_Buffer[44] = 0x07;
			pylonTechRawData_Tx_Buffer[45] = 0x08;
			pylonTechRawData_Tx_Buffer[46] = 0x09;
			pylonTechRawData_Tx_Buffer[47] = 'A';
			pylonTechRawData_Tx_Buffer[48] = 'B';
			pylonTechRawData_Tx_Buffer[49] = 'C';
			pylonTechRawData_Tx_Buffer[50] = 'D';
			pylonTechRawData_Tx_Buffer[51] = 'E';
			pylonTechRawData_Tx_Buffer[52] = 'F';

			tempLength = 52;
		}
		else if(PylonTech_RS485_Rx_Command_Converted.CID2 == 0x61)
		{
			/*Total Data Length*/
			tempVar = 49 * 2;
			tempVar |= (pylonTechLengthChecksum(tempVar) << 12);

			pylonTechRawData_Tx_Buffer[5] = (tempVar >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[6] = (tempVar >> 0) & 0xFF;

			pylonTechRawData_Tx_Buffer[7] = ((cellVoltageAndCurrent.stackVoltage) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[8] = ((cellVoltageAndCurrent.stackVoltage) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[9] = ((cellVoltageAndCurrent.CC2_Current) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[10] = ((cellVoltageAndCurrent.CC2_Current) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[11] = SOC_ChargePercentage;
			pylonTechRawData_Tx_Buffer[12] = (((BMS_CycleCount > 65535) ? 65535 : BMS_CycleCount) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[13] = (((BMS_CycleCount > 65535) ? 65535 : BMS_CycleCount) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[14] = (((BMS_CycleCount > 65535) ? 65535 : BMS_CycleCount) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[15] = (((BMS_CycleCount > 65535) ? 65535 : BMS_CycleCount) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[16] = (100 - SOH_DropPercentage);
			pylonTechRawData_Tx_Buffer[17] = (100 - SOH_DropPercentage);
			pylonTechRawData_Tx_Buffer[18] = (maxCellVoltage >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[19] = (maxCellVoltage >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[20] = 0x00;
			pylonTechRawData_Tx_Buffer[21] = 0x00;
			pylonTechRawData_Tx_Buffer[22] = (minCellVoltage >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[23] = (minCellVoltage >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[24] = 0x00;
			pylonTechRawData_Tx_Buffer[25] = 0x00;

			int16_t avgCellTemp = (temperatureArray[0] + temperatureArray[1] + temperatureArray[2] + temperatureArray[3] + temperatureArray[4] + temperatureArray[5] + temperatureArray[6] + temperatureArray[7] + temperatureArray[8]) / 9;
			avgCellTemp = avgCellTemp * 10 + 2731;
			pylonTechRawData_Tx_Buffer[26] = (avgCellTemp >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[27] = (avgCellTemp >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[28] = (((maxCellTemperature * 10) + 2731) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[29] = (((maxCellTemperature * 10) + 2731) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[30] = 0x00;
			pylonTechRawData_Tx_Buffer[31] = 0x00;
			pylonTechRawData_Tx_Buffer[32] = (((minCellTemperature * 10) + 2731) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[33] = (((minCellTemperature * 10) + 2731) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[34] = 0x00;
			pylonTechRawData_Tx_Buffer[35] = 0x00;
			pylonTechRawData_Tx_Buffer[36] = (((temperatureInCelsius.controller_TS1_Temp * 10) + 2731) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[37] = (((temperatureInCelsius.controller_TS1_Temp * 10) + 2731) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[38] = (((temperatureInCelsius.controller_TS1_Temp * 10) + 2731) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[39] = (((temperatureInCelsius.controller_TS1_Temp * 10) + 2731) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[40] = 0x00;
			pylonTechRawData_Tx_Buffer[41] = 0x00;
			pylonTechRawData_Tx_Buffer[42] = (((temperatureInCelsius.controller_TS1_Temp * 10) + 2731) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[43] = (((temperatureInCelsius.controller_TS1_Temp * 10) + 2731) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[44] = 0x00;
			pylonTechRawData_Tx_Buffer[45] = 0x00;
			pylonTechRawData_Tx_Buffer[46] = ((temperatureInCelsius.BQ_InternalTemp * 10 + 2713) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[47] = ((temperatureInCelsius.BQ_InternalTemp * 10 + 2713) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[48] = ((temperatureInCelsius.BQ_InternalTemp * 10 + 2713) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[49] = ((temperatureInCelsius.BQ_InternalTemp * 10 + 2713) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[50] = 0x00;
			pylonTechRawData_Tx_Buffer[51] = 0x00;
			pylonTechRawData_Tx_Buffer[52] = ((temperatureInCelsius.BQ_InternalTemp * 10 + 2713) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[53] = ((temperatureInCelsius.BQ_InternalTemp * 10 + 2713) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[54] = 0x00;
			pylonTechRawData_Tx_Buffer[55] = 0x00;

			tempLength = 55;
		}
		else if(PylonTech_RS485_Rx_Command_Converted.CID2 == 0x62)
		{
			uint8_t SystemAlarmStatus1 = (0 << 7) | (0 << 6) | (BQ_Faults.COV_Fault << 5) | (BQ_Faults.CUV_Fault << 4) | ((BQ_Faults.OTC_Fault || BQ_Faults.OTD_Fault) << 3) | ((BQ_Faults.UTC_Fault || BQ_Faults.UTD_Fault) << 2) | (0 << 1) | (0 << 0);
			uint8_t SystemAlarmStatus2 = (0 << 7) | (BQ_Faults.OCC_Fault << 6) | (BQ_Faults.OCD_Fault << 5) | (0 << 4) | (0 << 3) | (0 << 2) | (0 << 1) | (0 << 0);
			uint8_t SystemProtectionStatus1 = (BQ_Faults.POV_Fault << 7) | (BQ_Faults.PUV_Fault << 6) | (BQ_Faults.COV_Fault << 5) | (BQ_Faults.CUV_Fault << 4) | ((BQ_Faults.OTC_Fault || BQ_Faults.OTD_Fault) << 3) | ((BQ_Faults.UTC_Fault || BQ_Faults.UTD_Fault) << 2) | (0 << 1) | (0 << 0);
			uint8_t SystemProtectionStatus2 = (0 << 7) | (BQ_Faults.OCC_Fault << 6) | (BQ_Faults.OCD_Fault << 5) | (0 << 4) | (0 << 3) | (0 << 2) | (0 << 1) | (0 << 0);

			/*Total Data Length*/
			tempVar = 4 * 2;
			tempVar |= (pylonTechLengthChecksum(tempVar) << 12);

			pylonTechRawData_Tx_Buffer[5] = (tempVar >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[6] = (tempVar >> 0) & 0xFF;

			pylonTechRawData_Tx_Buffer[7] = SystemAlarmStatus1;
			pylonTechRawData_Tx_Buffer[8] = SystemAlarmStatus2;
			pylonTechRawData_Tx_Buffer[9] = SystemProtectionStatus1;
			pylonTechRawData_Tx_Buffer[10] = SystemProtectionStatus2;

			tempLength = 10;
		}
		else if(PylonTech_RS485_Rx_Command_Converted.CID2 == 0x63)
		{
			/*Total Data Length*/
			tempVar = 9 * 2;
			tempVar |= (pylonTechLengthChecksum(tempVar) << 12);

			pylonTechRawData_Tx_Buffer[5] = (tempVar >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[6] = (tempVar >> 0) & 0xFF;

			pylonTechRawData_Tx_Buffer[7] = ((POV_FaultConfig.faultThreshold + 1000) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[8] = ((POV_FaultConfig.faultThreshold + 1000) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[9] = ((PUV_FaultConfig.faultThreshold - 1000)>> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[10] = ((PUV_FaultConfig.faultThreshold - 1000)>> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[11] = ((OCC_L1_FaultConfig.faultThreshold / 10) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[12] = ((OCC_L1_FaultConfig.faultThreshold / 10) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[13] = (((prot_OCD3.threshold * BMS_USER_AMP) / 10) >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[14] = (((prot_OCD3.threshold * BMS_USER_AMP) / 10) >> 0) & 0xFF;
			pylonTechRawData_Tx_Buffer[15] = (chargeTerminationStatus << 4) | ((BQ_Faults.CUV_Fault || BQ_Faults.PUV_Fault) << 5) | (BQ_ReedBack_DSGFET_Status << 6) | (BQ_ReedBack_CHGFET_Status << 7);

			tempLength = 15;
		}
		else if(PylonTech_RS485_Rx_Command_Converted.CID2 == 0x64)
		{
			/*Total Data Length*/
			tempVar = 0;
			tempVar |= (pylonTechLengthChecksum(tempVar) << 12);

			pylonTechRawData_Tx_Buffer[5] = (tempVar >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[6] = (tempVar >> 0) & 0xFF;

			tempLength = 6;
		}
		else if(PylonTech_RS485_Rx_Command_Converted.CID2 == 0x4F)
		{
			/*Overwrite the address*/
			pylonTechRawData_Tx_Buffer[1] = 0x20;
			pylonTechRawData_Tx_Buffer[2] = 0x12;

			/*Total Data Length*/
			tempVar = 0;
			tempVar |= (pylonTechLengthChecksum(tempVar) << 12);

			pylonTechRawData_Tx_Buffer[5] = (tempVar >> 8) & 0xFF;
			pylonTechRawData_Tx_Buffer[6] = (tempVar >> 0) & 0xFF;

			tempLength = 6;
		}
		else
		{
			tempLength = 4;
		}

		pylonTech_ASCII_TX_Buffer[0] = pylonTechRawData_Tx_Buffer[0];
		frameHexTo_ASCII_Convertor((uint8_t *)&pylonTechRawData_Tx_Buffer[1], (uint8_t *)&pylonTech_ASCII_TX_Buffer[1], tempLength);
		tempLength *= 2; /*hex to ASCII 2x size is taken*/

		tempVar = pylonTechFrameChecksum((uint8_t *)&pylonTech_ASCII_TX_Buffer[1], tempLength);
		Hex_32_bit_To_ASCII_Converter(tempVar, (uint8_t *)&pylonTech_ASCII_TX_Buffer[tempLength + 1], 2);

		pylonTech_ASCII_TX_Buffer[tempLength + 5] = PYLONTECH_USER_CMD_END_BYTE;
		pylonTech_ASCII_TX_Buffer[tempLength + 6] = '\0';	/*To avoid garbage data*/

		USART_TRANSMIT(&huart5, (uint8_t *)pylonTech_ASCII_TX_Buffer, (uint16_t)tempLength + 6, HAL_MAX_DELAY);
	}

	return 0;
}

void pylonTechFrameIntegrityCheck(void)
{
	if((PylonTech_RS485_Rx_Command_Converted.protocolVersion != 0x20) && (PylonTech_RS485_Rx_Command_Converted.protocolVersion != 0x00))
	{
		pylonTechRxCommandError = PYLONTECH_FRAME_VER_ERROR;
	}
	else if(pylonTechFrameChecksum((uint8_t *)&RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 1], (uint16_t)(PylonTech_RS485_Rx_Command_Converted.length_ID + 12)) != PylonTech_RS485_Rx_Command_Converted.checkSum)
	{
		pylonTechRxCommandError = PYLONTECH_FRAME_CHECKSUM_ERROR;
	}
	else if(pylonTechLengthChecksum(PylonTech_RS485_Rx_Command_Converted.length_ID) != PylonTech_RS485_Rx_Command_Converted.lengthCheckSum)
	{
		pylonTechRxCommandError = PYLONTECH_FRAME_LENGTH_CHECKSUM_ERROR;
	}
	else if(PylonTech_RS485_Rx_Command_Converted.CID1 != 0x46)
	{
		pylonTechRxCommandError = PYLONTECH_FRAME_INVALID_ERROR;
	}
	else
	{
		pylonTechRxCommandError = PYLONTECH_FRAME_NORMAL;
	}
}

int16_t PylonTech_RS485_FrameFilter(void)
{
	/*Frame is received in ASCII format*/
	if(PylonTech_RS485_Rx_Command.frame_Rx_Status == PYLONTECH_FRAME_RECEIVED_AT_ISR)
	{
		PylonTech_RS485_Rx_Command_Converted.protocolVersion 	= (uint8_t)ASCII_To_Hex_32_bitConvertor((uint8_t *)PylonTech_RS485_Rx_Command.protocolVersion, 2);
		PylonTech_RS485_Rx_Command_Converted.address 			= (uint8_t)ASCII_To_Hex_32_bitConvertor((uint8_t *)PylonTech_RS485_Rx_Command.address, 2);
		PylonTech_RS485_Rx_Command_Converted.CID1 			= (uint8_t)ASCII_To_Hex_32_bitConvertor((uint8_t *)PylonTech_RS485_Rx_Command.CID1, 2);
		PylonTech_RS485_Rx_Command_Converted.CID2 			= (uint8_t)ASCII_To_Hex_32_bitConvertor((uint8_t *)PylonTech_RS485_Rx_Command.CID2, 2);
		PylonTech_RS485_Rx_Command_Converted.length_ID 		= (uint16_t)ASCII_To_Hex_32_bitConvertor((uint8_t *)PylonTech_RS485_Rx_Command.lengthData, 4) & 0xFFF;
		PylonTech_RS485_Rx_Command_Converted.lengthCheckSum 	= (uint32_t)(ASCII_To_Hex_32_bitConvertor((uint8_t *)PylonTech_RS485_Rx_Command.lengthData, 4) >> 12) & 0xF;

		for(uint8_t counter = 0; (counter < PylonTech_RS485_Rx_Command_Converted.length_ID) && (counter < sizeof(PylonTech_RS485_Rx_Command.payloadData)); counter++)
		{
			PylonTech_RS485_Rx_Command.payloadData[counter] 	= RS485_RX_Buffer[PylonTech_RS485_FrameStartingIndex + 12 + counter];
		}

		frame_ASCII_ToHexConvertor((uint8_t *)PylonTech_RS485_Rx_Command.payloadData, (uint8_t *)PylonTech_RS485_Rx_Command_Converted.payloadData, WEC_STD_Library_strlen((const char *)PylonTech_RS485_Rx_Command.payloadData));

		PylonTech_RS485_Rx_Command_Converted.checkSum 		= (uint16_t)ASCII_To_Hex_32_bitConvertor((uint8_t *)PylonTech_RS485_Rx_Command.checkSum, 4);

		PylonTech_RS485_Rx_Command.frame_Rx_Status 			= PYLONTECH_FRAME_FILTER_DONE;
		PylonTech_RS485_Rx_Command_Converted.frame_Rx_Status 	= PYLONTECH_FRAME_FILTER_DONE;

		pylonTechFrameIntegrityCheck();

		PylonTech_RS485_FrameStartingIndex = -1;
	}

	if(PylonTech_RS485_Rx_Command_Converted.frame_Rx_Status == PYLONTECH_FRAME_FILTER_DONE)
	{
		RS485_RE_DE_HIGH();
		HAL_Delay(2);
		pylontechQueryResponse();
		RS485_RE_DE_LOW();

		PylonTech_RS485_Rx_Command.frame_Rx_Status 			= PYLONTECH_FRAME_IDLE;
		PylonTech_RS485_Rx_Command_Converted.frame_Rx_Status 	= PYLONTECH_FRAME_IDLE;
	}
	return 0;
}

/**********Pylon-Tech RS485 communication section end**************/
