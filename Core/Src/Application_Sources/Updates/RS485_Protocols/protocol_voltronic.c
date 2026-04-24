/*
 * protocol_voltronic.c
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

volatile uint8_t Voltronic_RS485_FrameStartingIndex = -1;
volatile Struct_Voltronic_Rx_Command Voltronic_RS485_Rx_Command;
volatile uint8_t Voltronic_RS485_Response_TX_Buffer[100];
volatile int32_t Voltronic_RS485_Timout_Accumulator = -1;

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
extern volatile int32_t BMS_Initial_Ah_Capacity;
extern volatile Struct_Fault_Parameters OTD_Config;
extern volatile Struct_Fault_Parameters OTF_Config;
extern volatile Struct_Fault_Parameters UTC_Config;
extern volatile Struct_Fault_Parameters COV_FaultConfig;
extern volatile Struct_Fault_Parameters CUV_FaultConfig;
extern volatile Struct_Fault_Parameters OTC_Config;

void Filter_Voltronic_Rx_Command(void)
{
	Voltronic_RS485_Rx_Command.slaveID			= RS485_RX_Buffer[Voltronic_RS485_FrameStartingIndex];
	Voltronic_RS485_Rx_Command.commandType		= RS485_RX_Buffer[Voltronic_RS485_FrameStartingIndex + 1];
	Voltronic_RS485_Rx_Command.startAddress[0] 	= RS485_RX_Buffer[Voltronic_RS485_FrameStartingIndex + 2];
	Voltronic_RS485_Rx_Command.startAddress[1] 	= RS485_RX_Buffer[Voltronic_RS485_FrameStartingIndex + 3];
	Voltronic_RS485_Rx_Command.dataLength[0] 	= RS485_RX_Buffer[Voltronic_RS485_FrameStartingIndex + 4];
	Voltronic_RS485_Rx_Command.dataLength[1] 	= RS485_RX_Buffer[Voltronic_RS485_FrameStartingIndex+ 5];
	Voltronic_RS485_Rx_Command.Checksum 		= (RS485_RX_Buffer[Voltronic_RS485_FrameStartingIndex + 7] << 8)
																	| (RS485_RX_Buffer[Voltronic_RS485_FrameStartingIndex + 6]);

	Voltronic_RS485_Rx_Command.frame_Rx_Status 	= VOLTRONIC_FRAME_RECEIVED_AT_ISR;
	Voltronic_RS485_Response();
}

static uint16_t tempLength;
static Enum_Voltronic_Rx_Command_Error Voltronic_RxCommandError;
extern volatile uint8_t RS485_RX_Buffer[];

uint16_t Voltronic_Modbus_CRC16(uint8_t *buf, uint16_t len)
{
    volatile uint16_t crc = 0xFFFF;

    for (volatile uint16_t pos = 0; pos < len; pos++)
    {
        crc ^= buf[pos];

        for (volatile uint8_t i = 0; i < 8; i++)
        {
            if (crc & 0x0001)
            {
                crc >>= 1;
                crc ^= 0xA001;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static uint16_t Calc_CRC;

void VoltronicFrameIntegrityCheck(void)
{
	if(Voltronic_RS485_Rx_Command.frame_Rx_Status == VOLTRONIC_FRAME_RECEIVED_AT_ISR)
	{
		Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *) &RS485_RX_Buffer[Voltronic_RS485_FrameStartingIndex],6);

		if((Voltronic_RS485_Rx_Command.slaveID > 0x16) && (Voltronic_RS485_Rx_Command.slaveID < 0x01))
		{
			Voltronic_RxCommandError = VOLTRONIC_SLAVE_ID_ERROR;
		}
		else if(Voltronic_RS485_Rx_Command.commandType != 0x03)
		{
			Voltronic_RxCommandError = VOLTRONIC_COMMAND_TYPE_ERROR;
		}
		else if(Voltronic_RS485_Rx_Command.Checksum != Calc_CRC)
		{
			Voltronic_RxCommandError = VOLTRONIC_CRC_ERROR;
		}
		else
		{
			Voltronic_RxCommandError = VOLTRONIC_FRAME_NORMAL;
		}

		Voltronic_RS485_Rx_Command.frame_Rx_Status = VOLTRONIC_FRAME_FILTER_DONE;
	}
}

void Voltronic_RS485_Response(void)
{
	VoltronicFrameIntegrityCheck(); 		//checking any error are present in the frame

	if((Voltronic_RxCommandError == VOLTRONIC_FRAME_NORMAL) && (Voltronic_RS485_Rx_Command.frame_Rx_Status == VOLTRONIC_FRAME_FILTER_DONE))
	{
		//process normal response
		Voltronic_RS485_FrameFilter();
		Voltronic_RS485_FrameStartingIndex = -1;
	}
	else
	{
		//process error response
		if(Voltronic_RS485_Rx_Command.frame_Rx_Status == VOLTRONIC_FRAME_FILTER_DONE)
		{
			Voltronic_RS485_Response_TX_Buffer[0] = Voltronic_RS485_Rx_Command.slaveID;
			Voltronic_RS485_Response_TX_Buffer[1] = (Voltronic_RS485_Rx_Command.commandType + 128);
			Voltronic_RS485_Response_TX_Buffer[2] = Voltronic_RxCommandError;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer,3);

			Voltronic_RS485_Response_TX_Buffer[3] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[4] = (Calc_CRC >> 8) & 0xFF;

			RS485_RE_DE_HIGH();
			HAL_Delay(2);
			USART_TRANSMIT(&huart5, (uint8_t *)Voltronic_RS485_Response_TX_Buffer, (uint16_t)5 , HAL_MAX_DELAY);
			RS485_RE_DE_LOW();

			Voltronic_RS485_Rx_Command.frame_Rx_Status = VOLTRONIC_FRAME_IDLE;
			Voltronic_RS485_FrameStartingIndex = -1;
		}
	}
}

void Voltronic_RS485_FrameFilter(void)
{
	if(Voltronic_RS485_Rx_Command.frame_Rx_Status == VOLTRONIC_FRAME_FILTER_DONE)
	{
		Voltronic_RS485_Response_TX_Buffer[0] = Voltronic_RS485_Rx_Command.slaveID;
		Voltronic_RS485_Response_TX_Buffer[1] = Voltronic_RS485_Rx_Command.commandType;

		if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x01))		//Protocol Tpe
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
			Voltronic_RS485_Response_TX_Buffer[5] = 0x01;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x02))		//Protocol Version
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x11;
			Voltronic_RS485_Response_TX_Buffer[5] = 0x22;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x03))		//BMS Firmware Version
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x04;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x11;
			Voltronic_RS485_Response_TX_Buffer[5] = 0x22;
			Voltronic_RS485_Response_TX_Buffer[6] = 0x33;
			Voltronic_RS485_Response_TX_Buffer[7] = 0x44;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 8);

			Voltronic_RS485_Response_TX_Buffer[8] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[9] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 10;

		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x04))		//BMS Hardware Version
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x04;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x11;
			Voltronic_RS485_Response_TX_Buffer[5] = 0x22;
			Voltronic_RS485_Response_TX_Buffer[6] = 0x33;
			Voltronic_RS485_Response_TX_Buffer[7] = 0x44;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 8);

			Voltronic_RS485_Response_TX_Buffer[8] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[9] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 10;

		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x10))		//Number of cell
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (activeCells.totalNumberOfCellsUsed >> 8);
			Voltronic_RS485_Response_TX_Buffer[5] = (activeCells.totalNumberOfCellsUsed & 0xFF);


			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x11))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[0] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[0] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x12))		//Cell voltage2
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[1] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[1] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x13))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[2] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[2] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x14))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[3] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[3] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x15))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[4] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[4] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x16))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[5] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[5] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x17))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[6] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[6] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x18))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[7] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[7] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x19))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[8] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[8] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x1A))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[9] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[9] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x1B))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[10] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[10] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x1C))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[11] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[11] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x1D))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[12] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[12] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x1E))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[13] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[13] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x1F))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[14] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[14] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x20))		//Cell voltage1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (cellVoltageAndCurrent.cellVoltage[15] >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (cellVoltageAndCurrent.cellVoltage[15] & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x25))		//Number of Temperature
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
			Voltronic_RS485_Response_TX_Buffer[5] = (TOTAL_TEMP_SENSOR - 1);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x26))		//TS1
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (((temperatureInCelsius.BQ_CFETOFF_Temp + 273) * 10) >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = ((temperatureInCelsius.BQ_CFETOFF_Temp + 273) * 10) & 0xFF;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x27))		//TS2
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (((temperatureInCelsius.BQ_HDQ_Temp + 273) * 10) >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = ((temperatureInCelsius.BQ_HDQ_Temp + 273) * 10) & 0xFF;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x27))		//TS3
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (((temperatureInCelsius.BQ_TS3_Temp + 273) * 10) >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = ((temperatureInCelsius.BQ_TS3_Temp + 273) * 10) & 0xFF;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x27))		//TS4
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (((temperatureInCelsius.controller_TS1_Temp + 273) * 10) >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = ((temperatureInCelsius.controller_TS1_Temp + 273) * 10) & 0xFF;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x27))		//TS5
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (((temperatureInCelsius.controller_TS2_Temp + 273) * 10) >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = ((temperatureInCelsius.controller_TS2_Temp + 273) * 10) & 0xFF;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x27))		//TS6
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (((temperatureInCelsius.controller_TS3_Temp + 273) * 10) >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = ((temperatureInCelsius.controller_TS3_Temp + 273) * 10) & 0xFF;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x30))		//Module Charge Current
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x04;		//Data-Length LSB

			if(BMS_PresentStateStatus.presentStateStatus == CHARGE_STATE)
			{
				Voltronic_RS485_Response_TX_Buffer[4] = *( (char *)( &cellVoltageAndCurrent.CC2_Current + 1)) / 100;
				Voltronic_RS485_Response_TX_Buffer[5] = *( (char *)( &cellVoltageAndCurrent.CC2_Current + 1)) / 100;
				Voltronic_RS485_Response_TX_Buffer[6] = *( (char *)( &cellVoltageAndCurrent.CC2_Current + 1)) / 100;
				Voltronic_RS485_Response_TX_Buffer[7] = *( (char *)( &cellVoltageAndCurrent.CC2_Current)) / 100;
			}
			else
			{
				Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
				Voltronic_RS485_Response_TX_Buffer[5] = 0x00;
				Voltronic_RS485_Response_TX_Buffer[6] = 0x00;
				Voltronic_RS485_Response_TX_Buffer[7] = 0x00;
			}


			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 8);

			Voltronic_RS485_Response_TX_Buffer[8] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[9] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 10;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x31))		//Module Discharge Current
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x04;		//Data-Length LSB

			if(BMS_PresentStateStatus.presentStateStatus == DISCHARGE_STATE)
			{
				Voltronic_RS485_Response_TX_Buffer[4] = (*( (char *)( &cellVoltageAndCurrent.CC2_Current + 3 )) / 100);
				Voltronic_RS485_Response_TX_Buffer[5] = (*( (char *)( &cellVoltageAndCurrent.CC2_Current + 2 )) / 100);
				Voltronic_RS485_Response_TX_Buffer[6] = (*( (char *)( &cellVoltageAndCurrent.CC2_Current + 1)) / 100);
				Voltronic_RS485_Response_TX_Buffer[7] = (*( (char *)( &cellVoltageAndCurrent.CC2_Current)) / 100);
			}
			else
			{
				Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
				Voltronic_RS485_Response_TX_Buffer[5] = 0x00;
				Voltronic_RS485_Response_TX_Buffer[6] = 0x00;
				Voltronic_RS485_Response_TX_Buffer[7] = 0x00;
			}

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 8);

			Voltronic_RS485_Response_TX_Buffer[8] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[9] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 10;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x32))		//Module Voltage

		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = *( (char *)( &cellVoltageAndCurrent.stackVoltage) + 1);
			Voltronic_RS485_Response_TX_Buffer[5] = *( (char *)( &cellVoltageAndCurrent.stackVoltage));

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x33))		//SOC
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (SOC_ChargePercentage >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = SOC_ChargePercentage & 0xFF;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x34))		//Module Total Capacity
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x04;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (BMS_Initial_Ah_Capacity >> 24) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (BMS_Initial_Ah_Capacity >> 16) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[6] = (BMS_Initial_Ah_Capacity >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (BMS_Initial_Ah_Capacity & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 8);

			Voltronic_RS485_Response_TX_Buffer[8] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[9] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 10;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x40))		//Number of Cell
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (activeCells.totalNumberOfCellsUsed >> 8);
			Voltronic_RS485_Response_TX_Buffer[5] = (activeCells.totalNumberOfCellsUsed & 0xFF);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x41))		//cell 1 - 2 fault status
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = ((cellVoltageAndCurrent.cellVoltage[0] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[0] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));
			Voltronic_RS485_Response_TX_Buffer[5] = ((cellVoltageAndCurrent.cellVoltage[1] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[1] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x42))		//cell 3 - 4 fault status
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = ((cellVoltageAndCurrent.cellVoltage[2] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[2] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));
			Voltronic_RS485_Response_TX_Buffer[5] = ((cellVoltageAndCurrent.cellVoltage[3] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[3] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x43))		//cell 5 - 6 fault status
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = ((cellVoltageAndCurrent.cellVoltage[4] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[4] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));
			Voltronic_RS485_Response_TX_Buffer[5] = ((cellVoltageAndCurrent.cellVoltage[5] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[5] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x44))		//cell 7 - 8 fault status
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = ((cellVoltageAndCurrent.cellVoltage[6] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[6] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));
			Voltronic_RS485_Response_TX_Buffer[5] = ((cellVoltageAndCurrent.cellVoltage[7] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[7] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x45))		//cell 9 - 10 fault status
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = ((cellVoltageAndCurrent.cellVoltage[8] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[8] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));
			Voltronic_RS485_Response_TX_Buffer[5] = ((cellVoltageAndCurrent.cellVoltage[9] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[9] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x46))		//cell 11 - 12 fault status
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = ((cellVoltageAndCurrent.cellVoltage[10] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[10] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));
			Voltronic_RS485_Response_TX_Buffer[5] = ((cellVoltageAndCurrent.cellVoltage[11] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[11] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x47))		//cell 13 - 14 fault status
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = ((cellVoltageAndCurrent.cellVoltage[12] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[12] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));
			Voltronic_RS485_Response_TX_Buffer[5] = ((cellVoltageAndCurrent.cellVoltage[13] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[13] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x48))		//cell 15 - 16 fault status
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = ((cellVoltageAndCurrent.cellVoltage[14] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[14] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));
			Voltronic_RS485_Response_TX_Buffer[5] = ((cellVoltageAndCurrent.cellVoltage[15] < CUV_FaultConfig.faultThreshold) ? 0x1 :
													((cellVoltageAndCurrent.cellVoltage[15] > COV_FaultConfig.faultThreshold) ? 0x2 : 0x0));

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x50))		//Number of temperature sensor
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
			Voltronic_RS485_Response_TX_Buffer[5] = (TOTAL_TEMP_SENSOR - 1);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x51))		//cell TS1 - TS2 fault status
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = ((temperatureInCelsius.BQ_CFETOFF_Temp < UTC_Config.faultThreshold) ? 0x1 :
													((temperatureInCelsius.BQ_CFETOFF_Temp > OTC_Config.faultThreshold	) ? 0x2 : 0x0));
			Voltronic_RS485_Response_TX_Buffer[5] = ((temperatureInCelsius.BQ_HDQ_Temp < UTC_Config.faultThreshold) ? 0x1 :
													((temperatureInCelsius.BQ_HDQ_Temp > OTC_Config.faultThreshold	) ? 0x2 : 0x0));

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x52))		//cell TS3 - TS4 fault status
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = ((temperatureInCelsius.BQ_TS3_Temp < UTC_Config.faultThreshold) ? 0x1 :
													((temperatureInCelsius.BQ_TS3_Temp > OTC_Config.faultThreshold	) ? 0x2 : 0x0));
			Voltronic_RS485_Response_TX_Buffer[5] = ((temperatureInCelsius.controller_TS1_Temp < UTC_Config.faultThreshold) ? 0x1 :
													((temperatureInCelsius.controller_TS1_Temp > OTC_Config.faultThreshold	) ? 0x2 : 0x0));

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x53))		//cell TS5 - TS6 fault status
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = ((temperatureInCelsius.controller_TS2_Temp < UTC_Config.faultThreshold) ? 0x1 :
													((temperatureInCelsius.controller_TS2_Temp > OTC_Config.faultThreshold	) ? 0x2 : 0x0));
			Voltronic_RS485_Response_TX_Buffer[5] = ((temperatureInCelsius.controller_TS3_Temp < UTC_Config.faultThreshold) ? 0x1 :
													((temperatureInCelsius.controller_TS3_Temp > OTC_Config.faultThreshold	) ? 0x2 : 0x0));

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x60))		//battery charge voltage limit
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
			Voltronic_RS485_Response_TX_Buffer[5] = (BQ_Faults.POV_Fault == 1) ? 0x2 : 0x0;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x61))		//battery discharge voltage limit
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
			Voltronic_RS485_Response_TX_Buffer[5] = (BQ_Faults.PUV_Fault == 1) ? 0x1 : 0x0;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x62))		//cell charge voltage limit
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
			Voltronic_RS485_Response_TX_Buffer[5] = (BQ_Faults.COV_Fault == 1) ? 0x2 : 0x0;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x63))		//cell discharge voltage limit
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
			Voltronic_RS485_Response_TX_Buffer[5] = (BQ_Faults.CUV_Fault == 1) ? 0x1 : 0x0;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x64))		//Module charge current limit
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
			Voltronic_RS485_Response_TX_Buffer[5] = (BQ_Faults.OCC_Fault == 1) ? 0x2 : 0x0;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x65))		//Module discharge current limit
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
			Voltronic_RS485_Response_TX_Buffer[5] = (BQ_Faults.OCD_Fault == 1) ? 0x1 : 0x0;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x66))		//Module charge temperature limit
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
			Voltronic_RS485_Response_TX_Buffer[5] = (BQ_Faults.OTC_Fault == 1) ? 0x2 : ((BQ_Faults.UTC_Fault == 1) ? 0x1 : 0x00);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x67))		//Module discharge temperature limit
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
			Voltronic_RS485_Response_TX_Buffer[5] = (BQ_Faults.OTD_Fault == 1) ? 0x2 : ((BQ_Faults.UTD_Fault == 1) ? 0x1 : 0x00);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x68))		//Cell charge temperature limit
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
			Voltronic_RS485_Response_TX_Buffer[5] = (BQ_Faults.OTC_Fault == 1) ? 0x2 : ((BQ_Faults.UTC_Fault == 1) ? 0x1 : 0x00);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x69))		//Cell discharge temperature limit
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
			Voltronic_RS485_Response_TX_Buffer[5] = (BQ_Faults.OTD_Fault == 1) ? 0x2 : ((BQ_Faults.UTD_Fault == 1) ? 0x1 : 0x00);

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x70))		//Charge voltage limit
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = ((POV_FaultConfig.faultThreshold / 100) >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (POV_FaultConfig.faultThreshold / 100) & 0xFF;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x71))		//Discharge voltage limit
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = ((PUV_FaultConfig.faultThreshold / 100) >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (PUV_FaultConfig.faultThreshold / 100) & 0xFF;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x72))		//Charge current limit
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = ((OCC_L1_FaultConfig.faultThreshold / 100) >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = (OCC_L1_FaultConfig.faultThreshold / 100) & 0xFF;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x73))		//Discharge current limit
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB
			Voltronic_RS485_Response_TX_Buffer[4] = (( -(prot_OCD3.threshold * BMS_USER_AMP) / 100) >> 8) & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[5] = ( -(prot_OCD3.threshold * BMS_USER_AMP) / 100) & 0xFF;

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}
		else if((Voltronic_RS485_Rx_Command.startAddress[0] == 0x00) && (Voltronic_RS485_Rx_Command.startAddress[1] == 0x74))		//Charge Discharge Status
		{
			Voltronic_RS485_Response_TX_Buffer[2] = 0x00;		//Data-Length MSB
			Voltronic_RS485_Response_TX_Buffer[3] = 0x02;		//Data-Length LSB

			Voltronic_RS485_Response_TX_Buffer[4] = 0x00;
			Voltronic_RS485_Response_TX_Buffer[5] = (((SOC_ChargePercentage <= 9) && (SOC_ChargePercentage >= 5)) << 5) |
													(((SOC_ChargePercentage <= 14) && (SOC_ChargePercentage >= 10)) << 4) |
													(((SOC_ChargePercentage <= 4) && (SOC_ChargePercentage >= 0)) << 3);		//Doubt in this field....!

			Calc_CRC = Voltronic_Modbus_CRC16((uint8_t *)Voltronic_RS485_Response_TX_Buffer, 6);

			Voltronic_RS485_Response_TX_Buffer[6] = Calc_CRC & 0xFF;
			Voltronic_RS485_Response_TX_Buffer[7] = (Calc_CRC >> 8) & 0xFF;

			tempLength = 8;
		}

		RS485_RE_DE_HIGH();
		HAL_Delay(2);
		USART_TRANSMIT(&huart5, (uint8_t *)Voltronic_RS485_Response_TX_Buffer, (uint16_t)tempLength , HAL_MAX_DELAY);
		RS485_RE_DE_LOW();

		Voltronic_RS485_Rx_Command.frame_Rx_Status = VOLTRONIC_FRAME_IDLE;
	}
}
