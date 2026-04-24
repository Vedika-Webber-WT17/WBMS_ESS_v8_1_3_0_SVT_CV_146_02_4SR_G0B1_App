/*
 * protocol_pace.c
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

volatile uint8_t Pace_RS485_FrameStartingIndex = -1;
volatile int32_t Pace_RS485_Timeout_Accumulator = -1;
volatile Struct_PACE_Rx_Command PACE_RS485_Rx_Command;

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
extern volatile Struct_Fault_Parameters UTD_Config;
extern volatile int32_t controllerAccumulatedCharge;
extern volatile uint8_t highTemperatureAlarmStatus;
extern int16_t temperatureArray[];
extern volatile uint8_t IgnitionKeyStatus;
extern volatile uint8_t chargerDetectionFlag;

void Filter_Pace_Rx_Command(void)
{
	PACE_RS485_Rx_Command.slaveID			=  RS485_RX_Buffer[Pace_RS485_FrameStartingIndex];
	PACE_RS485_Rx_Command.functionType		=  RS485_RX_Buffer[Pace_RS485_FrameStartingIndex + 1];
	PACE_RS485_Rx_Command.startAddress		= (RS485_RX_Buffer[Pace_RS485_FrameStartingIndex + 2] << 8) | (RS485_RX_Buffer[Pace_RS485_FrameStartingIndex + 3]);
	PACE_RS485_Rx_Command.NumOfRegister 	= (RS485_RX_Buffer[Pace_RS485_FrameStartingIndex + 4] << 8) | (RS485_RX_Buffer[Pace_RS485_FrameStartingIndex + 5]);
	PACE_RS485_Rx_Command.Checksum 			= (RS485_RX_Buffer[Pace_RS485_FrameStartingIndex + 7] << 8) | (RS485_RX_Buffer[Pace_RS485_FrameStartingIndex + 6]);

	PACE_RS485_Rx_Command.frame_Rx_Status 	= PACE_FRAME_RECEIVED_AT_ISR;
	PACE_RS485_Response();
}

volatile uint8_t PACE_RS485_Response_TX_Buffer[100];
static uint16_t PACE_Calc_CRC;

static Enum_PACE_Rx_Command_Error PACE_RxCommandError;

static const uint8_t crc_High_table[256] = {
    0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,
    0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,
    0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,
    0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,
    0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,
    0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,
    0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,
    0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,
    0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,
    0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,
    0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,
    0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,
    0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,
    0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,
    0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40,0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,
    0x00,0xC1,0x81,0x40,0x01,0xC0,0x80,0x41,0x01,0xC0,0x80,0x41,0x00,0xC1,0x81,0x40
};

static const uint8_t crc_Low_table[256] = {
    0x00,0xC0,0xC1,0x01,0xC3,0x03,0x02,0xC2,0xC6,0x06,0x07,0xC7,0x05,0xC5,0xC4,0x04,
    0xCC,0x0C,0x0D,0xCD,0x0F,0xCF,0xCE,0x0E,0x0A,0xCA,0xCB,0x0B,0xC9,0x09,0x08,0xC8,
    0xD8,0x18,0x19,0xD9,0x1B,0xDB,0xDA,0x1A,0x1E,0xDE,0xDF,0x1F,0xDD,0x1D,0x1C,0xDC,
    0x14,0xD4,0xD5,0x15,0xD7,0x17,0x16,0xD6,0xD2,0x12,0x13,0xD3,0x11,0xD1,0xD0,0x10,
    0xF0,0x30,0x31,0xF1,0x33,0xF3,0xF2,0x32,0x36,0xF6,0xF7,0x37,0xF5,0x35,0x34,0xF4,
    0x3C,0xFC,0xFD,0x3D,0xFF,0x3F,0x3E,0xFE,0xFA,0x3A,0x3B,0xFB,0x39,0xF9,0xF8,0x38,
    0x28,0xE8,0xE9,0x29,0xEB,0x2B,0x2A,0xEA,0xEE,0x2E,0x2F,0xEF,0x2D,0xED,0xEC,0x2C,
    0xE4,0x24,0x25,0xE5,0x27,0xE7,0xE6,0x26,0x22,0xE2,0xE3,0x23,0xE1,0x21,0x20,0xE0,
    0xA0,0x60,0x61,0xA1,0x63,0xA3,0xA2,0x62,0x66,0xA6,0xA7,0x67,0xA5,0x65,0x64,0xA4,
    0x6C,0xAC,0xAD,0x6D,0xAF,0x6F,0x6E,0xAE,0xAA,0x6A,0x6B,0xAB,0x69,0xA9,0xA8,0x68,
    0x78,0xB8,0xB9,0x79,0xBB,0x7B,0x7A,0xBA,0xBE,0x7E,0x7F,0xBF,0x7D,0xBD,0xBC,0x7C,
    0xB4,0x74,0x75,0xB5,0x77,0xB7,0xB6,0x76,0x72,0xB2,0xB3,0x73,0xB1,0x71,0x70,0xB0,
    0x50,0x90,0x91,0x51,0x93,0x53,0x52,0x92,0x96,0x56,0x57,0x97,0x55,0x95,0x94,0x54,
    0x9C,0x5C,0x5D,0x9D,0x5F,0x9F,0x9E,0x5E,0x5A,0x9A,0x9B,0x5B,0x99,0x59,0x58,0x98,
    0x88,0x48,0x49,0x89,0x4B,0x8B,0x8A,0x4A,0x4E,0x8E,0x8F,0x4F,0x8D,0x4D,0x4C,0x8C,
    0x44,0x84,0x85,0x45,0x87,0x47,0x46,0x86,0x82,0x42,0x43,0x83,0x41,0x81,0x80,0x40
};

uint16_t PACE_Modbus_CRC16(volatile uint8_t *buf, uint16_t len)
{
    volatile uint8_t High = 0xFF, Low = 0xFF, idx;
    while (len--)
    {
        idx = Low ^ *buf++;
        Low = High ^ crc_High_table[idx];
        High = crc_Low_table[idx];
    }
    return ((uint16_t)High << 8) | Low;
}

static uint8_t PACE_read_register(uint16_t addr, uint16_t *val)
{
    // --- Live data ---
    if(addr == REG_CURRENT)
    {
    	*val = (cellVoltageAndCurrent.CC2_Current / 10); //g_bms.current_10mA;
    	return true;
    }
    if(addr == REG_PACK_VOLTAGE)
    {
    	*val = (cellVoltageAndCurrent.stackVoltage / 10);//g_bms.pack_voltage_10mV;
    	return true;
    }
    if(addr == REG_SOC)
    {
    	*val = SOC_ChargePercentage;//g_bms.soc_pct;
    	return true;
    }
    if(addr == REG_SOH)
    {
    	*val = (100 - SOH_DropPercentage);	//g_bms.soh_pct;
    	return true;
    }
    if(addr == REG_REMAIN_CAPACITY)
    {
    	*val = (controllerAccumulatedCharge / 10);	//g_bms.remain_capacity_10mAh;
    	return true;
    }
    if(addr == REG_FULL_CAPACITY)
    {
    	*val = (BMS_Initial_Ah_Capacity / 10);		//g_bms.full_capacity_10mAh;
    	return true;
    }
    if(addr == REG_DESIGN_CAPACITY)
    {
    	*val = (BMS_Initial_Ah_Capacity / 10);		//g_bms.design_capacity_10mAh;
    	return true;
    }
    if(addr == REG_CYCLE_COUNT)
    {
    	*val = BMS_CycleCount;		//g_bms.cycle_count;
    	return true;
    }
    if(addr == REG_RESERVED_0008)
    {
    	*val = 0x0000;
    	return true;
    }
    if(addr == REG_WARNING_FLAG)
    {
    	*val = 0x00;
    	return true;
    }
    if(addr == REG_PROTECTION_FLAG)
    {
    	*val = (BQ_Faults.COV_Fault | (BQ_Faults.CUV_Fault << 1) | (BQ_Faults.POV_Fault << 2) | (BQ_Faults.PUV_Fault << 3) | (BQ_Faults.OCC_Fault << 4) | (BQ_Faults.OCD_Fault << 5) | (BQ_Faults.SCD_Fault << 6) | (BQ_Faults.POV_Fault << 7)
    			| (BQ_Faults.OTC_Fault << 8) | (BQ_Faults.OTD_Fault << 9) | (BQ_Faults.UTC_Fault << 10) | (BQ_Faults.UTD_Fault << 11) | (highTemperatureAlarmStatus << 12)); //g_bms.protection_flags;
    	return true;
    }
    if(addr == REG_STATUS_FLAG)
    {
    	*val = 0x0000 | (BQ_Faults.CFETF_PF | (BQ_Faults.DFETF_PF << 1) | ((BMS_PresentStateStatus.presentStateStatus == CHARGE_STATE) << 8) | ((BMS_PresentStateStatus.presentStateStatus == DISCHARGE_STATE) << 9)
    			| ((chargerDetectionFlag && BQ_ReedBack_CHGFET_Status) << 10) | ((IgnitionKeyStatus && BQ_ReedBack_DSGFET_Status) << 11));
    	return true;
    }
    if(addr == REG_BALANCE_STATUS)
    {
    	*val = cellBalanceStatus.cellBalanceActiveFlag;
    	return true;
    }

    // Reserved 0x0013–0x0014
    if(addr >= 0x000D && addr <= 0x000E)
    {
    	*val = 0x0000;
    	return true;
    }

    // Cell voltages 0x0015–0x0024 (16 cells)
    if(addr >= REG_CELL_VOLT_BASE && addr <= (REG_CELL_VOLT_BASE + 15))
    {
        *val = cellVoltageAndCurrent.cellVoltage[addr - REG_CELL_VOLT_BASE];
        return true;
    }

    // Cell temps 0x0031–0x0034 (4 sensors)
    if(addr >= REG_CELL_TEMP_BASE && addr <= (REG_CELL_TEMP_BASE + 3))
    {
        *val = temperatureArray[addr - REG_CELL_TEMP_BASE];
        return true;
    }

    if(addr == REG_MOSFET_TEMP)
    {
    	*val = temperatureInCelsius.controller_TS4_Temp;
    	return true;
    }
    if(addr == REG_ENV_TEMP)
    {
    	*val = 0x00;
    	return true;
    }
    if(addr == REG_CHG_VOLT_LIMIT)
    {
    	*val = CAN_CHGR_DEFAULT_SET_VOLTAGE;
    	return true;
    }
    if(addr == REG_CHG_CURR_LIMIT)
    {
    	*val = CAN_CHGR_DEFAULT_SET_CURRENT;
    	return true;
    }
    if(addr == REG_DISCHG_CURR_LIMIT)
    {
    	*val = (prot_OCD3.threshold / 10);
    	return true;
    }

    // --- Protection thresholds ---
    if(addr == REG_PACK_OV_ALARM)
    {
    	*val = (POV_FaultConfig.faultThreshold - 500);
    	return true;
    }
    if(addr == REG_PACK_OV_PROTECT)
    {
    	*val = POV_FaultConfig.faultThreshold;
    	return true;
    }
    if(addr == REG_PACK_OV_RELEASE)
    {
    	*val = POV_FaultConfig.recoveryThreshold_1;
    	return true;
    }
    if(addr == REG_PACK_OV_DELAY)
    {
    	*val = POV_FaultConfig.faultTriggerDelay * 10;
    return true;
    }
    if(addr == REG_CELL_OV_ALARM)
    {
    	*val = COV_FaultConfig.faultThreshold - 50;
    	return true;
    }
    if(addr == REG_CELL_OV_PROTECT)
    {
    	*val = COV_FaultConfig.faultThreshold;
    	return true;
    }
    if(addr == REG_CELL_OV_RELEASE)
    {
    	*val = COV_FaultConfig.recoveryThreshold_1;
    	return true;
    }
    if(addr == REG_CELL_OV_DELAY)
    {
    	*val = COV_FaultConfig.faultTriggerDelay * 10;
    	return true;
    }
    if(addr == REG_PACK_UV_ALARM)
    {
    	*val = PUV_FaultConfig.faultThreshold - 500;
    	return true;
    }
    if(addr == REG_PACK_UV_PROTECT)
    {
    	*val = PUV_FaultConfig.faultThreshold;
    	return true;
    }
    if(addr == REG_PACK_UV_RELEASE)
    {
    	*val = PUV_FaultConfig.recoveryThreshold_1;
    	return true;
    }
    if(addr == REG_PACK_UV_DELAY)
    {
    	*val = PUV_FaultConfig.faultTriggerDelay * 10;
    	return true;
    }
    if(addr == REG_CELL_UV_ALARM)
    { *val = CUV_FaultConfig.faultThreshold - 50;
    return true;
    }
    if(addr == REG_CELL_UV_PROTECT)
    {
    	*val = CUV_FaultConfig.faultThreshold;
    return true;
    }
    if(addr == REG_CELL_UV_RELEASE)
    {
    	*val = CUV_FaultConfig.recoveryThreshold_1;
    	return true;
    }
    if(addr == REG_CELL_UV_DELAY)
    {
    	*val = CUV_FaultConfig.faultTriggerDelay * 10;
    	return true;
    }
    if(addr == REG_CHG_OC_ALARM)
    {
    	*val = ((OCC_L1_FaultConfig.faultThreshold - 5000) / 1000);
    	return true;
    }
    if(addr == REG_CHG_OC_PROTECT)
    {
    	*val = (OCC_L1_FaultConfig.faultThreshold / 1000);
    	return true;
    }
    if(addr == REG_CHG_OC_DELAY)
    {
    	*val = OCC_L1_FaultConfig.faultTriggerDelay * 10;
    	return true;
    }
    if(addr == REG_DISCHG_OC_ALARM)
    {
    	*val = (prot_OCD3.threshold / 100) - 5;
    	return true;
    }
    if(addr == REG_DISCHG_OC_PROTECT)
    {
    	*val = (prot_OCD3.threshold / 100);
    	return true;
    }
    if(addr == REG_DISCHG_OC_DELAY)
    {
    	*val = (prot_OCD3.delay * 10);
    	return true;
    }
    if(addr == REG_DISCHG_OC2_PROTECT)
    {
    	*val = (prot_OCD1.threshold * BMS_SENS_RESISTOR_VALUE * 2);
    	return true;
    }
    if(addr == REG_DISCHG_OC2_DELAY)
    {
    	*val = 0x00;
    	return true;
    }
    if(addr == REG_CHG_OT_ALARM)
    {
    	*val = ((OTC_Config.faultThreshold - 3) * 10);
    	return true;
    }
    if(addr == REG_CHG_OT_PROTECT)
    {
    	*val = (OTC_Config.faultThreshold * 10);
    	return true;
    }
    if(addr == REG_CHG_OT_RELEASE)
    {
    	*val = (OTC_Config.recoveryThreshold_1 * 10);
    	return true;
    }
    if(addr == REG_DISCHG_OT_ALARM)
    {
    	*val = ((OTD_Config.faultThreshold - 3) * 10);
    	return true;
    }
    if(addr == REG_DISCHG_OT_PROTECT)
    {
    	*val = (OTD_Config.faultThreshold * 10);
    	return true;
    }
    if(addr == REG_DISCHG_OT_RELEASE)
    {
    	*val = (OTD_Config.recoveryThreshold_1 * 10);
    	return true;
    }
    if(addr == REG_CHG_UT_ALARM)
    {
    	*val = ((UTC_Config.faultThreshold - 3) * 10);
    	return true;
    }
    if(addr == REG_CHG_UT_PROTECT)
    {
    	*val = (UTC_Config.faultThreshold * 10);
    	return true;
    }
    if(addr == REG_CHG_UT_RELEASE)
    {
    	*val = (UTC_Config.recoveryThreshold_1 * 10);
    	return true;
    }
    if(addr == REG_DISCHG_UT_ALARM)
    {
    	*val = ((UTD_Config.faultThreshold - 3) * 10);
    	return true;
    }
    if(addr == REG_DISCHG_UT_PROTECT)
    {
    	*val = (UTD_Config.faultThreshold * 10);
    	return true;
    }
    if(addr == REG_DISCHG_UT_RELEASE)
    {
    	*val = (UTD_Config.recoveryThreshold_1 * 10);
    	return true;
    }

    return false; // unknown register
}

void PACEFrameIntegrityCheck(void)
{
	if(PACE_RS485_Rx_Command.frame_Rx_Status == PACE_FRAME_RECEIVED_AT_ISR)
	{
//		PACE_Calc_CRC = PACE_Modbus_CRC16((uint8_t *) &RS485_RX_Buffer[Pace_RS485_FrameStartingIndex],6);

		if(PACE_RS485_Rx_Command.functionType != 0x03 /*read-Function*/)
		{
			PACE_RxCommandError = PACE_ILLEGAL_FUNCTION_CODE;
		}
		else if((PACE_RS485_Rx_Command.NumOfRegister == 0) || (PACE_RS485_Rx_Command.NumOfRegister > 125))
		{
			PACE_RxCommandError = PACE_ILLEGAL_DATA_OPERATION_ERROR;
		}
/*		else if(PACE_Calc_CRC != PACE_RS485_Rx_Command.Checksum)
		{
			PACE_RxCommandError = PACE_CRC_FAILURE;
		} */
		else
		{
			PACE_RxCommandError = PACE_FRAME_NORMAL;
		}

		PACE_RS485_Rx_Command.frame_Rx_Status = PACE_FRAME_FILTER_DONE;
	}
}

void PACE_RS485_Response(void)
{
	PACEFrameIntegrityCheck(); 		//checking any error are present in the frame

	if((PACE_RxCommandError == PACE_FRAME_NORMAL) && (PACE_RS485_Rx_Command.frame_Rx_Status == PACE_FRAME_FILTER_DONE))
	{
		//process normal response
		PACE_RS485_FrameFilter();
		Pace_RS485_FrameStartingIndex = -1;

	}
	else
	{
		//process error response
		if(PACE_RS485_Rx_Command.frame_Rx_Status == PACE_FRAME_FILTER_DONE)
		{
            // CRC errors are silently discarded (no response per Modbus spec)
            if(PACE_RxCommandError == PACE_CRC_FAILURE)
            {
                PACE_RS485_Rx_Command.frame_Rx_Status = PACE_FRAME_IDLE;
                Pace_RS485_FrameStartingIndex      = -1;

                return;
            }

			PACE_RS485_Response_TX_Buffer[0] = PACE_RS485_Rx_Command.slaveID;
			PACE_RS485_Response_TX_Buffer[1] = (PACE_RS485_Rx_Command.functionType + 0x80);
			PACE_RS485_Response_TX_Buffer[2] = PACE_RxCommandError;

			PACE_Calc_CRC = PACE_Modbus_CRC16((uint8_t *)PACE_RS485_Response_TX_Buffer,3);

			PACE_RS485_Response_TX_Buffer[3] = PACE_Calc_CRC & 0xFF;
			PACE_RS485_Response_TX_Buffer[4] = (PACE_Calc_CRC >> 8) & 0xFF;

			RS485_RE_DE_HIGH();
			HAL_Delay(2);
			USART_TRANSMIT(&huart5, (uint8_t *)PACE_RS485_Response_TX_Buffer, (uint16_t)5 , HAL_MAX_DELAY);
			RS485_RE_DE_LOW();

			PACE_RS485_Rx_Command.frame_Rx_Status = PACE_FRAME_IDLE;
			Pace_RS485_FrameStartingIndex = -1;

		}
	}
}

static uint8_t PACE_dataLength;
static uint16_t parseData;
static uint16_t PACE_FrameLength;

void PACE_RS485_FrameFilter(void)
{
	if(PACE_RS485_Rx_Command.frame_Rx_Status == PACE_FRAME_FILTER_DONE)
	{
	    PACE_dataLength = PACE_RS485_Rx_Command.NumOfRegister * 2;					// bytes of register data
	    PACE_FrameLength = 3 + PACE_dataLength + 2;									// total frame size

	    PACE_RS485_Response_TX_Buffer[0] = PACE_RS485_Rx_Command.slaveID;
	    PACE_RS485_Response_TX_Buffer[1] = PACE_RS485_Rx_Command.functionType;
	    PACE_RS485_Response_TX_Buffer[2] = (uint8_t)PACE_dataLength;				// byte count

		for(volatile uint16_t i = 0; i < PACE_RS485_Rx_Command.NumOfRegister; i++)
		{
			if(!PACE_read_register(PACE_RS485_Rx_Command.startAddress + i, &parseData)) //Error Response : Illegal register address 0x02
			{
			    PACE_RS485_Response_TX_Buffer[1] = PACE_RS485_Rx_Command.functionType;
			    PACE_RS485_Response_TX_Buffer[2] = (0x02 + 0x80);					// byte count

				// Append CRC over everything except the CRC bytes themselves
				PACE_Calc_CRC = PACE_Modbus_CRC16(PACE_RS485_Response_TX_Buffer, 3 + PACE_dataLength);

				PACE_RS485_Response_TX_Buffer[3] = (uint8_t)(PACE_Calc_CRC & 0xFF);		// CRC Lo first
				PACE_RS485_Response_TX_Buffer[4] = (uint8_t)(PACE_Calc_CRC >> 8);			// CRC Hi

				RS485_RE_DE_HIGH();
				HAL_Delay(2);
				USART_TRANSMIT(&huart5, (uint8_t *)PACE_RS485_Response_TX_Buffer, (uint16_t)5 , HAL_MAX_DELAY);
				RS485_RE_DE_LOW();

				PACE_RS485_Rx_Command.frame_Rx_Status = PACE_FRAME_IDLE;

				Pace_RS485_FrameStartingIndex      = -1;
				return;
			}

			PACE_RS485_Response_TX_Buffer[3 + i * 2]     = (uint8_t)(parseData >> 8);					// Hi byte first
			PACE_RS485_Response_TX_Buffer[3 + i * 2 + 1] = (uint8_t)(parseData & 0xFF);  				// Lo byte second

			parseData = 0x0000;

		}

		// Append CRC over everything except the CRC bytes themselves
		PACE_Calc_CRC = PACE_Modbus_CRC16(PACE_RS485_Response_TX_Buffer, 3 + PACE_dataLength);

		PACE_RS485_Response_TX_Buffer[3 + PACE_dataLength]     = (uint8_t)(PACE_Calc_CRC & 0xFF);		// CRC Lo first
		PACE_RS485_Response_TX_Buffer[3 + PACE_dataLength + 1] = (uint8_t)(PACE_Calc_CRC >> 8);			// CRC Hi

		RS485_RE_DE_HIGH();
		HAL_Delay(2);
		USART_TRANSMIT(&huart5, (uint8_t *)PACE_RS485_Response_TX_Buffer, (uint16_t)PACE_FrameLength , HAL_MAX_DELAY);
		RS485_RE_DE_LOW();

		PACE_RS485_Rx_Command.frame_Rx_Status = PACE_FRAME_IDLE;

		Pace_RS485_FrameStartingIndex      = -1;
	}

}



