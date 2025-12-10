/*
 * m95p32_eeprom_update.c
 *
 *  Created on: 29-Nov-2023
 *      Author: Admin
 */

#include "wec_std_library.h"
#include "bms_config.h"
#include "fault_and_recovery.h"

#include "state_update.h"
#include "m95p32_eeprom_update.h"
#include "temperature_sensor_update.h"
#include "bms_serial_can_communication_update.h"

Struct_M95P32_EEPROM_Status M95P32_EEPROM_Status;

/*Written by @analyzeAndUpdateDataTo_M95P32_EEPROM, @M95P32_EEPROM_Initial_Setup, @M95P32_EEPROM_Erase_All_Pages and
 * read by @analyzeAndUpdateDataTo_M95P32_EEPROM, @M95P32_EEPROM_Initial_Setup, @EEPROM_DataRequestHandle*/
volatile Struct_M95P32_EEPROM_MetaData M95P32_EEPROM_MetaData;
Struct_M95P32_EEPROM_Config M95P32_EEPROM_Config;
Struct_M95P32_EEPROM_Data_Backup M95P32_EEPROM_DataBackup;

//Struct_M95P32_EEPROM_Data_Backup M95P32_EEPROM_DataBackupRead;

int32_t M95P32_EEPROM_DataUpdateAccumulator = -1;

/**********extern symbol section start**********/
extern SPI_HandleTypeDef hspi2;
extern uint8_t buffer[];

extern volatile uint16_t BMS_RestartCounter;
extern volatile uint32_t RTC_TimeAccumulator;

extern volatile Struct_BQ769xx_Faults BQ_Faults;
extern volatile uint8_t thermalRunawayStatus;
extern volatile uint8_t highTemperatureAlarmStatus;
extern volatile uint8_t BMS_WarningFalg;
extern volatile uint8_t cellDisconnectStatus;
extern volatile Struct_Fault_Parameters highTemperatureAlarm_Config;
extern volatile uint8_t thermalRunawayMaxCellThreshold;
extern volatile uint8_t thermalRunaway_dT_Threshold;

extern volatile Struct_BMS_Present_State_Status BMS_PresentStateStatus;
extern volatile uint8_t IgnitionKeyStatus;
extern volatile uint8_t chargerDetectionFlag;
extern volatile uint8_t BQ_ReedBack_CHGFET_Status, BQ_ReedBack_DSGFET_Status;
extern volatile uint8_t read_BQ_SleepStateStatus;
extern volatile uint8_t chargerConnectionStatus;
extern volatile uint8_t chargeTerminationStatus;
//extern volatile uint16_t BQ_WriteBalanceFlagFromSubCommand;
extern volatile uint16_t serialPrintBalanceStatus;

extern volatile Struct_BMS_CellVolt_And_Current cellVoltageAndCurrent;
extern volatile int16_t maxCellVoltage, minCellVoltage, cellVoltDifference;
extern volatile uint8_t maxCellVoltageIndex, minCellVoltageIndex;
extern volatile int32_t averageCellVoltage;
extern volatile int16_t serialPrintCellVoltages[];

extern volatile Struct_Tempearature_In_Celsius temperatureInCelsius;
extern volatile int16_t maxCellTemperature, minCellTemperature;
extern volatile uint8_t maxCellTempIndex, minCellTempIndex;
extern volatile int16_t secondMaxCellTemperature;
extern volatile int16_t MOSFET_TemperatureActualValue;

extern volatile int32_t controllerAccumulatedCharge;
extern volatile int16_t SOC_ChargePercentage;
extern volatile uint32_t BMS_CycleCount;
extern volatile uint16_t SOH_DropPercentage;

extern volatile uint8_t M95P32_EEPROM_EraseStatus;

/**********extern symbol section end**********/

static void initializeDataFrame()
{
	WEC_STD_Library_memset((void *)&M95P32_EEPROM_DataBackup, 0, sizeof(M95P32_EEPROM_DataBackup));

	M95P32_EEPROM_DataBackup.max_BAT_Volt 				= (cellVoltageAndCurrent.stackVoltage / 10);
	M95P32_EEPROM_DataBackup.min_BAT_Volt 				= (cellVoltageAndCurrent.stackVoltage / 10);

	M95P32_EEPROM_DataBackup.max_Pack_Volt 				= (cellVoltageAndCurrent.PACK_PinVoltage / 10);
	M95P32_EEPROM_DataBackup.min_Pack_Volt 				= (cellVoltageAndCurrent.PACK_PinVoltage / 10);

	M95P32_EEPROM_DataBackup.max_BAT_Current 			= (cellVoltageAndCurrent.CC2_Current / 10);
	M95P32_EEPROM_DataBackup.min_BAT_Current 			= (cellVoltageAndCurrent.CC2_Current / 10);

	M95P32_EEPROM_DataBackup.maxCellTempValue 			= maxCellTemperature;
	M95P32_EEPROM_DataBackup.maxCellTempIndex 			= maxCellTempIndex + 1;

	M95P32_EEPROM_DataBackup.minCellTempValue 			= minCellTemperature;
	M95P32_EEPROM_DataBackup.minCellTempIndex 			= minCellTempIndex + 1;

	M95P32_EEPROM_DataBackup.maxCellVoltDifference 		= cellVoltDifference;
	M95P32_EEPROM_DataBackup.minCellVoltDifference 		= cellVoltDifference;

	M95P32_EEPROM_DataBackup.AFE_Temp_Max 				= temperatureInCelsius.BQ_InternalTemp;
	M95P32_EEPROM_DataBackup.AFE_Temp_Min 				= temperatureInCelsius.BQ_InternalTemp;

	M95P32_EEPROM_DataBackup.MOSFET_Temp_Max 			= temperatureInCelsius.controller_TS4_Temp;
	M95P32_EEPROM_DataBackup.MOSFET_Temp_Min 			= temperatureInCelsius.controller_TS4_Temp;

	M95P32_EEPROM_DataBackup.max_SOC 					= SOC_ChargePercentage;
	M95P32_EEPROM_DataBackup.min_SOC 					= SOC_ChargePercentage;

	M95P32_EEPROM_DataBackup.maxCellVolt = maxCellVoltage;
	M95P32_EEPROM_DataBackup.maxCellVoltIndex = maxCellVoltageIndex + 1;
	M95P32_EEPROM_DataBackup.differenceAtMaxVolt = cellVoltDifference;
	M95P32_EEPROM_DataBackup.AverageAtMaxVolt = averageCellVoltage;
	M95P32_EEPROM_DataBackup.CurentAtMaxVolt = (cellVoltageAndCurrent.CC2_Current / 10);

	M95P32_EEPROM_DataBackup.minCellVolt = minCellVoltage;
	M95P32_EEPROM_DataBackup.minCellVoltIndex = minCellVoltageIndex + 1;
	M95P32_EEPROM_DataBackup.differenceAtMinVolt = cellVoltDifference;
	M95P32_EEPROM_DataBackup.AverageAtMinVolt = averageCellVoltage;
	M95P32_EEPROM_DataBackup.CurentAtMinVolt = (cellVoltageAndCurrent.CC2_Current / 10);

	M95P32_EEPROM_DataBackup.faults = 0;
	M95P32_EEPROM_DataBackup.balancingStatus = 0;

	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[0] = serialPrintCellVoltages[0];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[1] = serialPrintCellVoltages[1];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[2] = serialPrintCellVoltages[2];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[3] = serialPrintCellVoltages[3];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[4] = serialPrintCellVoltages[4];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[5] = serialPrintCellVoltages[5];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[6] = serialPrintCellVoltages[6];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[7] = serialPrintCellVoltages[7];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[8] = serialPrintCellVoltages[8];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[9] = serialPrintCellVoltages[9];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[10] = serialPrintCellVoltages[10];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[11] = serialPrintCellVoltages[11];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[12] = serialPrintCellVoltages[12];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[13] = serialPrintCellVoltages[13];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[14] = serialPrintCellVoltages[14];
	M95P32_EEPROM_DataBackup.cellVoltageSnapShot[15] = serialPrintCellVoltages[15];

	M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[0] = temperatureInCelsius.BQ_CFETOFF_Temp;
	M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[1] = temperatureInCelsius.BQ_HDQ_Temp;
	M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[2] = temperatureInCelsius.BQ_TS3_Temp;
	M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[3] = temperatureInCelsius.controller_TS1_Temp;
	M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[4] = temperatureInCelsius.controller_TS2_Temp;
	M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[5] = temperatureInCelsius.controller_TS3_Temp;
	M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[6] = temperatureInCelsius.BQ_InternalTemp;
	M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[7] = temperatureInCelsius.controller_TS4_Temp;

	M95P32_EEPROM_DataBackup.screenshotTimeStamp = RTC_TimeAccumulator;

}

static void analyzeDataFrom_BMS()
{
	if(M95P32_EEPROM_DataUpdateAccumulator == 0)
	{
		initializeDataFrame();
	}

	M95P32_EEPROM_DataBackup.nodeTrackStatus 	= 1;
	M95P32_EEPROM_DataBackup.BMS_upTime 		= RTC_TimeAccumulator;

	M95P32_EEPROM_DataBackup.max_BAT_Volt 		= ((cellVoltageAndCurrent.stackVoltage / 10) >= M95P32_EEPROM_DataBackup.max_BAT_Volt) ?
			(cellVoltageAndCurrent.stackVoltage / 10) : M95P32_EEPROM_DataBackup.max_BAT_Volt;
	M95P32_EEPROM_DataBackup.min_BAT_Volt 		= ((cellVoltageAndCurrent.stackVoltage / 10) <= M95P32_EEPROM_DataBackup.min_BAT_Volt) ?
			(cellVoltageAndCurrent.stackVoltage / 10) : M95P32_EEPROM_DataBackup.min_BAT_Volt;

	M95P32_EEPROM_DataBackup.max_Pack_Volt 		= ((cellVoltageAndCurrent.PACK_PinVoltage / 10) >= M95P32_EEPROM_DataBackup.max_Pack_Volt) ?
			(cellVoltageAndCurrent.PACK_PinVoltage / 10) : M95P32_EEPROM_DataBackup.max_Pack_Volt;
	M95P32_EEPROM_DataBackup.min_Pack_Volt 		= ((cellVoltageAndCurrent.PACK_PinVoltage / 10) <= M95P32_EEPROM_DataBackup.min_Pack_Volt) ?
			(cellVoltageAndCurrent.PACK_PinVoltage / 10) : M95P32_EEPROM_DataBackup.min_Pack_Volt;

	M95P32_EEPROM_DataBackup.max_BAT_Current 		= ((cellVoltageAndCurrent.CC2_Current / 10) >= M95P32_EEPROM_DataBackup.max_BAT_Current) ?
			(cellVoltageAndCurrent.CC2_Current / 10) : M95P32_EEPROM_DataBackup.max_BAT_Current;
	M95P32_EEPROM_DataBackup.min_BAT_Current 		= ((cellVoltageAndCurrent.CC2_Current / 10) <= M95P32_EEPROM_DataBackup.min_BAT_Current) ?
			(cellVoltageAndCurrent.CC2_Current / 10) : M95P32_EEPROM_DataBackup.min_BAT_Current;

	M95P32_EEPROM_DataBackup.maxCellTempValue 		= (maxCellTemperature >= M95P32_EEPROM_DataBackup.maxCellTempValue) ?
			maxCellTemperature : M95P32_EEPROM_DataBackup.maxCellTempValue;
	M95P32_EEPROM_DataBackup.maxCellTempIndex 		= (maxCellTemperature >= M95P32_EEPROM_DataBackup.maxCellTempValue) ?
			(maxCellTempIndex + 1) : M95P32_EEPROM_DataBackup.maxCellTempIndex;

	M95P32_EEPROM_DataBackup.minCellTempValue 		= (minCellTemperature <= M95P32_EEPROM_DataBackup.minCellTempValue) ?
			minCellTemperature : M95P32_EEPROM_DataBackup.minCellTempValue;
	M95P32_EEPROM_DataBackup.minCellTempIndex 		= (minCellTemperature <= M95P32_EEPROM_DataBackup.minCellTempValue) ?
			(minCellTempIndex + 1) : M95P32_EEPROM_DataBackup.minCellTempIndex;

	M95P32_EEPROM_DataBackup.maxCellVoltDifference 		= (cellVoltDifference >= M95P32_EEPROM_DataBackup.maxCellVoltDifference) ?
			cellVoltDifference : M95P32_EEPROM_DataBackup.maxCellVoltDifference;
	M95P32_EEPROM_DataBackup.minCellVoltDifference 		= (cellVoltDifference <= M95P32_EEPROM_DataBackup.minCellVoltDifference) ?
			cellVoltDifference : M95P32_EEPROM_DataBackup.minCellVoltDifference;

	M95P32_EEPROM_DataBackup.AFE_Temp_Max 		= (temperatureInCelsius.BQ_InternalTemp >= M95P32_EEPROM_DataBackup.AFE_Temp_Max) ?
			temperatureInCelsius.BQ_InternalTemp : M95P32_EEPROM_DataBackup.AFE_Temp_Max;
	M95P32_EEPROM_DataBackup.AFE_Temp_Min 		= (temperatureInCelsius.BQ_InternalTemp <= M95P32_EEPROM_DataBackup.AFE_Temp_Min) ?
			temperatureInCelsius.BQ_InternalTemp : M95P32_EEPROM_DataBackup.AFE_Temp_Min;

	M95P32_EEPROM_DataBackup.MOSFET_Temp_Max 		= (temperatureInCelsius.controller_TS4_Temp >= M95P32_EEPROM_DataBackup.MOSFET_Temp_Max) ?
			temperatureInCelsius.controller_TS4_Temp : M95P32_EEPROM_DataBackup.MOSFET_Temp_Max;
	M95P32_EEPROM_DataBackup.MOSFET_Temp_Min 		= (temperatureInCelsius.controller_TS4_Temp <= M95P32_EEPROM_DataBackup.MOSFET_Temp_Min) ?
			temperatureInCelsius.controller_TS4_Temp : M95P32_EEPROM_DataBackup.MOSFET_Temp_Min;

	M95P32_EEPROM_DataBackup.max_SOC 		= (SOC_ChargePercentage >= M95P32_EEPROM_DataBackup.max_SOC) ?
			SOC_ChargePercentage : M95P32_EEPROM_DataBackup.max_SOC;
	M95P32_EEPROM_DataBackup.min_SOC 		= (SOC_ChargePercentage <= M95P32_EEPROM_DataBackup.min_SOC) ?
			SOC_ChargePercentage : M95P32_EEPROM_DataBackup.min_SOC;

	if(maxCellVoltage > M95P32_EEPROM_DataBackup.maxCellVolt)
	{
		M95P32_EEPROM_DataBackup.maxCellVolt = maxCellVoltage;
		M95P32_EEPROM_DataBackup.maxCellVoltIndex = (maxCellVoltageIndex + 1);
		M95P32_EEPROM_DataBackup.differenceAtMaxVolt = cellVoltDifference;
		M95P32_EEPROM_DataBackup.AverageAtMaxVolt = averageCellVoltage;
		M95P32_EEPROM_DataBackup.CurentAtMaxVolt = (cellVoltageAndCurrent.CC2_Current / 10);
	}

	if(minCellVoltage < M95P32_EEPROM_DataBackup.minCellVolt)
	{
		M95P32_EEPROM_DataBackup.minCellVolt = minCellVoltage;
		M95P32_EEPROM_DataBackup.minCellVoltIndex = (minCellVoltageIndex + 1);
		M95P32_EEPROM_DataBackup.differenceAtMinVolt = cellVoltDifference;
		M95P32_EEPROM_DataBackup.AverageAtMinVolt = averageCellVoltage;
		M95P32_EEPROM_DataBackup.CurentAtMinVolt = (cellVoltageAndCurrent.CC2_Current / 10);
	}

	M95P32_EEPROM_DataBackup.cycleCount 			= (BMS_CycleCount >= 65535) ? 65535 : BMS_CycleCount;
	M95P32_EEPROM_DataBackup.BMS_AvailableCapacity 	= controllerAccumulatedCharge;
	M95P32_EEPROM_DataBackup.SOH					= 100 - SOH_DropPercentage;

	M95P32_EEPROM_DataBackup.faults		|= (BQ_Faults.PermanentFail << 27) | (BQ_Faults.SafetyStatus << 26) | (((maxCellTemperature >= highTemperatureAlarm_Config.faultThreshold) || highTemperatureAlarmStatus) << 25) |
			(((maxCellTemperature >= thermalRunawayMaxCellThreshold) || thermalRunawayStatus || ((maxCellTemperature - secondMaxCellTemperature) >= thermalRunaway_dT_Threshold)) << 24) |
			((BQ_Faults.OCDL_PF << 22) |  (BQ_Faults.SCDL_PF << 21) |  (cellDisconnectStatus << 20) | (BQ_Faults.SUV_PF << 19) | (BQ_Faults.SOV_PF << 18) | (BQ_Faults.DFETF_PF << 17) | (BQ_Faults.CFETF_PF << 16)) |
			((BQ_Faults.reverseCurrentFault << 15) | (BQ_Faults.UTF_Fault << 14) | (0 << 13) |  (BQ_Faults.UTD_Fault << 12) | (BQ_Faults.UTC_Fault << 11) | (BQ_Faults.OTINT_Fault << 10) | (BQ_Faults.OTF_Fault << 9) | (BQ_Faults.OTD_Fault << 8)) |
			((BQ_Faults.OTC_Fault << 7) | (BQ_Faults.SCD_Fault << 6) |  (BQ_Faults.OCD_Fault << 5) |  (BQ_Faults.OCC_Fault << 4) | (BQ_Faults.PUV_Fault << 3) | (BQ_Faults.POV_Fault << 2) | (BQ_Faults.CUV_Fault << 1) | BQ_Faults.COV_Fault);

	M95P32_EEPROM_DataBackup.balancingStatus |= serialPrintBalanceStatus;

	M95P32_EEPROM_DataBackup.BMS_Status = (BQ_ReedBack_DSGFET_Status << 9) | (BQ_ReedBack_CHGFET_Status << 8) | (read_BQ_SleepStateStatus << 7) | (BMS_PresentStateStatus.idleBalancingTimeoutStatus << 6) |
			(chargeTerminationStatus << 5) | (BMS_PresentStateStatus.presentStateStatus << 3) | (chargerConnectionStatus << 2) | (chargerDetectionFlag << 1)| (IgnitionKeyStatus << 0);

	M95P32_EEPROM_DataBackup.TS_FailureStatus = BMS_WarningFalg;

	M95P32_EEPROM_DataBackup.clientUniqueNumber = CLIENT_UNQ_NUMBER;
	M95P32_EEPROM_DataBackup.BMS_Series 		= BMS_SERIES;
	M95P32_EEPROM_DataBackup.SW_Updates 		= BMS_SOFTWARE_UPDATE;
	M95P32_EEPROM_DataBackup.configModifyCount 	= BMS_CONFIG_MODIFY_COUNT;
	M95P32_EEPROM_DataBackup.CV_MinorUpdates 	= BMS_FIRMWARE_MINOR_UPDATE;

	if((cellVoltageAndCurrent.CC2_Current < 0) ? ((cellVoltageAndCurrent.CC2_Current / 10) <= M95P32_EEPROM_DataBackup.min_BAT_Current) : ((cellVoltageAndCurrent.CC2_Current / 10) >= M95P32_EEPROM_DataBackup.min_BAT_Current))
	{
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[0] = serialPrintCellVoltages[0];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[1] = serialPrintCellVoltages[1];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[2] = serialPrintCellVoltages[2];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[3] = serialPrintCellVoltages[3];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[4] = serialPrintCellVoltages[4];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[5] = serialPrintCellVoltages[5];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[6] = serialPrintCellVoltages[6];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[7] = serialPrintCellVoltages[7];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[8] = serialPrintCellVoltages[8];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[9] = serialPrintCellVoltages[9];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[10] = serialPrintCellVoltages[10];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[11] = serialPrintCellVoltages[11];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[12] = serialPrintCellVoltages[12];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[13] = serialPrintCellVoltages[13];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[14] = serialPrintCellVoltages[14];
		M95P32_EEPROM_DataBackup.cellVoltageSnapShot[15] = serialPrintCellVoltages[15];

		M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[0] = temperatureInCelsius.BQ_CFETOFF_Temp;
		M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[1] = temperatureInCelsius.BQ_HDQ_Temp;
		M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[2] = temperatureInCelsius.BQ_TS3_Temp;
		M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[3] = temperatureInCelsius.controller_TS1_Temp;
		M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[4] = temperatureInCelsius.controller_TS2_Temp;
		M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[5] = temperatureInCelsius.controller_TS3_Temp;
		M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[6] = temperatureInCelsius.BQ_InternalTemp;
		M95P32_EEPROM_DataBackup.temperatureSensorSnapShot[7] = temperatureInCelsius.controller_TS4_Temp;

		M95P32_EEPROM_DataBackup.screenshotTimeStamp = RTC_TimeAccumulator;
	}

	M95P32_EEPROM_DataBackup.CRC_VerificationValue = CRC8((uint8_t *)&M95P32_EEPROM_DataBackup, sizeof(M95P32_EEPROM_DataBackup) - 4);

}

static void verify_M9532_EEPROM_Communication(int32_t loopSpeed)
{
	extern volatile Struct_M95P32_EEPROM_Data_Backup M95P32_EEPROM_DataBackupRead;

	WEC_STD_Library_memset((void *)buffer, 0, M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE + 4);

	buffer[0] = M95P32_EEPROM_CMD_READ;
	buffer[1] = (M95P32_EEPROM_MetaData.writeAddress >> 16) & 0xFF;
	buffer[2] = (M95P32_EEPROM_MetaData.writeAddress >> 8) & 0xFF;
	buffer[3] = (M95P32_EEPROM_MetaData.writeAddress >> 0) & 0xFF;
	M95P32_EEPROM_ReadCommandWithData(buffer, 4, (uint8_t *)&buffer[5], M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE);
#if 0 /*No need to check all the data*/
	HAL_Delay(5);

	buffer[0] = M95P32_EEPROM_CMD_READ;
	buffer[1] = ((M95P32_EEPROM_MetaData.writeAddress + M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE) >> 16) & 0xFF;
	buffer[2] = ((M95P32_EEPROM_MetaData.writeAddress + M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE) >> 8) & 0xFF;
	buffer[3] = ((M95P32_EEPROM_MetaData.writeAddress + M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE) >> 0) & 0xFF;
	M95P32_EEPROM_ReadCommandWithData(buffer, 4, (uint8_t *)&buffer[5 + M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE], M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE);
	HAL_Delay(5);

	buffer[0] = M95P32_EEPROM_CMD_READ;
	buffer[1] = ((M95P32_EEPROM_MetaData.writeAddress + (2 * M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE)) >> 16) & 0xFF;
	buffer[2] = ((M95P32_EEPROM_MetaData.writeAddress + (2 * M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE)) >> 8) & 0xFF;
	buffer[3] = ((M95P32_EEPROM_MetaData.writeAddress + (2 * M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE)) >> 0) & 0xFF;
	M95P32_EEPROM_ReadCommandWithData(buffer, 4, (uint8_t *)&buffer[5 + (2 * M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE)], sizeof(Struct_M95P32_EEPROM_Data_Backup) - (M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE * 2));
	HAL_Delay(5);
#endif

	WEC_STD_Library_memcpy((void *)&M95P32_EEPROM_DataBackupRead, (void *)&buffer[5], M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE);

	if(M95P32_EEPROM_DataBackupRead.BMS_upTime >= RTC_TimeAccumulator - (M95P32_EEPROM_DATA_UPDATE_INTERVAL / 1000))
	{
		M95P32_EEPROM_MetaData.EEPROM_ConnectionStatus = 1;
	}
	else
	{
		M95P32_EEPROM_MetaData.EEPROM_ConnectionStatus = 0;

		M95P32_EEPROM_PinInitialization();

		/*Dummy read to avoid 0xFF read on every byte*/
		buffer[0] = M95P32_EEPROM_CMD_READ;
		buffer[1] = 0;
		buffer[2] = 0;
		buffer[3] = 0;
		M95P32_EEPROM_ReadCommandWithData(buffer, 4, (uint8_t *)&buffer[4], 1);
		HAL_Delay(5);
	}

	WEC_STD_Library_memset((void *)&M95P32_EEPROM_DataBackupRead, 0, M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE);
}

void analyzeAndUpdateDataTo_M95P32_EEPROM(int32_t loopSpeed)
{
	if(M95P32_EEPROM_EraseStatus == 1)
	{
		M95P32_EEPROM_Erase_All_Pages();

		HAL_Delay(50);

		M95P32_EEPROM_DataUpdateAccumulator = -1;

		M95P32_EEPROM_EraseStatus = 0;
	}

	/*Analyze and update data section start*/
	analyzeDataFrom_BMS();
	/*Analyze and update data section end*/

	/*data update section start*/
	M95P32_EEPROM_DataUpdateAccumulator += (M95P32_EEPROM_DataUpdateAccumulator == -1) ? 1 : loopSpeed;

	if(M95P32_EEPROM_DataUpdateAccumulator >= (int32_t)M95P32_EEPROM_DATA_UPDATE_INTERVAL)
	{
		M95P32_EEPROM_DataUpdateAccumulator = 0;

//		verify_M9532_EEPROM_Communication(loopSpeed);

//		if(M95P32_EEPROM_MetaData.EEPROM_ConnectionStatus == 1)
		{
			/*Write sub page section start*/
			M95P32_EEPROM_MetaData.writeAddress = ((uint32_t)M95P32_EEPROM_MetaData.presentDataPageNumber * M95P32_EEPROM_PAGE_SIZE) +
					((uint32_t)M95P32_EEPROM_MetaData.presentDataSubPageNumber * M95P32_EEPROM_SUB_PAGE_SIZE);
			buffer[0] = (M95P32_EEPROM_MetaData.writeAddress >> 16) & 0xFF;
			buffer[1] = (M95P32_EEPROM_MetaData.writeAddress >> 8) & 0xFF;
			buffer[2] = (M95P32_EEPROM_MetaData.writeAddress >> 0) & 0xFF;
	#if 0
			WEC_STD_Library_memcpy((void *)&buffer[3], (void *)&M95P32_EEPROM_DataBackup, sizeof(Struct_M95P32_EEPROM_Data_Backup));

			if(M95P32_EEPROM_MetaData.presentDataSubPageNumber == 0)
			{
				M95P32_EEPROM_WriteCommandWithData(M95P32_EEPROM_CMD_PGWR, buffer, (sizeof(Struct_M95P32_EEPROM_Data_Backup) + 3));
			}
			else
			{
				M95P32_EEPROM_WriteCommandWithData(M95P32_EEPROM_CMD_PGPR, buffer, (sizeof(Struct_M95P32_EEPROM_Data_Backup) + 3));
			}
	#endif

			if(M95P32_EEPROM_MetaData.presentDataSubPageNumber == 0)
			{
 				M95P32_EEPROM_PageErase(M95P32_EEPROM_MetaData.writeAddress);
				HAL_Delay(10);
			}

			WEC_STD_Library_memcpy((void *)&buffer[3], (void *)&M95P32_EEPROM_DataBackup, M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE);
			M95P32_EEPROM_WriteCommandWithData(M95P32_EEPROM_CMD_PGWR, buffer, (M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE + 3));
			HAL_Delay(5);

			buffer[0] = ((M95P32_EEPROM_MetaData.writeAddress + M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE) >> 16) & 0xFF;
			buffer[1] = ((M95P32_EEPROM_MetaData.writeAddress + M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE) >> 8) & 0xFF;
			buffer[2] = ((M95P32_EEPROM_MetaData.writeAddress + M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE) >> 0) & 0xFF;
			WEC_STD_Library_memcpy((void *)&buffer[3], (void *)&((uint8_t *)&M95P32_EEPROM_DataBackup)[M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE], M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE);
			M95P32_EEPROM_WriteCommandWithData(M95P32_EEPROM_CMD_PGWR, buffer, (M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE + 3));
			HAL_Delay(5);

			buffer[0] = ((M95P32_EEPROM_MetaData.writeAddress + (M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE * 2)) >> 16) & 0xFF;
			buffer[1] = ((M95P32_EEPROM_MetaData.writeAddress + (M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE * 2)) >> 8) & 0xFF;
			buffer[2] = ((M95P32_EEPROM_MetaData.writeAddress + (M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE * 2)) >> 0) & 0xFF;
			WEC_STD_Library_memcpy((void *)&buffer[3], (void *)&((uint8_t *)&M95P32_EEPROM_DataBackup)[(2 * M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE)],
					sizeof(Struct_M95P32_EEPROM_Data_Backup) - (M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE * 2));
			M95P32_EEPROM_WriteCommandWithData(M95P32_EEPROM_CMD_PGWR, buffer, (sizeof(Struct_M95P32_EEPROM_Data_Backup) - (2 * M95P32_EEPROM_MAX_DATA_TRANSFER_BYTE) + 3));
			HAL_Delay(5);
			/*Write sub page section end*/

			verify_M9532_EEPROM_Communication(loopSpeed);

			/*If in the middle of the page the data is not updated properly, then page should not get stuck, as in the middle of page, we do not erase it.
			 * So, the corrupted data should not stop the operation.*/
			if((M95P32_EEPROM_MetaData.EEPROM_ConnectionStatus == 1) || (M95P32_EEPROM_MetaData.presentDataSubPageNumber != 0))
			{
				M95P32_EEPROM_MetaData.presentDataSubPageNumber++;
			}

			if(((uint32_t)M95P32_EEPROM_MetaData.presentDataSubPageNumber * M95P32_EEPROM_SUB_PAGE_SIZE) >= (uint32_t)M95P32_EEPROM_PAGE_SIZE)
			{
				/*page & sub-page update section start*/
				M95P32_EEPROM_MetaData.presentDataPageNumber++;
				M95P32_EEPROM_MetaData.presentDataSubPageNumber = 0;

				if(((uint32_t)(M95P32_EEPROM_MetaData.presentDataPageNumber/* + 1*/) * M95P32_EEPROM_PAGE_SIZE) >= (uint32_t)M95P32_EEPROM_DATA_END_SECTION)//TODO: remove +1
				{
					M95P32_EEPROM_MetaData.presentDataPageNumber = 0;
				}
				/*page & sub-page update section end*/

				/*total page & initial page update section start*/
				if((M95P32_EEPROM_MetaData.presentDataPageNumber > M95P32_EEPROM_MetaData.pageStartNumber)
						&& (M95P32_EEPROM_MetaData.totalDataPageWritten < ((M95P32_EEPROM_DATA_END_SECTION / M95P32_EEPROM_PAGE_SIZE) - 1/*As one page is currently written*/)))
				{
					M95P32_EEPROM_MetaData.totalDataPageWritten++;
				}
				else if(M95P32_EEPROM_MetaData.totalDataPageWritten <= ((M95P32_EEPROM_DATA_END_SECTION / M95P32_EEPROM_PAGE_SIZE) - 1/*As one page is currently written*/))
				{
					if(M95P32_EEPROM_MetaData.pageStartNumber >= ((M95P32_EEPROM_DATA_END_SECTION / M95P32_EEPROM_PAGE_SIZE) - 1/*As one page is currently written*/))
					{
						M95P32_EEPROM_MetaData.pageStartNumber = 0;
					}
					else
					{
						M95P32_EEPROM_MetaData.pageStartNumber++;
					}
				}
				/*total page & initial page update section start*/
			}

			/*Config update section start*/
			if((M95P32_EEPROM_MetaData.EEPROM_ConnectionStatus == 1) || (M95P32_EEPROM_MetaData.presentDataSubPageNumber != 0))
			{
				M95P32_EEPROM_MetaData.unUpdatedSubPagesCount++;
			}

			if(M95P32_EEPROM_MetaData.unUpdatedSubPagesCount >= M95P32_EEPROM_CONFIG_UPDATE_INTERVAL)
			{
				M95P32_EEPROM_MetaData.writeAddress = M95P32_EEPROM_CONFIG_START;
				M95P32_EEPROM_PageErase(M95P32_EEPROM_MetaData.writeAddress);
				HAL_Delay(10);

				buffer[0] = (M95P32_EEPROM_MetaData.writeAddress >> 16) & 0xFF;
				buffer[1] = (M95P32_EEPROM_MetaData.writeAddress >> 8) & 0xFF;
				buffer[2] = (M95P32_EEPROM_MetaData.writeAddress >> 0) & 0xFF;

				M95P32_EEPROM_Config.lastBackupPageNumber 		= M95P32_EEPROM_MetaData.presentDataPageNumber;
				M95P32_EEPROM_Config.lastBackupPageNumber_CRC	= CRC8((uint8_t *)&M95P32_EEPROM_Config.lastBackupPageNumber, 2);
				M95P32_EEPROM_Config.lastBackupPageStatus		= 1;

				WEC_STD_Library_memcpy((void *)&buffer[3], (void *)&M95P32_EEPROM_Config, sizeof(Struct_M95P32_EEPROM_Config));

				M95P32_EEPROM_WriteCommandWithData(M95P32_EEPROM_CMD_PGWR, buffer, (sizeof(Struct_M95P32_EEPROM_Config) + 3));
				HAL_Delay(5);

				M95P32_EEPROM_MetaData.unUpdatedSubPagesCount = 0;
			}
			/*Config update section end*/
		}
	}
	/*data update section end*/

}

void M95P32_EEPROM_Initial_Setup()
{
	M95P32_EEPROM_PinInitialization();

	/*Dummy read to avoid 0xFF read on every byte*/
	buffer[0] = M95P32_EEPROM_CMD_READ;
	buffer[1] = 0;
	buffer[2] = 0;
	buffer[3] = 0;
	M95P32_EEPROM_ReadCommandWithData(buffer, 4, (uint8_t *)&buffer[4], 1);
	HAL_Delay(5);

	/*Config section data read back start*/
	buffer[0] = M95P32_EEPROM_CMD_READ;
	buffer[1] = ((uint32_t)M95P32_EEPROM_CONFIG_START >> 16) & 0xFF;
	buffer[2] = ((uint32_t)M95P32_EEPROM_CONFIG_START >> 8) & 0xFF;
	buffer[3] = ((uint32_t)M95P32_EEPROM_CONFIG_START >> 0) & 0xFF;

	M95P32_EEPROM_ReadCommandWithData(buffer, 4, (uint8_t *)&M95P32_EEPROM_Config, sizeof(Struct_M95P32_EEPROM_Config));
	HAL_Delay(10);
	/*Config section data read back end*/

	/*Config verification section*/
	if((M95P32_EEPROM_Config.lastBackupPageStatus == 1) && (M95P32_EEPROM_Config.lastBackupPageNumber_CRC == CRC8((uint8_t *)&M95P32_EEPROM_Config.lastBackupPageNumber, 2)))
	{
		//M95P32_EEPROM_Config.lastBackupPageNumber = 4096;

		if((uint32_t)M95P32_EEPROM_Config.lastBackupPageNumber >= (uint32_t)(M95P32_EEPROM_TOTAL_PAGES - 1 /*As index start from zero*/ - (M95P32_EEPROM_CONFIG_SIZE / M95P32_EEPROM_PAGE_SIZE)))
		{
			M95P32_EEPROM_MetaData.traversePageInitialIndex = 0;
		}
		else
		{
			M95P32_EEPROM_MetaData.traversePageInitialIndex = M95P32_EEPROM_Config.lastBackupPageNumber/* + 1*/;//M95P32_EEPROM_Config.lastBackupPageNumber;
		}
	}
	else
	{
		M95P32_EEPROM_MetaData.traversePageInitialIndex = 0;
	}

	/*Traverse section start*/
	for(uint8_t counter = 0; counter < M95P32_EEPROM_TRAVERSE_SUB_PAGE_COUNT; counter++)
	{
		M95P32_EEPROM_MetaData.readAddress = ((M95P32_EEPROM_MetaData.traversePageInitialIndex * M95P32_EEPROM_PAGE_SIZE) + (counter * M95P32_EEPROM_SUB_PAGE_SIZE)) % M95P32_EEPROM_DATA_END_SECTION;
		buffer[0] = M95P32_EEPROM_CMD_READ;
		buffer[1] = (M95P32_EEPROM_MetaData.readAddress >> 16) & 0xFF;
		buffer[2] = (M95P32_EEPROM_MetaData.readAddress >> 8) & 0xFF;
		buffer[3] = (M95P32_EEPROM_MetaData.readAddress >> 0) & 0xFF;

		buffer[10] = 0;
		M95P32_EEPROM_ReadCommandWithData(buffer, 4, &buffer[10], 1);
		HAL_Delay(5);

		if((buffer[10] == 1/*@nodeTrackStatus*/) && (counter != (M95P32_EEPROM_TRAVERSE_SUB_PAGE_COUNT - 1)))
		{
			M95P32_EEPROM_MetaData.traversesubPageCount ++;
		}
		else
		{
			if((buffer[10] == 1/*@nodeTrackStatus*/) && (counter == (M95P32_EEPROM_TRAVERSE_SUB_PAGE_COUNT - 1)))
			{
				M95P32_EEPROM_MetaData.traversesubPageCount ++;
			}

			M95P32_EEPROM_MetaData.presentDataPageNumber += M95P32_EEPROM_MetaData.traversePageInitialIndex +
					(M95P32_EEPROM_MetaData.traversesubPageCount / (M95P32_EEPROM_PAGE_SIZE / M95P32_EEPROM_SUB_PAGE_SIZE));
			/*If the page exceeds the total data byte section*/
			M95P32_EEPROM_MetaData.presentDataPageNumber = M95P32_EEPROM_MetaData.presentDataPageNumber % (M95P32_EEPROM_TOTAL_PAGES - (M95P32_EEPROM_CONFIG_SIZE / M95P32_EEPROM_PAGE_SIZE));

			M95P32_EEPROM_MetaData.presentDataSubPageNumber += (M95P32_EEPROM_MetaData.traversesubPageCount % (M95P32_EEPROM_PAGE_SIZE / M95P32_EEPROM_SUB_PAGE_SIZE));

			M95P32_EEPROM_MetaData.unUpdatedSubPagesCount = M95P32_EEPROM_MetaData.traversesubPageCount;/*(M95P32_EEPROM_MetaData.presentDataPageNumber % M95P32_EEPROM_CONFIG_UPDATE_INTERVAL);*/
			break;
		}
	}
	/*Traverse section end*/

	/*Find starting page number section start*/
	if(((uint32_t)(M95P32_EEPROM_MetaData.presentDataPageNumber + 1/*Convert from index to address*/) * M95P32_EEPROM_PAGE_SIZE) >= (uint32_t)M95P32_EEPROM_DATA_END_SECTION)
	{
		M95P32_EEPROM_MetaData.pageStartNumber = 0;
	}
	else
	{
		M95P32_EEPROM_MetaData.readAddress = (uint32_t)(M95P32_EEPROM_MetaData.presentDataPageNumber + 1) * M95P32_EEPROM_PAGE_SIZE;

		buffer[0] = M95P32_EEPROM_CMD_READ;
		buffer[1] = (M95P32_EEPROM_MetaData.readAddress >> 16) & 0xFF;
		buffer[2] = (M95P32_EEPROM_MetaData.readAddress >> 8) & 0xFF;
		buffer[3] = (M95P32_EEPROM_MetaData.readAddress >> 0) & 0xFF;

		buffer[10] = 0;
		M95P32_EEPROM_ReadCommandWithData(buffer, 4, &buffer[10], 1);
		HAL_Delay(5);

		if(buffer[10] == 1)
		{
			/*lines are added as plug-in to control the bug of EEPROM is reading complete EEPROM even after 1 day log*/
			M95P32_EEPROM_MetaData.readAddress = (uint32_t)((M95P32_EEPROM_DATA_END_SECTION / M95P32_EEPROM_PAGE_SIZE) - 1) * M95P32_EEPROM_PAGE_SIZE; /*check last sub-page is written or not*/

			buffer[0] = M95P32_EEPROM_CMD_READ;
			buffer[1] = (M95P32_EEPROM_MetaData.readAddress >> 16) & 0xFF;
			buffer[2] = (M95P32_EEPROM_MetaData.readAddress >> 8) & 0xFF;
			buffer[3] = (M95P32_EEPROM_MetaData.readAddress >> 0) & 0xFF;

			buffer[10] = 0;
			M95P32_EEPROM_ReadCommandWithData(buffer, 4, &buffer[10], 1);
			HAL_Delay(5);
			/*end of plug-in*/
			if(buffer[10] == 1)
			{
				M95P32_EEPROM_MetaData.pageStartNumber = (M95P32_EEPROM_MetaData.presentDataPageNumber + 1);
			}
			else
			{
				M95P32_EEPROM_MetaData.pageStartNumber = 0;
			}
		}
		else
		{
			M95P32_EEPROM_MetaData.pageStartNumber = 0;
		}
	}
	/*Find starting page number section end*/

	/*Total data written section start*/
	if(M95P32_EEPROM_MetaData.pageStartNumber > M95P32_EEPROM_MetaData.presentDataPageNumber)
	{
		M95P32_EEPROM_MetaData.totalDataPageWritten = (M95P32_EEPROM_DATA_END_SECTION / M95P32_EEPROM_PAGE_SIZE) - 1/*As one page is currently written*/;
	}
	else
	{
		M95P32_EEPROM_MetaData.totalDataPageWritten = M95P32_EEPROM_MetaData.presentDataPageNumber - M95P32_EEPROM_MetaData.pageStartNumber;
	}
	/*Total data written section end*/

}

void M95P32_EEPROM_Erase_All_Pages(void)
{
	WEC_STD_Library_memset((void *)&M95P32_EEPROM_DataBackup, 0, sizeof(M95P32_EEPROM_DataBackup));
	WEC_STD_Library_memset((void *)&M95P32_EEPROM_MetaData, 0, sizeof(M95P32_EEPROM_MetaData));
	WEC_STD_Library_memset((void *)&M95P32_EEPROM_Config, 0, sizeof(M95P32_EEPROM_Config));

	M95P32_EEPROM_ChipErase();
	HAL_Delay(100);
}
