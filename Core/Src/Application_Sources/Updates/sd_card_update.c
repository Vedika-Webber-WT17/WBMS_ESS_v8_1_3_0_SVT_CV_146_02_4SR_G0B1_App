/*
 * sd_card_update.c
 *
 *  Created on: Oct 25, 2022
 *      Author: Admin
 */

#include "bms_config.h"
#include "wec_std_library.h"

#include "bms_auto_addressing.h"

#include "precharge_feature_update.h"
#include "sd_card_update.h"

volatile uint8_t perviousDate;
#if (MICRO_SD_CARD_FEATURE_STATUS == FEATURE_ENABLE)

static FRESULT SD_Card_OpenFiles(void);
static FRESULT SD_Card_DataBackup(void);
static FRESULT SD_Card_OpenConfigFile(void);

static FATFS fs;	/*File system*/

static UINT byteReadRequest;
static UINT byteWriteRequest;
static UINT byteRead;
static UINT byteWritten;

/*Capacity related variables*/
static FATFS *pfs;
static DWORD fre_clust;
uint32_t total_space, free_space;

static FRESULT fresult;

/*uint8_t BMS_RestartStatus = POWER_RESTART;*/

/*Written by @SD_Card_DataUpdate, @SD_Card_OpenConfigFile, @SD_Card_DataBackup, @start_BMS, @task_Handler,
 * and read by @SD_Card_DataUpdate, @SD_Card_OpenConfigFile, @SD_Card_DataBackup, &sendRuntimeDataToSerialMonitor*/
volatile Struct_Config_File config_File = {
		.eraseDataFileStatus = FILE_ERASE,
		.presentFileNumber = 0,
		.fileOpenStatus = 0,
		.fileUpdateStatus = 0,
		.SD_CardStatus = 0
};

volatile Struct_Data_File data_File;

static uint8_t oldPathName[20];
static uint8_t newPathName[20];

static uint32_t faultBits;

/*******Extern data section start*******/
extern volatile uint32_t RTC_TimeAccumulator;
extern volatile uint16_t BMS_RestartCounter;
extern volatile Struct_BMS_Present_State_Status BMS_PresentStateStatus;

extern Struct_BMS_CellVolt_And_Current cellVoltageAndCurrent;
extern volatile int16_t maxCellVoltage, minCellVoltage, cellVoltDifference;
extern volatile int32_t averageCellVoltage;

extern volatile int8_t SOC_ChargePercentage;
extern volatile uint32_t BMS_CycleCount;
extern volatile int32_t controllerAccumulatedCharge;
extern volatile int32_t BQ_AccumulatedChargeIntegralPart;

extern volatile uint16_t BQ_WriteBalanceFlagFromSubCommand;

extern volatile uint8_t IgnitionKeyStatus;

extern volatile uint8_t chargeTerminationStatus;
extern volatile uint8_t read_BQ_SleepStateStatus;

extern Struct_Tempearature_In_Celsius temperatureInCelsius;

extern volatile Struct_BQ769xx_Faults BQ_Faults;
extern volatile uint8_t cellDisconnectStatus;
extern volatile uint8_t BQ_ReedBack_CHGFET_Status, BQ_ReedBack_DSGFET_Status;

extern volatile uint8_t chargerConnectionStatus;
extern volatile uint8_t thermalRunawayStatus;
extern volatile uint8_t highTemperatureAlarmStatus;

extern volatile RTC_DateTypeDef RTC_Date;

extern volatile uint16_t SOH_DropPercentage;

extern SPI_HandleTypeDef hspi2;

extern uint8_t buffer[];

extern volatile uint32_t uSD_CardRetryAccumulator;

extern char USERPath[4];
extern Diskio_drvTypeDef  USER_Driver;

#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
extern volatile Struct_Auto_Address_Node_Data	autoAddressNodeData;
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/
extern volatile Struct_PCHG_Control_Data PCHG_Control_Data;
extern volatile Struct_PCHG_DutyLimitDuringNoCurrent PCHG_DutyLimitData;
/*******Extern data section end*******/

void softwareDelay(volatile int32_t counter)
{
	while(counter >= 0)
	{
		counter --;
	}
}

FRESULT SD_Card_Initialize(void)
{
	/*Initialize only during restart (when there is no initial error) or after SD Card fail timeout*/
	if((fresult == FR_OK) || (uSD_CardRetryAccumulator >= SD_CARD_RETRY_DELAY))
	{
		if(uSD_CardRetryAccumulator >= SD_CARD_RETRY_DELAY)
		{
			LDO_POWER_OFF();
			HAL_SPI_DeInit(&hspi2);
			HAL_Delay(50);
			HAL_SPI_Init(&hspi2);
			LDO_POWER_ON();

			/*If already SD card detected and removed runtime*/
			if(USERPath[0] != 0)
			{
				FATFS_UnLinkDriver(USERPath);
			}
			FATFS_LinkDriver(&USER_Driver, USERPath);

		}
		/*Force mount logical drive*/
		fresult = f_mount(&fs, "", 0);
		softwareDelay(100);

		uSD_CardRetryAccumulator = 0;
	}

	if(fresult == FR_OK)
	{

		f_getfree("", &fre_clust, &pfs);
		total_space = (uint32_t)((pfs->n_fatent - 2) * pfs->csize * 0.5);

		free_space = (uint32_t)(fre_clust * pfs->csize * 0.5);

		fresult = SD_Card_OpenConfigFile();

		fresult = SD_Card_OpenFiles();

		/*If new file creation is failed, then code below will wait for for next loop to create a new file.*/
		if(fresult == FR_OK)
		{
			perviousDate = RTC_Date.Date;
		}
	}

	return fresult;
}

FRESULT SD_Card_DataUpdate(void)
{
	/*During Run time, if SD card is removed or some error occurred, then code below will retry to connect with SD card.*/
	if(config_File.SD_CardStatus != FR_OK)
	{
		if(data_File.fileOpenStatus == 1)
		{
			data_File.fileOpenStatus = 0;
			f_close((FIL *)&data_File.fil);
			softwareDelay(1000);
		}

		config_File.SD_CardStatus = SD_Card_Initialize();
	}

	/*Update file after change in RTC @Date*/
	if(perviousDate != RTC_Date.Date)
	{
		config_File.fileUpdateStatus = 1;
	}

	if((config_File.fileUpdateStatus == 1) && (config_File.SD_CardStatus == FR_OK))
	{
		fresult = SD_Card_OpenConfigFile();

		fresult = SD_Card_OpenFiles();

		/*If new file creation is failed, then code below will wait for for next loop to create a new file.*/
		if(fresult == FR_OK)
		{
			perviousDate = RTC_Date.Date;
		}
	}

	/*Write Data to the file.*/
	if(data_File.fileOpenStatus == 1)
	{
		faultBits = ((thermalRunawayStatus << 25) | (BQ_Faults.PermanentFail << 24) | (BQ_Faults.SafetyStatus << 23))|
				((BQ_Faults.OCDL_PF << 22) |  (BQ_Faults.SCDL_PF << 21) |  (cellDisconnectStatus << 20) | (BQ_Faults.SUV_PF << 19) | (BQ_Faults.SOV_PF << 18) | (BQ_Faults.DFETF_PF << 17) | (BQ_Faults.CFETF_PF << 16)) |
				( (BQ_Faults.reverseCurrentFault << 15) | (BQ_Faults.UTF_Fault << 14) | (0 << 13) |  (BQ_Faults.UTD_Fault << 12) | (BQ_Faults.UTC_Fault << 11) | (BQ_Faults.OTINT_Fault << 10) | (BQ_Faults.OTF_Fault << 9) | (BQ_Faults.OTD_Fault << 8)) |
				((BQ_Faults.OTC_Fault << 7) | (BQ_Faults.SCD_Fault << 6) |  (BQ_Faults.OCD_Fault << 5) |  (BQ_Faults.OCC_Fault << 4) | (BQ_Faults.PUV_Fault << 3) | (BQ_Faults.POV_Fault << 2) | (BQ_Faults.CUV_Fault << 1) | BQ_Faults.COV_Fault);

		WEC_STD_Library_sprintf((char *)buffer, "%d:%d:%d::%d:%d:%d, %d, %d, %u, %d, %d, %d, %d, %d, %d, %d, %u, %u, %u, %d, %d, %d, %d, %d, %d, %d, %d, %u, %u, %u,"
				" %d, %d, %d, %d, %d, %d, %d, %d, %d, %d, %d, %d, %d, %d, %d, %d, "
				"%d, %d, %d, %d:%d:%d:%d, %d\r\n",
				RTC_Date.Date, RTC_Date.Month, RTC_Date.Year, RTC_Time.Hours, RTC_Time.Minutes, RTC_Time.Seconds,
				RTC_TimeAccumulator, BMS_RestartCounter, BMS_PresentStateStatus.presentStateStatus, cellVoltageAndCurrent.stackVoltage, cellVoltageAndCurrent.CC2_Current,
				maxCellVoltage, minCellVoltage, averageCellVoltage, controllerAccumulatedCharge, BMS_CycleCount,
				BQ_WriteBalanceFlagFromSubCommand, IgnitionKeyStatus, chargeTerminationStatus, temperatureInCelsius.BQ_CFETOFF_Temp, temperatureInCelsius.BQ_HDQ_Temp,
				temperatureInCelsius.BQ_TS3_Temp, temperatureInCelsius.controller_TS1_Temp, temperatureInCelsius.controller_TS2_Temp, temperatureInCelsius.controller_TS3_Temp, temperatureInCelsius.BQ_InternalTemp,
				temperatureInCelsius.controller_TS4_Temp, faultBits, BQ_ReedBack_CHGFET_Status, BQ_ReedBack_DSGFET_Status,

				cellVoltageAndCurrent.cellVoltage[0], cellVoltageAndCurrent.cellVoltage[1], cellVoltageAndCurrent.cellVoltage[2], cellVoltageAndCurrent.cellVoltage[3], cellVoltageAndCurrent.cellVoltage[4], cellVoltageAndCurrent.cellVoltage[5],
				cellVoltageAndCurrent.cellVoltage[6], cellVoltageAndCurrent.cellVoltage[7], cellVoltageAndCurrent.cellVoltage[8], cellVoltageAndCurrent.cellVoltage[9], cellVoltageAndCurrent.cellVoltage[10], cellVoltageAndCurrent.cellVoltage[11],
				cellVoltageAndCurrent.cellVoltage[12], cellVoltageAndCurrent.cellVoltage[13], cellVoltageAndCurrent.cellVoltage[14], cellVoltageAndCurrent.cellVoltage[15], cellVoltageAndCurrent.PACK_PinVoltage,

#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
				((autoAddressNodeData.overloadNodeFlag << 11) | (autoAddressNodeData.IdenticalNodeFlag << 10) | (autoAddressNodeData.autoAddressSlaveFlag << 9) |
										(autoAddressNodeData.masterNodeFlag << 8) | (autoAddressNodeData.autoAddressingState << 6) |
#else
										(
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/
				(PCHG_DutyLimitData.dutyLimitFlag << 5) | (PCHG_Control_Data.PCHGFET_AllowFlag << 4) | (highTemperatureAlarmStatus << 3) | (thermalRunawayStatus << 2) | (chargerConnectionStatus << 1) | 0),
				(100 - SOH_DropPercentage), CLIENT_UNQ_NUMBER, BMS_SERIES, BMS_SOFTWARE_UPDATE, BMS_CONFIG_MODIFY_COUNT, BMS_FIRMWARE_MINOR_UPDATE);

		byteWriteRequest = WEC_STD_Library_strlen((const char *)buffer);
		fresult = f_write((FIL *)&data_File.fil, (uint8_t *)buffer, byteWriteRequest, &byteWritten);

		fresult = f_sync((FIL *)&data_File.fil);
		WEC_STD_Library_memset(buffer, 0, byteWriteRequest);

		if(byteWriteRequest != byteWritten)
		{
			fresult = FR_DISK_ERR;
		}

		byteWriteRequest = 0;
		byteWritten = 0;
	}

	return fresult;
}

static FRESULT SD_Card_OpenConfigFile(void)
{
	/*Check if config.txt file is not present or corrupted by the user then remove all the files*/
	fresult = f_open((FIL *)&config_File.fil, "config.txt", FA_OPEN_EXISTING | FA_READ);
	softwareDelay(1000);

	if(fresult == FR_OK)
	{
		byteReadRequest = 2;
		fresult = f_read((FIL *)&config_File.fil, (uint8_t *)&config_File.presentFileNumber, byteReadRequest, &byteRead);
		softwareDelay(1000);

		if(byteReadRequest == byteRead)
		{
			if((config_File.presentFileNumber > 0) && (config_File.presentFileNumber <= SD_CARD_BACKUP_TOTAL_DAYS))
			{
				config_File.eraseDataFileStatus = FILE_APPEND; 	/*Continue writing without erasing previous data*/
			}
			else
			{
				config_File.eraseDataFileStatus = FILE_ERASE;	/*Backup previous data and write from starting*/
			}
		}
		else
		{
			config_File.eraseDataFileStatus = FILE_ERASE;		/*Backup previous data and write from starting*/
		}

		f_close((FIL *)&config_File.fil);
	}
	else if((fresult == FR_NO_FILE) || (fresult == FR_NO_PATH))
	{
		config_File.eraseDataFileStatus = FILE_ERASE;			/*Backup previous data and write from starting*/
	}

	if(config_File.eraseDataFileStatus == FILE_ERASE)
	{
		SD_Card_DataBackup();
		config_File.presentFileNumber = 0;
		config_File.fileOpenStatus = 0;
	}

	if(config_File.fileUpdateStatus == 1)
	{
		f_close((FIL *)&data_File.fil);
		softwareDelay(1000);

		/*File number is updated*/
		(config_File.presentFileNumber < SD_CARD_BACKUP_TOTAL_DAYS) ?
				(config_File.presentFileNumber += 1) : (config_File.presentFileNumber = 1);

		/*After one complete cycle, previous file is erased*/
		WEC_STD_Library_sprintf((char *)oldPathName, "%d.csv", config_File.presentFileNumber);
		f_unlink((const TCHAR*)oldPathName);
		config_File.fileUpdateStatus = 0;
	}
	else if(config_File.presentFileNumber == 0)
	{
		config_File.presentFileNumber = 1;
	}

	/*f_close((FIL *)&config_File.fil);*/

	fresult = f_open((FIL *)&config_File.fil, "config.txt", FA_OPEN_APPEND | FA_OPEN_ALWAYS | FA_WRITE);
	softwareDelay(1000);

	if(fresult == FR_OK)
	{
		fresult = f_lseek((FIL *)&config_File.fil, 0);
		softwareDelay(1000);

		byteWriteRequest = 2;
		fresult = f_write((FIL *)&config_File.fil, (uint8_t *)&config_File.presentFileNumber, byteWriteRequest, &byteWritten);
		softwareDelay(1000);

		if(byteWritten != byteWriteRequest)
		{
			config_File.presentFileNumber = 0;
			config_File.fileOpenStatus = 0;
			config_File.eraseDataFileStatus = FILE_ERASE;
		}
		else
		{
			config_File.fileOpenStatus = 1;
		}
		PF_LED_Set();
		f_sync((FIL *)&config_File.fil);
		softwareDelay(1000);
		f_close((FIL *)&config_File.fil);
		PF_LED_Clear();
	}

	/*BMS_RestartStatus = RUNNING;*/
	byteReadRequest = 0;
	byteRead 		= 0;
	byteWritten 	= 0;
	byteWriteRequest = 0;

	return fresult;
}

static FRESULT SD_Card_DataBackup(void)
{
	int16_t counter = 0;

	fresult = f_unlink("/Backup");
	softwareDelay(1000);
	fresult = f_mkdir("/Backup");
	softwareDelay(1000);

	for(counter = 0; counter <= SD_CARD_BACKUP_TOTAL_DAYS; counter++)
	{
		WEC_STD_Library_sprintf((char *)oldPathName, "%d.csv", counter);
		WEC_STD_Library_sprintf((char *)newPathName, "/Backup/%d.csv", counter);
		fresult = f_rename((const TCHAR*)oldPathName, (const TCHAR*)newPathName);
		softwareDelay(1000);
	}
	return fresult;
}

static FRESULT SD_Card_OpenFiles(void)
{
	if(config_File.fileOpenStatus == 1)
	{
		WEC_STD_Library_sprintf((char *)newPathName, "%d.csv", config_File.presentFileNumber);
		/* Open file to write/ create a file if it doesn't exist */
		fresult = f_open((FIL *)&data_File.fil, (const TCHAR*)newPathName, FA_OPEN_APPEND | FA_OPEN_ALWAYS | FA_WRITE);
		softwareDelay(1000);
		if(fresult == FR_OK)
		{
			data_File.fileOpenStatus = 1;

			WEC_STD_Library_sprintf((char *)buffer, "Time(D:M:Y::H:M:S), Accumulated Seconds, RestartCounter, presentStateStatus, BAT Volt, BAT Current, maxCellVoltage, minCellVoltage, averageCellVoltage, capacity, CycleCount,"
					" BalanceFlagFromSubCommand, IgnitionKeyStatus, full Charge Status, TS1, TS2, TS3, TS4, TS5, TS6, InternalTemp, FET Temp, faultBits, CHGFET_Status, DSGFET_Status,"
					" C1, C2, C3, C4, C5, C6, C7, C8, C9, C10, C11, C12, C13, C14, C15, C16, Pack Volt, BMS Status 2, SOH, SW Version, MR\r\n");

			byteWriteRequest = WEC_STD_Library_strlen((const char *)buffer);
			fresult = f_write((FIL *)&data_File.fil, (uint8_t *)buffer, byteWriteRequest, &byteWritten);

			fresult = f_sync((FIL *)&data_File.fil);
			WEC_STD_Library_memset(buffer, 0, byteWriteRequest);

			if(byteWriteRequest != byteWritten)
			{
				fresult = FR_DISK_ERR;
			}

			byteWriteRequest = 0;
			byteWritten = 0;
		}
		else
		{
			data_File.fileOpenStatus = 0;
		}
	}
	else
	{
		fresult = FR_NO_FILE;
		data_File.fileOpenStatus = 0;
	}

	return fresult;
}

#endif /*MICRO_SD_CARD_FEATURE_STATUS*/
