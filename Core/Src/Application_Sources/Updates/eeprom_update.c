/*
 * eeprom_update.c
 *
 *  Created on: Jan 31, 2022
 *      Author: Admin
 */

#include "main.h"
#include "wec_std_library.h"

#include "eeprom_update.h"

#include "fault_and_recovery.h"
#include "status.h"
#include "board_defines.h"

#include "state_update.h"
#include "charge_termination_update.h"
#include "bq769xx_data_memory_config_update.h"

uint8_t CRC8(uint8_t *ptr, uint8_t len);

static uint8_t eepromWriteBuffer[256];
static uint64_t eepromReadBuffer[32];

/*read by @userCommandProcess, written by @userCommandProcess, @start_BMS*/
volatile Struct_EEPROM_User_Config_Data userConfig;

/*read by @powerRetartParameterUpdate and @userConfigChangeRequestUpdate
 *  , written by @userConfigChangeRequestUpdate and @powerRetartParameterUpdate*/
static Struct_EEPROM_User_Config_MetaData userConfigMetadata;

/*written by @BMS_SOC_Update, @runtimeParamterUpdate and read by @runtimeParamterUpdate, @userCommandProcess */
volatile Struct_EEPROM_Runtime_Parameter_Data EEPROM_RuntimeParameter;

static Struct_EEPROM_Runtime_Parameter_Metadata EEPROM_RuntimeParameterMetadata;

volatile Struct_EEPROM_Runtime_Extra_Parameter_Data EEPROM_RuntimeExtraParameter;

FLASH_EraseInitTypeDef flashEraseStruct =
{
		.Banks 		= FLASH_BANK_1,
		.NbPages 	= 1,
		.TypeErase 	= FLASH_TYPEERASE_PAGES
};
uint32_t PageError;

volatile uint16_t userConfigClientUniqNumber;
volatile uint8_t userConfigBMS_Series;
volatile uint8_t userConfigModifyCount;

extern volatile Struct_Present_Active_Cells activeCells;
extern volatile Struct_Settings_Configuration configuration;

extern volatile int32_t BMS_Max_Ah_Capacity;
extern volatile int32_t BMS_Initial_Ah_Capacity;
extern volatile Struct_Fault_Parameters COV_FaultConfig;
extern volatile Struct_Protection_COV prot_COV;

extern volatile Struct_Fault_Parameters CUV_FaultConfig;
extern volatile Struct_Protection_CUV prot_CUV;
extern volatile Struct_Protection_OCC prot_OCC;
extern volatile Struct_Power_Shutdown powerShutdown;
extern volatile Struct_Fault_Parameters OCC_L1_FaultConfig;
extern volatile uint16_t CAN_chargerSetVolatge;
extern volatile Struct_Protection_OCD1 prot_OCD1;
extern volatile Struct_Protection_OCD3 prot_OCD3;
extern volatile Struct_Protection_SCD prot_SCD;
extern volatile Struct_Settings_FET FET;

extern volatile Struct_Charge_Termination_Config chargeTerminationConfig;
extern volatile Struct_Fault_Parameters OTC_Config;

extern volatile Struct_Fault_Parameters OTD_Config;
extern volatile Struct_Fault_Parameters OTF_Config;
extern volatile Struct_Fault_Parameters UTC_Config;
extern volatile Struct_Fault_Parameters highTemperatureAlarm_Config;
extern volatile uint8_t temperatureSensorMaxIgnore;

extern volatile Struct_Fault_Parameters UTD_Config;
extern volatile Struct_Protection_Recovery prot_Recovery;
extern volatile Struct_Permanent_Fail_SOV permanentFail_SOV;
extern volatile Struct_Permanent_Fail_SUV permanentFail_SUV;

extern volatile Struct_Cell_Balance_Config cellBalanceConfig;
extern volatile Struct_Cell_Balance_Status  cellBalanceStatus;
extern volatile Struct_Cell_Balance_Config EEPROM_ChargeCellBalanceConfig;

extern volatile uint8_t thermalRunawayMaxCellThreshold;
extern volatile uint8_t thermalRunaway_dT_Threshold;
extern volatile uint8_t thermalRunawayRecoveryThreshold;
extern volatile int32_t thermalRunawayRecoveryDelay;
extern volatile int32_t thermalRunawayTriggerDelay;

extern volatile Struct_Calibration_Current cali_Current;
extern Struct_Calibration_Current cali_CurrentRead;
extern volatile Struct_Calibration_VCellOffset cali_VCellOffset;
extern volatile Struct_BMS_Present_State_Config BMS_PresentStateConfig;
extern volatile uint32_t BMS_CycleCount;
extern volatile uint32_t cycleCount_PresentAccumulatedDischarge;

extern volatile Struct_Fault_Parameters POV_FaultConfig;
extern volatile Struct_Fault_Parameters PUV_FaultConfig;

#if (DOD_CONTROL_PUV_FEATURE == FEATURE_ENABLE)
extern volatile Struct_Fault_Parameters PUV_DOD_ControlFaultConfig;
#endif /*DOD_CONTROL_PUV_FEATURE*/

#if (NON_CAN_BASED_CHARGER_FAULT == FEATURE_ENABLE)
extern volatile Struct_Fault_Parameters non_CAN_ChargerFaultConfig;
#endif /*NON_CAN_BASED_CHARGER_FAULT*/

extern volatile uint16_t BMS_RestartCounter;
extern volatile uint8_t cycleCount_EEPROM_UpdateStatus;

extern volatile float CAN_Updated_CC_GainValue;
extern volatile uint8_t CAN_Updated_CC_GainStatus;

extern volatile uint32_t cycleCountUpdateValue;

extern volatile uint32_t user_BMS_SerialNumber;
extern volatile uint16_t BMS_ConfigUpdateAccumulator;

extern volatile uint32_t RTC_TimeAccumulator;
extern volatile int32_t controllerAccumulatedCharge;
extern volatile int8_t BMS_SOC_CalibrationFlag;
extern volatile int32_t EEPROM_AvailableCapacityBackup;
extern volatile uint8_t EEPROM_SOC_UpdateStatus;
extern volatile uint8_t skip_SD_CardAccess;

extern volatile Struct_User_Config_Features userConfigFeatures;
extern volatile uint16_t AFE_SCD_LookUpTable[];

extern volatile uint32_t highVolt_BMS_SerialNumber;
extern volatile uint8_t highVolt_BMS_SerialNumberFlag;

static void updateUserConfigFrom_EEPROM(Struct_EEPROM_User_Config_Data *userConfig)
{
    HAL_FLASH_Unlock();
    FLASH_WaitForLastOperation(HAL_MAX_DELAY);

    /*Read @userConfig structure data from Emulated EEPROM*/
	for(int counter = 0; counter <= (sizeof(Struct_EEPROM_User_Config_Data) / EEEPROM_READ_SIZE); counter  ++)
	{
		eepromReadBuffer[counter] = *(uint64_t *)(EEEPROM_USER_CONFIG_SECTION_START + (EEEPROM_READ_SIZE * counter));
		FLASH_WaitForLastOperation(HAL_MAX_DELAY);
	}

	WEC_STD_Library_memcpy((uint8_t *)userConfig,  (uint8_t *)eepromReadBuffer, sizeof(Struct_EEPROM_User_Config_Data));
	WEC_STD_Library_memset(eepromReadBuffer, 0, sizeof(Struct_EEPROM_User_Config_Data));

	HAL_FLASH_Lock();
}

static void updateUserConfigMetadataFrom_EEPROM(Struct_EEPROM_User_Config_MetaData *userConfigMetadata)
{
    HAL_FLASH_Unlock();
    FLASH_WaitForLastOperation(HAL_MAX_DELAY);

    /*Read @Struct_EEPROM_User_Config_MetaData structure data from Emulated EEPROM*/
	for(int counter = 0; counter <= (sizeof(Struct_EEPROM_User_Config_MetaData) / EEEPROM_READ_SIZE); counter  ++)
	{
		eepromReadBuffer[counter] = *(uint64_t *)(EEEPROM_USER_CONFIG_META_DATA_SECTION_START + (EEEPROM_READ_SIZE * counter));
		FLASH_WaitForLastOperation(HAL_MAX_DELAY);
	}

	WEC_STD_Library_memcpy((uint8_t *)userConfigMetadata,  (uint8_t *)eepromReadBuffer, sizeof(Struct_EEPROM_User_Config_MetaData));
	WEC_STD_Library_memset(eepromReadBuffer, 0, sizeof(Struct_EEPROM_User_Config_MetaData));

	HAL_FLASH_Lock();
}

static void updateRuntimeParameterFrom_EEPROM(Struct_EEPROM_Runtime_Parameter_Data *EEPROM_RuntimeParameter)
{
    HAL_FLASH_Unlock();
    FLASH_WaitForLastOperation(HAL_MAX_DELAY);

    /*Read @Struct_EEPROM_Runtime_Parameter_Data structure data from Emulated EEPROM*/
	for(int counter = 0; counter <= (sizeof(Struct_EEPROM_Runtime_Parameter_Data) / EEEPROM_READ_SIZE); counter  ++)
	{
		eepromReadBuffer[counter] = *(uint64_t *)(EEEPROM_RUNTIME_PARAM_UPDATE_SECTION_START + (EEEPROM_READ_SIZE * counter));
		FLASH_WaitForLastOperation(HAL_MAX_DELAY);
	}

	WEC_STD_Library_memcpy((uint8_t *)EEPROM_RuntimeParameter,  (uint8_t *)eepromReadBuffer, sizeof(Struct_EEPROM_Runtime_Parameter_Data));
	WEC_STD_Library_memset(eepromReadBuffer, 0, sizeof(Struct_EEPROM_Runtime_Parameter_Data));

	HAL_FLASH_Lock();
}

static void updateRuntimeParameterMetaDataFrom_EEPROM(Struct_EEPROM_Runtime_Parameter_Metadata *EEPROM_RuntimeParameterMetadata)
{
    HAL_FLASH_Unlock();
    FLASH_WaitForLastOperation(HAL_MAX_DELAY);

    /*Read @Struct_EEPROM_Runtime_Parameter_Metadata structure data from Emulated EEPROM*/
	for(int counter = 0; counter <= (sizeof(Struct_EEPROM_Runtime_Parameter_Metadata) / EEEPROM_READ_SIZE); counter  ++)
	{
		eepromReadBuffer[counter] = *(uint64_t *)(EEEPROM_RUNTIME_PARAM_META_DATA_SECTION_START + (EEEPROM_READ_SIZE * counter));
		FLASH_WaitForLastOperation(HAL_MAX_DELAY);
	}

	WEC_STD_Library_memcpy((uint8_t *)EEPROM_RuntimeParameterMetadata,  (uint8_t *)eepromReadBuffer, sizeof(Struct_EEPROM_Runtime_Parameter_Metadata));
	WEC_STD_Library_memset(eepromReadBuffer, 0, sizeof(Struct_EEPROM_Runtime_Parameter_Metadata));

	HAL_FLASH_Lock();
}

static void updateUserConfigTo_EEPROM(Struct_EEPROM_User_Config_Data *userConfig)
{
    HAL_FLASH_Unlock();
    FLASH_WaitForLastOperation(HAL_MAX_DELAY);

    WEC_STD_Library_memcpy(eepromWriteBuffer, (uint8_t *)userConfig, sizeof(Struct_EEPROM_User_Config_Data));

	/*write @Struct_EEPROM_User_Config_Data structure data to Emulated EEPROM*/
 	for(uint8_t counter = 0; counter <= sizeof(Struct_EEPROM_User_Config_Data); counter += EEEPROM_WRITE_SIZE)
 	{
 	  HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, (uint32_t)(EEEPROM_USER_CONFIG_SECTION_START + counter), *(uint64_t *)((uint8_t *)eepromWriteBuffer + counter));
 	  FLASH_WaitForLastOperation(HAL_MAX_DELAY);
 	}

	HAL_FLASH_Lock();

	WEC_STD_Library_memset(eepromWriteBuffer, 0, sizeof(Struct_EEPROM_User_Config_Data));
}

static void updateUserConfigMetadataTo_EEPROM(Struct_EEPROM_User_Config_MetaData *userConfigMetadata)
{
    HAL_FLASH_Unlock();
    FLASH_WaitForLastOperation(HAL_MAX_DELAY);

    /*write @Struct_EEPROM_User_Config_MetaData structure data to Emulated EEPROM*/
	for(uint8_t counter = 0; counter <= sizeof(Struct_EEPROM_User_Config_MetaData); counter += EEEPROM_WRITE_SIZE)
	{
	  HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, (uint32_t)(EEEPROM_USER_CONFIG_META_DATA_SECTION_START + counter), *(uint64_t *)((uint8_t *)userConfigMetadata + counter));
	  FLASH_WaitForLastOperation(HAL_MAX_DELAY);
	}

	HAL_FLASH_Lock();
}

static void updateRuntimeParameterTo_EEPROM(Struct_EEPROM_Runtime_Parameter_Data *EEPROM_RuntimeParameter)
{
    HAL_FLASH_Unlock();
    FLASH_WaitForLastOperation(HAL_MAX_DELAY);

    /*write @Struct_EEPROM_Runtime_Parameter_Data structure data to Emulated EEPROM*/
	for(uint8_t counter = 0; counter <= sizeof(Struct_EEPROM_Runtime_Parameter_Data); counter += EEEPROM_WRITE_SIZE)
	{
	  HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, (uint32_t)(EEEPROM_RUNTIME_PARAM_UPDATE_SECTION_START + counter), *(uint64_t *)((uint8_t *)EEPROM_RuntimeParameter + counter));
	  FLASH_WaitForLastOperation(HAL_MAX_DELAY);
	}

	HAL_FLASH_Lock();
}

static void updateRuntimeParameterMetaDataTo_EEPROM(Struct_EEPROM_Runtime_Parameter_Metadata *EEPROM_RuntimeParameterMetadata)
{
    HAL_FLASH_Unlock();
    FLASH_WaitForLastOperation(HAL_MAX_DELAY);

    /*write @Struct_EEPROM_Runtime_Parameter_Metadata structure data to Emulated EEPROM*/
	for(uint8_t counter = 0; counter <= sizeof(Struct_EEPROM_Runtime_Parameter_Metadata); counter += EEEPROM_WRITE_SIZE)
	{
	  HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, (uint32_t)(EEEPROM_RUNTIME_PARAM_META_DATA_SECTION_START + counter), *(uint64_t *)((uint8_t *)EEPROM_RuntimeParameterMetadata + counter));
	  FLASH_WaitForLastOperation(HAL_MAX_DELAY);
	}

	HAL_FLASH_Lock();
}

/*Extra section start*/
static void updateRuntimeExtraParameterFrom_EEPROM(Struct_EEPROM_Runtime_Extra_Parameter_Data *EEPROM_RuntimeExtraParameter)
{
    HAL_FLASH_Unlock();
    FLASH_WaitForLastOperation(HAL_MAX_DELAY);

    /*Read @Struct_EEPROM_Runtime_Extra_Parameter_Data structure data from Emulated EEPROM*/
	for(int counter = 0; counter <= (sizeof(Struct_EEPROM_Runtime_Extra_Parameter_Data) / EEEPROM_READ_SIZE); counter  ++)
	{
		eepromReadBuffer[counter] = *(uint64_t *)(EEEPROM_RUNTIME_EXTRA_PARAM_META_DATA_SECTION_START + (EEEPROM_READ_SIZE * counter));
		FLASH_WaitForLastOperation(HAL_MAX_DELAY);
	}

	WEC_STD_Library_memcpy((uint8_t *)EEPROM_RuntimeExtraParameter,  (uint8_t *)eepromReadBuffer, sizeof(Struct_EEPROM_Runtime_Extra_Parameter_Data));
	WEC_STD_Library_memset(eepromReadBuffer, 0, sizeof(Struct_EEPROM_Runtime_Extra_Parameter_Data));

	HAL_FLASH_Lock();
}

static void updateRuntimeExtraParameterTo_EEPROM(Struct_EEPROM_Runtime_Extra_Parameter_Data *EEPROM_RuntimeExtraParameter)
{
    HAL_FLASH_Unlock();
    FLASH_WaitForLastOperation(HAL_MAX_DELAY);

    /*write @Struct_EEPROM_Runtime_Extra_Parameter_Data structure data to Emulated EEPROM*/
	for(uint8_t counter = 0; counter <= sizeof(Struct_EEPROM_Runtime_Extra_Parameter_Data); counter += EEEPROM_WRITE_SIZE)
	{
	  HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, (uint32_t)(EEEPROM_RUNTIME_EXTRA_PARAM_META_DATA_SECTION_START + counter), *(uint64_t *)((uint8_t *)EEPROM_RuntimeExtraParameter + counter));
	  FLASH_WaitForLastOperation(HAL_MAX_DELAY);
	}

	HAL_FLASH_Lock();
}
/*Extra section end*/

static void erase_EEPROM_Page(uint8_t pageNumber)
{
	if((pageNumber != EEEPROM_SEC_1) && (pageNumber != EEEPROM_SEC_2))
	{
		return;
	}

	flashEraseStruct.Page = (uint32_t)(FLASH_PAGE_NB - pageNumber);	/*Select which page to Erase*/

    HAL_FLASH_Unlock();
    FLASH_WaitForLastOperation(HAL_MAX_DELAY);

    HAL_FLASHEx_Erase(&flashEraseStruct, &PageError);
    FLASH_WaitForLastOperation(HAL_MAX_DELAY);

    HAL_FLASH_Lock();
}

int16_t powerRestartParameterUpdate(Struct_EEPROM_Runtime_Parameter_Data *EEPROM_RuntimeParameter, Struct_EEPROM_User_Config_Data *userConfig)
{
	uint8_t temp_CRC8 = 0;

	updateRuntimeParameterFrom_EEPROM(EEPROM_RuntimeParameter);
	updateRuntimeParameterMetaDataFrom_EEPROM(&EEPROM_RuntimeParameterMetadata);

	/*Calculate CRC of @EEPROM_RuntimeParameter*/
	temp_CRC8 = CRC8((uint8_t *)EEPROM_RuntimeParameter, sizeof(Struct_EEPROM_Runtime_Parameter_Data));

	/*If Data integrity don't matched with EEPROM data or BMS gets start for the first time*/
	if(temp_CRC8 != EEPROM_RuntimeParameterMetadata.runtimeParameter_CRC8)
	{
		WEC_STD_Library_memset(EEPROM_RuntimeParameter, 0, sizeof(Struct_EEPROM_Runtime_Parameter_Data));
	}

	(EEPROM_RuntimeParameter->BMS_restartCount == 0xFFFFFFFF)? (EEPROM_RuntimeParameter->BMS_restartCount = 1): (EEPROM_RuntimeParameter->BMS_restartCount ++);
	EEPROM_RuntimeParameter->BMS_SerialNumber = (EEPROM_RuntimeParameter->BMS_SerialNumber == 0xFFFFFFFF)? 0 : EEPROM_RuntimeParameter->BMS_SerialNumber;

	/*Update the CRC of @EEPROM_RuntimeParameter*/
	EEPROM_RuntimeParameterMetadata.runtimeParameter_CRC8 = CRC8((uint8_t *)EEPROM_RuntimeParameter, sizeof(Struct_EEPROM_Runtime_Parameter_Data));

	/*Extra section starts*/
	updateRuntimeExtraParameterFrom_EEPROM((Struct_EEPROM_Runtime_Extra_Parameter_Data *)&EEPROM_RuntimeExtraParameter);

	if(EEPROM_RuntimeExtraParameter.dataValidationStatus == 1)
	{
		RTC_TimeAccumulator = EEPROM_RuntimeExtraParameter.uptimeBackup;
		EEPROM_SOC_UpdateStatus = EEPROM_RuntimeExtraParameter.SOC_UpdateStatus;
		EEPROM_AvailableCapacityBackup = EEPROM_RuntimeExtraParameter.availableCapacityBackup;

		skip_SD_CardAccess = (EEPROM_RuntimeExtraParameter.skip_SD_CardAccessStatus == 1) ? 1 : 0;

		EEPROM_RuntimeExtraParameter.SOC_UpdateStatus = 0;
		EEPROM_RuntimeExtraParameter.availableCapacityBackup = 0;
		EEPROM_RuntimeExtraParameter.uptimeBackup = 0;
		EEPROM_RuntimeExtraParameter.skip_SD_CardAccessStatus = 0;
		EEPROM_RuntimeExtraParameter.dataValidationStatus = 0;
	}

	if(EEPROM_RuntimeExtraParameter.highVolt_BMS_SerialNumberFlag == 1)
	{
		//highVolt_BMS_SerialNumberFlag 	= 1;
		highVolt_BMS_SerialNumber 		= EEPROM_RuntimeExtraParameter.highVolt_BMS_SerialNumber;
	}
	/*Extra section ends*/

	erase_EEPROM_Page(EEEPROM_SEC_2);

	updateRuntimeParameterTo_EEPROM(EEPROM_RuntimeParameter);
	updateRuntimeParameterMetaDataTo_EEPROM(&EEPROM_RuntimeParameterMetadata);

	WEC_STD_Library_memset((uint8_t *)EEPROM_RuntimeParameter, 0, sizeof(Struct_EEPROM_Runtime_Parameter_Data));
	WEC_STD_Library_memset((uint8_t *)&EEPROM_RuntimeParameterMetadata, 0, sizeof(Struct_EEPROM_Runtime_Parameter_Metadata));

	updateRuntimeParameterFrom_EEPROM(EEPROM_RuntimeParameter);
	updateRuntimeParameterMetaDataFrom_EEPROM(&EEPROM_RuntimeParameterMetadata);

	/*Extra section starts*/
	updateRuntimeExtraParameterTo_EEPROM((Struct_EEPROM_Runtime_Extra_Parameter_Data *)&EEPROM_RuntimeExtraParameter);

	WEC_STD_Library_memset((uint8_t *)&EEPROM_RuntimeExtraParameter, 0, sizeof(Struct_EEPROM_Runtime_Extra_Parameter_Data));

	updateRuntimeExtraParameterFrom_EEPROM((Struct_EEPROM_Runtime_Extra_Parameter_Data *)&EEPROM_RuntimeExtraParameter);
	/*Extra section ends*/

	/*Calculate CRC of @EEPROM_RuntimeParameter*/
	temp_CRC8 = CRC8((uint8_t *)EEPROM_RuntimeParameter, sizeof(Struct_EEPROM_Runtime_Parameter_Data));

	/*If Data integrity matched with EEPROM data update all related global symbols*/
	if(temp_CRC8 == EEPROM_RuntimeParameterMetadata.runtimeParameter_CRC8)
	{
		BMS_RestartCounter 		= EEPROM_RuntimeParameter->BMS_restartCount;
		BMS_CycleCount 			= EEPROM_RuntimeParameter->BMS_AccumulatedCycleCount;
		user_BMS_SerialNumber 	= EEPROM_RuntimeParameter->BMS_SerialNumber;

		/*If user config is updated through UART, then UART value will be updated over CAN DATA*/
		if(EEPROM_RuntimeParameter->CAN_Updated_CC_GainStatus == 1)
		{
			/*Code below will keep the limit of 20% error calibration, if it exceeds then it will reject current calibration*/
			if((EEPROM_RuntimeParameter->CAN_Updated_CC_GainValue <= ((float)BMS_CURRENT_GAIN + ((float)BMS_CURRENT_GAIN * 0.21))) &&
					(EEPROM_RuntimeParameter->CAN_Updated_CC_GainValue >= ((float)BMS_CURRENT_GAIN - ((float)BMS_CURRENT_GAIN * 0.21))))
			{

			}
			else if(EEPROM_RuntimeParameter->CAN_Updated_CC_GainValue >= ((float)BMS_CURRENT_GAIN + ((float)BMS_CURRENT_GAIN * 0.21)))
			{
				EEPROM_RuntimeParameter->CAN_Updated_CC_GainValue = ((float)BMS_CURRENT_GAIN + ((float)BMS_CURRENT_GAIN * 0.21));
			}
			else if(EEPROM_RuntimeParameter->CAN_Updated_CC_GainValue <= ((float)BMS_CURRENT_GAIN - ((float)BMS_CURRENT_GAIN * 0.21)))
			{
				EEPROM_RuntimeParameter->CAN_Updated_CC_GainValue = ((float)BMS_CURRENT_GAIN - ((float)BMS_CURRENT_GAIN * 0.21));
			}

			cali_Current.CC_gain 		= EEPROM_RuntimeParameter->CAN_Updated_CC_GainValue;
			cali_Current.capacityGain	= cali_Current.CC_gain * 298261.6178;   /*dependency on: @currentgain*/
		}
	}
	else
	{
		/*Print error message*/

		/*Restart*/
		while(1)
		{
			;
		}
	}

	readUserConfigAndUpdateTo_BMS_Configuration(userConfig);

	return 0;
}

int16_t readUserConfigAndUpdateTo_BMS_Configuration(Struct_EEPROM_User_Config_Data *userConfig)
{
	uint8_t temp_CRC8_1 = 0, temp_CRC8_2 = 0;
	int16_t errorStatus = 0;

	updateUserConfigFrom_EEPROM(userConfig);
	updateUserConfigMetadataFrom_EEPROM(&userConfigMetadata);

	if(userConfigMetadata.userConfigUpdateStatus == 1)
	{
		/*Check data integrity*/
        eepromWriteBuffer[0]  = userConfigMetadata.userConfigUpdateStatus;
        eepromWriteBuffer[1]  = userConfigMetadata.userConfigData_CRC8;
        eepromWriteBuffer[2]  = (userConfigMetadata.userConfigUpdateAccumulator >> 8);
        eepromWriteBuffer[3]  = (userConfigMetadata.userConfigUpdateAccumulator & 0xFF);
        temp_CRC8_1           = CRC8(eepromWriteBuffer, 4);

        temp_CRC8_2 		  = CRC8((uint8_t *)userConfig, sizeof(Struct_EEPROM_User_Config_Data));

        if((temp_CRC8_1 == userConfigMetadata.userConfigMetadata_CRC8) && (temp_CRC8_2 == userConfigMetadata.userConfigData_CRC8))
        {
        	/*Finally update all data to global symbols of BMS*/

            activeCells.totalNumberOfCellsUsed  = userConfig->numberOfCell;

            for(uint8_t counter = 0; counter < activeCells.maxCellCapacity; counter++)
            {
                if(counter < (activeCells.totalNumberOfCellsUsed - 1))
                {
                    activeCells.activeCells |= (1 << counter);
                }
                else if(counter < (activeCells.maxCellCapacity - 1))
                {
                    activeCells.activeCells &= ~(1 << counter);
                }
                else if(counter == (activeCells.maxCellCapacity - 1))
                {
                    activeCells.activeCells |= (1 << counter);
                }
            }

            configuration.vCell_Mode 			= activeCells.activeCells;

            BMS_Max_Ah_Capacity                 = (userConfig->bms_Ah_Capacity * 10);
            BMS_Initial_Ah_Capacity				= (userConfig->bms_Ah_Capacity * 10);	/*SOH related variable*/
            COV_FaultConfig.faultThreshold      = userConfig->COV_Threshold;
            prot_COV.threshold					= ((int)(((float)COV_FaultConfig.faultThreshold + 20/*Constant Offset*/) / 50.6/*AFE specific multiplication factor*/) + 1);
            COV_FaultConfig.faultTriggerDelay   = (userConfig->COV_TriggerDelay * CORE_RUN_MODE_LOOP_SPEED); /*every single loop speed is at least 500mSec, convert loop count to loop speed */
            COV_FaultConfig.recoveryThreshold_1 = userConfig->COV_RecoveryThreshold;
            COV_FaultConfig.recoveryThreshold_2 = userConfig->COV_RecoveryThreshold;

            /*COV_FaultConfig.recoveryDelay_1     = userConfig->COV_RecoveryDelay * 1000;
            COV_FaultConfig.recoveryDelay_2     = userConfig->COV_RecoveryDelay * 1000;*/
            CUV_FaultConfig.faultThreshold      = userConfig->CUV_Threshold;
            CUV_FaultConfig.faultTriggerDelay   = (userConfig->CUV_TriggerDelay * CORE_RUN_MODE_LOOP_SPEED); /*every single loop speed is at least 500mSec, convert loop count to loop speed */
            CUV_FaultConfig.recoveryThreshold_1 = userConfig->CUV_RecoveryThreshold;
            CUV_FaultConfig.recoveryThreshold_2 = userConfig->CUV_RecoveryThreshold;

            powerShutdown.shutdownCellVoltage 	= userConfig->cellDeepDischargeThreshold;
            chargeTerminationConfig.minCellThreshold = userConfig->chargeTerminationMinCellThreshold;
            OCC_L1_FaultConfig.faultTriggerDelay = (userConfig->OCC_1_TriggerDelay * CORE_RUN_MODE_LOOP_SPEED);

/*            chargeTerminationConfig.ChargeCurrentTaperingThershold
                                                = userConfig->chargeTerminationCurrent;*/
            OTC_Config.faultThreshold           = userConfig->OTC_Threshold;
            OTC_Config.recoveryThreshold_1      = userConfig->OTC_RecoveryThreshold;
            OTC_Config.recoveryThreshold_2      = userConfig->OTC_RecoveryThreshold;
            OTC_Config.faultTriggerDelay        = (userConfig->OTC_TriggerDelay * 1000);
            OTD_Config.faultThreshold           = userConfig->OTD_Threshold;
            OTD_Config.recoveryThreshold_1      = userConfig->OTD_RecoveryThreshold;
            OTD_Config.recoveryThreshold_2      = userConfig->OTD_RecoveryThreshold;
            OTD_Config.faultTriggerDelay        = (userConfig->OTD_TriggerDelay * 1000);

            OTF_Config.faultThreshold           = userConfig->OTM_Threshold ;
            OTF_Config.recoveryThreshold_1      = userConfig->OTM_RecoveryThreshold;
            OTF_Config.recoveryThreshold_2      = userConfig->OTM_RecoveryThreshold;
            OTF_Config.faultTriggerDelay        = (userConfig->OTM_TriggerDelay * 1000);
            UTC_Config.faultThreshold           = userConfig->UTC_Threshold;
            UTC_Config.recoveryThreshold_1      = userConfig->UTC_RecoveryThreshold;
            UTC_Config.recoveryThreshold_2      = userConfig->UTC_RecoveryThreshold;
            UTC_Config.faultTriggerDelay        = (userConfig->UTC_TriggerDelay * 1000);

            highTemperatureAlarm_Config.recoveryThreshold_1 = userConfig->highTempFaultRecoveryThr;
            highTemperatureAlarm_Config.recoveryThreshold_2 = userConfig->highTempFaultRecoveryThr;
            temperatureSensorMaxIgnore			= userConfig->temperatureSensorMaxIgnore;

            UTD_Config.faultThreshold           = userConfig->UTD_Threshold ;
            UTD_Config.recoveryThreshold_1      = userConfig->UTD_RecoveryThreshold;
            UTD_Config.recoveryThreshold_2      = userConfig->UTD_RecoveryThreshold;
            UTD_Config.faultTriggerDelay        = (userConfig->UTD_TriggerDelay * 1000);
            prot_Recovery.time                  = userConfig->faultRecoveryDelay;
            permanentFail_SOV.threshold         = userConfig->SOV_Threshold;
            permanentFail_SUV.threshold         = userConfig->SUV_Threshold;

            OTC_Config.recoveryDelay_1          = prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            OTC_Config.recoveryDelay_2          = prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            OTD_Config.recoveryDelay_1          = prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            OTD_Config.recoveryDelay_2          = prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            OTF_Config.recoveryDelay_1          = prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            OTF_Config.recoveryDelay_2          = prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            UTC_Config.recoveryDelay_1          = prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            UTC_Config.recoveryDelay_2          = prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            UTD_Config.recoveryDelay_1          = prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            UTD_Config.recoveryDelay_2          = prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            POV_FaultConfig.recoveryDelay_1		= prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            POV_FaultConfig.recoveryDelay_2		= prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            PUV_FaultConfig.recoveryDelay_1		= prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            PUV_FaultConfig.recoveryDelay_2		= prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            CUV_FaultConfig.recoveryDelay_1		= prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            CUV_FaultConfig.recoveryDelay_2		= prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            OCC_L1_FaultConfig.recoveryDelay_1	= prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            OCC_L1_FaultConfig.recoveryDelay_2	= prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            highTemperatureAlarm_Config.recoveryDelay_1 = prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            highTemperatureAlarm_Config.recoveryDelay_1 = prot_Recovery.time * 1000;       /*dependency on: @prot_Recovery.time*/
            COV_FaultConfig.recoveryDelay_1     = prot_Recovery.time * 1000;
            COV_FaultConfig.recoveryDelay_2     = prot_Recovery.time * 1000;

#if (DOD_CONTROL_PUV_FEATURE == FEATURE_ENABLE)
			PUV_DOD_ControlFaultConfig.recoveryDelay_1 = prot_Recovery.time * 1000;
			PUV_DOD_ControlFaultConfig.recoveryDelay_2 = prot_Recovery.time * 1000;
#endif /*DOD_CONTROL_PUV_FEATURE*/

#if (NON_CAN_BASED_CHARGER_FAULT == FEATURE_ENABLE)
			non_CAN_ChargerFaultConfig.recoveryDelay_1 = prot_Recovery.time * 1000;
			non_CAN_ChargerFaultConfig.recoveryDelay_2 = prot_Recovery.time * 1000;
#endif /*NON_CAN_BASED_CHARGER_FAULT*/

            /*Clear all present cell balance accumulator and status as configuration is updated , BMS should start cell balance with new parameter*/
            WEC_STD_Library_memset((void *)&cellBalanceStatus, 0, sizeof(cellBalanceStatus));

//            EEPROM_ChargeCellBalanceConfig.maxVoltThreshold = userConfig->CB_maxVoltThreshold;
//            EEPROM_ChargeCellBalanceConfig.minVoltThreshold = userConfig->CB_minVoltThreshold;
//            EEPROM_ChargeCellBalanceConfig.balancingON_Time = (userConfig->CB_balancingON_Time * 1000);
//            EEPROM_ChargeCellBalanceConfig.balancingOFF_Time = (userConfig->CB_balancingOFF_Time * 1000);
//            EEPROM_ChargeCellBalanceConfig.startDelta = userConfig->CB_startDelta;
//            EEPROM_ChargeCellBalanceConfig.stopDelta = userConfig->CB_stopDelta;

            cellBalanceConfig.maxVoltThreshold 	= userConfig->CB_maxVoltThreshold;
            cellBalanceConfig.minVoltThreshold 	= userConfig->CB_minVoltThreshold;
            cellBalanceConfig.balancingON_Time 	= (userConfig->CB_balancingON_Time * 1000);
            cellBalanceConfig.balancingOFF_Time	= (userConfig->CB_balancingOFF_Time * 1000);
            cellBalanceConfig.startDelta		= userConfig->CB_startDelta;
            cellBalanceConfig.stopDelta			= userConfig->CB_stopDelta;

            thermalRunawayMaxCellThreshold 					= userConfig->thermalRunawayMaxTempThreshold;
            thermalRunaway_dT_Threshold 					= userConfig->thermalRunaway_dT_Threshold;
            thermalRunawayTriggerDelay						= userConfig->thermalRunawayTriggerDelay * 1000;
            highTemperatureAlarm_Config.faultThreshold		= userConfig->highTempFaultThreshold;
            highTemperatureAlarm_Config.faultTriggerDelay	= userConfig->highTempFaultTriggerDelay * 1000;
            thermalRunawayRecoveryThreshold					= userConfig->thermalRunawayRecoveryThreshold;

            cali_VCellOffset.VCellOffset        = (COV_FaultConfig.faultTriggerDelay >= 3700) ? 10 : 8;
            BMS_PresentStateConfig.idleAfterChargeToIdleBasedOnVoltThreshold = (COV_FaultConfig.faultTriggerDelay >= 3700) ? 3800 : 3250;

            if((userConfig->SCD_Threshold != 0) && ((userConfig->SCD_Threshold * 10) <= (AFE_SCD_LookUpTable[USER_SCD_THRESHOLD] * BMS_SENS_RESISTOR_VALUE)))
            {
            	for(volatile int8_t count = USER_SCD_THRESHOLD; count >= 0; count--)
            	{
            		if((userConfig->SCD_Threshold * 10) >= (AFE_SCD_LookUpTable[count] * BMS_SENS_RESISTOR_VALUE))
            		{
            			prot_SCD.threshold = count;
            			break;
            		}
            	}
            }

            POV_FaultConfig.faultThreshold 		= userConfig->POV_Threshold * 10;
            POV_FaultConfig.recoveryThreshold_1	= userConfig->POV_RecoveryThreshold * 10;
            POV_FaultConfig.recoveryThreshold_2	= userConfig->POV_RecoveryThreshold * 10;
            POV_FaultConfig.faultTriggerDelay	= COV_FaultConfig.faultTriggerDelay;
            PUV_FaultConfig.faultThreshold 		= userConfig->PUV_Threshold * 10;
            PUV_FaultConfig.recoveryThreshold_1	= userConfig->PUV_RecoveryThreshold * 10;
            PUV_FaultConfig.recoveryThreshold_2	= userConfig->PUV_RecoveryThreshold * 10;
            PUV_FaultConfig.faultTriggerDelay	= CUV_FaultConfig.faultTriggerDelay;

#if (DOD_CONTROL_PUV_FEATURE == FEATURE_ENABLE)
			PUV_DOD_ControlFaultConfig.faultThreshold 		= PUV_FaultConfig.faultThreshold + (650 * activeCells.totalNumberOfCellsUsed);
			PUV_DOD_ControlFaultConfig.recoveryThreshold_1 	= PUV_FaultConfig.recoveryThreshold_1 + (500 * activeCells.totalNumberOfCellsUsed);
			PUV_DOD_ControlFaultConfig.recoveryThreshold_2 	= PUV_FaultConfig.recoveryThreshold_2 + (500 * activeCells.totalNumberOfCellsUsed);
			PUV_DOD_ControlFaultConfig.faultTriggerDelay 	= PUV_FaultConfig.faultTriggerDelay;
#endif /*DOD_CONTROL_PUV_FEATURE*/

            BMS_ConfigUpdateAccumulator 		= userConfigMetadata.userConfigUpdateAccumulator;

            if(((userConfig->featureControl_1 >> 0) & 0x3) != 0)
            {
                userConfigFeatures.NON_CAN_ChargingFaultFeature 	= (userConfig->featureControl_1 >> 0) & 0x3;
            }

            if(((userConfig->featureControl_1 >> 2) & 0x3) != 0)
            {
                userConfigFeatures.DOD_ControlFeature				= (userConfig->featureControl_1 >> 2) & 0x3;
            }

            if(((userConfig->featureControl_1 >> 4) & 0x3) != 0)
            {
                userConfigFeatures.GPIO_AssertionFeature			= (userConfig->featureControl_1 >> 4) & 0x3;
            }

            if(((userConfig->featureControl_1 >> 6) & 0x3) != 0)
            {
                userConfigFeatures.cellBalancingLimitFeature		= (userConfig->featureControl_1 >> 6) & 0x3;
            }

            if(((userConfig->featureControl_2 >> 0) & 0x3) != 0)
            {
            	userConfigFeatures.parallelContactorFeature			= (userConfig->featureControl_2 >> 0) & 0x3;
            }

            if(userConfig->PDSG_Time != 0)
            {
            	FET.predischargeTimeout						= userConfig->PDSG_Time;
            }

            userConfigClientUniqNumber				= userConfig->clientUniqNumber;
            userConfigBMS_Series					= userConfig->BMS_Series;
            userConfigModifyCount					= userConfig->configModifyCount;

            prot_OCD3.threshold                 = (-(userConfig->OCD_1_Threshold * 1000) / BMS_USER_AMP);
            prot_OCD3.delay                     = userConfig->OCD_1_TriggerDelay;
            prot_OCD1.threshold                 = (userConfig->OCD_2_Threshold / (BMS_SENS_RESISTOR_VALUE * 2) );
            prot_OCC.threshold					= (userConfig->OCC_2_Threshold / (2/*unit of 2mVolt*/ * BMS_SENS_RESISTOR_VALUE));
            OCC_L1_FaultConfig.faultThreshold	= (userConfig->OCC_1_Threshold * 1000);

        	errorStatus = 0;
        }
        else
        {
        	erase_EEPROM_Page(EEEPROM_SEC_1);
        	errorStatus = -1;
        }
	}

	return errorStatus;
}

int16_t userConfigChangeRequestUpdate(Struct_EEPROM_Runtime_Parameter_Data *EEPROM_RuntimeParameter, Struct_EEPROM_User_Config_Data *userConfig)
{

	updateUserConfigMetadataFrom_EEPROM(&userConfigMetadata);

	(userConfigMetadata.userConfigUpdateStatus == 1) ?
			(userConfigMetadata.userConfigUpdateAccumulator++) : ((userConfigMetadata.userConfigUpdateAccumulator = 1), (userConfigMetadata.userConfigUpdateStatus = 1));

	/*Update CRC for both @userConfigData_CRC8 and @userConfigMetadata_CRC8*/
	userConfigMetadata.userConfigData_CRC8 = CRC8((uint8_t *)userConfig, sizeof(Struct_EEPROM_User_Config_Data));

    eepromWriteBuffer[0]  = userConfigMetadata.userConfigUpdateStatus;
    eepromWriteBuffer[1]  = userConfigMetadata.userConfigData_CRC8;
    eepromWriteBuffer[2]  = (userConfigMetadata.userConfigUpdateAccumulator >> 8);
    eepromWriteBuffer[3]  = (userConfigMetadata.userConfigUpdateAccumulator & 0xFF);

    userConfigMetadata.userConfigMetadata_CRC8 = CRC8(eepromWriteBuffer, 4);

    EEPROM_RuntimeParameter->BMS_restartCount = BMS_RestartCounter;

	/*Update the CRC of @EEPROM_RuntimeParameter*/
	EEPROM_RuntimeParameterMetadata.runtimeParameter_CRC8 = CRC8((uint8_t *)EEPROM_RuntimeParameter, sizeof(Struct_EEPROM_Runtime_Parameter_Data));

	/*Extra section starts*/
	updateRuntimeExtraParameterFrom_EEPROM((Struct_EEPROM_Runtime_Extra_Parameter_Data *)&EEPROM_RuntimeExtraParameter);

	if(EEPROM_RuntimeExtraParameter.dataValidationStatus == 1)
	{
		RTC_TimeAccumulator = EEPROM_RuntimeExtraParameter.uptimeBackup;
		EEPROM_SOC_UpdateStatus = EEPROM_RuntimeExtraParameter.SOC_UpdateStatus;
		EEPROM_AvailableCapacityBackup = EEPROM_RuntimeExtraParameter.availableCapacityBackup;

		skip_SD_CardAccess = (EEPROM_RuntimeExtraParameter.skip_SD_CardAccessStatus == 1) ? 1 : 0;

		EEPROM_RuntimeExtraParameter.SOC_UpdateStatus = 0;
		EEPROM_RuntimeExtraParameter.availableCapacityBackup = 0;
		EEPROM_RuntimeExtraParameter.uptimeBackup = 0;
		EEPROM_RuntimeExtraParameter.skip_SD_CardAccessStatus = 0;
		EEPROM_RuntimeExtraParameter.dataValidationStatus = 0;
	}

	if(EEPROM_RuntimeExtraParameter.highVolt_BMS_SerialNumberFlag == 1)
	{
		highVolt_BMS_SerialNumber 		= EEPROM_RuntimeExtraParameter.highVolt_BMS_SerialNumber;
	}
	/*Extra section ends*/

    erase_EEPROM_Page(EEEPROM_SEC_2);

	updateRuntimeParameterTo_EEPROM(EEPROM_RuntimeParameter);
	updateRuntimeParameterMetaDataTo_EEPROM(&EEPROM_RuntimeParameterMetadata);

	/*Extra section starts*/
	updateRuntimeExtraParameterTo_EEPROM((Struct_EEPROM_Runtime_Extra_Parameter_Data *)&EEPROM_RuntimeExtraParameter);

	WEC_STD_Library_memset((uint8_t *)&EEPROM_RuntimeExtraParameter, 0, sizeof(Struct_EEPROM_Runtime_Extra_Parameter_Data));

	updateRuntimeExtraParameterFrom_EEPROM((Struct_EEPROM_Runtime_Extra_Parameter_Data *)&EEPROM_RuntimeExtraParameter);
	/*Extra section ends*/
    /*update cycle count end*/

    erase_EEPROM_Page(EEEPROM_SEC_1);

    updateUserConfigTo_EEPROM(userConfig);
    updateUserConfigMetadataTo_EEPROM(&userConfigMetadata);

    WEC_STD_Library_memset((uint8_t *)userConfig, 0, sizeof(Struct_EEPROM_User_Config_Data));
    WEC_STD_Library_memset((uint8_t *)&userConfigMetadata, 0, sizeof(Struct_EEPROM_User_Config_MetaData));

    return readUserConfigAndUpdateTo_BMS_Configuration(userConfig);
}

int16_t runtimeParamterUpdate(Struct_EEPROM_Runtime_Parameter_Data *EEPROM_RuntimeParameter)
{
	uint8_t temp_CRC8 = 0;

	updateRuntimeParameterFrom_EEPROM(EEPROM_RuntimeParameter);
	updateRuntimeParameterMetaDataFrom_EEPROM(&EEPROM_RuntimeParameterMetadata);

	EEPROM_RuntimeParameter->BMS_restartCount 			= BMS_RestartCounter;
	EEPROM_RuntimeParameter->BMS_AccumulatedCycleCount 	= (BMS_CycleCount + cycleCountUpdateValue);

	if(CAN_Updated_CC_GainStatus == 1)
	{
		EEPROM_RuntimeParameter->CAN_Updated_CC_GainValue	= CAN_Updated_CC_GainValue;
		EEPROM_RuntimeParameter->CAN_Updated_CC_GainStatus 	= CAN_Updated_CC_GainStatus;
	}

	EEPROM_RuntimeParameter->BMS_SerialNumber			= user_BMS_SerialNumber;

	BMS_CycleCount = EEPROM_RuntimeParameter->BMS_AccumulatedCycleCount;

	/*Update the CRC of @EEPROM_RuntimeParameter*/
	EEPROM_RuntimeParameterMetadata.runtimeParameter_CRC8 = CRC8((uint8_t *)EEPROM_RuntimeParameter, sizeof(Struct_EEPROM_Runtime_Parameter_Data));

	/*Extra section starts*/
	updateRuntimeExtraParameterFrom_EEPROM((Struct_EEPROM_Runtime_Extra_Parameter_Data *)&EEPROM_RuntimeExtraParameter);

	if(skip_SD_CardAccess == 1)
	{
		EEPROM_RuntimeExtraParameter.dataValidationStatus = 1;
		if((BMS_SOC_CalibrationFlag == SOC_RESET_ALLOWED) || (BMS_SOC_CalibrationFlag == SOC_RESET_NOT_ALLOWED))
		{
			EEPROM_RuntimeExtraParameter.SOC_UpdateStatus = 1;
			EEPROM_RuntimeExtraParameter.availableCapacityBackup = controllerAccumulatedCharge;
		}
		EEPROM_RuntimeExtraParameter.uptimeBackup = RTC_TimeAccumulator;

		EEPROM_RuntimeExtraParameter.skip_SD_CardAccessStatus = skip_SD_CardAccess;
	}

	if(highVolt_BMS_SerialNumberFlag == 1)
	{
		EEPROM_RuntimeExtraParameter.highVolt_BMS_SerialNumberFlag 	= highVolt_BMS_SerialNumberFlag;
		EEPROM_RuntimeExtraParameter.highVolt_BMS_SerialNumber		= highVolt_BMS_SerialNumber;
	}
	/*Extra section ends*/

	erase_EEPROM_Page(EEEPROM_SEC_2);

	updateRuntimeParameterTo_EEPROM(EEPROM_RuntimeParameter);
	updateRuntimeParameterMetaDataTo_EEPROM(&EEPROM_RuntimeParameterMetadata);

	WEC_STD_Library_memset((uint8_t *)EEPROM_RuntimeParameter, 0, sizeof(Struct_EEPROM_Runtime_Parameter_Data));
	WEC_STD_Library_memset((uint8_t *)&EEPROM_RuntimeParameterMetadata, 0, sizeof(Struct_EEPROM_Runtime_Parameter_Metadata));

	updateRuntimeParameterFrom_EEPROM(EEPROM_RuntimeParameter);
	updateRuntimeParameterMetaDataFrom_EEPROM(&EEPROM_RuntimeParameterMetadata);

	/*Extra section starts*/
	updateRuntimeExtraParameterTo_EEPROM((Struct_EEPROM_Runtime_Extra_Parameter_Data *)&EEPROM_RuntimeExtraParameter);

	WEC_STD_Library_memset((uint8_t *)&EEPROM_RuntimeExtraParameter, 0, sizeof(Struct_EEPROM_Runtime_Extra_Parameter_Data));

	updateRuntimeExtraParameterFrom_EEPROM((Struct_EEPROM_Runtime_Extra_Parameter_Data *)&EEPROM_RuntimeExtraParameter);
	/*Extra section ends*/

	/*Calculate CRC of @EEPROM_RuntimeParameter*/
	temp_CRC8 = CRC8((uint8_t *)EEPROM_RuntimeParameter, sizeof(Struct_EEPROM_Runtime_Parameter_Data));

	/*If Data integrity matched with EEPROM data update all related global symbols*/
	if(temp_CRC8 == EEPROM_RuntimeParameterMetadata.runtimeParameter_CRC8)
	{
		if(CAN_Updated_CC_GainStatus == 1)
		{
			cali_Current.CC_gain 		= EEPROM_RuntimeParameter->CAN_Updated_CC_GainValue;
			cali_Current.capacityGain	= cali_Current.CC_gain * 298261.6178;   /*dependency on: @currentGain*/

			enter_CONFIG_UPDATE_Mode();
			update_DMS_Calibration_Current((const Struct_Calibration_Current *)&cali_Current);
			read_DMS_Calibration_Current(&cali_CurrentRead);
			exit_CONFIG_UPDATE_Mode();
		}

		return 0;
	}
	else
	{
		erase_EEPROM_Page(EEEPROM_SEC_2);
		return -1;
	}
}

void eraseUserConfigparametersFrom_EEPROM(void)
{
	erase_EEPROM_Page(EEEPROM_SEC_1);

	WEC_STD_Library_memset((uint8_t *)&userConfig, 0, sizeof(Struct_EEPROM_User_Config_Data));
	WEC_STD_Library_memset((uint8_t *)&userConfigMetadata, 0, sizeof(Struct_EEPROM_User_Config_MetaData));
}

