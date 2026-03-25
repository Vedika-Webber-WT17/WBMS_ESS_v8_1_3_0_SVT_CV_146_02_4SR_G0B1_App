/*
 * eeprom_update.h
 *
 *  Created on: Jan 31, 2022
 *      Author: Admin
 */

#ifndef INC_APPLICATION_HEADERS_UPDATES_EEPROM_UPDATE_H_
#define INC_APPLICATION_HEADERS_UPDATES_EEPROM_UPDATE_H_

#include <stdint.h>

/*EEEPROM: Emulated electronically erasable programmable read-only memory*/

#define EEEPROM_END_ADDRESS       					0x0803FFFFU
#define EEEPROM_START_ADDRESS     					0x0803F000U		//0x0803F800U
#define EEEPROM_TOTAL_SIZE        					4096U           /*BYTE*/

#define EEEPROM_PAGE_SIZE         					2048U           /*BYTE*/
#define EEEPROM_NUMBER_OF_PAGES						2U				/*NUMBER*/
#define EEEPROM_WRITE_SIZE							8				/*BYTE*/
#define EEEPROM_READ_SIZE							8				/*BYTE*/

#define EEEPROM_SOFTWARE_SUB_PAGE_SIZE				64				/*BYTE*/	/*To make compatible with ATSAML1x(0/1) controller*/

/*EEPROM
 * Section 1(Page 1) : It holds User Configuration, Configuration status and CRC.
 * Section 2(Page 2) : It holds Runtime BMS parameter updates, runtime parameter status and CRC
 */

#define EEEPROM_SEC_1								1
#define EEEPROM_SEC_2								2

/*EEPROM Section 1 start*/
#define EEEPROM_SEC_1_END							(EEEPROM_END_ADDRESS)
#define EEEPROM_SEC_1_START							0x0803F800U

#define EEEPROM_USER_CONFIG_SECTION_START     		(EEEPROM_SEC_1_START)    /*512 byte*/
#define EEEPROM_USER_CONFIG_SECTION_END       		(EEEPROM_USER_CONFIG_SECTION_START + (8 * EEEPROM_SOFTWARE_SUB_PAGE_SIZE) - 1)

#define EEEPROM_USER_CONFIG_META_DATA_SECTION_START	(EEEPROM_SEC_1_START + (EEEPROM_SOFTWARE_SUB_PAGE_SIZE * 9)) /*64 byte*/
#define EEEPROM_USER_CONFIG_META_DATA_SECTION_END	(EEEPROM_USER_CONFIG_META_DATA_SECTION_START + (EEEPROM_SOFTWARE_SUB_PAGE_SIZE * 1) - 1)
/*EEPROM Section 1 end*/

/*EEPROM Section 2 start*/
#define EEEPROM_SEC_2_END							(EEEPROM_SEC_1_START - 1)
#define EEEPROM_SEC_2_START							(EEEPROM_START_ADDRESS)

#define EEEPROM_RUNTIME_PARAM_UPDATE_SECTION_START	(EEEPROM_SEC_2_START) /*192 byte*/
#define EEEPROM_RUNTIME_PARAM_UPDATE_SECTION_END	(EEEPROM_RUNTIME_PARAM_UPDATE_SECTION_START + (EEEPROM_SOFTWARE_SUB_PAGE_SIZE * 3) - 1)

#define EEEPROM_RUNTIME_PARAM_META_DATA_SECTION_START	(EEEPROM_SEC_2_START + (EEEPROM_SOFTWARE_SUB_PAGE_SIZE * 4)) /*64 byte*/
#define EEEPROM_RUNTIME_PARAM_META_DATA_SECTION_END		(EEEPROM_RUNTIME_PARAM_META_DATA_SECTION_START + (EEEPROM_SOFTWARE_SUB_PAGE_SIZE * 1) - 1)

#define EEEPROM_RUNTIME_EXTRA_PARAM_META_DATA_SECTION_START		(EEEPROM_SEC_2_START + (EEEPROM_SOFTWARE_SUB_PAGE_SIZE * 6)) /*64 byte*/
#define EEEPROM_RUNTIME_EXTRA_PARAM_META_DATA_SECTION_END		(EEEPROM_RUNTIME_EXTRA_PARAM_META_DATA_SECTION_START + (EEEPROM_SOFTWARE_SUB_PAGE_SIZE * 1) - 1)
/*EEPROM Section 2 end*/

 typedef struct
 {
	uint8_t numberOfCell;          			/*Dependencies : @activeCells.activeCells and @configuration.vCell_Mode*/
	int32_t bms_Ah_Capacity;				/*Dependencies : @BMS_Max_Ah_Capacity, @BMS_Initial_Ah_Capacity*/
	int16_t COV_Threshold;					/*Dependencies : @COV_FaultConfig.faultThreshold, @prot_COV.threshold, @cali_VCellOffset.VCellOffset*/
	int8_t  COV_TriggerDelay;				/*Dependencies : @COV_FaultConfig.faultTriggerDelay, @POV_FaultConfig.POV_TriggerDelay*/
	int16_t COV_RecoveryThreshold;			/*Dependencies : @COV_FaultConfig.recoveryThreshold_1 and @COV_FaultConfig.recoveryThreshold_2*/

	int16_t COV_RecoveryDelay;				/*Dependencies : @COV_FaultConfig.recoveryDelay_1 and @COV_FaultConfig.recoveryDelay_2*/
	int16_t CUV_Threshold;					/*Dependencies : @CUV_FaultConfig.faultThreshold */
	int8_t  CUV_TriggerDelay;				/*Dependencies : @CUV_FaultConfig.faultTriggerDelay, @PUV_FaultConfig.faultTriggerDelay*/
	int16_t CUV_RecoveryThreshold;			/*Dependencies : @CUV_FaultConfig.recoveryThreshold_1 and @CUV_FaultConfig.recoveryThreshold_2*/

	int16_t cellDeepDischargeThreshold;		/*power shutdown*/
	int16_t chargeTerminationMinCellThreshold;
	uint8_t OCC_1_TriggerDelay;

	int32_t chargeTerminationCurrent;
	int8_t  OTC_Threshold;
	int8_t  OTC_RecoveryThreshold;
	int16_t OTC_TriggerDelay;
	int8_t  OTD_Threshold;
	int8_t  OTD_RecoveryThreshold;
	int16_t OTD_TriggerDelay;

	int8_t  OTM_Threshold;
	int8_t  OTM_RecoveryThreshold;
	int16_t OTM_TriggerDelay;
	int8_t  UTC_Threshold;
	int8_t  UTC_RecoveryThreshold;
	int16_t UTC_TriggerDelay;
	int8_t highTempFaultRecoveryThr;
	uint8_t temperatureSensorMaxIgnore;

	int8_t  UTD_Threshold ;
	int8_t  UTD_RecoveryThreshold;
	int16_t UTD_TriggerDelay;
	int16_t faultRecoveryDelay;    	/*Dependencies : @OTC_Config.recoveryDelay_1, @OTC_Config.recoveryDelay_2, @OTD_Config.recoveryDelay_1,
									 *  @OTD_Config.recoveryDelay_2, @OTF_Config.recoveryDelay_1, @OTF_Config.recoveryDelay_2, @UTC_Config.recoveryDelay_1,
									 @UTC_Config.recoveryDelay_2, @UTD_Config.recoveryDelay_1, @UTD_Config.recoveryDelay_2, @PUV_DOD_ControlFaultConfig, @non_CAN_ChargerFaultConfig*/
	int16_t SOV_Threshold;
	int16_t SUV_Threshold;

	int16_t CB_maxVoltThreshold;	/*dependency : @cellBalanceConfig*/
	int16_t CB_minVoltThreshold;	/*dependency : @cellBalanceConfig*/
	int8_t  CB_startDelta;			/*dependency : @cellBalanceConfig*/
	int8_t  CB_stopDelta;			/*dependency : @cellBalanceConfig*/
	int8_t  CB_balancingON_Time; 	/*dependency : @cellBalanceConfig*/
	int8_t  CB_balancingOFF_Time;	/*dependency : @cellBalanceConfig*/

	uint8_t thermalRunawayMaxTempThreshold;
	uint8_t thermalRunaway_dT_Threshold;
	uint16_t thermalRunawayTriggerDelay;
	uint8_t highTempFaultThreshold;
	uint16_t highTempFaultTriggerDelay;
	uint8_t thermalRunawayRecoveryThreshold;

	uint32_t CC_Gain_ReadOnly;
	uint8_t SCD_Threshold;
	uint8_t BMS_Series;
	uint8_t configModifyCount;
	uint8_t CRC_8_Data_1;

	int32_t POV_Threshold;
	int32_t POV_RecoveryThreshold;
	int32_t PUV_Threshold;
	int32_t PUV_RecoveryThreshold;

	uint8_t featureControl_1;
	uint8_t PDSG_Time;
	uint16_t clientUniqNumber;
	uint16_t configUpdateCountReadOnly;
	uint8_t featureControl_2;
	uint8_t CRC_8_Data_2;

	uint16_t OCD_1_Threshold;
	uint8_t OCD_1_TriggerDelay;
	uint16_t OCD_2_Threshold;
	uint16_t OCC_2_Threshold;
	uint8_t OCC_1_Threshold;

 }Struct_EEPROM_User_Config_Data;

 typedef struct
 {
	uint8_t userConfigData_CRC8;
	uint8_t userConfigUpdateStatus;    /*0xFF: means config is not updated, 1: means config is updated*/
	uint16_t userConfigUpdateAccumulator;
	uint8_t userConfigMetadata_CRC8;

 } Struct_EEPROM_User_Config_MetaData;

 typedef struct
 {
	uint32_t BMS_AccumulatedCycleCount;
	uint32_t BMS_restartCount;
	uint8_t CAN_Updated_CC_GainStatus;
	float CAN_Updated_CC_GainValue;
	uint32_t BMS_SerialNumber;

 } Struct_EEPROM_Runtime_Parameter_Data;

 typedef struct
 {
	 uint8_t runtimeParameter_CRC8;

 } Struct_EEPROM_Runtime_Parameter_Metadata;

 typedef struct
 {
	uint32_t uptimeBackup;
	int32_t availableCapacityBackup;
	uint8_t SOC_UpdateStatus;
	uint8_t dataValidationStatus;
	uint8_t skip_SD_CardAccessStatus;
	uint32_t highVolt_BMS_SerialNumber;
	uint8_t highVolt_BMS_SerialNumberFlag;

 } Struct_EEPROM_Runtime_Extra_Parameter_Data;

int16_t powerRestartParameterUpdate(Struct_EEPROM_Runtime_Parameter_Data *, Struct_EEPROM_User_Config_Data *);

int16_t userConfigChangeRequestUpdate(Struct_EEPROM_Runtime_Parameter_Data *EEPROM_RuntimeParameter, Struct_EEPROM_User_Config_Data *userConfig);

int16_t readUserConfigAndUpdateTo_BMS_Configuration(Struct_EEPROM_User_Config_Data *);

int16_t runtimeParamterUpdate(Struct_EEPROM_Runtime_Parameter_Data *);

void eraseUserConfigparametersFrom_EEPROM(void);

#endif /* INC_APPLICATION_HEADERS_UPDATES_EEPROM_UPDATE_H_ */
