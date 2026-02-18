/************************************************
*	Developer	:Jyoti Ranjan Swain				*
*	Project		:BMS with BQ769xx				*
*	File		:BQ769xx_InitalConfigDriver.c	*
*	Start		:19-Jan-2021					*
*												*
*		 										*
*		##WEBBER ELECTRO CORP##					*
*												*
*												*
************************************************/

#include "stm32g0xx_hal.h"

#include "bms_config.h"
#include "bq769xx.h"
#include "bq769xx_data_memory_config_update.h"

/*Macros for configuration update parameter start*/
#define V_CELL_OFFSET					-2
#define V_CELL_MODE						PRESENT_ACTIVE_CELLS
#define PROTECTION_CONFIG				258			/*OCDL recovery:: 258,for open wire and 770, for current based recovery*/

#define SHUTDWN_CELL_VOLTAGE			2400		/*LFP = 2400, NMC  = 2600*/

#define CUV_THRESHOLD					20
#define CUV_REC_HYSTERESIS				2

#define COV_THRESHOLD					75			/*LFP = 75, NMC  = 85*/
#define COV_REC_HYSTERESIS				1

#define OCC_THRESHOLD					15

#define OCD1_THRESHOLD					15

#define SCD_THRESHOLD					USER_SCD_THRESHOLD

#define OCD3_THRESHOLD					-6000
#define OCD3_DELAY						30

#define PERMANENT_FAIL_SUV_THR			1900		/*LFP = 1900, NMC  = 2000*/
#define PERMANENT_FAIL_SOV_THR			3900		/*LFP = 3900, NMC  = 4400*/

/*Macros for configuration update parameter end*/

#define CC_GAIN					BMS_CURRENT_GAIN
#define CAPACITY_GAIN			9628213.742

#define PROTECTION_RECOVERY		90

/*Global buffer is used to store data received from AFE*/
uint8_t tempBuffer[200];

Struct_Calibration_Voltage cali_Voltage 				= {
														.cell_1_Gain 			= 12137,
														.cell_2_Gain 			= 12137,
														.cell_3_Gain 			= 12137,
														.cell_4_Gain 			= 12137,
														.cell_5_Gain 			= 12137,
														.cell_6_Gain 			= 12137,
														.cell_7_Gain 			= 12137,
														.cell_8_Gain 			= 12137,
														.cell_9_Gain 			= 12137,
														.cell_10_Gain 			= 12137,
														.cell_11_Gain 			= 12137,
														.cell_12_Gain 			= 12137,
														.cell_13_Gain 			= 12137,
														.cell_14_Gain 			= 12137,
														.cell_15_Gain 			= 12137,
														.cell_16_Gain 			= 12137,
														.cell_Pack_Gain			= 36747,
														.cell_LD_Gain			= 36674
														};

volatile Struct_Calibration_Current cali_Current 				= {
														.CC_gain 				= CC_GAIN,
														.capacityGain 			= CAPACITY_GAIN
														};


volatile Struct_Calibration_VCellOffset cali_VCellOffset 		= {
														.VCellOffset 			= V_CELL_OFFSET  //8mV for LFP and 10mV for NMC (mV Subtracted))
														};

Struct_Calibration_Temperature cali_Temperature 		= {
														.internalTempOffset		= -80,
														.CFETOFF_TempOffset		= 0,
														.TS1_TempOffset 		= 0,
														.TS2_TempOffset 		= 0,
														.TS3_TempOffset 		= 0,
														.HDQ_TempOffset 		= 0,
														};

Struct_Calibration_Current_Offset cali_CurrentOffset    = {
                                                        .CC_OffsetSamples       = 64,
                                                        .boardOffset            = 54
                                                        };

Struct_Calibration_CurrentDeadBand cali_CurrentDeadBand = {
														.CC_DeadBand 			= 3
														};

Struct_Calibration_CUV cali_CUV 						= {
														.CUV_ThresholdOverride = 65535,     /*Runtime update only*/
														};

Struct_Calibration_COV cali_COV 						= {
														.COV_ThresholdOverride = 65535      /*Runtime update only*/
														};

volatile Struct_Settings_Configuration configuration 			= {
														.powerConfig 			= 10557,    /*OTP Only*/
														.REG12_Config 			= 221,      /*OTP Only*/
														.REG0_Config 			= 1,        /*OTP Only*/
														.HWD_RegulatorOptions 	= 37,       /*OTP Only*/
														.commType 				= 8,        /*OTP Only*/
														.I2C_Address 			= 0,        /*OTP Only*/
														.commIdleTime 			= 15,       /*OTP Only*/
														.CFETOFF_PinConfig 		= 179,      /*OTP Only*/
														.DFETOFF_PinConfig 		= 134,      /*OTP Only*/
														.alertPinConfig 		= 162,      /*OTP Only*/
														.TS1_Config 			= 179,      /*OTP Only*/
														.TS2_Config 			= 0,        /*OTP Only*/
														.TS3_Config 			= 179,      /*OTP Only*/
														.HDQ_PinConfig 			= 179,      /*OTP Only*/
														.DCHG_PinConfig 		= 162,      /*OTP Only*/
														.DDSG_PinConfig 		= 162,      /*OTP Only*/
														.DA_Configuration 		= 6,        /*OTP Only*/
														.vCell_Mode 			= V_CELL_MODE,
														.CC3_Samples 			= 20//80        /*Runtime update only*/
														};

Struct_Settings_Protection protection 					= {
														.protectionConfiguration = PROTECTION_CONFIG,
														.enabledProtections_A 	= 188,      /*OTP Only*/
														.enabledProtections_B 	= 64,       /*OTP Only*/
														.enabledProtections_C 	= 226,      /*OTP Only*/
														.CHG_FET_Protections_A 	= 152,      /*OTP Only*/
														.CHG_FET_Protections_B 	= 64,       /*OTP Only*/
														.CHG_FET_Protections_C 	= 66,       /*OTP Only*/
														.DSG_FET_Protections_A 	= 228,      /*OTP Only*/
														.DSG_FET_Protections_B 	= 64,       /*OTP Only*/
														.DSG_FET_Protections_C 	= 226,      /*OTP Only*/
														.bodyDiodeThreshold 	= 3000       /*OTP Only*/
														};

Struct_Settings_Alarm alarm 							= {
#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_ENABLE)
														.defaultAlarmMask 		= 2,        /*OTP Only*/
#else
														.defaultAlarmMask 		= 49152,    /*OTP Only*/
#endif
														.PF_AlertMask_A 		= 0,        /*OTP Only*/
														.PF_AlertMask_B 		= 0,        /*OTP Only*/
														.PF_AlertMask_C 		= 0,        /*OTP Only*/
														.PF_AlertMask_D 		= 0,        /*OTP Only*/
														.SF_AlertMask_A 		= 0,        /*OTP Only*/
														.SF_AlertMask_B 		= 0,        /*OTP Only*/
														.SF_AlertMask_C 		= 0         /*OTP Only*/
														};

Struct_Settings_PermanentFailure permanentFailure 		= {
														.enabled_PF_A 			= 3,
														.enabled_PF_B 			= 2,//3,
														.enabled_PF_C 			= 0,
														.enabled_PF_D 			= 0
														};


volatile Struct_Settings_FET FET 								= {
														.FET_Options 			= 63,
														.chgPumpControl 		= 1,
														.prechargeStartVoltage 	= 0,
														.prechargeStopVoltage 	= 0,
														.predischargeTimeout 	= 50,//10,
														.predischargeStopDelta 	= 0
														};

Struct_Settings_CurrentThreshold currentThreshold 		= {
														.dsgCurrentThreshold 	= 25,
														.chgCurrentThreshold 	= 25
														};

Struct_Settings_CellOpenWire cellOpenWire 				= {
														.CellOpenWireCheckTime 	= 30       /*OTP Only*/
														};

Struct_Settings_Manufacturing manufacturing 			= {
														.mfgStatusInit 			= 80        /*OTP Only*/
														};

Struct_Settings_Balancing balancing 					= {
														.balancingConfig 		= 12,       /*OTP Only*/
														};

volatile Struct_Power_Shutdown powerShutdown            = {
                                                        .shutdownCellVoltage    = SHUTDWN_CELL_VOLTAGE, //2800 for NMC pack, 2400 for LFP
                                                        .shutdownStackVoltage   = 600,
                                                        .low_V_ShutdownDelay    = 63,
                                                        .shutdownTemperature    = 90,
                                                        .shutdownTemperatureDelay = 5,
                                                        .FET_OffDelay           = 0,
                                                        .shutdownCommandDelay   = 0,
                                                        .autoShutdownTime       = 0,
                                                        .RAM_FailShutdownTime   = 5
                                                        };

Struct_Power_Sleep sleep 								= {
														.current 				= 200,      /*OTP Only*/
														.voltageTime 			= 5,        /*OTP Only*/
														.wakeComparatorCurrent 	= 500,      /*OTP Only*/
														.hysteresisTime 		= 10,       /*OTP Only*/
														.chargerVoltageThreshold = 7000,    /*OTP Only*/
														.charger_PACK_TOS_Delta = 10        /*OTP Only*/
														};

volatile Struct_Protection_CUV prot_CUV			 		= {
														.threshold 				= CUV_THRESHOLD,
														.delay 					= 909,
														.recoveryHysteresis 	= CUV_REC_HYSTERESIS
														};

volatile Struct_Protection_COV prot_COV 				= {
														.threshold 				= COV_THRESHOLD,
														.delay 					= 303,
														.recoveryHysteresis 	= COV_REC_HYSTERESIS,
														};

volatile Struct_Protection_OCC prot_OCC 				= {
														.threshold 				= OCC_THRESHOLD,
														.delay 					= 1,//127,
														.recoveryThreshold 		= 7000,//150,
														.PACK_TOS_Delta 		= 2000
														};

volatile Struct_Protection_OCD1 prot_OCD1 						= {
														.threshold 				= OCD1_THRESHOLD,  /* 2mVolt*/
														.delay 					= 29
														};

volatile Struct_Protection_SCD prot_SCD 							= {
														.threshold 				= SCD_THRESHOLD , // 2 = 40mV, 3 = 60mV, 4 = 80mV
														.delay 					= 1,
														.recoveryTime 			= 5
														};

volatile Struct_Protection_OCD3 prot_OCD3 						= {
														.threshold 				= OCD3_THRESHOLD,
														.delay 					= OCD3_DELAY
														};

Struct_Protection_OCD prot_OCD 							= {
														.recoveryThreshold 		= -500
														};

Struct_Protection_OCDL prot_OCDL 						= {
														.latchLimit 			= 3,
														.counterDecDelay 		= 255,
														.recoveryTime 			= 90,
														.recoveryThreshold 		= -500
														};

Struct_Protection_SCDL prot_SCDL 						= {
														.latchLimit 			= 2,
														.counterDecDelay 		= 30,
														.recoveryTime 			= 25,
														.recoveryThreshold 		= -500
														};

Struct_Protection_OTINT prot_OTINT 						= {
														.threshold 				= 85,
														.delay 					= 5,
														.recovery 				= 70
														};

volatile Struct_Protection_Recovery prot_Recovery 				= {
														.time 					= PROTECTION_RECOVERY
														};

Struct_Protection_HWD prot_HWD 							= {
														.delay 					= 40
														};

Struct_Protection_LoadDetect prot_LoadDetect 			= {
														.activeTime 			= 5,
														.retryDelay 			= 20,
														.timeout 				= 336
														};

volatile Struct_Permanent_Fail_SUV permanentFail_SUV 			= {
														.threshold 				= PERMANENT_FAIL_SUV_THR,
														.delay 					= 10
														};

volatile Struct_Permanent_Fail_SOV permanentFail_SOV 			= {
														.threshold 				= PERMANENT_FAIL_SOV_THR,
														.delay 					= 10
														};

Struct_Permanent_Fail_CFETF permanentFail_CFETF 		= {
														.offThreshold 			= 500,
														.offDelay 				= 1
														};

Struct_Permanent_Fail_DFETF permanentFail_DFETF 		= {
														.offThreshold 			= -500,
														.offDelay 				= 1
														};

Struct_Calibration_Voltage 				cali_VoltageRead;
Struct_Calibration_Current 				cali_CurrentRead;
Struct_Calibration_VCellOffset 			cali_VCellOffsetRead;
Struct_Calibration_Temperature 			cali_TemperatureRead;
Struct_Calibration_Current_Offset       cali_CurrentOffsetRead;
Struct_Calibration_CurrentDeadBand 		cali_CurrentDeadBandRead;
Struct_Calibration_CUV 					cali_CUV_Read;
Struct_Calibration_COV 					cali_COV_Read;
Struct_Settings_Configuration 			configurationRead;
Struct_Settings_Protection 				protectionRead;
Struct_Settings_Alarm 					alarmRead;
Struct_Settings_PermanentFailure 		permanentFailureRead;
Struct_Settings_FET 					FET_Read;
Struct_Settings_CurrentThreshold 		currentThresholdRead;
Struct_Settings_CellOpenWire 			cellOpenWireRead;
Struct_Settings_Manufacturing 			manufacturingRead;
Struct_Settings_Balancing 				balancingRead;
Struct_Power_Shutdown                   powerShutdownRead;
Struct_Power_Sleep 						sleepRead;
Struct_Protection_CUV 					prot_CUV_Read;
Struct_Protection_COV 					prot_COV_Read;
Struct_Protection_COVL 					prot_COVL_Read;
Struct_Protection_OCC 					prot_OCC_Read;
Struct_Protection_OCD1 					prot_OCD1_Read;
Struct_Protection_OCD2 					prot_OCD2_Read;
Struct_Protection_SCD 					prot_SCD_Read;
Struct_Protection_OCD3 					prot_OCD3_Read;
Struct_Protection_OCD 					prot_OCD_Read;
Struct_Protection_OCDL 					prot_OCDL_Read;
Struct_Protection_SCDL 					prot_SCDL_Read;
Struct_Protection_OTC 					prot_OTC_Read;
Struct_Protection_OTD 					prot_OTD_Read;
Struct_Protection_OTF 					prot_OTF_Read;
Struct_Protection_OTINT 				prot_OTINT_Read;
Struct_Protection_Recovery 				prot_RecoveryRead;
Struct_Protection_HWD 					prot_HWD_Read;
Struct_Protection_LoadDetect 			prot_LoadDetectRead;
Struct_Permanent_Fail_SUV 				permanentFail_SUV_Read;
Struct_Permanent_Fail_SOV 				permanentFail_SOV_Read;
Struct_Permanent_Fail_CFETF 			permanentFail_CFETF_Read;
Struct_Permanent_Fail_DFETF 			permanentFail_DFETF_Read;

status_t read_BQ769xx_DataMemorySettings(void)
{
	read_DMS_Calibration_Voltage(&cali_VoltageRead);

	read_DMS_Calibration_Current(&cali_CurrentRead);

	read_DMS_Calibration_VCellOffset(&cali_VCellOffsetRead);

	read_DMS_Calibration_Temperature(&cali_TemperatureRead);

    read_DMS_Calibration_CurrentOffset(&cali_CurrentOffsetRead);

	read_DMS_Calibration_CurrentDeadBand(&cali_CurrentDeadBandRead);

	read_DMS_Calibration_CUV(&cali_CUV_Read);

	read_DMS_Calibration_COV(&cali_COV_Read);

	read_DMS_Settings_Configuration(&configurationRead);

	read_DMS_Settings_Protection(&protectionRead);

	read_DMS_Settings_Alarm(&alarmRead);

	read_DMS_Settings_PermanentFailure(&permanentFailureRead);

	read_DMS_Settings_FET(&FET_Read);

	read_DMS_Settings_CurrentThreshold(&currentThresholdRead);

	read_DMS_Settings_CellOpenWire(&cellOpenWireRead);

	read_DMS_Settings_Manufacturing(&manufacturingRead);

	read_DMS_Settings_Balancing(&balancingRead);

    read_DMS_Power_Shutdown(&powerShutdownRead);

	read_DMS_Power_Sleep(&sleepRead);

	read_DMS_Protection_CUV(&prot_CUV_Read);

	read_DMS_Protection_COV(&prot_COV_Read);

	read_DMS_Protection_COVL(&prot_COVL_Read);

	read_DMS_Protection_OCC(&prot_OCC_Read);

	read_DMS_Protection_OCD1(&prot_OCD1_Read);

	read_DMS_Protection_OCD2(&prot_OCD2_Read);

	read_DMS_Protection_SCD(&prot_SCD_Read);

	read_DMS_Protection_OCD3(&prot_OCD3_Read);

	read_DMS_Protection_OCD(&prot_OCD_Read);

	read_DMS_Protection_OCDL(&prot_OCDL_Read);

	read_DMS_Protection_SCDL(&prot_SCDL_Read);

	read_DMS_Protection_OTC(&prot_OTC_Read);

	read_DMS_Protection_OTD(&prot_OTD_Read);

	read_DMS_Protection_OTF(&prot_OTF_Read);

	read_DMS_Protection_OTINT(&prot_OTINT_Read);

	read_DMS_Protection_Recovery(&prot_RecoveryRead);

	read_DMS_Protection_HWD(&prot_HWD_Read);

	read_DMS_Protection_LoadDetect(&prot_LoadDetectRead);

	read_DMS_PermanentFail_SUV(&permanentFail_SUV_Read);

	read_DMS_PermanentFail_SOV(&permanentFail_SOV_Read);

	read_DMS_PermanentFail_CFETF(&permanentFail_CFETF_Read);

	read_DMS_PermanentFail_DFETF(&permanentFail_DFETF_Read);

	return STATUS_SUCCESS;
}

status_t write_BQ769xx_DataMemorySettings(uint8_t BMS_ConfigUpdateModeStatus)
{
    if(BMS_ConfigUpdateModeStatus == 0)
    {
        enter_CONFIG_UPDATE_Mode();
        HAL_Delay(100);
    }

	update_DMS_Calibration_Voltage(&cali_Voltage);

	update_DMS_Calibration_Current((const Struct_Calibration_Current *)&cali_Current);

	update_DMS_Calibration_VCellOffset((const Struct_Calibration_VCellOffset *)&cali_VCellOffset);

	update_DMS_Calibration_Temperature(&cali_Temperature);

    update_DMS_Calibration_CurrentOffset(&cali_CurrentOffset);

	update_DMS_Calibration_CurrentDeadBand(&cali_CurrentDeadBand);
	HAL_Delay(5);	/*5 mSec time gap is provided to free the I2C bus in between long data transmission.*/

	update_DMS_Calibration_CUV(&cali_CUV);

	update_DMS_Calibration_COV(&cali_COV);

	update_DMS_Settings_Configuration((const Struct_Settings_Configuration *)&configuration);

	update_DMS_Settings_Protection(&protection);

#if (OTP_PROGRAM_STATUS == OTP_NOT_PROGRAMMED)
	update_DMS_Settings_Alarm(&alarm);
#endif

	update_DMS_Settings_PermanentFailure(&permanentFailure);

	update_DMS_Settings_FET((const Struct_Settings_FET *)&FET);

	update_DMS_Settings_CurrentThreshold(&currentThreshold);
	HAL_Delay(5);	/*5 mSec time gap is provided to free the I2C bus in between long data transmission.*/

#if (OTP_PROGRAM_STATUS == OTP_NOT_PROGRAMMED)
	update_DMS_Settings_CellOpenWire(&cellOpenWire);

	update_DMS_Settings_Manufacturing(&manufacturing);

    update_DMS_Settings_Balancing(&balancing);
#endif

    update_DMS_Power_Shutdown((const Struct_Power_Shutdown *)&powerShutdown);

#if (OTP_PROGRAM_STATUS == OTP_NOT_PROGRAMMED)
	update_DMS_Power_Sleep(&sleep);
#endif

	update_DMS_Protection_CUV((const Struct_Protection_CUV *)&prot_CUV);

	update_DMS_Protection_COV((const Struct_Protection_COV *)&prot_COV);

	update_DMS_Protection_OCC((const Struct_Protection_OCC *)&prot_OCC);

	update_DMS_Protection_OCD1((const Struct_Protection_OCD1 *)&prot_OCD1);
	HAL_Delay(5);	/*5 mSec time gap is provided to free the I2C bus in between long data transmission.*/

	update_DMS_Protection_SCD((const Struct_Protection_SCD *)&prot_SCD);

	update_DMS_Protection_OCD3((const Struct_Protection_OCD3 *)&prot_OCD3);

	update_DMS_Protection_OCD(&prot_OCD);

	update_DMS_Protection_OCDL(&prot_OCDL);

	update_DMS_Protection_SCDL(&prot_SCDL);

	update_DMS_Protection_OTINT(&prot_OTINT);

	update_DMS_Protection_Recovery((const Struct_Protection_Recovery *)&prot_Recovery);

	update_DMS_Protection_HWD(&prot_HWD);
	HAL_Delay(5);	/*5 mSec time gap is provided to free the I2C bus in between long data transmission.*/

	update_DMS_Protection_LoadDetect(&prot_LoadDetect);

	update_DMS_PermanentFail_SUV((const Struct_Permanent_Fail_SUV *)&permanentFail_SUV);

	update_DMS_PermanentFail_SOV((const Struct_Permanent_Fail_SOV *)&permanentFail_SOV);

	update_DMS_PermanentFail_CFETF(&permanentFail_CFETF);

	update_DMS_PermanentFail_DFETF(&permanentFail_DFETF);

    if(BMS_ConfigUpdateModeStatus == 0)
    {
        exit_CONFIG_UPDATE_Mode();
    }

	return STATUS_SUCCESS;
}


status_t update_DMS_Calibration_Voltage(const Struct_Calibration_Voltage * cali_Voltage)
{
	//TODO: add PV, TOS, LD and rest gain

	uint16_t returnStatus = 0;

	tempBuffer[0] = (cali_Voltage->cell_1_Gain & 0xFF);
	tempBuffer[1] = (cali_Voltage->cell_1_Gain >> 8);
	tempBuffer[2] = (cali_Voltage->cell_2_Gain & 0xFF);
	tempBuffer[3] = (cali_Voltage->cell_2_Gain >> 8);
	tempBuffer[4] = (cali_Voltage->cell_3_Gain & 0xFF);
	tempBuffer[5] = (cali_Voltage->cell_3_Gain >> 8);
	tempBuffer[6] = (cali_Voltage->cell_4_Gain & 0xFF);
	tempBuffer[7] = (cali_Voltage->cell_4_Gain >> 8);
	tempBuffer[8] = (cali_Voltage->cell_5_Gain & 0xFF);
	tempBuffer[9] = (cali_Voltage->cell_5_Gain >> 8);
	tempBuffer[10] = (cali_Voltage->cell_6_Gain & 0xFF);
	tempBuffer[11] = (cali_Voltage->cell_6_Gain >> 8);
	tempBuffer[12] = (cali_Voltage->cell_7_Gain & 0xFF);
	tempBuffer[13] = (cali_Voltage->cell_7_Gain >> 8);
	tempBuffer[14] = (cali_Voltage->cell_8_Gain & 0xFF);
	tempBuffer[15] = (cali_Voltage->cell_8_Gain >> 8);
	tempBuffer[16] = (cali_Voltage->cell_9_Gain & 0xFF);
	tempBuffer[17] = (cali_Voltage->cell_9_Gain >> 8);
	tempBuffer[18] = (cali_Voltage->cell_10_Gain & 0xFF);
	tempBuffer[19] = (cali_Voltage->cell_10_Gain >> 8);
	tempBuffer[20] = (cali_Voltage->cell_11_Gain & 0xFF);
	tempBuffer[21] = (cali_Voltage->cell_11_Gain >> 8);
	tempBuffer[22] = (cali_Voltage->cell_12_Gain & 0xFF);
	tempBuffer[23] = (cali_Voltage->cell_12_Gain >> 8);
	tempBuffer[24] = (cali_Voltage->cell_13_Gain & 0xFF);
	tempBuffer[25] = (cali_Voltage->cell_13_Gain >> 8);
	tempBuffer[26] = (cali_Voltage->cell_14_Gain & 0xFF);
	tempBuffer[27] = (cali_Voltage->cell_14_Gain >> 8);
	tempBuffer[28] = (cali_Voltage->cell_15_Gain & 0xFF);
	tempBuffer[29] = (cali_Voltage->cell_15_Gain >> 8);
	tempBuffer[30] = (cali_Voltage->cell_16_Gain & 0xFF);
	tempBuffer[31] = (cali_Voltage->cell_16_Gain >> 8);

	returnStatus = writeToDataMemory(CALIBRATION_VOLTAGE_CELL_1_GAIN, tempBuffer, 32);

	tempBuffer[0] = (cali_Voltage->cell_Pack_Gain & 0xFF);
	tempBuffer[1] = (cali_Voltage->cell_Pack_Gain >> 8);

	returnStatus = writeToDataMemory(CALIBRATION_PACK_GAIN, tempBuffer, 2);

	tempBuffer[0] = (cali_Voltage->cell_LD_Gain & 0xFF);
	tempBuffer[1] = (cali_Voltage->cell_LD_Gain >> 8);

	returnStatus = writeToDataMemory(CALIBRATION_LD_GAIN, tempBuffer, 2);

	return returnStatus;
}

status_t update_DMS_Calibration_Current(const Struct_Calibration_Current *cali_Current)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = *( (char *)( &cali_Current->CC_gain));
	tempBuffer[1] = *( (char *)( &cali_Current->CC_gain) + 1 );
	tempBuffer[2] = *( (char *)( &cali_Current->CC_gain) + 2 );
	tempBuffer[3] = *( (char *)( &cali_Current->CC_gain) + 3 );
	tempBuffer[4] = *( (char *)( &cali_Current->capacityGain));
	tempBuffer[5] = *( (char *)( &cali_Current->capacityGain) + 1 );
	tempBuffer[6] = *( (char *)( &cali_Current->capacityGain) + 2 );
	tempBuffer[7] = *( (char *)( &cali_Current->capacityGain) + 3 );

	returnStatus = writeToDataMemory(CALIBRATION_CURRENT_CC_GAIN, tempBuffer, 8);

	return returnStatus;
}

status_t update_DMS_Calibration_VCellOffset(const Struct_Calibration_VCellOffset * cali_VCellOffset)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = *( (char *)( &cali_VCellOffset->VCellOffset));
	tempBuffer[1] = *( (char *)( &cali_VCellOffset->VCellOffset) + 1 );

	returnStatus = writeToDataMemory(CALIBRATION_VCELL_OFFSET, tempBuffer, 2);

	return returnStatus;
}

status_t update_DMS_Calibration_CurrentOffset(const Struct_Calibration_Current_Offset * cali_CurrentOffset)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = *( (char *)( &cali_CurrentOffset->CC_OffsetSamples));
	tempBuffer[1] = *( (char *)( &cali_CurrentOffset->CC_OffsetSamples) + 1 );
	tempBuffer[2] = *( (char *)( &cali_CurrentOffset->boardOffset));
	tempBuffer[3] = *( (char *)( &cali_CurrentOffset->boardOffset) + 1 );

	returnStatus = writeToDataMemory(CALIBRATION_CURRENT_OFFSET_CC_OFST_SAPMLE, tempBuffer, 4);

	return returnStatus;
}

status_t update_DMS_Calibration_Temperature(const Struct_Calibration_Temperature *cali_Temperature)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = cali_Temperature->internalTempOffset;
	tempBuffer[1] = cali_Temperature->CFETOFF_TempOffset;

	returnStatus = writeToDataMemory(CALIBRATION_TEMPERATURE_INT_TEMP_OFST, tempBuffer, 2);

	if(returnStatus == STATUS_SUCCESS)	/*If previous data transfer is succeed then transfer further*/
	{
		tempBuffer[0] = cali_Temperature->TS1_TempOffset;
		tempBuffer[1] = cali_Temperature->TS2_TempOffset;
		tempBuffer[2] = cali_Temperature->TS3_TempOffset;
		tempBuffer[3] = cali_Temperature->HDQ_TempOffset;

		returnStatus = writeToDataMemory(CALIBRATION_TEMPERATURE_TS_1_TEMP_OFST, tempBuffer, 4);
	}

	return returnStatus;
}

status_t update_DMS_Calibration_18K_TempModel(const Struct_Calibration_18K_TempModel *cali_18K_TempModel)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = *( (char *)( &cali_18K_TempModel->coeff_a1));
	tempBuffer[1] = *( (char *)( &cali_18K_TempModel->coeff_a1) + 1 );
	tempBuffer[2] = *( (char *)( &cali_18K_TempModel->coeff_a2));
	tempBuffer[3] = *( (char *)( &cali_18K_TempModel->coeff_a2) + 1 );
	tempBuffer[4] = *( (char *)( &cali_18K_TempModel->coeff_a3));
	tempBuffer[5] = *( (char *)( &cali_18K_TempModel->coeff_a3) + 1 );
	tempBuffer[6] = *( (char *)( &cali_18K_TempModel->coeff_a4));
	tempBuffer[7] = *( (char *)( &cali_18K_TempModel->coeff_a4) + 1 );
	tempBuffer[8] = *( (char *)( &cali_18K_TempModel->coeff_a5));
	tempBuffer[9] = *( (char *)( &cali_18K_TempModel->coeff_a5) + 1 );
	tempBuffer[10] = *( (char *)( &cali_18K_TempModel->coeff_b1));
	tempBuffer[11] = *( (char *)( &cali_18K_TempModel->coeff_b1) + 1 );
	tempBuffer[12] = *( (char *)( &cali_18K_TempModel->coeff_b2));
	tempBuffer[13] = *( (char *)( &cali_18K_TempModel->coeff_b2) + 1 );
	tempBuffer[14] = *( (char *)( &cali_18K_TempModel->coeff_b3));
	tempBuffer[15] = *( (char *)( &cali_18K_TempModel->coeff_b3) + 1 );
	tempBuffer[16] = *( (char *)( &cali_18K_TempModel->coeff_b4));
	tempBuffer[17] = *( (char *)( &cali_18K_TempModel->coeff_b4) + 1 );

	returnStatus = writeToDataMemory(CALIBRATION_INT_18K_TEMP_MODEL_COEFF_A1, tempBuffer, 18);

	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = *( (char *)( &cali_18K_TempModel->coeff_ADC0));
		tempBuffer[1] = *( (char *)( &cali_18K_TempModel->coeff_ADC0) + 1 );

		returnStatus = writeToDataMemory(CALIBRATION_INT_18K_TEMP_MODEL_COEFF_ADC0, tempBuffer, 2);
	}

	return returnStatus;
}

status_t update_DMS_Calibration_180K_TempModel(const Struct_Calibration_180K_TempModel *cali_180K_TempModel)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = *( (char *)( &cali_180K_TempModel->coeff_a1));
	tempBuffer[1] = *( (char *)( &cali_180K_TempModel->coeff_a1) + 1 );
	tempBuffer[2] = *( (char *)( &cali_180K_TempModel->coeff_a2));
	tempBuffer[3] = *( (char *)( &cali_180K_TempModel->coeff_a2) + 1 );
	tempBuffer[4] = *( (char *)( &cali_180K_TempModel->coeff_a3));
	tempBuffer[5] = *( (char *)( &cali_180K_TempModel->coeff_a3) + 1 );
	tempBuffer[6] = *( (char *)( &cali_180K_TempModel->coeff_a4));
	tempBuffer[7] = *( (char *)( &cali_180K_TempModel->coeff_a4) + 1 );
	tempBuffer[8] = *( (char *)( &cali_180K_TempModel->coeff_a5));
	tempBuffer[9] = *( (char *)( &cali_180K_TempModel->coeff_a5) + 1 );
	tempBuffer[10] = *( (char *)( &cali_180K_TempModel->coeff_b1));
	tempBuffer[11] = *( (char *)( &cali_180K_TempModel->coeff_b1) + 1 );
	tempBuffer[12] = *( (char *)( &cali_180K_TempModel->coeff_b2));
	tempBuffer[13] = *( (char *)( &cali_180K_TempModel->coeff_b2) + 1 );
	tempBuffer[14] = *( (char *)( &cali_180K_TempModel->coeff_b3));
	tempBuffer[15] = *( (char *)( &cali_180K_TempModel->coeff_b3) + 1 );
	tempBuffer[16] = *( (char *)( &cali_180K_TempModel->coeff_b4));
	tempBuffer[17] = *( (char *)( &cali_180K_TempModel->coeff_b4) + 1 );

	returnStatus = writeToDataMemory(CALIBRATION_INT_180K_TEMP_MODEL_COEFF_A1, tempBuffer, 18);
	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = *( (char *)( &cali_180K_TempModel->coeff_ADC0));
		tempBuffer[1] = *( (char *)( &cali_180K_TempModel->coeff_ADC0) + 1 );

		returnStatus = writeToDataMemory(CALIBRATION_INT_180K_TEMP_MODEL_COEFF_ADC0, tempBuffer, 2);
	}

	return returnStatus;
}

status_t update_DMS_Calibration_Custom_TempModel(const Struct_Calibration_Custom_TempModel *cali_Custom_TempModel)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = *( (char *)( &cali_Custom_TempModel->coeff_a1));
	tempBuffer[1] = *( (char *)( &cali_Custom_TempModel->coeff_a1) + 1 );
	tempBuffer[2] = *( (char *)( &cali_Custom_TempModel->coeff_a2));
	tempBuffer[3] = *( (char *)( &cali_Custom_TempModel->coeff_a2) + 1 );
	tempBuffer[4] = *( (char *)( &cali_Custom_TempModel->coeff_a3));
	tempBuffer[5] = *( (char *)( &cali_Custom_TempModel->coeff_a3) + 1 );
	tempBuffer[6] = *( (char *)( &cali_Custom_TempModel->coeff_a4));
	tempBuffer[7] = *( (char *)( &cali_Custom_TempModel->coeff_a4) + 1 );
	tempBuffer[8] = *( (char *)( &cali_Custom_TempModel->coeff_a5));
	tempBuffer[9] = *( (char *)( &cali_Custom_TempModel->coeff_a5) + 1 );
	tempBuffer[10] = *( (char *)( &cali_Custom_TempModel->coeff_b1));
	tempBuffer[11] = *( (char *)( &cali_Custom_TempModel->coeff_b1) + 1 );
	tempBuffer[12] = *( (char *)( &cali_Custom_TempModel->coeff_b2));
	tempBuffer[13] = *( (char *)( &cali_Custom_TempModel->coeff_b2) + 1 );
	tempBuffer[14] = *( (char *)( &cali_Custom_TempModel->coeff_b3));
	tempBuffer[15] = *( (char *)( &cali_Custom_TempModel->coeff_b3) + 1 );
	tempBuffer[16] = *( (char *)( &cali_Custom_TempModel->coeff_b4));
	tempBuffer[17] = *( (char *)( &cali_Custom_TempModel->coeff_b4) + 1 );
	tempBuffer[18] = *( (char *)( &cali_Custom_TempModel->Rc_0));
	tempBuffer[19] = *( (char *)( &cali_Custom_TempModel->Rc_0) + 1 );
	tempBuffer[20] = *( (char *)( &cali_Custom_TempModel->coeff_ADC0));
	tempBuffer[21] = *( (char *)( &cali_Custom_TempModel->coeff_ADC0) + 1 );

	returnStatus = writeToDataMemory(CALIBRATION_INT_180K_TEMP_MODEL_COEFF_A1, tempBuffer, 22);

	return returnStatus;
}

status_t update_DMS_Calibration_CurrentDeadBand(const Struct_Calibration_CurrentDeadBand * cali_CurrentDeadBand)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = cali_CurrentDeadBand->CC_DeadBand;

	returnStatus = writeToDataMemory(CALIBRATION_CURRENT_DEADBAND_CC_DEADBAND, tempBuffer, 1);

	return returnStatus;
}

status_t update_DMS_Calibration_CUV(const Struct_Calibration_CUV * cali_CUV)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = *( (char *)( &cali_CUV->CUV_ThresholdOverride));
	tempBuffer[1] = *( (char *)( &cali_CUV->CUV_ThresholdOverride) + 1 );

	returnStatus = writeToDataMemory(CALIBRATION_CUV_THRESHOLD_OVERRIDE, tempBuffer, 2);

	return returnStatus;
}

status_t update_DMS_Calibration_COV(const Struct_Calibration_COV * cali_COV)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = *( (char *)( &cali_COV->COV_ThresholdOverride));
	tempBuffer[1] = *( (char *)( &cali_COV->COV_ThresholdOverride) + 1 );

	returnStatus = writeToDataMemory(CALIBRATION_COV_THRESHOLD_OVERRIDE, tempBuffer, 2);

	return returnStatus;
}

status_t update_DMS_Settings_Configuration(const Struct_Settings_Configuration *configuration)
{
	uint16_t returnStatus = 0;

#if(OTP_PROGRAM_STATUS == OTP_NOT_PROGRAMMED)
	tempBuffer[0] = (configuration->powerConfig & 0xFF);
	tempBuffer[1] = (configuration->powerConfig >> 8);
	tempBuffer[2] = configuration->REG12_Config;
	tempBuffer[3] = configuration->REG0_Config;
	tempBuffer[4] = configuration->HWD_RegulatorOptions;
	tempBuffer[5] = configuration->commType;
	tempBuffer[6] = configuration->I2C_Address;

	returnStatus = writeToDataMemory(SETTING_CONFIGURATION_POWER_CONFIG, tempBuffer, 7);

	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = configuration->commIdleTime;

		returnStatus = writeToDataMemory(SETTING_CONFIGURATION_COMM_IDLE_TIME, tempBuffer, 1);
	}

	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = configuration->CFETOFF_PinConfig;
		tempBuffer[1] = configuration->DFETOFF_PinConfig;
		tempBuffer[2] = configuration->alertPinConfig;
		tempBuffer[3] = configuration->TS1_Config;
		tempBuffer[4] = configuration->TS2_Config;
		tempBuffer[5] = configuration->TS3_Config;
		tempBuffer[6] = configuration->HDQ_PinConfig;
		tempBuffer[7] = configuration->DCHG_PinConfig;
		tempBuffer[8] = configuration->DDSG_PinConfig;
		tempBuffer[9] = configuration->DA_Configuration;
		tempBuffer[10] = configuration->vCell_Mode & 0xFF;
		tempBuffer[11] = configuration->vCell_Mode >> 8;

		returnStatus = writeToDataMemory(SETTING_CONFIGURATION_CFETOFF_PIN_CONFIG, tempBuffer, 12);
	}

#else
    tempBuffer[10] = configuration->vCell_Mode & 0xFF;
	tempBuffer[11] = configuration->vCell_Mode >> 8;

	returnStatus = writeToDataMemory(SETTING_CONFIGURATION_VCELL_MODE, &tempBuffer[10], 2);
#endif

	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = configuration->CC3_Samples;

		returnStatus = writeToDataMemory(SETTING_CONFIGURATION_CC3_SAMPLE, tempBuffer, 1);
	}

	return returnStatus;
}

status_t update_DMS_Settings_Protection(const Struct_Settings_Protection *protection)
{
	uint16_t returnStatus = 0;

#if(OTP_PROGRAM_STATUS == OTP_NOT_PROGRAMMED)
	tempBuffer[0] = (protection->protectionConfiguration & 0xFF);
	tempBuffer[1] = (protection->protectionConfiguration  >> 8);
	tempBuffer[2] = protection->enabledProtections_A;
	tempBuffer[3] = protection->enabledProtections_B;
	tempBuffer[4] = protection->enabledProtections_C;

	returnStatus = writeToDataMemory(SETTING_PROTECTION_CONFIGURATION, tempBuffer, 5);

	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = protection->CHG_FET_Protections_A;
		tempBuffer[1] = protection->CHG_FET_Protections_B;
		tempBuffer[2] = protection->CHG_FET_Protections_C;

		returnStatus = writeToDataMemory(SETTING_PROTECTION_CHG_FET_PROTCTION_A, tempBuffer, 3);
	}

	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = protection->DSG_FET_Protections_A;
		tempBuffer[1] = protection->DSG_FET_Protections_B;
		tempBuffer[2] = protection->DSG_FET_Protections_C;

		returnStatus = writeToDataMemory(SETTING_PROTECTION_DSG_FET_PROTCTION_A, tempBuffer, 3);
	}

	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = (protection->bodyDiodeThreshold & 0xFF);
		tempBuffer[1] = (protection->bodyDiodeThreshold  >> 8);

		returnStatus = writeToDataMemory(SETTING_PROTECTION_BODY_DIODE_THRESHOLD, tempBuffer, 2);
	}

#else
    tempBuffer[0] = (protection->protectionConfiguration & 0xFF);
	tempBuffer[1] = (protection->protectionConfiguration  >> 8);

    returnStatus = writeToDataMemory(SETTING_PROTECTION_CONFIGURATION, tempBuffer, 2);

#endif

	return returnStatus;
}

status_t update_DMS_Settings_Alarm(const Struct_Settings_Alarm *alarm)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = (alarm->defaultAlarmMask & 0xFF);
	tempBuffer[1] = (alarm->defaultAlarmMask >> 8);
	tempBuffer[2] = alarm->SF_AlertMask_A;
	tempBuffer[3] = alarm->SF_AlertMask_B;
	tempBuffer[4] = alarm->SF_AlertMask_C;

	returnStatus = writeToDataMemory(SETTING_ALARM_DEFAULT_ALARM_MASK, tempBuffer, 5);

	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = alarm->PF_AlertMask_A;
		tempBuffer[1] = alarm->PF_AlertMask_B;
		tempBuffer[2] = alarm->PF_AlertMask_C;
		tempBuffer[3] = alarm->PF_AlertMask_D;

		returnStatus = writeToDataMemory(SETTING_ALARM_PF_ALERT_MASK_A, tempBuffer, 4);
	}

	return returnStatus;
}

status_t update_DMS_Settings_PermanentFailure(const Struct_Settings_PermanentFailure *permanentFailure)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = permanentFailure->enabled_PF_A;
	tempBuffer[1] = permanentFailure->enabled_PF_B;
	tempBuffer[2] = permanentFailure->enabled_PF_C;
	tempBuffer[3] = permanentFailure->enabled_PF_D;

	returnStatus = writeToDataMemory(SETTING_PERMANENT_FAILURE_ENABLED_PF_A, tempBuffer, 4);

	return returnStatus;
}

status_t update_DMS_Settings_FET(const Struct_Settings_FET *FET)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = FET->FET_Options;
	tempBuffer[1] = FET->chgPumpControl;
	tempBuffer[2] = FET->prechargeStartVoltage & 0xFF;
	tempBuffer[3] = FET->prechargeStartVoltage >> 8;
	tempBuffer[4] = FET->prechargeStopVoltage & 0xFF;
	tempBuffer[5] = FET->prechargeStopVoltage >> 8;
	tempBuffer[6] = FET->predischargeTimeout;
	tempBuffer[7] = FET->predischargeStopDelta;

	returnStatus = writeToDataMemory(SETTING_FET_OPTION, tempBuffer, 8);

	return returnStatus;
}

status_t update_DMS_Settings_CurrentThreshold(const Struct_Settings_CurrentThreshold * currentThreshold)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = currentThreshold->dsgCurrentThreshold & 0xFF;
	tempBuffer[1] = currentThreshold->dsgCurrentThreshold >> 8;
	tempBuffer[2] = currentThreshold->chgCurrentThreshold & 0xFF;
	tempBuffer[3] = currentThreshold->chgCurrentThreshold >> 8;

	returnStatus = writeToDataMemory(SETTING_CURRENT_THRSHLD_DSG_CURRENT_THRSHLD, tempBuffer, 4);

	return returnStatus;
}

status_t update_DMS_Settings_CellOpenWire(const Struct_Settings_CellOpenWire * cellOpenWire)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = cellOpenWire->CellOpenWireCheckTime ;

	returnStatus = writeToDataMemory(SETTING_CELL_OPEN_WIRE_CHECK_TIME, tempBuffer, 1);

	return returnStatus;
}

status_t update_DMS_Settings_Manufacturing(const Struct_Settings_Manufacturing *manufacturing)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = manufacturing->mfgStatusInit & 0xFF;
	tempBuffer[1] = manufacturing->mfgStatusInit >> 8;

	returnStatus = writeToDataMemory(SETTING_MANUFACTURING_STATUS_INIT, tempBuffer, 2);

	return returnStatus;
}

status_t update_DMS_Settings_Balancing(const Struct_Settings_Balancing *balancing)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = balancing->balancingConfig;
	returnStatus = writeToDataMemory(SETTING_CELL_BALANCING_CONFIG, tempBuffer, 1);

	return returnStatus;
}

status_t update_DMS_Power_Shutdown(const Struct_Power_Shutdown *powerShutdown)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = powerShutdown->shutdownCellVoltage & 0xFF;
	tempBuffer[1] = powerShutdown->shutdownCellVoltage >> 8;
    tempBuffer[2] = powerShutdown->shutdownStackVoltage & 0xFF;
	tempBuffer[3] = powerShutdown->shutdownStackVoltage >> 8;
	tempBuffer[4] = powerShutdown->low_V_ShutdownDelay ;
	tempBuffer[5] = powerShutdown->shutdownTemperature;
	tempBuffer[6] = powerShutdown->shutdownTemperatureDelay;

    returnStatus = writeToDataMemory(POWER_SHUTDOWN_CELL_VOLTAGE, tempBuffer, 7);
	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = powerShutdown->FET_OffDelay;
		tempBuffer[1] = powerShutdown->shutdownCommandDelay;
		tempBuffer[2] = powerShutdown->autoShutdownTime;
		tempBuffer[3] = powerShutdown->RAM_FailShutdownTime;

	    returnStatus = writeToDataMemory(POWER_SHUTDOWN_FET_OFF_DELAY, tempBuffer, 4);
	}

	return returnStatus;
}

status_t update_DMS_Power_Sleep(const Struct_Power_Sleep *sleep)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = sleep->current & 0xFF;
	tempBuffer[1] = sleep->current >> 8;
	tempBuffer[2] = sleep->voltageTime ;
	tempBuffer[3] = sleep->wakeComparatorCurrent & 0xFF;
	tempBuffer[4] = sleep->wakeComparatorCurrent >> 8;
	tempBuffer[5] = sleep->hysteresisTime ;
	tempBuffer[6] = sleep->chargerVoltageThreshold & 0xFF;
	tempBuffer[7] = sleep->chargerVoltageThreshold >> 8;
	tempBuffer[8] = sleep->charger_PACK_TOS_Delta & 0xFF;
	tempBuffer[9] = sleep->charger_PACK_TOS_Delta >> 8;

	returnStatus = writeToDataMemory(POWER_SLEEP_CURRENT, tempBuffer, 10);

	return returnStatus;
}

status_t update_DMS_Protection_CUV(const Struct_Protection_CUV *prot_CUV)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_CUV->threshold ;
	tempBuffer[1] = prot_CUV->delay & 0xFF;
	tempBuffer[2] = prot_CUV->delay >> 8;

	returnStatus = writeToDataMemory(PROTECTIONS_CUV_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = prot_CUV->recoveryHysteresis ;

		returnStatus = writeToDataMemory(PROTECTIONS_CUV_RECOVERY_HYSTERESIS, tempBuffer, 1);
	}

	return returnStatus;
}

status_t update_DMS_Protection_COV(const Struct_Protection_COV *prot_COV)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_COV->threshold ;
	tempBuffer[1] = prot_COV->delay & 0xFF;
	tempBuffer[2] = prot_COV->delay >> 8;

	returnStatus = writeToDataMemory(PROTECTIONS_COV_THRESHOLD, tempBuffer, 3);

	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = prot_COV->recoveryHysteresis ;

		returnStatus = writeToDataMemory(PROTECTIONS_COV_RECOVERY_HYSTERESIS, tempBuffer, 1);
	}

	return returnStatus;
}

status_t update_DMS_Protection_COVL(const Struct_Protection_COVL *prot_COVL)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_COVL->latchLimit ;
	tempBuffer[1] = prot_COVL->counterDecDelay ;
	tempBuffer[2] = prot_COVL->recoveryTime ;

	returnStatus = writeToDataMemory(PROTECTIONS_COVL_LATCH_LIMIT, tempBuffer, 3);

	return returnStatus;
}

status_t update_DMS_Protection_OCC(const Struct_Protection_OCC *prot_OCC)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_OCC->threshold ;
	tempBuffer[1] = prot_OCC->delay ;

	returnStatus = writeToDataMemory(PROTECTIONS_OCC_THRESHOLD, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = prot_OCC->recoveryThreshold & 0xFF;
		tempBuffer[1] = prot_OCC->recoveryThreshold >> 8 ;

		returnStatus = writeToDataMemory(PROTECTIONS_OCC_RECOVERY_THRESHOLD, tempBuffer, 2);
	}

	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = prot_OCC->PACK_TOS_Delta & 0xFF;
		tempBuffer[1] = prot_OCC->PACK_TOS_Delta >> 8 ;

		returnStatus = writeToDataMemory(PROTECTIONS_OCC_PACK_TOS_DELTA, tempBuffer, 2);
	}

	return returnStatus;
}

status_t update_DMS_Protection_OCD1(const Struct_Protection_OCD1 *prot_OCD1)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_OCD1->threshold ;
	tempBuffer[1] = prot_OCD1->delay ;

	returnStatus = writeToDataMemory(PROTECTIONS_OCD1_THRESHOLD, tempBuffer, 2);

	return returnStatus;
}

status_t update_DMS_Protection_OCD2(const Struct_Protection_OCD2 *prot_OCD2)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_OCD2->threshold ;
	tempBuffer[1] = prot_OCD2->delay ;

	returnStatus = writeToDataMemory(PROTECTIONS_OCD2_THRESHOLD, tempBuffer, 2);

	return returnStatus;
}

status_t update_DMS_Protection_SCD(const Struct_Protection_SCD *prot_SCD)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_SCD->threshold ;
	tempBuffer[1] = prot_SCD->delay;

	returnStatus = writeToDataMemory(PROTECTIONS_SCD_THRESHOLD, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		tempBuffer[0] = prot_SCD->recoveryTime ;

		returnStatus = writeToDataMemory(PROTECTIONS_SCD_RECOVERY_TIME, tempBuffer, 1);
	}

	return returnStatus;
}

status_t update_DMS_Protection_OCD3(const Struct_Protection_OCD3 *prot_OCD3)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_OCD3->threshold & 0xFF;
	tempBuffer[1] = prot_OCD3->threshold >> 8;
	tempBuffer[2] = prot_OCD3->delay ;

	returnStatus = writeToDataMemory(PROTECTIONS_OCD3_THRESHOLD, tempBuffer, 3);

	return returnStatus;
}

status_t update_DMS_Protection_OCD(const Struct_Protection_OCD *prot_OCD)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = (prot_OCD->recoveryThreshold & 0xFF) ;
	tempBuffer[1] = prot_OCD->recoveryThreshold >> 8 ;

	returnStatus = writeToDataMemory(PROTECTIONS_OCD_RECOVERY_THRESHOLD, tempBuffer, 2);

	return returnStatus;
}

status_t update_DMS_Protection_OCDL(const Struct_Protection_OCDL *prot_OCDL)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_OCDL->latchLimit ;
	tempBuffer[1] = prot_OCDL->counterDecDelay ;
	tempBuffer[2] = prot_OCDL->recoveryTime ;
	tempBuffer[3] = prot_OCDL->recoveryThreshold & 0xFF;
	tempBuffer[4] = prot_OCDL->recoveryThreshold >> 8;

	returnStatus = writeToDataMemory(PROTECTIONS_OCDL_LATCH_LIMIT, tempBuffer, 5);

	return returnStatus;
}

status_t update_DMS_Protection_SCDL(const Struct_Protection_SCDL *prot_SCDL)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_SCDL->latchLimit ;
	tempBuffer[1] = prot_SCDL->counterDecDelay ;
	tempBuffer[2] = prot_SCDL->recoveryTime ;
	tempBuffer[3] = prot_SCDL->recoveryThreshold & 0xFF;
	tempBuffer[4] = prot_SCDL->recoveryThreshold >> 8;

	returnStatus = writeToDataMemory(PROTECTIONS_SCDL_LATCH_LIMIT, tempBuffer, 5);

	return returnStatus;
}

status_t update_DMS_Protection_OTC(const Struct_Protection_OTC *prot_OTC)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_OTC->threshold ;
	tempBuffer[1] = prot_OTC->delay ;
	tempBuffer[2] = prot_OTC->recovery ;

	returnStatus = writeToDataMemory(PROTECTIONS_OTC_THRESHOLD, tempBuffer, 3);

	return returnStatus;
}

status_t update_DMS_Protection_OTD(const Struct_Protection_OTD *prot_OTD)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_OTD->threshold ;
	tempBuffer[1] = prot_OTD->delay ;
	tempBuffer[2] = prot_OTD->recovery ;

	returnStatus = writeToDataMemory(PROTECTIONS_OTD_THRESHOLD, tempBuffer, 3);

	return returnStatus;
}

status_t update_DMS_Protection_OTF(const Struct_Protection_OTF *prot_OTF)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_OTF->threshold ;
	tempBuffer[1] = prot_OTF->delay ;
	tempBuffer[2] = prot_OTF->recovery ;

	returnStatus = writeToDataMemory(PROTECTIONS_OTF_THRESHOLD, tempBuffer, 3);

	return returnStatus;
}

status_t update_DMS_Protection_OTINT(const Struct_Protection_OTINT *prot_OTINT)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_OTINT->threshold ;
	tempBuffer[1] = prot_OTINT->delay ;
	tempBuffer[2] = prot_OTINT->recovery ;

	returnStatus = writeToDataMemory(PROTECTIONS_OTINT_THRESHOLD, tempBuffer, 3);

	return returnStatus;
}

status_t update_DMS_Protection_UTC(const Struct_Protection_UTC *prot_UTC)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_UTC->threshold ;
	tempBuffer[1] = prot_UTC->delay ;
	tempBuffer[2] = prot_UTC->recovery ;

	returnStatus = writeToDataMemory(PROTECTIONS_UTC_THRESHOLD, tempBuffer, 3);

	return returnStatus;
}

status_t update_DMS_Protection_UTD(const Struct_Protection_UTD *prot_UTD)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_UTD->threshold ;
	tempBuffer[1] = prot_UTD->delay ;
	tempBuffer[2] = prot_UTD->recovery ;

	returnStatus = writeToDataMemory(PROTECTIONS_UTD_THRESHOLD, tempBuffer, 3);

	return returnStatus;
}

status_t update_DMS_Protection_UTINT(const Struct_Protection_UTINT *prot_UTINT)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_UTINT->threshold ;
	tempBuffer[1] = prot_UTINT->delay ;
	tempBuffer[2] = prot_UTINT->recovery ;

	returnStatus = writeToDataMemory(PROTECTIONS_UTINT_THRESHOLD, tempBuffer, 3);

	return returnStatus;
}

status_t update_DMS_Protection_Recovery(const Struct_Protection_Recovery *prot_Recovery)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_Recovery->time ;

	returnStatus = writeToDataMemory(PROTECTIONS_RECOVERY_TIME, tempBuffer, 1);

	return returnStatus;
}

status_t update_DMS_Protection_HWD(const Struct_Protection_HWD *prot_HWD)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_HWD->delay & 0xFF;
	tempBuffer[1] = prot_HWD->delay >> 8;

	returnStatus = writeToDataMemory(PROTECTIONS_HWD_DELAY, tempBuffer, 2);

	return returnStatus;
}

status_t update_DMS_Protection_LoadDetect(const Struct_Protection_LoadDetect *prot_LoadDetect)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_LoadDetect->activeTime ;
	tempBuffer[1] = prot_LoadDetect->retryDelay ;
	tempBuffer[2] = prot_LoadDetect->timeout & 0xFF;
	tempBuffer[3] = prot_LoadDetect->timeout >> 8;

	returnStatus = writeToDataMemory(PROTECTIONS_LOAD_DETECT_ACTIVE_TIME, tempBuffer, 4);

	return returnStatus;
}

status_t update_DMS_Protection_PTO(const Struct_Protection_PTO *prot_PTO)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = prot_PTO->chargeThreshold && 0xFF ;
	tempBuffer[1] = prot_PTO->chargeThreshold >> 8 ;
	tempBuffer[2] = prot_PTO->delay && 0xFF ;
	tempBuffer[3] = prot_PTO->delay >> 8 ;
	tempBuffer[4] = prot_PTO->reset && 0xFF ;
	tempBuffer[5] = prot_PTO->reset >> 8 ;

	returnStatus = writeToDataMemory(PROTECTIONS_PTO_CHARGE_THRESHOLD, tempBuffer, 6);

	return returnStatus;
}

status_t update_DMS_PermanentFail_SUV(const Struct_Permanent_Fail_SUV *permanentFail_SUV)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = *( (char *)( &permanentFail_SUV->threshold));
	tempBuffer[1] = *( (char *)( &permanentFail_SUV->threshold) + 1 );

	tempBuffer[2] = permanentFail_SUV->delay ;

	returnStatus = writeToDataMemory(PERMANENT_FAIL_SUV_THRESHOLD, tempBuffer, 3);

	return returnStatus;
}

status_t update_DMS_PermanentFail_SOV(const Struct_Permanent_Fail_SOV *permanentFail_SOV)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = *( (char *)( &permanentFail_SOV->threshold));
	tempBuffer[1] = *( (char *)( &permanentFail_SOV->threshold) + 1 );

	tempBuffer[2] = permanentFail_SOV->delay ;

	returnStatus = writeToDataMemory(PERMANENT_FAIL_SOV_THRESHOLD, tempBuffer, 3);

	return returnStatus;
}

status_t update_DMS_PermanentFail_CFETF(const Struct_Permanent_Fail_CFETF *permanentFail_CFETF)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = *( (char *)( &permanentFail_CFETF->offThreshold));
	tempBuffer[1] = *( (char *)( &permanentFail_CFETF->offThreshold) + 1 );

	tempBuffer[2] = permanentFail_CFETF->offDelay ;

	returnStatus = writeToDataMemory(PERMANENT_FAIL_CFETF_OFF_THRESHOLD, tempBuffer, 3);

	return returnStatus;
}

status_t update_DMS_PermanentFail_DFETF(const Struct_Permanent_Fail_DFETF *permanentFail_DFETF)
{
	uint16_t returnStatus = 0;

	tempBuffer[0] = *( (char *)( &permanentFail_DFETF->offThreshold));
	tempBuffer[1] = *( (char *)( &permanentFail_DFETF->offThreshold) + 1 );

	tempBuffer[2] = permanentFail_DFETF->offDelay ;

	returnStatus = writeToDataMemory(PERMANENT_FAIL_DFETF_OFF_THRESHOLD, tempBuffer, 3);

	return returnStatus;
}

/**********######################Read Data Memory######################****/

status_t read_DMS_Calibration_Voltage(Struct_Calibration_Voltage * caliVoltageRead)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(CALIBRATION_VOLTAGE_CELL_1_GAIN, tempBuffer, 32);
	if(returnStatus == STATUS_SUCCESS)
	{
		caliVoltageRead->cell_1_Gain   = (tempBuffer[1]) << 8 | (tempBuffer[0] & 0xFF);
		caliVoltageRead->cell_2_Gain   = (tempBuffer[3]) << 8 | (tempBuffer[2] & 0xFF);
		caliVoltageRead->cell_3_Gain   = (tempBuffer[5]) << 8 | (tempBuffer[4] & 0xFF);
		caliVoltageRead->cell_4_Gain   = (tempBuffer[7]) << 8 | (tempBuffer[6] & 0xFF);
		caliVoltageRead->cell_5_Gain   = (tempBuffer[9]) << 8 | (tempBuffer[8] & 0xFF);
		caliVoltageRead->cell_6_Gain   = (tempBuffer[11]) << 8 | (tempBuffer[10] & 0xFF);
		caliVoltageRead->cell_7_Gain   = (tempBuffer[13]) << 8 | (tempBuffer[12] & 0xFF);
		caliVoltageRead->cell_8_Gain   = (tempBuffer[15]) << 8 | (tempBuffer[14] & 0xFF);
		caliVoltageRead->cell_9_Gain   = (tempBuffer[17]) << 8 | (tempBuffer[16] & 0xFF);
		caliVoltageRead->cell_10_Gain  = (tempBuffer[19]) << 8 | (tempBuffer[18] & 0xFF);
		caliVoltageRead->cell_11_Gain  = (tempBuffer[21]) << 8 | (tempBuffer[20] & 0xFF);
		caliVoltageRead->cell_12_Gain  = (tempBuffer[23]) << 8 | (tempBuffer[22] & 0xFF);
		caliVoltageRead->cell_13_Gain  = (tempBuffer[25]) << 8 | (tempBuffer[24] & 0xFF);
		caliVoltageRead->cell_14_Gain  = (tempBuffer[27]) << 8 | (tempBuffer[26] & 0xFF);
		caliVoltageRead->cell_15_Gain  = (tempBuffer[29]) << 8 | (tempBuffer[28] & 0xFF);
		caliVoltageRead->cell_16_Gain  = (tempBuffer[31]) << 8 | (tempBuffer[30] & 0xFF);
	}

	returnStatus = readFromDataMemory(CALIBRATION_PACK_GAIN, tempBuffer, 6);
	if(returnStatus == STATUS_SUCCESS)
	{
		caliVoltageRead->cell_Pack_Gain  = ((uint16_t)tempBuffer[1]) << 8 | (tempBuffer[0] & 0xFF);
		caliVoltageRead->cell_TOS_Gain  = ((uint16_t)tempBuffer[3]) << 8 | (tempBuffer[2] & 0xFF);
		caliVoltageRead->cell_LD_Gain  = ((uint16_t)tempBuffer[5]) << 8 | (tempBuffer[4] & 0xFF);
	}

	return returnStatus;
}

status_t read_DMS_Calibration_Current(Struct_Calibration_Current *caliCurrent)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(CALIBRATION_CURRENT_CC_GAIN, tempBuffer, 8);
	if(returnStatus == STATUS_SUCCESS)
	{
		*( (char *)( &caliCurrent->CC_gain)) = tempBuffer[0];
		*( (char *)( &caliCurrent->CC_gain) + 1 ) = tempBuffer[1];
		*( (char *)( &caliCurrent->CC_gain) + 2 ) = tempBuffer[2];
		*( (char *)( &caliCurrent->CC_gain) + 3 ) = tempBuffer[3];
		*( (char *)( &caliCurrent->capacityGain)) = tempBuffer[4];
		*( (char *)( &caliCurrent->capacityGain) + 1 ) = tempBuffer[5];
		*( (char *)( &caliCurrent->capacityGain) + 2 ) = tempBuffer[6];
		*( (char *)( &caliCurrent->capacityGain) + 3 ) = tempBuffer[7];
	}

	return returnStatus;
}

status_t read_DMS_Calibration_VCellOffset(Struct_Calibration_VCellOffset * caliVCellOffset)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(CALIBRATION_VCELL_OFFSET, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		//caliVCellOffset->VCellOffset = (tempBuffer[1] << 8) | (tempBuffer[0] & 0xFF);
		*( (char *)( &caliVCellOffset->VCellOffset)) = tempBuffer[0];
		*( (char *)( &caliVCellOffset->VCellOffset) + 1 ) = tempBuffer[1];
	}

	return returnStatus;
}

status_t read_DMS_Calibration_CurrentOffset(Struct_Calibration_Current_Offset * cali_CurrentOffset)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(CALIBRATION_CURRENT_OFFSET_CC_OFST_SAPMLE, tempBuffer, 4);
	if(returnStatus == STATUS_SUCCESS)
	{
		*( (char *)( &cali_CurrentOffset->CC_OffsetSamples))        = tempBuffer[0];
		*( (char *)( &cali_CurrentOffset->CC_OffsetSamples) + 1 )   = tempBuffer[1];
		*( (char *)( &cali_CurrentOffset->boardOffset))             = tempBuffer[2];
		*( (char *)( &cali_CurrentOffset->boardOffset) + 1 )        = tempBuffer[3];
	}

	return returnStatus;
}

status_t read_DMS_Calibration_Temperature( Struct_Calibration_Temperature *caliTemperature)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(CALIBRATION_TEMPERATURE_INT_TEMP_OFST, tempBuffer, 8);
	if(returnStatus == STATUS_SUCCESS)
	{
		caliTemperature->internalTempOffset = tempBuffer[0];
		caliTemperature->CFETOFF_TempOffset = tempBuffer[1];
		caliTemperature->TS1_TempOffset 	= tempBuffer[4];
		caliTemperature->TS2_TempOffset 	= tempBuffer[5];
		caliTemperature->TS3_TempOffset 	= tempBuffer[6];
		caliTemperature->HDQ_TempOffset 	= tempBuffer[7];
	}

	return returnStatus;
}

status_t read_DMS_Calibration_18K_TempModel( Struct_Calibration_18K_TempModel *cali_18K_TempModel)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(CALIBRATION_INT_18K_TEMP_MODEL_COEFF_A1, tempBuffer, 18);
	if(returnStatus == STATUS_SUCCESS)
	{
		*( (char *)( &cali_18K_TempModel->coeff_a1)) 		= tempBuffer[0];
		*( (char *)( &cali_18K_TempModel->coeff_a1) + 1 ) 	= tempBuffer[1];
		*( (char *)( &cali_18K_TempModel->coeff_a2)) 		= tempBuffer[2];
		*( (char *)( &cali_18K_TempModel->coeff_a2) + 1 ) 	= tempBuffer[3];
		*( (char *)( &cali_18K_TempModel->coeff_a3)) 		= tempBuffer[4];
		*( (char *)( &cali_18K_TempModel->coeff_a3) + 1 ) 	= tempBuffer[5];
		*( (char *)( &cali_18K_TempModel->coeff_a4)) 		= tempBuffer[6];
		*( (char *)( &cali_18K_TempModel->coeff_a4) + 1 )	= tempBuffer[7];
		*( (char *)( &cali_18K_TempModel->coeff_a5))		= tempBuffer[8];
		*( (char *)( &cali_18K_TempModel->coeff_a5) + 1 )	= tempBuffer[9];
		*( (char *)( &cali_18K_TempModel->coeff_b1)) 		= tempBuffer[10];
		*( (char *)( &cali_18K_TempModel->coeff_b1) + 1 ) 	= tempBuffer[11];
		*( (char *)( &cali_18K_TempModel->coeff_b2)) 		= tempBuffer[12];
		*( (char *)( &cali_18K_TempModel->coeff_b2) + 1 ) 	= tempBuffer[13];
		*( (char *)( &cali_18K_TempModel->coeff_b3)) 		= tempBuffer[14];
		*( (char *)( &cali_18K_TempModel->coeff_b3) + 1 ) 	= tempBuffer[15];
		*( (char *)( &cali_18K_TempModel->coeff_b4)) 		= tempBuffer[16];
		*( (char *)( &cali_18K_TempModel->coeff_b4) + 1 )	= tempBuffer[17];
	}

	returnStatus = readFromDataMemory(CALIBRATION_INT_18K_TEMP_MODEL_COEFF_ADC0, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		*( (char *)( &cali_18K_TempModel->coeff_ADC0)) 			= tempBuffer[0];
		*( (char *)( &cali_18K_TempModel->coeff_ADC0) + 1 ) 	= tempBuffer[1];
	}

	return returnStatus;
}

status_t read_DMS_Calibration_180K_TempModel( Struct_Calibration_180K_TempModel *cali_180K_TempModel)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(CALIBRATION_INT_180K_TEMP_MODEL_COEFF_A1, tempBuffer, 18);
	if(returnStatus == STATUS_SUCCESS)
	{
		*( (char *)( &cali_180K_TempModel->coeff_a1)) 		= tempBuffer[0];
		*( (char *)( &cali_180K_TempModel->coeff_a1) + 1 ) 	= tempBuffer[1];
		*( (char *)( &cali_180K_TempModel->coeff_a2)) 		= tempBuffer[2];
		*( (char *)( &cali_180K_TempModel->coeff_a2) + 1 ) 	= tempBuffer[3];
		*( (char *)( &cali_180K_TempModel->coeff_a3)) 		= tempBuffer[4];
		*( (char *)( &cali_180K_TempModel->coeff_a3) + 1 ) 	= tempBuffer[5];
		*( (char *)( &cali_180K_TempModel->coeff_a4)) 		= tempBuffer[6];
		*( (char *)( &cali_180K_TempModel->coeff_a4) + 1 )	= tempBuffer[7];
		*( (char *)( &cali_180K_TempModel->coeff_a5))		= tempBuffer[8];
		*( (char *)( &cali_180K_TempModel->coeff_a5) + 1 )	= tempBuffer[9];
		*( (char *)( &cali_180K_TempModel->coeff_b1)) 		= tempBuffer[10];
		*( (char *)( &cali_180K_TempModel->coeff_b1) + 1 ) 	= tempBuffer[11];
		*( (char *)( &cali_180K_TempModel->coeff_b2)) 		= tempBuffer[12];
		*( (char *)( &cali_180K_TempModel->coeff_b2) + 1 ) 	= tempBuffer[13];
		*( (char *)( &cali_180K_TempModel->coeff_b3)) 		= tempBuffer[14];
		*( (char *)( &cali_180K_TempModel->coeff_b3) + 1 ) 	= tempBuffer[15];
		*( (char *)( &cali_180K_TempModel->coeff_b4)) 		= tempBuffer[16];
		*( (char *)( &cali_180K_TempModel->coeff_b4) + 1 )	= tempBuffer[17];
	}

	returnStatus = readFromDataMemory(CALIBRATION_INT_180K_TEMP_MODEL_COEFF_ADC0, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		*( (char *)( &cali_180K_TempModel->coeff_ADC0)) 		= tempBuffer[0];
		*( (char *)( &cali_180K_TempModel->coeff_ADC0) + 1 ) 	= tempBuffer[1];
	}

	return returnStatus;
}

status_t read_DMS_Calibration_Custom_TempModel( Struct_Calibration_Custom_TempModel *cali_Custom_TempModel)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(CALIBRATION_INT_180K_TEMP_MODEL_COEFF_A1, tempBuffer, 22);
	if(returnStatus == STATUS_SUCCESS)
	{
		*( (char *)( &cali_Custom_TempModel->coeff_a1)) 		= tempBuffer[0];
		*( (char *)( &cali_Custom_TempModel->coeff_a1) + 1 ) 	= tempBuffer[1];
		*( (char *)( &cali_Custom_TempModel->coeff_a2)) 		= tempBuffer[2];
		*( (char *)( &cali_Custom_TempModel->coeff_a2) + 1 ) 	= tempBuffer[3];
		*( (char *)( &cali_Custom_TempModel->coeff_a3)) 		= tempBuffer[4];
		*( (char *)( &cali_Custom_TempModel->coeff_a3) + 1 ) 	= tempBuffer[5];
		*( (char *)( &cali_Custom_TempModel->coeff_a4)) 		= tempBuffer[6];
		*( (char *)( &cali_Custom_TempModel->coeff_a4) + 1 )	= tempBuffer[7];
		*( (char *)( &cali_Custom_TempModel->coeff_a5))			= tempBuffer[8];
		*( (char *)( &cali_Custom_TempModel->coeff_a5) + 1 )	= tempBuffer[9];
		*( (char *)( &cali_Custom_TempModel->coeff_b1)) 		= tempBuffer[10];
		*( (char *)( &cali_Custom_TempModel->coeff_b1) + 1 ) 	= tempBuffer[11];
		*( (char *)( &cali_Custom_TempModel->coeff_b2)) 		= tempBuffer[12];
		*( (char *)( &cali_Custom_TempModel->coeff_b2) + 1 ) 	= tempBuffer[13];
		*( (char *)( &cali_Custom_TempModel->coeff_b3)) 		= tempBuffer[14];
		*( (char *)( &cali_Custom_TempModel->coeff_b3) + 1 ) 	= tempBuffer[15];
		*( (char *)( &cali_Custom_TempModel->coeff_b4)) 		= tempBuffer[16];
		*( (char *)( &cali_Custom_TempModel->coeff_b4) + 1 )	= tempBuffer[17];
		*( (char *)( &cali_Custom_TempModel->Rc_0)) 			= tempBuffer[18];
		*( (char *)( &cali_Custom_TempModel->Rc_0) + 1 ) 		= tempBuffer[19];
		*( (char *)( &cali_Custom_TempModel->coeff_ADC0)) 		= tempBuffer[20];
		*( (char *)( &cali_Custom_TempModel->coeff_ADC0) + 1 ) 	= tempBuffer[21];
	}

	return returnStatus;
}

status_t read_DMS_Calibration_CurrentDeadBand(Struct_Calibration_CurrentDeadBand *caliCurrentDeadBand)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(CALIBRATION_CURRENT_DEADBAND_CC_DEADBAND, tempBuffer, 1);
	if(returnStatus == STATUS_SUCCESS)
	{
		caliCurrentDeadBand->CC_DeadBand = tempBuffer[0];
	}

	return returnStatus;
}

status_t read_DMS_Calibration_CUV(Struct_Calibration_CUV * cali_CUV)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(CALIBRATION_CUV_THRESHOLD_OVERRIDE, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		cali_CUV->CUV_ThresholdOverride = (tempBuffer[1] << 8) | (tempBuffer[0] & 0xFF);
	}

	return returnStatus;
}

status_t read_DMS_Calibration_COV(Struct_Calibration_COV * cali_COV)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(CALIBRATION_COV_THRESHOLD_OVERRIDE, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		cali_COV->COV_ThresholdOverride = (tempBuffer[1] << 8) | (tempBuffer[0] & 0xFF);
	}

	return returnStatus;
}

status_t read_DMS_Settings_Configuration(Struct_Settings_Configuration *configuration)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(SETTING_CONFIGURATION_POWER_CONFIG, tempBuffer, 6);
	if(returnStatus == STATUS_SUCCESS)
	{
		configuration->powerConfig = (uint16_t)tempBuffer[0] | ((uint16_t)tempBuffer[1] << 8);
		configuration->REG12_Config = tempBuffer[2];
		configuration->REG0_Config = tempBuffer[3];
		configuration->HWD_RegulatorOptions = tempBuffer[4];
		configuration->commType = tempBuffer[5];
		configuration->I2C_Address = tempBuffer[6];
	}

	returnStatus = readFromDataMemory(SETTING_CONFIGURATION_COMM_IDLE_TIME, tempBuffer, 1);
	if(returnStatus == STATUS_SUCCESS)
	{
		configuration->commIdleTime = tempBuffer[0] ;
	}

	returnStatus = readFromDataMemory(SETTING_CONFIGURATION_CFETOFF_PIN_CONFIG, tempBuffer, 12);
	if(returnStatus == STATUS_SUCCESS)
	{
		configuration->CFETOFF_PinConfig = tempBuffer[0];
		configuration->DFETOFF_PinConfig = tempBuffer[1];
		configuration->alertPinConfig = tempBuffer[2];
		configuration->TS1_Config = tempBuffer[3];
		configuration->TS2_Config = tempBuffer[4];
		configuration->TS3_Config = tempBuffer[5];
		configuration->HDQ_PinConfig = tempBuffer[6];
		configuration->DCHG_PinConfig = tempBuffer[7];
		configuration->DDSG_PinConfig = tempBuffer[8];
		configuration->DA_Configuration = tempBuffer[9];
		configuration->vCell_Mode = (uint16_t)tempBuffer[10] | ((uint16_t)tempBuffer[11] << 8);
	}

	returnStatus = readFromDataMemory(SETTING_CONFIGURATION_CC3_SAMPLE, tempBuffer, 1);
	if(returnStatus == STATUS_SUCCESS)
	{
		configuration->CC3_Samples = tempBuffer[0];
	}

	return returnStatus;
}

status_t read_DMS_Settings_Protection(Struct_Settings_Protection *protection)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(SETTING_PROTECTION_CONFIGURATION, tempBuffer, 5);
	if(returnStatus == STATUS_SUCCESS)
	{
		protection->protectionConfiguration = (uint16_t)tempBuffer[0] | ((uint16_t)tempBuffer[1] << 8);
		protection->enabledProtections_A = tempBuffer[2];
		protection->enabledProtections_B = tempBuffer[3];
		protection->enabledProtections_C = tempBuffer[4];
	}

	returnStatus = readFromDataMemory(SETTING_PROTECTION_CHG_FET_PROTCTION_A, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		protection->CHG_FET_Protections_A = tempBuffer[0];
		protection->CHG_FET_Protections_B = tempBuffer[1];
		protection->CHG_FET_Protections_C = tempBuffer[2];
	}

	returnStatus = readFromDataMemory(SETTING_PROTECTION_DSG_FET_PROTCTION_A, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		protection->DSG_FET_Protections_A = tempBuffer[0];
		protection->DSG_FET_Protections_B = tempBuffer[1];
		protection->DSG_FET_Protections_C = tempBuffer[2];
	}

	returnStatus = readFromDataMemory(SETTING_PROTECTION_BODY_DIODE_THRESHOLD, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		protection->bodyDiodeThreshold = (uint16_t)tempBuffer[0] | ((uint16_t)tempBuffer[1] << 8);
	}

	return returnStatus;
}

status_t read_DMS_Settings_Alarm(Struct_Settings_Alarm *alarm)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(SETTING_ALARM_DEFAULT_ALARM_MASK, tempBuffer, 5);
	if(returnStatus == STATUS_SUCCESS)
	{
		alarm->defaultAlarmMask = (uint16_t)tempBuffer[0] | ((uint16_t)tempBuffer[1] << 8);
		alarm->SF_AlertMask_A = tempBuffer[2];
		alarm->SF_AlertMask_B = tempBuffer[3];
		alarm->SF_AlertMask_C = tempBuffer[4];
	}

	returnStatus = readFromDataMemory(SETTING_ALARM_PF_ALERT_MASK_A, tempBuffer, 4);
	if(returnStatus == STATUS_SUCCESS)
	{
		alarm->PF_AlertMask_A = tempBuffer[0];
		alarm->PF_AlertMask_B = tempBuffer[1];
		alarm->PF_AlertMask_C = tempBuffer[2];
		alarm->PF_AlertMask_D = tempBuffer[3];
	}

	return returnStatus;
}

status_t read_DMS_Settings_PermanentFailure(Struct_Settings_PermanentFailure *permanentFailure)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(SETTING_PERMANENT_FAILURE_ENABLED_PF_A, tempBuffer, 4);
	if(returnStatus == STATUS_SUCCESS)
	{
		permanentFailure->enabled_PF_A = tempBuffer[0];
		permanentFailure->enabled_PF_B = tempBuffer[1];
		permanentFailure->enabled_PF_C = tempBuffer[2];
		permanentFailure->enabled_PF_D = tempBuffer[3];
	}

	return returnStatus;
}

status_t read_DMS_Settings_FET(Struct_Settings_FET *FET)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(SETTING_FET_OPTION, tempBuffer, 8);
	if(returnStatus == STATUS_SUCCESS)
	{
		FET->FET_Options = tempBuffer[0];
		FET->chgPumpControl = tempBuffer[1];
		FET->prechargeStartVoltage = (uint16_t)tempBuffer[2] | ((uint16_t)tempBuffer[3] << 8);
		FET->prechargeStopVoltage = (uint16_t)tempBuffer[4] | ((uint16_t)tempBuffer[5] << 8);
		FET->predischargeTimeout = tempBuffer[6];
		FET->predischargeStopDelta = tempBuffer[7];
	}

	return returnStatus;
}

status_t read_DMS_Settings_CurrentThreshold(Struct_Settings_CurrentThreshold *currentThreshold)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(SETTING_CURRENT_THRSHLD_DSG_CURRENT_THRSHLD, tempBuffer, 4);
	if(returnStatus == STATUS_SUCCESS)
	{
		currentThreshold->dsgCurrentThreshold = (uint16_t)tempBuffer[0] | ((uint16_t)tempBuffer[1] << 8);
		currentThreshold->chgCurrentThreshold = (uint16_t)tempBuffer[2] | ((uint16_t)tempBuffer[3] << 8);
	}

	return returnStatus;
}

status_t read_DMS_Settings_CellOpenWire(Struct_Settings_CellOpenWire *cellOpenWire)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(SETTING_CELL_OPEN_WIRE_CHECK_TIME, tempBuffer, 1);
	if(returnStatus == STATUS_SUCCESS)
	{
		cellOpenWire->CellOpenWireCheckTime = tempBuffer[0];
	}

	return returnStatus;
}

status_t read_DMS_Settings_Manufacturing(Struct_Settings_Manufacturing *manufacturing)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(SETTING_MANUFACTURING_STATUS_INIT, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		manufacturing->mfgStatusInit = (uint16_t)tempBuffer[0] | ((uint16_t)tempBuffer[1] << 8);
	}

	return returnStatus;
}

status_t read_DMS_Settings_Balancing(Struct_Settings_Balancing *balancing)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(SETTING_CELL_BALANCING_CONFIG, tempBuffer, 14);
	if(returnStatus == STATUS_SUCCESS)
	{
		balancing->balancingConfig 							= tempBuffer[0];
		*( (char *)( &balancing->minCellTemperature)) 		= tempBuffer[1];
		*( (char *)( &balancing->maxCellTemperature))		= tempBuffer[2];
		*( (char *)( &balancing->maxInternalTemperature)) 	= tempBuffer[3];
		balancing->balancingInterval 						= tempBuffer[4];
		balancing->balanceMaxCell 							= tempBuffer[5];
		*( (char *)( &balancing->chargeMinCell_V)) 			= tempBuffer[6];
		*( (char *)( &balancing->chargeMinCell_V) + 1 ) 	= tempBuffer[7];
		balancing->chargeMinDelta 							= tempBuffer[8];
		balancing->chargeStopDelta 							= tempBuffer[9];
		*( (char *)( &balancing->relaxMinCell_V)) 			= tempBuffer[10];
		*( (char *)( &balancing->relaxMinCell_V) + 1 ) 		= tempBuffer[11];
		balancing->relaxMinDelta 							= tempBuffer[12];
		balancing->relaxStopDelta 							= tempBuffer[13];
	}

	return returnStatus;
}

status_t read_DMS_Power_Shutdown(Struct_Power_Shutdown *powerShutdown)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(POWER_SHUTDOWN_CELL_VOLTAGE, tempBuffer, 7);
	if(returnStatus == STATUS_SUCCESS)
	{
		powerShutdown->shutdownCellVoltage 		= (uint16_t)tempBuffer[0] | ((uint16_t)tempBuffer[1] << 8);
		powerShutdown->shutdownStackVoltage 	= (uint16_t)tempBuffer[2] | ((uint16_t)tempBuffer[3] << 8);
		powerShutdown->low_V_ShutdownDelay      = tempBuffer[4];
		powerShutdown->shutdownTemperature 		= tempBuffer[5];
		powerShutdown->shutdownTemperatureDelay = tempBuffer[6];
	}

    returnStatus = readFromDataMemory(POWER_SHUTDOWN_FET_OFF_DELAY, tempBuffer, 4);
	if(returnStatus == STATUS_SUCCESS)
	{
	    powerShutdown->FET_OffDelay             = tempBuffer[0];
		powerShutdown->shutdownCommandDelay 	= tempBuffer[1];
		powerShutdown->autoShutdownTime         = tempBuffer[2];
	    powerShutdown->RAM_FailShutdownTime     = tempBuffer[3];
	}

	return returnStatus;
}

status_t read_DMS_Power_Sleep(Struct_Power_Sleep *sleep)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(POWER_SLEEP_CURRENT, tempBuffer, 10);
	if(returnStatus == STATUS_SUCCESS)
	{
		sleep->current 					= (uint16_t)tempBuffer[0] | ((uint16_t)tempBuffer[1] << 8);
		sleep->voltageTime 				= tempBuffer[2];
		sleep->wakeComparatorCurrent 	= (uint16_t)tempBuffer[3] | ((uint16_t)tempBuffer[4] << 8);
		sleep->hysteresisTime 			= tempBuffer[5];
		sleep->chargerVoltageThreshold 	= (uint16_t)tempBuffer[6] | ((uint16_t)tempBuffer[7] << 8);
		sleep->charger_PACK_TOS_Delta 	= (uint16_t)tempBuffer[8] | ((uint16_t)tempBuffer[9] << 8);
	}

	return returnStatus;
}

status_t read_DMS_Protection_CUV(Struct_Protection_CUV *prot_CUV)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_CUV_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_CUV->threshold = tempBuffer[0];
		prot_CUV->delay 	= (uint16_t)tempBuffer[1] | ((uint16_t)tempBuffer[2] << 8);
	}

	returnStatus = readFromDataMemory(PROTECTIONS_CUV_RECOVERY_HYSTERESIS, tempBuffer, 1);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_CUV->recoveryHysteresis = tempBuffer[0];
	}

	return returnStatus;
}

status_t read_DMS_Protection_COV(Struct_Protection_COV *prot_COV)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_COV_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_COV->threshold = tempBuffer[0];
		prot_COV->delay 	= (uint16_t)tempBuffer[1] | ((uint16_t)tempBuffer[2] << 8);
	}

	returnStatus = readFromDataMemory(PROTECTIONS_COV_RECOVERY_HYSTERESIS, tempBuffer, 1);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_COV->recoveryHysteresis = tempBuffer[0];
	}

	return returnStatus;
}

status_t read_DMS_Protection_COVL(Struct_Protection_COVL *prot_COVL)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_COVL_LATCH_LIMIT, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_COVL->latchLimit 		= tempBuffer[0];
		prot_COVL->counterDecDelay	= tempBuffer[1];
		prot_COVL->recoveryTime 	= tempBuffer[2];
	}

	return returnStatus;
}

status_t read_DMS_Protection_OCC(Struct_Protection_OCC *prot_OCC)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_OCC_THRESHOLD, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_OCC->threshold = tempBuffer[0];
		prot_OCC->delay 	= tempBuffer[1];
	}

	returnStatus = readFromDataMemory(PROTECTIONS_OCC_RECOVERY_THRESHOLD, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_OCC->recoveryThreshold = ( (int16_t)tempBuffer[1] << 8 ) | (int16_t)tempBuffer[0] ;
	}

	returnStatus = readFromDataMemory(PROTECTIONS_OCC_PACK_TOS_DELTA, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_OCC->PACK_TOS_Delta = ( (int16_t)tempBuffer[1] << 8 ) | (int16_t)tempBuffer[0];
	}

	return returnStatus;
}

status_t read_DMS_Protection_OCD1(Struct_Protection_OCD1 *prot_OCD1)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_OCD1_THRESHOLD, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_OCD1->threshold 	= tempBuffer[0];
		prot_OCD1->delay 	 	= tempBuffer[1];
	}

	return returnStatus;
}

status_t read_DMS_Protection_OCD2(Struct_Protection_OCD2 *prot_OCD2)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_OCD2_THRESHOLD, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_OCD2->threshold 	= tempBuffer[0];
		prot_OCD2->delay 		= tempBuffer[1];
	}

	return returnStatus;
}

status_t read_DMS_Protection_SCD(Struct_Protection_SCD *prot_SCD)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_SCD_THRESHOLD, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_SCD->threshold = tempBuffer[0];
		prot_SCD->delay = tempBuffer[1];
	}

	returnStatus = readFromDataMemory(PROTECTIONS_SCD_RECOVERY_TIME, tempBuffer, 1);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_SCD->recoveryTime = tempBuffer[0];
	}

	return returnStatus;
}

status_t read_DMS_Protection_OCD3(Struct_Protection_OCD3 *prot_OCD3)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_OCD3_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_OCD3->threshold 	= ( (int16_t)tempBuffer[1] << 8 ) | (int16_t)tempBuffer[0];
		prot_OCD3->delay 		= tempBuffer[2];
	}

	return returnStatus;
}

status_t read_DMS_Protection_OCD(Struct_Protection_OCD *prot_OCD)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_OCD_RECOVERY_THRESHOLD, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_OCD->recoveryThreshold = (int16_t)tempBuffer[0] | ((int16_t)tempBuffer[1] << 8);
	}

	return returnStatus;
}

status_t read_DMS_Protection_OCDL(Struct_Protection_OCDL *prot_OCDL)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_OCDL_LATCH_LIMIT, tempBuffer, 5);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_OCDL->latchLimit 			= tempBuffer[0];
		prot_OCDL->counterDecDelay 		= tempBuffer[1];
		prot_OCDL->recoveryTime 		= tempBuffer[2];
		prot_OCDL->recoveryThreshold 	= (uint16_t)tempBuffer[3] | ((uint16_t)tempBuffer[4] << 8);
	}

	return returnStatus;
}

status_t read_DMS_Protection_SCDL(Struct_Protection_SCDL *prot_SCDL)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_SCDL_LATCH_LIMIT, tempBuffer, 5);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_SCDL->latchLimit 			= tempBuffer[0];
		prot_SCDL->counterDecDelay 		= tempBuffer[1];
		prot_SCDL->recoveryTime 		= tempBuffer[2];
		prot_SCDL->recoveryThreshold 	= (uint16_t)tempBuffer[3] | ((uint16_t)tempBuffer[4] << 8);
	}

	return returnStatus;
}

status_t read_DMS_Protection_OTC(Struct_Protection_OTC *prot_OTC)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_OTC_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_OTC->threshold = tempBuffer[0];
		prot_OTC->delay 	= tempBuffer[1];
		prot_OTC->recovery 	= tempBuffer[2];
	}

	return returnStatus;
}

status_t read_DMS_Protection_OTD(Struct_Protection_OTD *prot_OTD)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_OTD_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_OTD->threshold = tempBuffer[0];
		prot_OTD->delay 	= tempBuffer[1];
		prot_OTD->recovery 	= tempBuffer[2];
	}

	return returnStatus;
}

status_t read_DMS_Protection_OTF(Struct_Protection_OTF *prot_OTF)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_OTF_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_OTF->threshold = tempBuffer[0];
		prot_OTF->delay 	= tempBuffer[1];
		prot_OTF->recovery 	= tempBuffer[2];
	}

	return returnStatus;
}

status_t read_DMS_Protection_OTINT(Struct_Protection_OTINT *prot_OTINT)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_OTINT_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_OTINT->threshold 	= tempBuffer[0];
		prot_OTINT->delay 		= tempBuffer[1];
		prot_OTINT->recovery 	= tempBuffer[2];
	}

	return returnStatus;
}

status_t read_DMS_Protection_UTC(Struct_Protection_UTC *prot_UTC)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_UTC_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_UTC->threshold = tempBuffer[0];
		prot_UTC->delay 	= tempBuffer[1];
		prot_UTC->recovery 	= tempBuffer[2];
	}

	return returnStatus;
}

status_t read_DMS_Protection_UTD(Struct_Protection_UTD *prot_UTD)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_UTD_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_UTD->threshold = tempBuffer[0];
		prot_UTD->delay 	= tempBuffer[1];
		prot_UTD->recovery 	= tempBuffer[2];
	}

	return returnStatus;
}

status_t read_DMS_Protection_UTINT(Struct_Protection_UTINT *prot_UTINT)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_UTINT_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_UTINT->threshold 	= tempBuffer[0];
		prot_UTINT->delay 		= tempBuffer[1];
		prot_UTINT->recovery 	= tempBuffer[2];
	}

	return returnStatus;
}

status_t read_DMS_Protection_Recovery(Struct_Protection_Recovery *prot_Recovery)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_RECOVERY_TIME, tempBuffer, 1);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_Recovery->time = tempBuffer[0];
	}

	return returnStatus;
}

status_t read_DMS_Protection_HWD(Struct_Protection_HWD *prot_HWD)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_HWD_DELAY, tempBuffer, 2);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_HWD->delay = (uint16_t)tempBuffer[0] | ((uint16_t)tempBuffer[1] << 8);
	}

	return returnStatus;
}

status_t read_DMS_Protection_LoadDetect(Struct_Protection_LoadDetect *prot_LoadDetect)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PROTECTIONS_LOAD_DETECT_ACTIVE_TIME, tempBuffer, 4);
	if(returnStatus == STATUS_SUCCESS)
	{
		prot_LoadDetect->activeTime = tempBuffer[0];
		prot_LoadDetect->retryDelay = tempBuffer[1];
		prot_LoadDetect->timeout 	= (uint16_t)tempBuffer[2] | ((uint16_t)tempBuffer[3] << 8);
	}

	return returnStatus;
}

status_t read_DMS_PermanentFail_SUV(Struct_Permanent_Fail_SUV *permanentFail_SUV)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PERMANENT_FAIL_SUV_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		permanentFail_SUV->threshold 	= (uint16_t)tempBuffer[0] | ((uint16_t)tempBuffer[1] << 8);
		permanentFail_SUV->delay 		= tempBuffer[2];
	}

	return returnStatus;
}

status_t read_DMS_PermanentFail_SOV(Struct_Permanent_Fail_SOV *permanentFail_SOV)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PERMANENT_FAIL_SOV_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		permanentFail_SOV->threshold 	= (uint16_t)tempBuffer[0] | ((uint16_t)tempBuffer[1] << 8);
		permanentFail_SOV->delay 		= tempBuffer[2];
	}

	return returnStatus;
}

status_t read_DMS_PermanentFail_CFETF(Struct_Permanent_Fail_CFETF *permanentFail_CFETF)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PERMANENT_FAIL_CFETF_OFF_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		permanentFail_CFETF->offThreshold 	= (uint16_t)tempBuffer[0] | ((uint16_t)tempBuffer[1] << 8);
		permanentFail_CFETF->offDelay 		= tempBuffer[2];
	}

	return returnStatus;
}

status_t read_DMS_PermanentFail_DFETF(Struct_Permanent_Fail_DFETF *permanentFail_DFETF)
{
	uint16_t returnStatus = 0;

	returnStatus = readFromDataMemory(PERMANENT_FAIL_DFETF_OFF_THRESHOLD, tempBuffer, 3);
	if(returnStatus == STATUS_SUCCESS)
	{
		permanentFail_DFETF->offThreshold 	= (uint16_t)tempBuffer[0] | ((uint16_t)tempBuffer[1] << 8);
		permanentFail_DFETF->offDelay 		= tempBuffer[2];
	}

	return returnStatus;
}
