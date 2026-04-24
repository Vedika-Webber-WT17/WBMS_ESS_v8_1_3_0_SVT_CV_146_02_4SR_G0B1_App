/*
 * bms_serial_can_communication_update.c
 *
 *  Created on: Jan 6, 2022
 *      Author: Admin
 */


#include "main.h"
#include "bms_config.h"
#include "peripherals.h"

#include "bms_auto_addressing.h"
#include "fault_and_recovery.h"

#include "state_update.h"
#include "cellbalancing_update.h"
#include "bms_serial_can_communication_update.h"
#include "charge_termination_update.h"
#include "temperature_sensor_update.h"
#include "sd_card_update.h"
#include "can_charger_cv_control_loop_update.h"
#include "eeprom_update.h"
#include "bq769xx_data_memory_config_update.h"
#include "m95p32_eeprom_update.h"
#include "precharge_feature_update.h"

#if (CAN_PROTOCOL_FEATURE_STATUS == FEATURE_ENABLE)

static int16_t send_BMS_ConfigurationThrough_CAN(void);
static int16_t send_BMS_BroadcastMessageThrough_CAN(void);
static void runtimeParameterUpdateThrough_CAN();
int16_t send_BMS_ParallelDataThrough_CAN(void);
void parallel_BMS_Info();
void ESS_SummaryInfo();
void ESS_Slave_SummaryInfo();
static int16_t send_Slave_BMS_BroadcastMessageThrough_CAN(void);
void send_Pylontech_BroadcastMessageThrough_CAN(void);

static uint32_t CAN_StatusCheckCounter;
static uint32_t CAN_TransferStatus;

static FDCAN_ProtocolStatusTypeDef ProtocolStatus;
static FDCAN_ErrorCountersTypeDef ErrorCounters;

static uint8_t CAN_Tx_Data[CLIENT_DATA_LENGTH];
static uint8_t PylonTech_CAN_Tx_Data[CLIENT_DATA_LENGTH];

static int16_t returnStatus = 0;

/*Written by @charger_CAN_CommunicationSetup and read by @task_Handler, @BMS_SOC_Update, @CUV_FaultChargeAllowCycle, @SD_Card_DataUpdate*/
volatile uint8_t chargerConnectionStatus = 0;

/*written by @HAL_FDCAN_RxFifo0Callback, @transfer_BMS_DataWith_Charger and read by @transfer_BMS_DataWith_Charger*/
volatile uint8_t chargerWakeUp;

/*Written by @HAL_FDCAN_RxFifo0Callback, @transfer_BMS_DataWith_Charger and
 * read by @transfer_BMS_DataWith_Charger*/
volatile uint16_t charger_ACK_Status = 1;

/*written by @HAL_FDCAN_RxFifo0Callback, and read by HAL_FDCAN_RxFifo0Callback, @transfer_BMS_DataWith_charger, @CAN_Charger_CV_ControlLoopAnalyze*/
volatile int16_t maxChargerVoltage;
volatile int16_t maxChargerCurrent;

/*Written by @HAL_FDCAN_RxFifo0Callback and*/
volatile Struct_Charger_Faults chargerFaults;

/*Written by @send_BMS_DataToClientThrough_CAN and @BLE_FrameTransfer, read by @send_BMS_DataToClientThrough_CAN and @BLE_FrameTransfer*/
volatile uint8_t cellDisconnectStatus = 0;

/*written by @ and read by @charger_CAN_CommunicationSetup, @sendConfigurationData, @sendRuntimeDataToSerialMonitor, @readUserConfigAndUpdateTo_BMS_Configuration*/
volatile uint16_t CAN_chargerSetVolatge;

/*Written by @HAL_FDCAN_RxFifo0Callback, @runtimeParameterUpdateThrough_CAN and read by @runtimeParameterUpdateThrough_CAN, @runtimeParamterUpdate*/
volatile float CAN_Updated_CC_GainValue = 0;
volatile uint8_t CAN_Updated_CC_GainStatus = 0;
volatile uint8_t CAN_CC_Gain_ReadRequestStatus = 0;

/*Written by @HAL_FDCAN_RxFifo0Callback, @ and read by @HAL_FDCAN_RxFifo0Callback*/
volatile Struct_CAN_Based_ConfigUpdate CAN_Based_ConfigUpdate =
{
	.CAN_BasedConfigUpdateEachFrameStatus 			= {0},
	.CAN_BasedConfigUpdateFrameCounter				= 0,
	.CAN_BasedConfigUpdateFrameReceiveStart			= 0,
	.CAN_BasedConfigUpdateFrameTimeoutAccumulator	= -1,
	.commandProcessingError							= 0,
	.configurationRequest							= 0,
	.enterConfigurationUpdateModeStatus				= 0,
	.AFE_RefreshAccumulator							= -1
};

/*written by @HAL_FDCAN_RxFifo0Callback, @runtimeParameterUpdateThrough_CAN and read by @runtimeParamterUpdate, @runtimeParameterUpdateThrough_CAN*/
volatile uint8_t cycleCountUpdateRequest;
volatile uint32_t cycleCountUpdateValue;

static uint8_t CRC_8_Buffer[8];

volatile uint16_t AFE_SCD_LookUpTable[16] = {10, 20, 40, 60, 80, 100, 125, 150, 175, 200, 250, 300, 350, 400, 450, 500};

/**********extern symbol section start**********/
extern FDCAN_HandleTypeDef * HAL_CAN;
extern volatile FDCAN_TxHeaderTypeDef TxHeader;
extern volatile FDCAN_TxHeaderTypeDef STD_TxHeader;

extern FDCAN_HandleTypeDef * HAL_CAN_2;
extern volatile FDCAN_TxHeaderTypeDef TxHeader_2;

extern volatile uint32_t user_BMS_SerialNumber;
extern volatile uint16_t BMS_ConfigUpdateAccumulator;
extern volatile uint16_t BMS_RestartCounter;
extern volatile uint32_t RTC_TimeAccumulator;
extern volatile Struct_BMS_Present_State_Status BMS_PresentStateStatus;
extern volatile Struct_BMS_CellVolt_And_Current cellVoltageAndCurrent;
extern volatile int16_t SOC_ChargePercentage;
extern volatile Struct_Tempearature_In_Celsius temperatureInCelsius;
extern volatile Struct_BQ769xx_Faults BQ_Faults;
extern volatile int16_t maxCellVoltage, minCellVoltage, cellVoltDifference;
extern volatile int32_t averageCellVoltage;
extern volatile int32_t controllerAccumulatedCharge;
extern volatile uint32_t BMS_CycleCount;
extern volatile uint16_t BQ_WriteBalanceFlagFromSubCommand;
extern volatile uint16_t timeToCharge;
extern volatile uint8_t IgnitionKeyStatus;
extern volatile uint8_t chargerDetectionFlag;
extern volatile uint8_t read_BQ_SleepStateStatus;
extern volatile uint8_t BQ_ReedBack_CHGFET_Status, BQ_ReedBack_DSGFET_Status;
extern volatile Struct_Fault_Parameters PUV_FaultConfig;
extern volatile Struct_Fault_Parameters POV_FaultConfig;
extern volatile int16_t maxCellTemperature, minCellTemperature;
extern volatile int16_t secondMaxCellTemperature;

#if (MICRO_SD_CARD_FEATURE_STATUS == FEATURE_ENABLE)
extern volatile Struct_Config_File config_File;
#endif /*MICRO_SD_CARD_FEATURE_STATUS*/

extern volatile uint8_t chargeFrameTransmitStatus;
extern volatile uint8_t thermalRunawayStatus;
extern volatile uint8_t highTemperatureAlarmStatus;

extern volatile Struct_Calibration_Current cali_Current;
extern volatile int32_t charger_CV_SetCurrent;

extern volatile int16_t MOSFET_TemperatureActualValue;
extern volatile uint8_t cellTemperatureSensorFailureEventCounter[];
extern volatile uint8_t FET_TemperatureSensorFailureEventCounter;
extern volatile uint8_t BMS_WarningFalg;

extern volatile int16_t serialPrintCellVoltages[];
extern volatile uint16_t serialPrintBalanceStatus;

/*Configuration variables*/
extern volatile Struct_Present_Active_Cells activeCells;
extern volatile int32_t BMS_Initial_Ah_Capacity;
extern volatile Struct_Fault_Parameters COV_FaultConfig;

extern volatile Struct_Fault_Parameters CUV_FaultConfig;
extern volatile Struct_Protection_OCC prot_OCC;
extern volatile Struct_Power_Shutdown powerShutdown;
extern volatile Struct_Fault_Parameters OCC_L1_FaultConfig;
extern volatile Struct_Protection_OCD1 prot_OCD1;
extern volatile Struct_Protection_OCD3 prot_OCD3;
extern volatile Struct_Protection_SCD prot_SCD;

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

//extern volatile Struct_Cell_Balance_Config EEPROM_ChargeCellBalanceConfig;

extern volatile uint8_t thermalRunawayMaxCellThreshold;
extern volatile uint8_t thermalRunaway_dT_Threshold;
extern volatile uint8_t thermalRunawayRecoveryThreshold;
extern volatile int32_t thermalRunawayRecoveryDelay;
extern volatile int32_t thermalRunawayTriggerDelay;

extern Struct_Calibration_Current cali_CurrentRead;

extern volatile Struct_Fault_Parameters POV_FaultConfig;
extern volatile Struct_Fault_Parameters PUV_FaultConfig;

extern volatile uint16_t BMS_RestartCounter;
extern volatile uint8_t cycleCount_EEPROM_UpdateStatus;

extern volatile Struct_EEPROM_User_Config_Data userConfig;
extern volatile Struct_EEPROM_Runtime_Parameter_Data EEPROM_RuntimeParameter;

extern volatile Struct_EEPROM_User_Config_Data tempUserConfig;

extern volatile uint32_t user_BMS_SerialNumber;
extern volatile uint8_t user_BMS_SerialNumberUpdateStatus;
extern volatile int32_t BQ_AccumulatedChargeIntegralPart;

extern volatile uint8_t current_CHGFET_Status;
extern volatile uint8_t current_DSGFET_Status;

extern volatile uint8_t userExitConfigUpdateModeRequest;

extern volatile uint16_t SOH_DropPercentage;

extern volatile Struct_M95P32_EEPROM_MetaData M95P32_EEPROM_MetaData;

extern volatile uint8_t userConfig_EraseStatus;
extern volatile Struct_RTC_Data_From_SerialPort RTC_DataFromSerialPort;

extern volatile Struct_User_Config_Features userConfigFeatures;
extern volatile Struct_Settings_FET FET;
extern volatile uint16_t userConfigClientUniqNumber;
extern volatile uint8_t userConfigBMS_Series;
extern volatile uint8_t userConfigModifyCount;
extern volatile Struct_PCHG_Control_Data PCHG_Control_Data;
extern volatile Struct_PCHG_DutyLimitDuringNoCurrent PCHG_DutyLimitData;
extern volatile Struct_Precharge_PI_Data precharge_PI_Data;

/*******************Auto Addressing Section Start********************/
#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
extern volatile Struct_Auto_Address_Unassigned_Rx_Data autoAddressUnassigned_Rx_Data;
extern volatile Struct_Auto_Address_Node_Data	autoAddressNodeData;
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/

static uint32_t CAN_TransmitBase_ID;

extern volatile uint32_t highVolt_BMS_SerialNumber;
extern volatile uint8_t highVolt_BMS_SerialNumberFlag;
extern volatile uint8_t broadcast_ID_Enable;
extern volatile Struct_BMS_Node_Data BMS_NodeData;
extern volatile uint8_t CAN_Based_ShutdownCommandFlag;
/*******************Auto Addressing Section End********************/
/**********extern symbol section end**********/

static int32_t configurationUpdateDelayAccumulator = -1;
static uint8_t tempBuffer[1];

uint8_t slaveDataSamplingIndex;
static int32_t slaveDataSamplingTimeout = -1;

/*wait for the transfer complete, using dirty delay*/
int16_t check_CAN_StatusUsingDirtydelay(uint32_t loopCounts, uint32_t waitCounts)
{
	/*check transfer status using dirty delay*/
	for(CAN_StatusCheckCounter = 0; CAN_StatusCheckCounter < loopCounts; CAN_StatusCheckCounter++)
	{
		CAN_TransferStatus =  HAL_FDCAN_IsTxBufferMessagePending(HAL_CAN, FDCAN_TX_BUFFER0);

		if(CAN_TransferStatus == 0 )
		{
			break;
		}

		for(volatile uint32_t delayCounter = 0; delayCounter < waitCounts; delayCounter++)
		{
			;
		}
	}

	return CAN_TransferStatus;
}

int16_t serial_CAN_Communication(int32_t loopSpeed)
{
	configurationUpdateDelayAccumulator += (configurationUpdateDelayAccumulator == -1) ? 1 : loopSpeed;

	if(configurationUpdateDelayAccumulator >= 10000)
	{
		send_BMS_ConfigurationThrough_CAN();

		configurationUpdateDelayAccumulator = 0;
	}
	else
	{
#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
		HAL_Delay(autoAddressNodeData.autoAddress_ID + 2);/*To add delay for each slave & avoid bus arbitration*/
		send_BMS_ParallelDataThrough_CAN();

		if((autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED) && (autoAddressNodeData.masterNodeFlag == 1))
		{
			if(BMS_NodeData.BMS_NodeType == ROTATIONAL_NODE_DATA)
			{
				slaveDataSamplingTimeout += (slaveDataSamplingTimeout == -1) ? 1 : loopSpeed;

				if(slaveDataSamplingTimeout >= 1000)
				{
					if(slaveDataSamplingIndex >= autoAddressUnassigned_Rx_Data.nodeCount)
					{
						slaveDataSamplingIndex = 0;
					}
					else
					{
						slaveDataSamplingIndex++;
					}

					slaveDataSamplingTimeout = 0;
				}
			}
			else if(BMS_NodeData.BMS_NodeType == MASTER_NODE_DATA)
			{
				slaveDataSamplingIndex = autoAddressUnassigned_Rx_Data.nodeCount;
			}
			else
			{
				slaveDataSamplingIndex = BMS_NodeData.slaveNumber - 1;

				slaveDataSamplingTimeout = -1;
			}
		}
		else
		{
			slaveDataSamplingIndex = autoAddressUnassigned_Rx_Data.nodeCount;
		}

		if(slaveDataSamplingIndex >= autoAddressUnassigned_Rx_Data.nodeCount)
		{
			if(autoAddressNodeData.masterNodeFlag == 1)
			{
				send_HV_MasterDataToSlave(0, 0, 1);
			}

			send_BMS_BroadcastMessageThrough_CAN();
			send_Pylontech_BroadcastMessageThrough_CAN();
			ESS_SummaryInfo();
		}
		else
		{
			send_HV_MasterDataToSlave(autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].BMS_SerialNumber, 1, 1);

			send_Slave_BMS_BroadcastMessageThrough_CAN();
			ESS_Slave_SummaryInfo();
		}

		parallel_BMS_Info();

#else
		send_BMS_BroadcastMessageThrough_CAN();
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/
	}

	runtimeParameterUpdateThrough_CAN();

	charger_CAN_Communication();

    /*CAN protocol error handling start*/
    HAL_FDCAN_GetErrorCounters(HAL_CAN, &ErrorCounters);
    HAL_FDCAN_GetProtocolStatus(HAL_CAN, &ProtocolStatus);

    if(ProtocolStatus.BusOff == 1)
    {
    	/*Abort transmission*/
    	(ProtocolStatus.Activity == FDCAN_COM_STATE_TX) ? HAL_FDCAN_AbortTxRequest(HAL_CAN, FDCAN_FILTER_TO_RXFIFO0) : 0;

    	HAL_FDCAN_DeInit(HAL_CAN);

    	HAL_FDCAN_Init(HAL_CAN);

    	CAN_Initialization();
    }
    /*CAN protocol error handling end*/

	return returnStatus;
}

volatile int8_t configUpdateFrameIndex = -1;
volatile uint8_t CAN_CommandRequestTransitStatus = 0;

void update_BMS_ConfigurationThrough_CAN(void)
{
	uint8_t temp_CHGFET_Status = 0;

	if(CAN_CommandRequestTransitStatus == 2)
	{
		CAN_CommandRequestTransitStatus = 0;
	}
	/*Enter configuration update mode request*/
	if((CAN_CommandRequestTransitStatus == 0) && (CAN_Based_ConfigUpdate.configurationRequest == 1))
	{
		CAN_Based_ConfigUpdate.frameAnalyzeLockStatus = 1;

		if((CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus == 0) && (CAN_Based_ConfigUpdate.requested_BMS_Address == USER_COMMAND_BMS_ADDRESS))
		{
			/*set to configuration update mode*/
			CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus = 1;

			DSG_OFF();

			PF_LED_Clear();
			BUZZER_Clear();
			HEART_BEAT_OFF();

			temp_CHGFET_Status = (1 << CHGFET_BIT_POS);
			writeDataFromSubCommand(FET_CONTROL, &temp_CHGFET_Status, 1);

			current_CHGFET_Status = DISABLE_FET;
			current_DSGFET_Status = DISABLE_FET;

			enter_CONFIG_UPDATE_Mode();

			/*Read back both FET status from AFE*/
			readWithDirectCommand(FET_STATUS, tempBuffer, 1);
			BQ_ReedBack_CHGFET_Status = ( (tempBuffer[0] >> 0) & 0x1 );
			BQ_ReedBack_DSGFET_Status = ( (tempBuffer[0] >> 2) & 0x1 );

			CAN_Based_ConfigUpdate.commandProcessingError = 0;
		}
		else if((CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus == 1) && (CAN_Based_ConfigUpdate.requested_BMS_Address == USER_COMMAND_BMS_ADDRESS))
		{
			CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameTimeoutAccumulator = -1;
			CAN_Based_ConfigUpdate.commandProcessingError = 0;
		}
		else
		{
			CAN_Based_ConfigUpdate.commandProcessingError = 1;
		}
	}
	/*Configuration update parameters*/
	else if((CAN_CommandRequestTransitStatus == 0) && (CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus == 1) && (CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameReceiveStart == 1) &&
			(CAN_Based_ConfigUpdate.configurationRequest == 0) && (configUpdateFrameIndex != -1))
	{
		CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameReceiveStart = 0;
		CAN_Based_ConfigUpdate.frameAnalyzeLockStatus = 1;
		/*******************Frame filter section start*******************/
		if(configUpdateFrameIndex == 0)
		{
	        /*Error handling*/
	        if((tempUserConfig.numberOfCell > 16) || (tempUserConfig.numberOfCell < 3) || (tempUserConfig.bms_Ah_Capacity > 65500) || (tempUserConfig.bms_Ah_Capacity < 100) ||
	            (tempUserConfig.COV_Threshold > 4300) || (tempUserConfig.COV_Threshold < 3000) || (tempUserConfig.COV_TriggerDelay > 30) || (tempUserConfig.COV_TriggerDelay < 1) ||
	            (tempUserConfig.COV_RecoveryThreshold > 4300) || (tempUserConfig.COV_RecoveryThreshold < 3000))
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 0;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 1;
	        }
	        else
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 1;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 0;
	        }
		}
		else if(configUpdateFrameIndex == 1)
		{
			/*Error handling*/
			if( /*(tempUserConfig.COV_RecoveryDelay > 1800) || (tempUserConfig.COV_RecoveryDelay < 1) ||*/ (tempUserConfig.CUV_Threshold > 3600) || (tempUserConfig.CUV_Threshold < 2000) ||
					(tempUserConfig.CUV_TriggerDelay > 30) || (tempUserConfig.CUV_TriggerDelay < 1) || (tempUserConfig.CUV_RecoveryThreshold > 3600) || (tempUserConfig.CUV_RecoveryThreshold < 2000))
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 0;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 1;
	        }
	        else
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 1;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 0;
	        }
		}
		else if(configUpdateFrameIndex == 2)
		{
	        /*Error handling*/
	        if( (tempUserConfig.cellDeepDischargeThreshold > 3600) || (tempUserConfig.cellDeepDischargeThreshold < 2000) ||
	        		(tempUserConfig.chargeTerminationMinCellThreshold > 4250) || (tempUserConfig.chargeTerminationMinCellThreshold < 3000) ||
					(tempUserConfig.OCC_1_TriggerDelay > 255) || (tempUserConfig.OCC_1_TriggerDelay < 1))
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 0;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 1;
	        }
	        else
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 1;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 0;
	        }
		}
		else if(configUpdateFrameIndex == 3)
		{
	        /*Error handling*/
	        if((tempUserConfig.OTC_Threshold > 120) || (tempUserConfig.OTC_Threshold < 20) || (tempUserConfig.OTC_RecoveryThreshold > 120) || (tempUserConfig.OTC_RecoveryThreshold < 20) ||
	            (tempUserConfig.OTC_TriggerDelay > 255) || (tempUserConfig.OTC_TriggerDelay < 1) || (tempUserConfig.OTD_Threshold > 120) || (tempUserConfig.OTD_Threshold < 20) || (tempUserConfig.OTD_RecoveryThreshold > 120) || (tempUserConfig.OTD_RecoveryThreshold < 20) ||
	            (tempUserConfig.OTD_TriggerDelay > 255) || (tempUserConfig.OTD_TriggerDelay < 1))
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 0;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 1;
	        }
	        else
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 1;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 0;
	        }
		}
		else if(configUpdateFrameIndex == 4)
		{
	        /*Error handling*/
	        if( (tempUserConfig.OTM_Threshold > 100) || (tempUserConfig.OTM_Threshold < 30) || (tempUserConfig.OTM_RecoveryThreshold > 100) || (tempUserConfig.OTM_RecoveryThreshold < 30) ||
	            (tempUserConfig.OTM_TriggerDelay > 60) || (tempUserConfig.OTM_TriggerDelay < 1) || (tempUserConfig.UTC_Threshold > 30) || (tempUserConfig.UTC_Threshold < -20) ||
	            (tempUserConfig.UTC_RecoveryThreshold > 30) || (tempUserConfig.UTC_RecoveryThreshold < -20) || (tempUserConfig.UTC_TriggerDelay > 255) || (tempUserConfig.UTC_TriggerDelay < 1) ||
					(tempUserConfig.highTempFaultRecoveryThr > 120) || (tempUserConfig.highTempFaultRecoveryThr < 20) || (tempUserConfig.temperatureSensorMaxIgnore > 6) || (tempUserConfig.temperatureSensorMaxIgnore < 0))
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 0;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 1;
	        }
	        else
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 1;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 0;
	        }
		}
		else if(configUpdateFrameIndex == 5)
		{
	        /*Error handling*/
	        if( (tempUserConfig.UTD_Threshold > 30) || (tempUserConfig.UTD_Threshold < -20) || (tempUserConfig.UTD_RecoveryThreshold > 30) || (tempUserConfig.UTD_RecoveryThreshold < -20) ||
	            (tempUserConfig.UTD_TriggerDelay > 255) || (tempUserConfig.UTD_TriggerDelay < 1) || (tempUserConfig.faultRecoveryDelay > 255) || (tempUserConfig.faultRecoveryDelay < 1) ||
	            (tempUserConfig.SOV_Threshold > 4600) || (tempUserConfig.SOV_Threshold < 3600) || (tempUserConfig.SUV_Threshold > 2600) || (tempUserConfig.SUV_Threshold < 1500) )
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 0;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 1;
	        }
	        else
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 1;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 0;
	        }
		}
		else if(configUpdateFrameIndex == 6)
		{
	        /*Error handling*/
	        if( (tempUserConfig.CB_maxVoltThreshold > 4200) || (tempUserConfig.CB_maxVoltThreshold < 3000) || (tempUserConfig.CB_minVoltThreshold > 4200) || (tempUserConfig.CB_minVoltThreshold < 3000) ||
	            (tempUserConfig.CB_startDelta > 100) || (tempUserConfig.CB_startDelta < 5) || (tempUserConfig.CB_stopDelta > 100) || (tempUserConfig.CB_stopDelta < 5) ||
	            (tempUserConfig.CB_balancingON_Time > 120) || (tempUserConfig.CB_balancingON_Time < 1) || (tempUserConfig.CB_balancingOFF_Time > 60) || (tempUserConfig.CB_balancingOFF_Time < 1))
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 0;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 1;
	        }
	        else
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 1;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 0;
	        }
		}
		else if(configUpdateFrameIndex == 7)
		{
	        /*Error handling*/
	        if((tempUserConfig.thermalRunawayMaxTempThreshold > 120) || (tempUserConfig.thermalRunawayMaxTempThreshold < 40) || (tempUserConfig.thermalRunaway_dT_Threshold > 120) || (tempUserConfig.thermalRunaway_dT_Threshold < 5) ||
	            (tempUserConfig.thermalRunawayTriggerDelay > 600) || (tempUserConfig.thermalRunawayTriggerDelay < 1) || (tempUserConfig.highTempFaultThreshold > 120) || (tempUserConfig.highTempFaultThreshold < 40) ||
	            (tempUserConfig.highTempFaultTriggerDelay > 600) || (tempUserConfig.highTempFaultTriggerDelay < 1) || (tempUserConfig.thermalRunawayRecoveryThreshold > 120) || (tempUserConfig.thermalRunawayRecoveryThreshold < 20))
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 0;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 1;
	        }
	        else
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 1;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 0;
	        }
		}
		else if(configUpdateFrameIndex == 8)
		{
			CRC_8_Buffer[0] = (tempUserConfig.CC_Gain_ReadOnly >> 24) & 0xFF;
			CRC_8_Buffer[1] = (tempUserConfig.CC_Gain_ReadOnly >> 16) & 0xFF;
			CRC_8_Buffer[2] = (tempUserConfig.CC_Gain_ReadOnly >> 8) & 0xFF;
			CRC_8_Buffer[3] = (tempUserConfig.CC_Gain_ReadOnly >> 0) & 0xFF;
			CRC_8_Buffer[4] = tempUserConfig.SCD_Threshold;
			CRC_8_Buffer[5] = tempUserConfig.BMS_Series;
			CRC_8_Buffer[6] = tempUserConfig.configModifyCount;

#if(BMS_CURRENT_CAPACITY == CURRENT_CONTACTOR)
			if(((tempUserConfig.SCD_Threshold > 150) || (tempUserConfig.SCD_Threshold < 5)) && (tempUserConfig.CRC_8_Data_1 == CRC8(CRC_8_Buffer, 7)))
#elif (BMS_CURRENT_CAPACITY == CURRENT_100A)
			if(((tempUserConfig.SCD_Threshold > 32) || (tempUserConfig.SCD_Threshold < 4)) && (tempUserConfig.CRC_8_Data_1 == CRC8(CRC_8_Buffer, 7)))
#elif (BMS_CURRENT_CAPACITY == CURRENT_75A)
			if(((tempUserConfig.SCD_Threshold > 24) || (tempUserConfig.SCD_Threshold < 4)) && (tempUserConfig.CRC_8_Data_1 == CRC8(CRC_8_Buffer, 7)))
#elif (BMS_CURRENT_CAPACITY == CURRENT_60A)
			if(((tempUserConfig.SCD_Threshold > 24) || (tempUserConfig.SCD_Threshold < 4)) && (tempUserConfig.CRC_8_Data_1 == CRC8(CRC_8_Buffer, 7)))
#elif (BMS_CURRENT_CAPACITY == CURRENT_45A)
			if(((tempUserConfig.SCD_Threshold > 18) || (tempUserConfig.SCD_Threshold < 3)) && (tempUserConfig.CRC_8_Data_1 == CRC8(CRC_8_Buffer, 7)))
#endif
			{
				CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 0;
				CAN_Based_ConfigUpdate.commandProcessingError = 1;
			}
			else
			{
				if(tempUserConfig.CRC_8_Data_1 != CRC8(CRC_8_Buffer, 7))
				{
					tempUserConfig.SCD_Threshold 		= 0;
					tempUserConfig.BMS_Series 			= 0;
					tempUserConfig.configModifyCount 	= 0;
				}
				CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 1;
				CAN_Based_ConfigUpdate.commandProcessingError = 0;
			}
		}
		else if(configUpdateFrameIndex == 9)
		{
	        /*Error handling*/
	        if( (tempUserConfig.POV_Threshold > 7000) || (tempUserConfig.POV_Threshold < 750) || (tempUserConfig.POV_RecoveryThreshold > 7000) || (tempUserConfig.POV_RecoveryThreshold < 750) ||
	            (tempUserConfig.PUV_Threshold > 7000) || (tempUserConfig.PUV_Threshold < 750) || (tempUserConfig.PUV_RecoveryThreshold > 7000) || (tempUserConfig.PUV_RecoveryThreshold < 750) )
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 0;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 1;
	        }
	        else
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 1;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 0;
	        }
		}
		else if(configUpdateFrameIndex == 10)
		{
			CRC_8_Buffer[0] = tempUserConfig.featureControl_1;
			CRC_8_Buffer[1] = tempUserConfig.PDSG_Time;
			CRC_8_Buffer[2] = (tempUserConfig.clientUniqNumber >> 8) & 0xFF;
			CRC_8_Buffer[3] = (tempUserConfig.clientUniqNumber >> 0) & 0xFF;
			CRC_8_Buffer[4] = (tempUserConfig.configUpdateCountReadOnly >> 8) & 0xFF;
			CRC_8_Buffer[5] = (tempUserConfig.configUpdateCountReadOnly >> 0) & 0xFF;
			CRC_8_Buffer[6] = tempUserConfig.featureControl_2;

	        /*Error handling*/
	        if((tempUserConfig.PDSG_Time > 100) && (tempUserConfig.CRC_8_Data_2 == CRC8(CRC_8_Buffer, 7)))
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 0;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 1;
	        }
	        else
	        {
				if(tempUserConfig.CRC_8_Data_2 != CRC8(CRC_8_Buffer, 7))
				{
					tempUserConfig.featureControl_1 	= 0;
					tempUserConfig.PDSG_Time 			= 0;
					tempUserConfig.clientUniqNumber 	= 0;
					tempUserConfig.featureControl_2 	= 0;
				}

	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 1;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 0;
	        }
		}
		else if(configUpdateFrameIndex == 11)
		{
	           /*Error handling*/
#if(BMS_CURRENT_CAPACITY == CURRENT_CONTACTOR)
			if( (tempUserConfig.OCD_1_Threshold > 350) || (tempUserConfig.OCD_1_Threshold < 1) || (tempUserConfig.OCD_1_TriggerDelay > 255) || (tempUserConfig.OCD_1_TriggerDelay < 1) || (tempUserConfig.OCD_2_Threshold > 700) ||
				(tempUserConfig.OCD_2_Threshold < 20) || (tempUserConfig.OCC_2_Threshold > 350) || (tempUserConfig.OCC_2_Threshold < 20) || (tempUserConfig.OCC_1_Threshold > 250) || (tempUserConfig.OCC_1_Threshold < 1))
#elif (BMS_CURRENT_CAPACITY == CURRENT_100A)
			if( (tempUserConfig.OCD_1_Threshold > 110) || (tempUserConfig.OCD_1_Threshold < 1) || (tempUserConfig.OCD_1_TriggerDelay > 255) || (tempUserConfig.OCD_1_TriggerDelay < 1) || (tempUserConfig.OCD_2_Threshold > 240) ||
				(tempUserConfig.OCD_2_Threshold < 16) || (tempUserConfig.OCC_2_Threshold > 240) || (tempUserConfig.OCC_2_Threshold < 16) || (tempUserConfig.OCC_1_Threshold > 110) || (tempUserConfig.OCC_1_Threshold < 1))
#elif (BMS_CURRENT_CAPACITY == CURRENT_75A)
			if( (tempUserConfig.OCD_1_Threshold > 90) || (tempUserConfig.OCD_1_Threshold < 1) || (tempUserConfig.OCD_1_TriggerDelay > 255) || (tempUserConfig.OCD_1_TriggerDelay < 1) || (tempUserConfig.OCD_2_Threshold > 208) ||
				(tempUserConfig.OCD_2_Threshold < 16) || (tempUserConfig.OCC_2_Threshold > 160) || (tempUserConfig.OCC_2_Threshold < 16) || (tempUserConfig.OCC_1_Threshold > 90) || (tempUserConfig.OCC_1_Threshold < 1))
#elif (BMS_CURRENT_CAPACITY == CURRENT_60A)
			if( (tempUserConfig.OCD_1_Threshold > 70) || (tempUserConfig.OCD_1_Threshold < 1) || (tempUserConfig.OCD_1_TriggerDelay > 255) || (tempUserConfig.OCD_1_TriggerDelay < 1) || (tempUserConfig.OCD_2_Threshold > 160) ||
				(tempUserConfig.OCD_2_Threshold < 16) || (tempUserConfig.OCC_2_Threshold > 160) || (tempUserConfig.OCC_2_Threshold < 16) || (tempUserConfig.OCC_1_Threshold > 70) || (tempUserConfig.OCC_1_Threshold < 1))
#elif (BMS_CURRENT_CAPACITY == CURRENT_45A)
		if( (tempUserConfig.OCD_1_Threshold > 55) || (tempUserConfig.OCD_1_Threshold < 1) || (tempUserConfig.OCD_1_TriggerDelay > 255) || (tempUserConfig.OCD_1_TriggerDelay < 1) || (tempUserConfig.OCD_2_Threshold > 120) ||
			(tempUserConfig.OCD_2_Threshold < 12) || (tempUserConfig.OCC_2_Threshold > 120) || (tempUserConfig.OCC_2_Threshold < 12) || (tempUserConfig.OCC_1_Threshold > 55) || (tempUserConfig.OCC_1_Threshold < 1))
#endif
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 0;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 1;
	        }
	        else
	        {
	        	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[configUpdateFrameIndex] = 1;
	        	CAN_Based_ConfigUpdate.commandProcessingError = 0;
	        }
		}
		else
		{
			CAN_Based_ConfigUpdate.commandProcessingError = 1;
		}
		/********************Frame filter section end*******************/
	}
    /*Apply configuration update*/
	else if((CAN_CommandRequestTransitStatus == 0) && (CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus == 1) && (CAN_Based_ConfigUpdate.configurationRequest == 3)
	    		&& (CAN_Based_ConfigUpdate.requested_BMS_Address == USER_COMMAND_BMS_ADDRESS))
    {
    	CAN_Based_ConfigUpdate.frameAnalyzeLockStatus = 1;
    	CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameCounter = 0;

        /*All configuration CAN frames are verified*/
         for(uint8_t counter = 0; counter < CAN_BASED_CONFIG_UPDATE_TOTAL_FRAME; counter ++)
         {
             if(CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus[counter] == 1)
             {
            	 CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameCounter++;
             }
         }

 		/*if all CAN frames are received*/
 		if(CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameCounter >= CAN_BASED_CONFIG_UPDATE_TOTAL_FRAME)
 		{
 			/*new configuration is updated from temporary structure*/
 			userConfig = tempUserConfig;

 			userConfigChangeRequestUpdate((Struct_EEPROM_Runtime_Parameter_Data *)&EEPROM_RuntimeParameter, (Struct_EEPROM_User_Config_Data *)&userConfig);

 			/****BQ parameter is updated*****/
 			write_BQ769xx_DataMemorySettings(1);

 			read_BQ769xx_DataMemorySettings();

 			userExitConfigUpdateModeRequest = 1;

 			exit_CONFIG_UPDATE_Mode();

 			CAN_Based_ConfigUpdate.commandProcessingError = 0;
 		}
        else
        {
        	CAN_Based_ConfigUpdate.commandProcessingError = 1;
        }

		WEC_STD_Library_memset((void *)&tempUserConfig, 0, sizeof(tempUserConfig));
		//WEC_STD_Library_memset((void *)CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus, 0, sizeof(CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateEachFrameStatus));
		CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameTimeoutAccumulator = -1;
		CAN_Based_ConfigUpdate.AFE_RefreshAccumulator = -1;
    }
    /*exit configuration update*/
	 else if((CAN_CommandRequestTransitStatus == 0) && (CAN_Based_ConfigUpdate.configurationRequest == 2) /*&& (CAN_Based_ConfigUpdate.requested_BMS_Address == USER_COMMAND_BMS_ADDRESS)*/)
    {
    	CAN_Based_ConfigUpdate.frameAnalyzeLockStatus = 1;

    	if(CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus == 1)
    	{
    		CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus = 0;

    		userExitConfigUpdateModeRequest = 1;

    		exit_CONFIG_UPDATE_Mode();

    		writeWithDirectCommand(ALARM_STATUS, 0xFFFF);

    		WEC_STD_Library_memset((void *)&tempUserConfig, 0, sizeof(tempUserConfig));

    		CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameTimeoutAccumulator = -1;
    		CAN_Based_ConfigUpdate.AFE_RefreshAccumulator = -1;
    	}

		CAN_Based_ConfigUpdate.commandProcessingError = 0;
    }
    /*check for read configuration request*/
	 else if((CAN_CommandRequestTransitStatus == 0) && (CAN_Based_ConfigUpdate.configurationRequest == 4) && (CAN_Based_ConfigUpdate.requested_BMS_Address == USER_COMMAND_BMS_ADDRESS))
    {
    	CAN_Based_ConfigUpdate.frameAnalyzeLockStatus = 1;

    	send_BMS_ConfigurationThrough_CAN();

        CAN_Based_ConfigUpdate.commandProcessingError = 0;
    }
    /*check BMS Type*/
    else if((CAN_CommandRequestTransitStatus == 0) && (CAN_Based_ConfigUpdate.configurationRequest == 5))
    {
    	CAN_Based_ConfigUpdate.frameAnalyzeLockStatus = 1;

        CAN_Based_ConfigUpdate.commandProcessingError = 0;
    }
    else if((CAN_CommandRequestTransitStatus == 0) && (CAN_Based_ConfigUpdate.configurationRequest != 0) && ((CAN_Based_ConfigUpdate.requested_BMS_Address != USER_COMMAND_BMS_ADDRESS) || (configUpdateFrameIndex != -1)))
    {
    	CAN_Based_ConfigUpdate.frameAnalyzeLockStatus = 1;

    	CAN_Based_ConfigUpdate.commandProcessingError = 1;
    }

	/*Response to master node*/
	if((CAN_CommandRequestTransitStatus == 0) && (configUpdateFrameIndex != -1) && (CAN_Based_ConfigUpdate.frameAnalyzeLockStatus == 1))
	{
		if	(
				(CAN_Based_ConfigUpdate.configurationRequest == 2) || ((CAN_Based_ConfigUpdate.configurationRequest == 5) && (CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus == 0)) ||
				((CAN_Based_ConfigUpdate.configurationRequest == 3) && (CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameCounter >= CAN_BASED_CONFIG_UPDATE_TOTAL_FRAME))
			)
		{
			WEC_STD_Library_memset((void *)&CAN_Based_ConfigUpdate, 0, sizeof(CAN_Based_ConfigUpdate));
			CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameTimeoutAccumulator = -1;
			CAN_Based_ConfigUpdate.AFE_RefreshAccumulator = -1;
		}

		WEC_STD_Library_memset((void *)CAN_Tx_Data, 0, sizeof(CAN_Tx_Data));

        CAN_Tx_Data[0] = !CAN_Based_ConfigUpdate.commandProcessingError;
        CAN_Tx_Data[1] = USER_COMMAND_BMS_ADDRESS;
        CAN_Tx_Data[2] = configUpdateFrameIndex;

        configUpdateFrameIndex = -1;
    	CAN_Based_ConfigUpdate.configurationRequest = 0;
    	CAN_Based_ConfigUpdate.commandProcessingError = 0;

		TxHeader.Identifier = 0x18100400;
		HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

		/*check for dirty delay to complete the CAN data transfer*/
		returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

		CAN_Based_ConfigUpdate.frameAnalyzeLockStatus = 0;
	}

	if(CAN_Based_ConfigUpdate.AFE_RefreshAccumulator >= 120000)
	{
		exit_CONFIG_UPDATE_Mode();
		HAL_Delay(2);
		enter_CONFIG_UPDATE_Mode();

		CAN_Based_ConfigUpdate.AFE_RefreshAccumulator = 0;
	}

	/*Timeout handling after partially or corrupted or wrong configuration is received.*/
	if(CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameTimeoutAccumulator >= (int32_t)CAN_BASED_CONFIG_UPDATE_FRAME_RECEIVE_TIMEOUT)
	{
		WEC_STD_Library_memset((void *)&CAN_Based_ConfigUpdate, 0, sizeof(CAN_Based_ConfigUpdate));
		CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameTimeoutAccumulator = -1;
		CAN_Based_ConfigUpdate.AFE_RefreshAccumulator = -1;

		WEC_STD_Library_memset((void *)&tempUserConfig, 0, sizeof(tempUserConfig));

		userExitConfigUpdateModeRequest = 1;

		CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus = 0;

        exit_CONFIG_UPDATE_Mode();

        writeWithDirectCommand(ALARM_STATUS, 0xFFFF);

		WEC_STD_Library_memset((void *)CAN_Tx_Data, 0, sizeof(CAN_Tx_Data));

        CAN_Tx_Data[0] = 2;	/*Timeout*/
        CAN_Tx_Data[1] = USER_COMMAND_BMS_ADDRESS;
        CAN_Tx_Data[2] = 0x20;

        configUpdateFrameIndex = -1;
    	CAN_Based_ConfigUpdate.configurationRequest = 0;
    	CAN_Based_ConfigUpdate.commandProcessingError = 0;

		TxHeader.Identifier = 0x18100400;
		HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

		/*check for dirty delay to complete the CAN data transfer*/
		returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);
	}

}

static void runtimeParameterUpdateThrough_CAN()
{
	if(CAN_CC_Gain_ReadRequestStatus == 1)
	{
		CAN_Tx_Data[0] = ((uint32_t)(cali_Current.CC_gain * 1000000) >> 0) & 0xFF;
		CAN_Tx_Data[1] = ((uint32_t)(cali_Current.CC_gain * 1000000) >> 8) & 0xFF;
		CAN_Tx_Data[2] = ((uint32_t)(cali_Current.CC_gain * 1000000) >> 16) & 0xFF;
		CAN_Tx_Data[3] = ((uint32_t)(cali_Current.CC_gain * 1000000) >> 24) & 0xFF;
		CAN_Tx_Data[4] = 0;
		CAN_Tx_Data[5] = 0;
		CAN_Tx_Data[6] = 0;
		CAN_Tx_Data[7] = 0;

		TxHeader.Identifier = 0x18000303;
		HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

		/*check for dirty delay to complete the CAN data transfer*/
		returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

		CAN_CC_Gain_ReadRequestStatus = 0;
	}

    if(CAN_Updated_CC_GainStatus == 1)
    {
    	runtimeParamterUpdate((Struct_EEPROM_Runtime_Parameter_Data *)&EEPROM_RuntimeParameter);

    	CAN_Updated_CC_GainStatus = 0;
    	CAN_Updated_CC_GainValue = 0;
    }

    if(cycleCountUpdateRequest == 1)
    {
    	runtimeParamterUpdate((Struct_EEPROM_Runtime_Parameter_Data *)&EEPROM_RuntimeParameter);

    	cycleCountUpdateRequest = 0;
    	cycleCountUpdateValue = 0;
    }

    if(user_BMS_SerialNumberUpdateStatus == 1)
    {
    	runtimeParamterUpdate((Struct_EEPROM_Runtime_Parameter_Data *)&EEPROM_RuntimeParameter);

    	user_BMS_SerialNumberUpdateStatus = 0;
    }

	if(userConfig_EraseStatus == 1)
	{
		eraseUserConfigparametersFrom_EEPROM();
		userConfig_EraseStatus = 0;
	}

    if(highVolt_BMS_SerialNumberFlag == 1)
    {
    	runtimeParamterUpdate((Struct_EEPROM_Runtime_Parameter_Data *)&EEPROM_RuntimeParameter);

    	highVolt_BMS_SerialNumberFlag = 0;
    }

	update_System_RTC();
}

static int16_t send_BMS_BroadcastMessageThrough_CAN(void)
{
	CAN_TransmitBase_ID = EXTD_TX_ID;

	/********Frame 1********/
	if(highVolt_BMS_SerialNumber != 0)
	{
		CAN_Tx_Data[0] = (highVolt_BMS_SerialNumber & 0xFF);
		CAN_Tx_Data[1] = (highVolt_BMS_SerialNumber >> 8) & 0xff;
		CAN_Tx_Data[2] = (highVolt_BMS_SerialNumber >> 16) & 0xff;
		CAN_Tx_Data[3] = (highVolt_BMS_SerialNumber >> 24) & 0xff;
	}
	else
	{
		CAN_Tx_Data[0] = (user_BMS_SerialNumber & 0xFF);
		CAN_Tx_Data[1] = (user_BMS_SerialNumber >> 8) & 0xff;
		CAN_Tx_Data[2] = (user_BMS_SerialNumber >> 16) & 0xff;
		CAN_Tx_Data[3] = (user_BMS_SerialNumber >> 24) & 0xff;
	}

	CAN_Tx_Data[4] = (BQ_AccumulatedChargeIntegralPart & 0xFF);
	CAN_Tx_Data[5] = ((BQ_AccumulatedChargeIntegralPart >> 8) & 0xFF);
	CAN_Tx_Data[6] = ((BQ_AccumulatedChargeIntegralPart >> 16) & 0xFF);
	CAN_Tx_Data[7] = ((BQ_AccumulatedChargeIntegralPart >> 24) & 0xFF);

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0);			/*Extended transmit ID : 0x1801A1F0 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 2********/
	CAN_Tx_Data[0] = (BMS_RestartCounter & 0xFF);
	CAN_Tx_Data[1] = ((BMS_RestartCounter >> 8) & 0xFF);
	CAN_Tx_Data[2] = (RTC_TimeAccumulator & 0xFF);
	CAN_Tx_Data[3] = ((RTC_TimeAccumulator >> 8) & 0xFF);
	CAN_Tx_Data[4] = ((RTC_TimeAccumulator >> 16) & 0xFF);
	CAN_Tx_Data[5] = ((RTC_TimeAccumulator >> 24) & 0xFF);
	CAN_Tx_Data[6] = 0;	/*Reserved*/
	CAN_Tx_Data[7] = 0;	/*Reserved*/

	TxHeader.Identifier = (CAN_TransmitBase_ID + 1);			/*Extended transmit ID : 0x1801A1F1 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 3********/
	CAN_Tx_Data[0] = *( (char *)( &controllerAccumulatedCharge));
	CAN_Tx_Data[1] = *( (char *)( &controllerAccumulatedCharge) + 1 );
	CAN_Tx_Data[2] = *( (char *)( &controllerAccumulatedCharge) + 2 );
	CAN_Tx_Data[3] = *( (char *)( &controllerAccumulatedCharge) + 3 );
	CAN_Tx_Data[4] = (cellVoltageAndCurrent.PACK_PinVoltage / 10) & 0xff;
	CAN_Tx_Data[5] = ((cellVoltageAndCurrent.PACK_PinVoltage / 10) >> 8) & 0xff;
	CAN_Tx_Data[6] = 0;
	CAN_Tx_Data[7] = 0;

	TxHeader.Identifier = (CAN_TransmitBase_ID + 2);			/*Extended transmit ID : 0x1801A1F2 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 4********/
	CAN_Tx_Data[0]  = *( (char *)( &serialPrintCellVoltages[0]));
	CAN_Tx_Data[1]  = *( (char *)( &serialPrintCellVoltages[0]) + 1 );
	CAN_Tx_Data[2]  = *( (char *)( &serialPrintCellVoltages[1]));
	CAN_Tx_Data[3]  = *( (char *)( &serialPrintCellVoltages[1]) + 1 );
	CAN_Tx_Data[4]  = *( (char *)( &serialPrintCellVoltages[2]));
	CAN_Tx_Data[5]  = *( (char *)( &serialPrintCellVoltages[2]) + 1 );
	CAN_Tx_Data[6]  = *( (char *)( &serialPrintCellVoltages[3]));
	CAN_Tx_Data[7]  = *( (char *)( &serialPrintCellVoltages[3]) + 1 );

	TxHeader.Identifier = (CAN_TransmitBase_ID + 3);			/*Extended transmit ID : 0x1801A1F3 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 5********/
	CAN_Tx_Data[0]  = *( (char *)( &serialPrintCellVoltages[4]));
	CAN_Tx_Data[1]  = *( (char *)( &serialPrintCellVoltages[4]) + 1 );
	CAN_Tx_Data[2]  = *( (char *)( &serialPrintCellVoltages[5]));
	CAN_Tx_Data[3]  = *( (char *)( &serialPrintCellVoltages[5]) + 1 );
	CAN_Tx_Data[4]  = *( (char *)( &serialPrintCellVoltages[6]));
	CAN_Tx_Data[5]  = *( (char *)( &serialPrintCellVoltages[6]) + 1 );
	CAN_Tx_Data[6]  = *( (char *)( &serialPrintCellVoltages[7]));
	CAN_Tx_Data[7]  = *( (char *)( &serialPrintCellVoltages[7]) + 1 );

	TxHeader.Identifier = (CAN_TransmitBase_ID + 4);			/*Extended transmit ID : 0x1801A1F4 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 6********/
	CAN_Tx_Data[0]  = *( (char *)( &serialPrintCellVoltages[8]));
	CAN_Tx_Data[1]  = *( (char *)( &serialPrintCellVoltages[8]) + 1 );
	CAN_Tx_Data[2]  = *( (char *)( &serialPrintCellVoltages[9]));
	CAN_Tx_Data[3]  = *( (char *)( &serialPrintCellVoltages[9]) + 1 );
	CAN_Tx_Data[4]  = *( (char *)( &serialPrintCellVoltages[10]));
	CAN_Tx_Data[5]  = *( (char *)( &serialPrintCellVoltages[10]) + 1 );
	CAN_Tx_Data[6]  = *( (char *)( &serialPrintCellVoltages[11]));
	CAN_Tx_Data[7]  = *( (char *)( &serialPrintCellVoltages[11]) + 1 );

	TxHeader.Identifier = (CAN_TransmitBase_ID + 5);			/*Extended transmit ID : 0x1801A1F5 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 7********/
	CAN_Tx_Data[0]  = *( (char *)( &serialPrintCellVoltages[12]));
	CAN_Tx_Data[1]  = *( (char *)( &serialPrintCellVoltages[12]) + 1 );
	CAN_Tx_Data[2]  = *( (char *)( &serialPrintCellVoltages[13]));
	CAN_Tx_Data[3]  = *( (char *)( &serialPrintCellVoltages[13]) + 1 );
	CAN_Tx_Data[4]  = *( (char *)( &serialPrintCellVoltages[14]));
	CAN_Tx_Data[5]  = *( (char *)( &serialPrintCellVoltages[14]) + 1 );
	CAN_Tx_Data[6]  = *( (char *)( &serialPrintCellVoltages[15]));
	CAN_Tx_Data[7]  = *( (char *)( &serialPrintCellVoltages[15]) + 1 );

	TxHeader.Identifier = (CAN_TransmitBase_ID + 6);			/*Extended transmit ID : 0x1801A1F6 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 8********/
	CAN_Tx_Data[0] = (cellVoltageAndCurrent.stackVoltage / 10) & 0xff;
	CAN_Tx_Data[1] = ((cellVoltageAndCurrent.stackVoltage / 10) >> 8) & 0xff;
	CAN_Tx_Data[2] = *( (char *)( &cellVoltageAndCurrent.CC2_Current));
	CAN_Tx_Data[3] = *( (char *)( &cellVoltageAndCurrent.CC2_Current) + 1 );
	CAN_Tx_Data[4] = *( (char *)( &cellVoltageAndCurrent.CC2_Current) + 2 );
	CAN_Tx_Data[5] = *( (char *)( &cellVoltageAndCurrent.CC2_Current) + 3 );
	CAN_Tx_Data[6] = ((maxCellTemperature >= thermalRunawayMaxCellThreshold) || thermalRunawayStatus || ((maxCellTemperature - secondMaxCellTemperature) >= thermalRunaway_dT_Threshold));
	CAN_Tx_Data[7] = ((maxCellTemperature >= highTemperatureAlarm_Config.faultThreshold) || highTemperatureAlarmStatus);

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0xC);			/*Extended transmit ID : 0x1801A1FC */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 9********/
	CAN_Tx_Data[0] = (maxCellVoltage & 0xFF);
	CAN_Tx_Data[1] = (maxCellVoltage >> 8);

	/*If @minCellVoltage is negative value then send 0*/
	if(minCellVoltage < 0)
	{
		CAN_Tx_Data[2] = 0;
		CAN_Tx_Data[3] = 0;
	}
	else
	{
		CAN_Tx_Data[2] = (minCellVoltage & 0xFF);
		CAN_Tx_Data[3] = (minCellVoltage >> 8);
	}

	/*If @minCellVoltage is negative value then send average cell voltage = (@maxCellVoltage - 0) i.e. @maxCellVoltage*/
	if(minCellVoltage < 0)
	{
		CAN_Tx_Data[4] = (maxCellVoltage & 0xFF);
		CAN_Tx_Data[5] = (maxCellVoltage >> 8);
	}
	else
	{
		CAN_Tx_Data[4] = (cellVoltDifference & 0xFF);
		CAN_Tx_Data[5] = (cellVoltDifference >> 8);
	}

	CAN_Tx_Data[6] = ((int16_t)averageCellVoltage & 0xFF);
	CAN_Tx_Data[7] = ((int16_t)averageCellVoltage >> 8);

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0xD);			/*Extended transmit ID : 0x1801A1FD */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 10********/
#if (MICRO_SD_CARD_FEATURE_STATUS == FEATURE_ENABLE)
			CAN_Tx_Data[0] = config_File.SD_CardStatus;
#else
			CAN_Tx_Data[0] = !M95P32_EEPROM_MetaData.EEPROM_ConnectionStatus;
#endif /*MICRO_SD_CARD_FEATURE_STATUS*/
	CAN_Tx_Data[1] = chargerConnectionStatus;
	CAN_Tx_Data[2] = (serialPrintBalanceStatus & 0xFF); 			/*C0 to C7*/
	CAN_Tx_Data[3] = ((serialPrintBalanceStatus >> 8) & 0xFF); 	/*C8 to C16*/
	CAN_Tx_Data[4] = (uint8_t)(SOC_ChargePercentage & 0xFF);
	CAN_Tx_Data[5] = 100 - SOH_DropPercentage;
	CAN_Tx_Data[6] = (((BMS_CycleCount >= 65535) ? 65535 : BMS_CycleCount) & 0xFF);
	CAN_Tx_Data[7] = (((BMS_CycleCount >= 65535) ? 65535 : BMS_CycleCount) >> 0x8);

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0xE);			/*Extended transmit ID : 0x1801A1FE */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 11********/
	CAN_Tx_Data[0] = IgnitionKeyStatus;

	CAN_Tx_Data[1] = ((cellVoltageAndCurrent.CC2_Current > DISCHARGE_CURRENT_THRESHOLD ) && (cellVoltageAndCurrent.CC2_Current < CHARGE_CURRENT_THRESHOLD)) ?
			0x00 : ((cellVoltageAndCurrent.CC2_Current <= DISCHARGE_CURRENT_THRESHOLD ) ? 0x01 : 0x02);

	CAN_Tx_Data[2] = BMS_PresentStateStatus.presentStateStatus;
	CAN_Tx_Data[3] = chargeTerminationStatus;
	CAN_Tx_Data[4] = BMS_PresentStateStatus.idleBalancingTimeoutStatus;
	CAN_Tx_Data[5] = read_BQ_SleepStateStatus;
	CAN_Tx_Data[6] = 0;	/*Reserved for hand break*/
	CAN_Tx_Data[7] = chargerDetectionFlag;

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0xF);			/*Extended transmit ID : 0x1801A1FF */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 12********/
	CAN_Tx_Data[0] = temperatureInCelsius.BQ_CFETOFF_Temp;
	CAN_Tx_Data[1] = temperatureInCelsius.BQ_HDQ_Temp;
	CAN_Tx_Data[2] = temperatureInCelsius.BQ_TS3_Temp;
	CAN_Tx_Data[3] = temperatureInCelsius.controller_TS1_Temp;
	CAN_Tx_Data[4] = temperatureInCelsius.controller_TS2_Temp;
	CAN_Tx_Data[5] = temperatureInCelsius.controller_TS3_Temp;
	CAN_Tx_Data[6] = temperatureInCelsius.BQ_InternalTemp;
	CAN_Tx_Data[7] = temperatureInCelsius.controller_TS4_Temp;

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0x10);			/*Extended transmit ID : 0x1801A200 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 13********/
	CAN_Tx_Data[0] = BQ_ReedBack_CHGFET_Status;
	CAN_Tx_Data[1] = BQ_ReedBack_DSGFET_Status;
	CAN_Tx_Data[2] = BQ_Faults.SafetyStatus;
	CAN_Tx_Data[3] = BQ_Faults.PermanentFail;
	CAN_Tx_Data[4] = ((BQ_Faults.OTC_Fault << 7) | (BQ_Faults.SCD_Fault << 6) |  (BQ_Faults.OCD_Fault << 5) |  (BQ_Faults.OCC_Fault << 4) | (BQ_Faults.PUV_Fault << 3) | (BQ_Faults.POV_Fault << 2) | (BQ_Faults.CUV_Fault << 1) | BQ_Faults.COV_Fault);
	CAN_Tx_Data[5] = ((BQ_Faults.reverseCurrentFault << 7) | (BQ_Faults.UTF_Fault << 6) | (0 << 5) |  (BQ_Faults.UTD_Fault << 4) | (BQ_Faults.UTC_Fault << 3) | (BQ_Faults.OTINT_Fault << 2) | (BQ_Faults.OTF_Fault << 1) | BQ_Faults.OTD_Fault);

	/*Beyond BQ cell voltage reading limit, the cell voltage is converted to negative as BQ cell voltage reading limit ranges from -0.2 V to 5.5 V*/
	cellDisconnectStatus = ((minCellVoltage < -5800) || (BQ_Faults.SOV_PF == 1)) ? 1 : 0;

	CAN_Tx_Data[6] = ((BQ_Faults.OCDL_PF << 6) |  (BQ_Faults.SCDL_PF << 5) |  (cellDisconnectStatus << 4) | (BQ_Faults.SUV_PF << 3) | (BQ_Faults.SOV_PF << 2) | (BQ_Faults.DFETF_PF << 1) | BQ_Faults.CFETF_PF);
	CAN_Tx_Data[7] = 0;
	TxHeader.Identifier = (CAN_TransmitBase_ID + 0x11);			/*Extended transmit ID : 0x1801A201*/
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 14********/
	CAN_Tx_Data[0] = (BMS_HW_VERSION & 0xFF);
	CAN_Tx_Data[1] = (BMS_HW_VERSION >> 8);
	CAN_Tx_Data[2] = (BMS_SW_VERSION_MAJOR & 0xFF);
	CAN_Tx_Data[3] = (BMS_SW_VERSION_MAJOR >> 8);
	CAN_Tx_Data[4] = BMS_SW_VERSION_MINOR;
	CAN_Tx_Data[5] = BMS_SW_VERSION_PATCH;
	CAN_Tx_Data[6] = BMS_SW_VERSION_FEATURE;
	CAN_Tx_Data[7] = USER_COMMAND_BMS_ADDRESS;

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0x12);			/*Extended transmit ID : 0x1801A202 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 15********/
	CAN_Tx_Data[0] = (CLIENT_UNQ_NUMBER & 0xFF);
	CAN_Tx_Data[1] = (CLIENT_UNQ_NUMBER >> 8);
	CAN_Tx_Data[2] = BMS_SERIES;
	CAN_Tx_Data[3] = (BMS_SOFTWARE_UPDATE & 0xFF);
	CAN_Tx_Data[4] = (BMS_SOFTWARE_UPDATE >> 8);
	CAN_Tx_Data[5] = BMS_CONFIG_MODIFY_COUNT;
	CAN_Tx_Data[6] = BMS_FIRMWARE_MINOR_UPDATE;
	CAN_Tx_Data[7] = MOSFET_TemperatureActualValue;

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0x13);			/*Extended transmit ID : 0x1801A203 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 16********/
	CAN_Tx_Data[0] = cellTemperatureSensorFailureEventCounter[0];
	CAN_Tx_Data[1] = cellTemperatureSensorFailureEventCounter[1];
	CAN_Tx_Data[2] = cellTemperatureSensorFailureEventCounter[2];
	CAN_Tx_Data[3] = cellTemperatureSensorFailureEventCounter[3];
	CAN_Tx_Data[4] = cellTemperatureSensorFailureEventCounter[4];
	CAN_Tx_Data[5] = cellTemperatureSensorFailureEventCounter[5];
	CAN_Tx_Data[6] = FET_TemperatureSensorFailureEventCounter;
	CAN_Tx_Data[7] = BMS_WarningFalg;

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0x14);			/*Extended transmit ID : 0x1801A204 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 17********/
	CAN_Tx_Data[0] = ((RTC_Date.Year + 2000) >> 0) & 0xFF;
	CAN_Tx_Data[1] = ((RTC_Date.Year + 2000) >> 8) & 0xFF;
	CAN_Tx_Data[2] = RTC_Date.Month;
	CAN_Tx_Data[3] = RTC_Date.Date;
	CAN_Tx_Data[4] = RTC_Time.Hours;
	CAN_Tx_Data[5] = RTC_Time.Minutes;
	CAN_Tx_Data[6] = RTC_Time.Seconds;
	CAN_Tx_Data[7] = RTC_DataFromSerialPort.Hour_Format;

	TxHeader.Identifier = 0x18010447;	/*RTC time*/
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	return returnStatus;
}

static int16_t send_BMS_ConfigurationThrough_CAN(void)
{
	/********Frame 1********/
	CAN_Tx_Data[0] = activeCells.totalNumberOfCellsUsed;
	CAN_Tx_Data[1] = ((BMS_Initial_Ah_Capacity / 10) & 0xFF);
	CAN_Tx_Data[2] = ((BMS_Initial_Ah_Capacity / 10) >> 8);
	CAN_Tx_Data[3] = (COV_FaultConfig.faultThreshold & 0xFF);
	CAN_Tx_Data[4] = (COV_FaultConfig.faultThreshold >> 8);
	CAN_Tx_Data[5] = (COV_FaultConfig.faultTriggerDelay / CORE_RUN_MODE_LOOP_SPEED);
	CAN_Tx_Data[6] = (COV_FaultConfig.recoveryThreshold_1 & 0xFF);
	CAN_Tx_Data[7] = (COV_FaultConfig.recoveryThreshold_1 >> 8);

	TxHeader.Identifier = 0x18100105;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 2********/
	CAN_Tx_Data[0] = ((COV_FaultConfig.recoveryDelay_1 / 1000) & 0xFF);
	CAN_Tx_Data[1] = ((COV_FaultConfig.recoveryDelay_1 / 1000) >> 8);
	CAN_Tx_Data[2] = (CUV_FaultConfig.faultThreshold & 0xFF);
	CAN_Tx_Data[3] = (CUV_FaultConfig.faultThreshold >> 8);
	CAN_Tx_Data[4] = (CUV_FaultConfig.faultTriggerDelay / CORE_RUN_MODE_LOOP_SPEED);
	CAN_Tx_Data[5] = (CUV_FaultConfig.recoveryThreshold_1 & 0xFF);
	CAN_Tx_Data[6] = (CUV_FaultConfig.recoveryThreshold_1 >> 8);
	CAN_Tx_Data[7] = (TOTAL_TEMP_SENSOR - 1);

	TxHeader.Identifier = 0x18100106;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 3********/
	CAN_Tx_Data[0] = (powerShutdown.shutdownCellVoltage & 0xFF);
	CAN_Tx_Data[1] = (powerShutdown.shutdownCellVoltage >> 8);
	CAN_Tx_Data[2] = 0;
	CAN_Tx_Data[3] = 0;
	CAN_Tx_Data[4] = 0;
	CAN_Tx_Data[5] = (chargeTerminationConfig.minCellThreshold & 0xFF);
	CAN_Tx_Data[6] = (chargeTerminationConfig.minCellThreshold >> 8);
	CAN_Tx_Data[7] = (OCC_L1_FaultConfig.faultTriggerDelay / CORE_RUN_MODE_LOOP_SPEED);

	TxHeader.Identifier = 0x18100107;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 4********/
	CAN_Tx_Data[0]  = 0;//(chargeTerminationConfig.ChargeCurrentTaperingThershold & 0xFF);
	CAN_Tx_Data[1]  = 0;//(chargeTerminationConfig.ChargeCurrentTaperingThershold >> 8);
	CAN_Tx_Data[2]  = OTC_Config.faultThreshold;
	CAN_Tx_Data[3]  = OTC_Config.recoveryThreshold_1;
	CAN_Tx_Data[4]  = (OTC_Config.faultTriggerDelay / 1000);
	CAN_Tx_Data[5]  = OTD_Config.faultThreshold;
	CAN_Tx_Data[6]  = OTD_Config.recoveryThreshold_1;
	CAN_Tx_Data[7]  = (OTD_Config.faultTriggerDelay / 1000);

	TxHeader.Identifier = 0x18100108;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 5********/
	CAN_Tx_Data[0] = OTF_Config.faultThreshold;
	CAN_Tx_Data[1] = OTF_Config.recoveryThreshold_1;
	CAN_Tx_Data[2] = (OTF_Config.faultTriggerDelay / 1000);
	CAN_Tx_Data[3] = UTC_Config.faultThreshold;
	CAN_Tx_Data[4] = UTC_Config.recoveryThreshold_1;
	CAN_Tx_Data[5] = (UTC_Config.faultTriggerDelay / 1000);
	CAN_Tx_Data[6] = highTemperatureAlarm_Config.recoveryThreshold_1;
	CAN_Tx_Data[7] = temperatureSensorMaxIgnore;

	TxHeader.Identifier = 0x18100109;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 6********/
	CAN_Tx_Data[0] = UTD_Config.faultThreshold;
	CAN_Tx_Data[1] = UTD_Config.recoveryThreshold_1;
	CAN_Tx_Data[2] = (UTD_Config.faultTriggerDelay / 1000);
	CAN_Tx_Data[3] = prot_Recovery.time;
	CAN_Tx_Data[4] = (permanentFail_SOV.threshold & 0xFF);
	CAN_Tx_Data[5] = (permanentFail_SOV.threshold >> 8);
	CAN_Tx_Data[6] = (permanentFail_SUV.threshold & 0xFF);
	CAN_Tx_Data[7] = (permanentFail_SUV.threshold >> 8);

	TxHeader.Identifier = 0x1810010A;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 7********/
	CAN_Tx_Data[0] = (cellBalanceConfig.maxVoltThreshold & 0xFF);
	CAN_Tx_Data[1] = (cellBalanceConfig.maxVoltThreshold >> 8);
	CAN_Tx_Data[2] = (cellBalanceConfig.minVoltThreshold & 0xFF);
	CAN_Tx_Data[3] = (cellBalanceConfig.minVoltThreshold >> 8);
	CAN_Tx_Data[4] = cellBalanceConfig.startDelta;
	CAN_Tx_Data[5] = cellBalanceConfig.stopDelta;
	CAN_Tx_Data[6] = (cellBalanceConfig.balancingON_Time / 1000);
	CAN_Tx_Data[7] = (cellBalanceConfig.balancingOFF_Time / 1000);

	TxHeader.Identifier = 0x1810010B;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 8********/
	CAN_Tx_Data[0] = thermalRunawayMaxCellThreshold;
	CAN_Tx_Data[1] = thermalRunaway_dT_Threshold;
	CAN_Tx_Data[2] = ((thermalRunawayTriggerDelay / 1000) & 0xFF);
	CAN_Tx_Data[3] = ((thermalRunawayTriggerDelay / 1000) >> 8);
	CAN_Tx_Data[4] = highTemperatureAlarm_Config.faultThreshold;
	CAN_Tx_Data[5] = ((highTemperatureAlarm_Config.faultTriggerDelay / 1000) & 0xFF);
	CAN_Tx_Data[6] = ((highTemperatureAlarm_Config.faultTriggerDelay / 1000) >> 8);
	CAN_Tx_Data[7] = thermalRunawayRecoveryThreshold;

	TxHeader.Identifier = 0x1810010C;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 9********/
	CAN_Tx_Data[0] = ((int32_t)(cali_CurrentRead.CC_gain * 1000000) >> 0) & 0xFF;
	CAN_Tx_Data[1] = ((int32_t)(cali_CurrentRead.CC_gain * 1000000) >> 8) & 0xFF;
	CAN_Tx_Data[2] = ((int32_t)(cali_CurrentRead.CC_gain * 1000000) >> 16) & 0xFF;
	CAN_Tx_Data[3] = ((int32_t)(cali_CurrentRead.CC_gain * 1000000) >> 24) & 0xFF;
	CAN_Tx_Data[4] = (AFE_SCD_LookUpTable[prot_SCD.threshold] * BMS_SENS_RESISTOR_VALUE) / 10;
	CAN_Tx_Data[5] = userConfigBMS_Series;
	CAN_Tx_Data[6] = userConfigModifyCount;
	CAN_Tx_Data[7] = CRC8(CAN_Tx_Data, 7);

	TxHeader.Identifier = 0x1810010D;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 10********/
	CAN_Tx_Data[0] = (POV_FaultConfig.faultThreshold / 10) & 0xFF;
	CAN_Tx_Data[1] = ((POV_FaultConfig.faultThreshold / 10) >> 8) & 0xFF;
	CAN_Tx_Data[2] = (POV_FaultConfig.recoveryThreshold_1 / 10) & 0xFF;
	CAN_Tx_Data[3] = ((POV_FaultConfig.recoveryThreshold_1 / 10) >> 8) & 0xFF;
	CAN_Tx_Data[4] = (PUV_FaultConfig.faultThreshold / 10) & 0xFF;
	CAN_Tx_Data[5] = ((PUV_FaultConfig.faultThreshold / 10) >> 8) & 0xFF;
	CAN_Tx_Data[6] = (PUV_FaultConfig.recoveryThreshold_1 / 10) & 0xFF;
	CAN_Tx_Data[7] = ((PUV_FaultConfig.recoveryThreshold_1 / 10) >> 8) & 0xFF;

	TxHeader.Identifier = 0x1810010E;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 11********/
	CAN_Tx_Data[0] = (userConfigFeatures.cellBalancingLimitFeature << 6) | (userConfigFeatures.GPIO_AssertionFeature << 4) |
			(userConfigFeatures.DOD_ControlFeature << 2) | (userConfigFeatures.NON_CAN_ChargingFaultFeature << 0);
	CAN_Tx_Data[1] = FET.predischargeTimeout;
	CAN_Tx_Data[2] = (userConfigClientUniqNumber >> 0) & 0xFF;
	CAN_Tx_Data[3] = (userConfigClientUniqNumber >> 8) & 0xFF;
	CAN_Tx_Data[4] = (BMS_ConfigUpdateAccumulator >> 0) & 0xFF;
	CAN_Tx_Data[5] = (BMS_ConfigUpdateAccumulator >> 8) & 0xFF;
	CAN_Tx_Data[6] = (userConfigFeatures.parallelContactorFeature << 0);
	CAN_Tx_Data[7] = CRC8(CAN_Tx_Data, 7);

	TxHeader.Identifier = 0x1810010F;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 12********/
	CAN_Tx_Data[0] = ( -(prot_OCD3.threshold * BMS_USER_AMP) / 1000) & 0xFF;
	CAN_Tx_Data[1] = (( -(prot_OCD3.threshold * BMS_USER_AMP) / 1000) >> 8) & 0xFF;
	CAN_Tx_Data[2] = prot_OCD3.delay;
	CAN_Tx_Data[3] = ((prot_OCD1.threshold * BMS_SENS_RESISTOR_VALUE * 2/*unit of 2mVolt*/) & 0xFF);
	CAN_Tx_Data[4] = ((prot_OCD1.threshold * BMS_SENS_RESISTOR_VALUE * 2/*unit of 2mVolt*/) >> 8) & 0xFF;
	CAN_Tx_Data[5] = ((prot_OCC.threshold * BMS_SENS_RESISTOR_VALUE * 2/*unit of 2mVolt*/) & 0xFF);
	CAN_Tx_Data[6] = ((prot_OCC.threshold * BMS_SENS_RESISTOR_VALUE * 2/*unit of 2mVolt*/) >> 8) & 0xFF;
	CAN_Tx_Data[7] = (OCC_L1_FaultConfig.faultThreshold / 1000);

	TxHeader.Identifier = 0x18100110;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	return returnStatus;
}

int16_t charger_CAN_Communication(void)
{
	CAN_chargerSetVolatge = CAN_CHGR_DEFAULT_SET_VOLTAGE;

	if((chargerWakeUp == 0xAA) || (charger_ACK_Status == 0))
	{
		chargerConnectionStatus = 1;
	}
	else
	{
		chargerConnectionStatus = 0;
	}

#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
	/*As ESS is having 2 CAN node, in any node if we will connect the charger CAN, it should able to charge the system.
	 * So, we have allow slave & master both can control the charger protocol*/
	/*if(autoAddressNodeData.autoAddressSlaveFlag == 0)*/
	{
		if(chargerWakeUp == 0xAA)
		{
			CAN_Tx_Data[0] = ((PUV_FaultConfig.faultThreshold / 100) >> 8) & 0xFF;
			CAN_Tx_Data[1] = (PUV_FaultConfig.faultThreshold / 100) & 0xFF;
			CAN_Tx_Data[2] = ((POV_FaultConfig.faultThreshold / 100) >> 8) & 0xFF;
			CAN_Tx_Data[3] = (POV_FaultConfig.faultThreshold / 100) & 0xFF;
			if(maxChargerCurrent == 0)
			{
				CAN_Tx_Data[4] = (CAN_CHGR_DEFAULT_SET_CURRENT >> 8) & 0xFF;
				CAN_Tx_Data[5] = (CAN_CHGR_DEFAULT_SET_CURRENT & 0xFF);
			}
			else
			{
				CAN_Tx_Data[4] = ((maxChargerCurrent + 20) >> 8) & 0xFF;	/*Ex:25Amp*/
				CAN_Tx_Data[5] = ((maxChargerCurrent + 20) & 0xFF);
			}

			CAN_Tx_Data[6] = 0;	/*Reserved*/
			CAN_Tx_Data[7] = 0;	/*Reserved*/

			TxHeader.Identifier = CHGR_INIT_RESPONSE_EXTD_TX_ID;
			HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

			/*check for dirty delay to complete the CAN data transfer*/
			returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

			chargerWakeUp = 0;		/*Reset to default value*/
			charger_ACK_Status = 1; /*Reset to NACK value*/
		}

		if((charger_ACK_Status == 0) && (chargeFrameTransmitStatus == 1))
		{
			chargeFrameTransmitStatus = 0;

			CAN_Tx_Data[0] = (CAN_chargerSetVolatge >> 8) & 0xFF;
			CAN_Tx_Data[1] = (CAN_chargerSetVolatge & 0xFF);

			if((minCellVoltage <= powerShutdown.shutdownCellVoltage) ||
					((autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED) && (autoAddressNodeData.nodeSummary.minCellVoltage <= powerShutdown.shutdownCellVoltage)))
			{
				CAN_Tx_Data[2] = (20 >> 8) & 0xFF;
				CAN_Tx_Data[3] = (20 & 0xFF);
			}
			else
			{
	#if (CC_CV_LOOP_FEATURE == FEATURE_ENABLE)
				if(charger_CV_SetCurrent < 30)
				{
					CAN_Tx_Data[2] = (30 >> 8) & 0xFF;
					CAN_Tx_Data[3] = (30 & 0xFF);
				}
				else
				{
					CAN_Tx_Data[2] = (charger_CV_SetCurrent >> 8) & 0xFF;
					CAN_Tx_Data[3] = (charger_CV_SetCurrent & 0xFF);
				}
	#else
				CAN_Tx_Data[2] = (maxChargerCurrent >> 8) & 0xFF;
				CAN_Tx_Data[3] = (maxChargerCurrent & 0xFF);
	#endif /*CC_CV_LOOP_FEATURE*/
			}

			CAN_Tx_Data[4] = 0;
			CAN_Tx_Data[5] = ((chargeTerminationStatus == 1) && (autoAddressNodeData.nodeSummary.chargeTerminationSummary == 1)) ? 2 : (!(BQ_ReedBack_CHGFET_Status  || PCHG_Control_Data.PCHGFET_AllowFlag || autoAddressNodeData.nodeSummary.CMOS_FlagSummary));
			CAN_Tx_Data[6] = (0 << 1) | ((BQ_ReedBack_CHGFET_Status || PCHG_Control_Data.PCHGFET_AllowFlag || autoAddressNodeData.nodeSummary.CMOS_FlagSummary) << 0);
			CAN_Tx_Data[7] = ((BQ_Faults.SUV_PF || autoAddressNodeData.nodeSummary.faults.SUV_PF) << 7) | ((BQ_Faults.SCD_Fault || autoAddressNodeData.nodeSummary.faults.SCD_Fault) << 6) |
					((BQ_Faults.OCD_Fault && autoAddressNodeData.nodeSummary.faults.OCD_Fault) << 5) | ((BQ_Faults.OCC_Fault && autoAddressNodeData.nodeSummary.faults.OCC_Fault) << 4) |
					/*(BQ_Faults.PUV_Fault << 3) | (BQ_Faults.POV_Fault << 2) |*/
					((BQ_Faults.UTC_Fault && autoAddressNodeData.nodeSummary.faults.UTC_Fault) << 1) | ((BQ_Faults.OTC_Fault && autoAddressNodeData.nodeSummary.faults.OTC_Fault) << 0);

			TxHeader.Identifier = CHGR_REPEATED_DATA_EXTD_TX_ID;
			HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

			/*check for dirty delay to complete the CAN data transfer*/
			returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);
		}
	}
#else
	if(chargerWakeUp == 0xAA)
	{
		CAN_Tx_Data[0] = (((PUV_FaultConfig.faultThreshold - 500) / 100) >> 8) & 0xFF;
		CAN_Tx_Data[1] = ((PUV_FaultConfig.faultThreshold - 500) / 100) & 0xFF;
		CAN_Tx_Data[2] = (((POV_FaultConfig.faultThreshold + 1000) / 100) >> 8) & 0xFF;
		CAN_Tx_Data[3] = ((POV_FaultConfig.faultThreshold + 1000) / 100) & 0xFF;
		if(maxChargerCurrent == 0)
		{
			CAN_Tx_Data[4] = (CAN_CHGR_DEFAULT_SET_CURRENT >> 8) & 0xFF;
			CAN_Tx_Data[5] = (CAN_CHGR_DEFAULT_SET_CURRENT & 0xFF);
		}
		else
		{
			CAN_Tx_Data[4] = ((maxChargerCurrent + 20) >> 8) & 0xFF;	/*Ex:25Amp*/
			CAN_Tx_Data[5] = ((maxChargerCurrent + 20) & 0xFF);
		}

		CAN_Tx_Data[6] = 0;	/*Reserved*/
		CAN_Tx_Data[7] = 0;	/*Reserved*/

		TxHeader.Identifier = CHGR_INIT_RESPONSE_EXTD_TX_ID;
		HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

		/*check for dirty delay to complete the CAN data transfer*/
		returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

		chargerWakeUp = 0;		/*Reset to default value*/
		charger_ACK_Status = 1; /*Reset to NACK value*/
	}

	if((charger_ACK_Status == 0) && (chargeFrameTransmitStatus == 1))
	{
		chargeFrameTransmitStatus = 0;

		CAN_Tx_Data[0] = (CAN_chargerSetVolatge >> 8) & 0xFF;
		CAN_Tx_Data[1] = (CAN_chargerSetVolatge & 0xFF);

		if(minCellVoltage <= powerShutdown.shutdownCellVoltage)
		{
			CAN_Tx_Data[2] = (20 >> 8) & 0xFF;
			CAN_Tx_Data[3] = (20 & 0xFF);
		}
		else
		{
#if (CC_CV_LOOP_FEATURE == FEATURE_ENABLE)
			if(charger_CV_SetCurrent < 30)
			{
				CAN_Tx_Data[2] = (30 >> 8) & 0xFF;
				CAN_Tx_Data[3] = (30 & 0xFF);
			}
			else
			{
				CAN_Tx_Data[2] = (charger_CV_SetCurrent >> 8) & 0xFF;
				CAN_Tx_Data[3] = (charger_CV_SetCurrent & 0xFF);
			}
#else
			CAN_Tx_Data[2] = (maxChargerCurrent >> 8) & 0xFF;
			CAN_Tx_Data[3] = (maxChargerCurrent & 0xFF);
#endif /*CC_CV_LOOP_FEATURE*/
		}

		CAN_Tx_Data[4] = 0;
		CAN_Tx_Data[5] = (chargeTerminationStatus == 1) ? 2 : (!(BQ_ReedBack_CHGFET_Status || PCHG_Control_Data.PCHGFET_AllowFlag));
		CAN_Tx_Data[6] = (0 << 1) | ((BQ_ReedBack_CHGFET_Status || PCHG_Control_Data.PCHGFET_AllowFlag) << 0);
		CAN_Tx_Data[7] = (BQ_Faults.SUV_PF << 7) | (BQ_Faults.SCD_Fault << 6) | (BQ_Faults.OCD_Fault << 5) | /*(BQ_Faults.OCC_Fault << 4) | (BQ_Faults.PUV_Fault << 3) | (BQ_Faults.POV_Fault << 2) |*/ (BQ_Faults.UTC_Fault << 1) | (BQ_Faults.OTC_Fault << 0);

		TxHeader.Identifier = CHGR_REPEATED_DATA_EXTD_TX_ID;
		HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

		/*check for dirty delay to complete the CAN data transfer*/
		returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);
	}
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/
	return returnStatus;
}

/*******************Auto Addressing Section Start********************/
static int16_t send_Slave_BMS_BroadcastMessageThrough_CAN(void)
{
	CAN_TransmitBase_ID = EXTD_TX_ID;

	/*Frame 0 is obsoleted*/
	/********Frame 1********/
	CAN_Tx_Data[0] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].BMS_SerialNumber & 0xFF);
	CAN_Tx_Data[1] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].BMS_SerialNumber >> 8) & 0xff;
	CAN_Tx_Data[2] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].BMS_SerialNumber >> 16) & 0xff;
	CAN_Tx_Data[3] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].BMS_SerialNumber >> 24) & 0xff;
	CAN_Tx_Data[4] = 0;
	CAN_Tx_Data[5] = 0;
	CAN_Tx_Data[6] = 0;
	CAN_Tx_Data[7] = 0;

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0);			/*Extended transmit ID : 0x1801A1F0 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 2********/
	CAN_Tx_Data[0] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].restartCount & 0xFF);
	CAN_Tx_Data[1] = ((autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].restartCount >> 8) & 0xFF);
	CAN_Tx_Data[2] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].BMS_Uptime & 0xFF);
	CAN_Tx_Data[3] = ((autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].BMS_Uptime >> 8) & 0xFF);
	CAN_Tx_Data[4] = ((autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].BMS_Uptime >> 16) & 0xFF);
	CAN_Tx_Data[5] = ((autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].BMS_Uptime >> 24) & 0xFF);
	CAN_Tx_Data[6] = 0;	/*Reserved*/
	CAN_Tx_Data[7] = 0;	/*Reserved*/

	TxHeader.Identifier = (CAN_TransmitBase_ID + 1);			/*Extended transmit ID : 0x1801A1F1 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 3********/
	CAN_Tx_Data[0] = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].availableCapacity));
	CAN_Tx_Data[1] = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].availableCapacity) + 1 );
	CAN_Tx_Data[2] = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].availableCapacity) + 2 );
	CAN_Tx_Data[3] = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].availableCapacity) + 3 );
	CAN_Tx_Data[4] = (cellVoltageAndCurrent.PACK_PinVoltage / 10) & 0xff;
	CAN_Tx_Data[5] = ((cellVoltageAndCurrent.PACK_PinVoltage / 10) >> 8) & 0xff;
	CAN_Tx_Data[6] = 0;
	CAN_Tx_Data[7] = 0;

	TxHeader.Identifier = (CAN_TransmitBase_ID + 2);			/*Extended transmit ID : 0x1801A1F2 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 4********/
	CAN_Tx_Data[0]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[0]));
	CAN_Tx_Data[1]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[0]) + 1 );
	CAN_Tx_Data[2]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[1]));
	CAN_Tx_Data[3]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[1]) + 1 );
	CAN_Tx_Data[4]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[2]));
	CAN_Tx_Data[5]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[2]) + 1 );
	CAN_Tx_Data[6]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[3]));
	CAN_Tx_Data[7]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[3]) + 1 );

	TxHeader.Identifier = (CAN_TransmitBase_ID + 3);			/*Extended transmit ID : 0x1801A1F3 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 5********/
	CAN_Tx_Data[0]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[4]));
	CAN_Tx_Data[1]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[4]) + 1 );
	CAN_Tx_Data[2]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[5]));
	CAN_Tx_Data[3]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[5]) + 1 );
	CAN_Tx_Data[4]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[6]));
	CAN_Tx_Data[5]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[6]) + 1 );
	CAN_Tx_Data[6]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[7]));
	CAN_Tx_Data[7]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[7]) + 1 );

	TxHeader.Identifier = (CAN_TransmitBase_ID + 4);			/*Extended transmit ID : 0x1801A1F4 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 6********/
	CAN_Tx_Data[0]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[8]));
	CAN_Tx_Data[1]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[8]) + 1 );
	CAN_Tx_Data[2]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[9]));
	CAN_Tx_Data[3]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[9]) + 1 );
	CAN_Tx_Data[4]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[10]));
	CAN_Tx_Data[5]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[10]) + 1 );
	CAN_Tx_Data[6]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[11]));
	CAN_Tx_Data[7]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[11]) + 1 );

	TxHeader.Identifier = (CAN_TransmitBase_ID + 5);			/*Extended transmit ID : 0x1801A1F5 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 7********/
	CAN_Tx_Data[0]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[12]));
	CAN_Tx_Data[1]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[12]) + 1 );
	CAN_Tx_Data[2]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[13]));
	CAN_Tx_Data[3]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[13]) + 1 );
	CAN_Tx_Data[4]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[14]));
	CAN_Tx_Data[5]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[14]) + 1 );
	CAN_Tx_Data[6]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[15]));
	CAN_Tx_Data[7]  = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellVoltages[15]) + 1 );

	TxHeader.Identifier = (CAN_TransmitBase_ID + 6);			/*Extended transmit ID : 0x1801A1F6 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 8********/
	CAN_Tx_Data[0] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].BAT_Voltage / 10) & 0xff;
	CAN_Tx_Data[1] = ((autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].BAT_Voltage / 10) >> 8) & 0xff;
	CAN_Tx_Data[2] = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].current));
	CAN_Tx_Data[3] = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].current) + 1 );
	CAN_Tx_Data[4] = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].current) + 2 );
	CAN_Tx_Data[5] = *( (char *)( &autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].current) + 3 );
	CAN_Tx_Data[6] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].thermalRunawayFlag;
	CAN_Tx_Data[7] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].highTemperatureFlag;

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0xC);			/*Extended transmit ID : 0x1801A1FC */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 9********/
	CAN_Tx_Data[0] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].maxCellVoltage & 0xFF);
	CAN_Tx_Data[1] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].maxCellVoltage >> 8);
	CAN_Tx_Data[2] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].minCellVoltage & 0xFF);
	CAN_Tx_Data[3] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].minCellVoltage >> 8);
	CAN_Tx_Data[4] = ((autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].maxCellVoltage - autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].minCellVoltage) & 0xFF);
	CAN_Tx_Data[5] = ((autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].maxCellVoltage - autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].minCellVoltage) >> 8);
	CAN_Tx_Data[6] = ((int16_t)autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].averageCellVoltage & 0xFF);
	CAN_Tx_Data[7] = ((int16_t)autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].averageCellVoltage >> 8);

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0xD);			/*Extended transmit ID : 0x1801A1FD */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 10********/
	CAN_Tx_Data[0] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].SD_CardFlag;
	CAN_Tx_Data[1] = 0;
	CAN_Tx_Data[2] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].balancingFlag & 0xFF); 			/*C0 to C7*/
	CAN_Tx_Data[3] = ((autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].balancingFlag >> 8) & 0xFF); 	/*C8 to C16*/
	CAN_Tx_Data[4] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].SOC;
	CAN_Tx_Data[5] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].SOH;
	CAN_Tx_Data[6] = (((autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cycleCount >= 65535) ? 65535 : autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cycleCount) & 0xFF);
	CAN_Tx_Data[7] = (((autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cycleCount >= 65535) ? 65535 : autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cycleCount) >> 0x8);

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0xE);			/*Extended transmit ID : 0x1801A1FE */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 11********/
	CAN_Tx_Data[0] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].ignitionKeyStatus;
	CAN_Tx_Data[1] = ((autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].current > DISCHARGE_CURRENT_THRESHOLD ) && (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].current < CHARGE_CURRENT_THRESHOLD)) ?
			0x00 : ((autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].current <= DISCHARGE_CURRENT_THRESHOLD ) ? 0x01 : 0x02);
	CAN_Tx_Data[2] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].systemState;
	CAN_Tx_Data[3] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].chargeTerminationStatus;
	CAN_Tx_Data[4] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellBalancingTimeout;
	CAN_Tx_Data[5] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].sleepStatus;
	CAN_Tx_Data[6] = 0;	/*Reserved for hand break*/
	CAN_Tx_Data[7] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].chargeDetectStatus;

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0xF);			/*Extended transmit ID : 0x1801A1FF */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 12********/
	CAN_Tx_Data[0] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellTemperatureSensor[0];
	CAN_Tx_Data[1] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellTemperatureSensor[1];
	CAN_Tx_Data[2] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellTemperatureSensor[2];
	CAN_Tx_Data[3] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellTemperatureSensor[3];
	CAN_Tx_Data[4] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellTemperatureSensor[4];
	CAN_Tx_Data[5] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].cellTemperatureSensor[5];
	CAN_Tx_Data[6] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].AFE_Temperature;
	CAN_Tx_Data[7] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].MOSFET_Temperature;

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0x10);			/*Extended transmit ID : 0x1801A200 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 13********/
	CAN_Tx_Data[0] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].CMOS_Status;
	CAN_Tx_Data[1] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].DMOS_Status;
	CAN_Tx_Data[2] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].safetyFaultStatus;
	CAN_Tx_Data[3] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].permanentFaultStatus;
	CAN_Tx_Data[4] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].safetyFaultBits >> 0) & 0xFF;
	CAN_Tx_Data[5] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].safetyFaultBits >> 8) & 0xFF;
	CAN_Tx_Data[6] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].permanentFaultBits >> 0) & 0xFF;
	CAN_Tx_Data[7] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].permanentFaultBits >> 8) & 0xFF;
	TxHeader.Identifier = (CAN_TransmitBase_ID + 0x11);			/*Extended transmit ID : 0x1801A201*/
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 14********/
	CAN_Tx_Data[0] = (BMS_HW_VERSION & 0xFF);
	CAN_Tx_Data[1] = (BMS_HW_VERSION >> 8);
	CAN_Tx_Data[2] = (BMS_SW_VERSION_MAJOR & 0xFF);
	CAN_Tx_Data[3] = (BMS_SW_VERSION_MAJOR >> 8);
	CAN_Tx_Data[4] = BMS_SW_VERSION_MINOR;
	CAN_Tx_Data[5] = BMS_SW_VERSION_PATCH;
	CAN_Tx_Data[6] = BMS_SW_VERSION_FEATURE;
	CAN_Tx_Data[7] = USER_COMMAND_BMS_ADDRESS;

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0x12);			/*Extended transmit ID : 0x1801A202 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 15********/
	CAN_Tx_Data[0] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].CV_Client_ID & 0xFF);
	CAN_Tx_Data[1] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].CV_Client_ID >> 8);
	CAN_Tx_Data[2] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].CV_Series;
	CAN_Tx_Data[3] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].CV_Updates & 0xFF);
	CAN_Tx_Data[4] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].CV_Updates >> 8);
	CAN_Tx_Data[5] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].CV_ConfigModifyCount;
	CAN_Tx_Data[6] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].CV_MinorUpdates;
	CAN_Tx_Data[7] = 0;

	TxHeader.Identifier = (CAN_TransmitBase_ID + 0x13);			/*Extended transmit ID : 0x1801A203 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);



	return returnStatus;
}

void ESS_Slave_SummaryInfo()
{
	/********Frame 1********/
	CAN_Tx_Data[0] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].dutyLimitFlag << 1) | (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].PCHGFET_AllowFlag << 0);
	CAN_Tx_Data[1] = 0;
	CAN_Tx_Data[2] = 0;
	CAN_Tx_Data[3] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].PCHG_StateHoldAccumulator >> 0) & 0xff;
	CAN_Tx_Data[4] = (autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].PCHG_StateHoldAccumulator >> 8) & 0xff;
	CAN_Tx_Data[5] = (precharge_PI_Data.signalSetValue >> 0) & 0xff;
	CAN_Tx_Data[6] = (precharge_PI_Data.signalSetValue >> 8) & 0xff;
	CAN_Tx_Data[7] = autoAddressUnassigned_Rx_Data.nodeData[slaveDataSamplingIndex].PCHG_DutyCycle;

	TxHeader.Identifier = 0x1801094A;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);
	HAL_Delay(1);
}

void ESS_SummaryInfo()
{
	/********Frame 1********/
	CAN_Tx_Data[0] = (PCHG_DutyLimitData.dutyLimitFlag << 1) | (PCHG_Control_Data.PCHGFET_AllowFlag << 0);
	CAN_Tx_Data[1] = (PCHG_Control_Data.PCHG_DutyCycle >> 0) & 0xff;
	CAN_Tx_Data[2] = (PCHG_Control_Data.PCHG_DutyCycle >> 8) & 0xff;
	CAN_Tx_Data[3] = ((PCHG_Control_Data.PCHG_StateHoldAccumulator / 1000) >> 0) & 0xff;
	CAN_Tx_Data[4] = ((PCHG_Control_Data.PCHG_StateHoldAccumulator / 1000) >> 8) & 0xff;
	CAN_Tx_Data[5] = (precharge_PI_Data.signalSetValue >> 0) & 0xff;
	CAN_Tx_Data[6] = (precharge_PI_Data.signalSetValue >> 8) & 0xff;
	CAN_Tx_Data[7] = (PCHG_Control_Data.PCHG_DutyCycle * 100) / (400 - 1);	/*In %*/

	TxHeader.Identifier = 0x1801094A;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);
	HAL_Delay(1);
}

#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
/*wait for the transfer complete, using dirty delay*/
int16_t check_CAN_2_StatusUsingDirtydelay(uint32_t loopCounts, uint32_t waitCounts)
{
	/*check transfer status using dirty delay*/
	for(CAN_StatusCheckCounter = 0; CAN_StatusCheckCounter < loopCounts; CAN_StatusCheckCounter++)
	{
		CAN_TransferStatus =  HAL_FDCAN_IsTxBufferMessagePending(HAL_CAN_2, FDCAN_TX_BUFFER0);

		if(CAN_TransferStatus == 0 )
		{
			break;
		}

		for(volatile uint32_t delayCounter = 0; delayCounter < waitCounts; delayCounter++)
		{
			;
		}
	}

	return CAN_TransferStatus;
}

void send_HV_MasterDataToSlave(uint8_t slaveNode_ID, uint8_t broadcastFlag, uint8_t signalControl)
{
	CAN_Tx_Data[0] = (CAN_Based_ShutdownCommandFlag << 2) | (broadcastFlag << 0);
	CAN_Tx_Data[1] = (chargerDetectionFlag << 2) | (IgnitionKeyStatus << 1) | (signalControl << 0);
	CAN_Tx_Data[2] = 0;
	CAN_Tx_Data[3] = 0;
	CAN_Tx_Data[4] = slaveNode_ID;
	CAN_Tx_Data[5] = 1;
	CAN_Tx_Data[6] = 0;
	CAN_Tx_Data[7] = 0;

	TxHeader_2.Identifier = 0x18010B79;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);
}

void parallel_BMS_Info()
{
	/********Frame 1********/
	CAN_Tx_Data[0] = (autoAddressNodeData.nodeSummary.average_BAT_Voltge / 10) & 0xff;
	CAN_Tx_Data[1] = ((autoAddressNodeData.nodeSummary.average_BAT_Voltge / 10) >> 8) & 0xff;
	CAN_Tx_Data[2] = (autoAddressNodeData.nodeSummary.sum_BAT_Current >> 0) & 0xff;
	CAN_Tx_Data[3] = (autoAddressNodeData.nodeSummary.sum_BAT_Current >> 8) & 0xff;
	CAN_Tx_Data[4] = (autoAddressNodeData.nodeSummary.sum_BAT_Current >> 16) & 0xff;
	CAN_Tx_Data[5] = (autoAddressNodeData.nodeSummary.sum_BAT_Current >> 24) & 0xff;
	CAN_Tx_Data[6] = autoAddressNodeData.nodeSummary.average_SOC;
	CAN_Tx_Data[7] = (((BQ_ReedBack_DSGFET_Status | autoAddressNodeData.nodeSummary.DMOS_FlagSummary) << 1) | ((BQ_ReedBack_CHGFET_Status | autoAddressNodeData.nodeSummary.CMOS_FlagSummary) << 0));

	TxHeader.Identifier = 0x18010749;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);
	HAL_Delay(1);

	/********Frame 2********/
	CAN_Tx_Data[0] = (autoAddressNodeData.nodeSummary.averageCapacity >> 0) & 0xff;
	CAN_Tx_Data[1] = (autoAddressNodeData.nodeSummary.averageCapacity >> 8) & 0xff;
	CAN_Tx_Data[2] = (autoAddressNodeData.nodeSummary.averageCapacity >> 16) & 0xff;
	CAN_Tx_Data[3] = (autoAddressNodeData.nodeSummary.averageCapacity >> 24) & 0xff;
	CAN_Tx_Data[4] = (autoAddressNodeData.overloadNodeFlag << 5) | (autoAddressNodeData.IdenticalNodeFlag << 4) | (autoAddressNodeData.autoAddressSlaveFlag << 3) |
						(autoAddressNodeData.masterNodeFlag << 2) | (autoAddressNodeData.autoAddressingState << 0);
	CAN_Tx_Data[5] = autoAddressUnassigned_Rx_Data.nodeCount + 1;
	CAN_Tx_Data[6] = autoAddressNodeData.autoAddress_ID;
	CAN_Tx_Data[7] = 0;

	TxHeader.Identifier = 0x18010849;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);
	HAL_Delay(1);

	/********Frame 3********/
	if(autoAddressNodeData.nodeSummary.maxCellVoltage > maxCellVoltage)
	{
		CAN_Tx_Data[0] = (autoAddressNodeData.nodeSummary.maxCellVoltage >> 0) & 0xff;
		CAN_Tx_Data[1] = (autoAddressNodeData.nodeSummary.maxCellVoltage >> 8) & 0xff;
	}
	else
	{
		CAN_Tx_Data[0] = (maxCellVoltage >> 0) & 0xff;
		CAN_Tx_Data[1] = (maxCellVoltage >> 8) & 0xff;
	}

	if((autoAddressNodeData.nodeSummary.minCellVoltage < minCellVoltage) && (autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED))
	{
		CAN_Tx_Data[2] = (autoAddressNodeData.nodeSummary.minCellVoltage >> 0) & 0xff;
		CAN_Tx_Data[3] = (autoAddressNodeData.nodeSummary.minCellVoltage >> 8) & 0xff;
	}
	else
	{
		CAN_Tx_Data[2] = (minCellVoltage >> 0) & 0xff;
		CAN_Tx_Data[3] = (minCellVoltage >> 8) & 0xff;
	}

	if(autoAddressNodeData.nodeSummary.maxCellTemperature > maxCellTemperature)
	{
		CAN_Tx_Data[4] = autoAddressNodeData.nodeSummary.maxCellTemperature;
	}
	else
	{
		CAN_Tx_Data[4] = maxCellTemperature;
	}

	if((autoAddressNodeData.nodeSummary.minCellTemperature < minCellTemperature) && (autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED))
	{
		CAN_Tx_Data[5] = autoAddressNodeData.nodeSummary.minCellTemperature;
	}
	else
	{
		CAN_Tx_Data[5] = minCellTemperature;
	}

	if(autoAddressNodeData.nodeSummary.max_AFE_Temperature > temperatureInCelsius.BQ_InternalTemp)
	{
		CAN_Tx_Data[6] = autoAddressNodeData.nodeSummary.max_AFE_Temperature;
	}
	else
	{
		CAN_Tx_Data[6] = temperatureInCelsius.BQ_InternalTemp;
	}

	if(autoAddressNodeData.nodeSummary.max_MOSFET_Temperature > temperatureInCelsius.controller_TS4_Temp)
	{
		CAN_Tx_Data[7] = autoAddressNodeData.nodeSummary.max_MOSFET_Temperature;
	}
	else
	{
		CAN_Tx_Data[7] = temperatureInCelsius.controller_TS4_Temp;
	}

	TxHeader.Identifier = 0x18010949;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&TxHeader, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);
	HAL_Delay(1);
}

void sendSlaveMonitoringdata()
{
	/*Frame 5*/
	CAN_Tx_Data[0]  = *( (char *)( &serialPrintCellVoltages[0]));
	CAN_Tx_Data[1]  = *( (char *)( &serialPrintCellVoltages[0]) + 1 );
	CAN_Tx_Data[2]  = *( (char *)( &serialPrintCellVoltages[1]));
	CAN_Tx_Data[3]  = *( (char *)( &serialPrintCellVoltages[1]) + 1 );
	CAN_Tx_Data[4]  = *( (char *)( &serialPrintCellVoltages[2]));
	CAN_Tx_Data[5]  = *( (char *)( &serialPrintCellVoltages[2]) + 1 );
	CAN_Tx_Data[6]  = *( (char *)( &serialPrintCellVoltages[3]));
	CAN_Tx_Data[7]  = *( (char *)( &serialPrintCellVoltages[3]) + 1 );

	TxHeader_2.Identifier = (CAN_TransmitBase_ID + 4);			/*Extended transmit ID : 0x1801A2F4*/
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/*Frame 6*/
	CAN_Tx_Data[0]  = *( (char *)( &serialPrintCellVoltages[4]));
	CAN_Tx_Data[1]  = *( (char *)( &serialPrintCellVoltages[4]) + 1 );
	CAN_Tx_Data[2]  = *( (char *)( &serialPrintCellVoltages[5]));
	CAN_Tx_Data[3]  = *( (char *)( &serialPrintCellVoltages[5]) + 1 );
	CAN_Tx_Data[4]  = *( (char *)( &serialPrintCellVoltages[6]));
	CAN_Tx_Data[5]  = *( (char *)( &serialPrintCellVoltages[6]) + 1 );
	CAN_Tx_Data[6]  = *( (char *)( &serialPrintCellVoltages[7]));
	CAN_Tx_Data[7]  = *( (char *)( &serialPrintCellVoltages[7]) + 1 );

	TxHeader_2.Identifier = (CAN_TransmitBase_ID + 5);			/*Extended transmit ID : 0x1801A2F5*/
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/*Frame 7*/
	CAN_Tx_Data[0]  = *( (char *)( &serialPrintCellVoltages[8]));
	CAN_Tx_Data[1]  = *( (char *)( &serialPrintCellVoltages[8]) + 1 );
	CAN_Tx_Data[2]  = *( (char *)( &serialPrintCellVoltages[9]));
	CAN_Tx_Data[3]  = *( (char *)( &serialPrintCellVoltages[9]) + 1 );
	CAN_Tx_Data[4]  = *( (char *)( &serialPrintCellVoltages[10]));
	CAN_Tx_Data[5]  = *( (char *)( &serialPrintCellVoltages[10]) + 1 );
	CAN_Tx_Data[6]  = *( (char *)( &serialPrintCellVoltages[11]));
	CAN_Tx_Data[7]  = *( (char *)( &serialPrintCellVoltages[11]) + 1 );

	TxHeader_2.Identifier = (CAN_TransmitBase_ID + 6);			/*Extended transmit ID : 0x1801A2F6*/
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/*Frame 8*/
	CAN_Tx_Data[0]  = *( (char *)( &serialPrintCellVoltages[12]));
	CAN_Tx_Data[1]  = *( (char *)( &serialPrintCellVoltages[12]) + 1 );
	CAN_Tx_Data[2]  = *( (char *)( &serialPrintCellVoltages[13]));
	CAN_Tx_Data[3]  = *( (char *)( &serialPrintCellVoltages[13]) + 1 );
	CAN_Tx_Data[4]  = *( (char *)( &serialPrintCellVoltages[14]));
	CAN_Tx_Data[5]  = *( (char *)( &serialPrintCellVoltages[14]) + 1 );
	CAN_Tx_Data[6]  = *( (char *)( &serialPrintCellVoltages[15]));
	CAN_Tx_Data[7]  = *( (char *)( &serialPrintCellVoltages[15]) + 1 );

	TxHeader_2.Identifier = (CAN_TransmitBase_ID + 7);			/*Extended transmit ID : 0x1801A2F7*/
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/*Frame 9*/
	CAN_Tx_Data[0] = temperatureInCelsius.BQ_CFETOFF_Temp;
	CAN_Tx_Data[1] = temperatureInCelsius.BQ_HDQ_Temp;
	CAN_Tx_Data[2] = temperatureInCelsius.BQ_TS3_Temp;
	CAN_Tx_Data[3] = temperatureInCelsius.controller_TS1_Temp;
	CAN_Tx_Data[4] = temperatureInCelsius.controller_TS2_Temp;
	CAN_Tx_Data[5] = temperatureInCelsius.controller_TS3_Temp;
	CAN_Tx_Data[6] = ((serialPrintBalanceStatus >> 0) & 0xFF); 	/*C1 to C8*/
	CAN_Tx_Data[7] = ((serialPrintBalanceStatus >> 8) & 0xFF); 	/*C9 to C16*/

	TxHeader_2.Identifier = (CAN_TransmitBase_ID + 8);			/*Extended transmit ID : 0x1801A2F8*/
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/*Frame 10*/
	CAN_Tx_Data[0] = (CLIENT_UNQ_NUMBER & 0xFF);
	CAN_Tx_Data[1] = (CLIENT_UNQ_NUMBER >> 8);
	CAN_Tx_Data[2] = BMS_SERIES;
	CAN_Tx_Data[3] = (BMS_SOFTWARE_UPDATE & 0xFF);
	CAN_Tx_Data[4] = (BMS_SOFTWARE_UPDATE >> 8);
	CAN_Tx_Data[5] = BMS_CONFIG_MODIFY_COUNT;
	CAN_Tx_Data[6] = BMS_FIRMWARE_MINOR_UPDATE;
	CAN_Tx_Data[7] = TOTAL_NUMBER_OF_USED_CELL;

	TxHeader_2.Identifier = (CAN_TransmitBase_ID + 9);			/*Extended transmit ID : 0x1801A2F9*/
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/*Frame 11*/
	CAN_Tx_Data[0] = (BMS_RestartCounter & 0xFF);
	CAN_Tx_Data[1] = ((BMS_RestartCounter >> 8) & 0xFF);
	CAN_Tx_Data[2] = (RTC_TimeAccumulator & 0xFF);
	CAN_Tx_Data[3] = ((RTC_TimeAccumulator >> 8) & 0xFF);
	CAN_Tx_Data[4] = ((RTC_TimeAccumulator >> 16) & 0xFF);
	CAN_Tx_Data[5] = ((RTC_TimeAccumulator >> 24) & 0xFF);
	CAN_Tx_Data[6] = ((averageCellVoltage >> 0) & 0xFF);
	CAN_Tx_Data[7] = ((averageCellVoltage >> 8) & 0xFF);

	TxHeader_2.Identifier = (CAN_TransmitBase_ID + 0xA);			/*Extended transmit ID : 0x1801A2FA*/
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/*Frame 12*/
	CAN_Tx_Data[0] = (((BMS_CycleCount >= 65535) ? 65535 : BMS_CycleCount) & 0xFF);
	CAN_Tx_Data[1] = (((BMS_CycleCount >= 65535) ? 65535 : BMS_CycleCount) >> 0x8);
	CAN_Tx_Data[2] = (BMS_PresentStateStatus.presentStateStatus << 4) | (read_BQ_SleepStateStatus << 3) | (BMS_PresentStateStatus.idleBalancingTimeoutStatus << 2) |
						(PCHG_DutyLimitData.dutyLimitFlag << 1) | (PCHG_Control_Data.PCHGFET_AllowFlag << 0);
	CAN_Tx_Data[3] = (PCHG_Control_Data.PCHG_DutyCycle * 100) / (400 - 1);	/*In %*/
	CAN_Tx_Data[4] = ((PCHG_Control_Data.PCHG_StateHoldAccumulator / 1000) >> 0) & 0xff;
	CAN_Tx_Data[5] = ((PCHG_Control_Data.PCHG_StateHoldAccumulator / 1000) >> 8) & 0xff;
	CAN_Tx_Data[6] = 100 - SOH_DropPercentage;
	CAN_Tx_Data[7] = 0;

	TxHeader_2.Identifier = (CAN_TransmitBase_ID + 0xB);			/*Extended transmit ID : 0x1801A2FB*/
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);
}

int16_t send_BMS_ParallelDataThrough_CAN(void)
{
#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
	if(autoAddressNodeData.autoAddressSlaveFlag == 1)
	{
		CAN_TransmitBase_ID = (0x180002F0 | (autoAddressNodeData.autoAddress_ID << 12));
	}
	else
	{
		CAN_TransmitBase_ID = 0x1801A2F0;
	}
#else
	CAN_TransmitBase_ID = EXTD_TX_ID;
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/

	/********Frame 1********/
	if(highVolt_BMS_SerialNumber != 0)
	{
		CAN_Tx_Data[0] = (highVolt_BMS_SerialNumber & 0xFF);
		CAN_Tx_Data[1] = (highVolt_BMS_SerialNumber >> 8) & 0xff;
		CAN_Tx_Data[2] = (highVolt_BMS_SerialNumber >> 16) & 0xff;
		CAN_Tx_Data[3] = (highVolt_BMS_SerialNumber >> 24) & 0xff;
	}
	else
	{
		CAN_Tx_Data[0] = (user_BMS_SerialNumber & 0xFF);
		CAN_Tx_Data[1] = (user_BMS_SerialNumber >> 8) & 0xff;
		CAN_Tx_Data[2] = (user_BMS_SerialNumber >> 16) & 0xff;
		CAN_Tx_Data[3] = (user_BMS_SerialNumber >> 24) & 0xff;
	}
	CAN_Tx_Data[4] = (controllerAccumulatedCharge & 0xFF);
	CAN_Tx_Data[5] = ((controllerAccumulatedCharge >> 8) & 0xFF);
	CAN_Tx_Data[6] = ((controllerAccumulatedCharge >> 16) & 0xFF);
	CAN_Tx_Data[7] = ((controllerAccumulatedCharge >> 24) & 0xFF);

	TxHeader_2.Identifier = (CAN_TransmitBase_ID + 0);			/*Extended transmit ID : 0x1801A2F0 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 2********/
	CAN_Tx_Data[0] = (cellVoltageAndCurrent.stackVoltage / 10) & 0xff;
	CAN_Tx_Data[1] = ((cellVoltageAndCurrent.stackVoltage / 10) >> 8) & 0xff;
	CAN_Tx_Data[2] = *( (char *)( &cellVoltageAndCurrent.CC2_Current));
	CAN_Tx_Data[3] = *( (char *)( &cellVoltageAndCurrent.CC2_Current) + 1 );
	CAN_Tx_Data[4] = *( (char *)( &cellVoltageAndCurrent.CC2_Current) + 2 );
	CAN_Tx_Data[5] = *( (char *)( &cellVoltageAndCurrent.CC2_Current) + 3 );
	CAN_Tx_Data[6] = 0;
	CAN_Tx_Data[7] = (uint8_t)(SOC_ChargePercentage & 0xFF);

	TxHeader_2.Identifier = (CAN_TransmitBase_ID + 1);			/*Extended transmit ID : 0x1801A2F1 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 3********/
	CAN_Tx_Data[0] = (maxCellVoltage & 0xFF);
	CAN_Tx_Data[1] = (maxCellVoltage >> 8);

	/*If @minCellVoltage is negative value then send 0*/
	if(minCellVoltage < 0)
	{
		CAN_Tx_Data[2] = 0;
		CAN_Tx_Data[3] = 0;
	}
	else
	{
		CAN_Tx_Data[2] = (minCellVoltage & 0xFF);
		CAN_Tx_Data[3] = (minCellVoltage >> 8);
	}

	CAN_Tx_Data[4] = maxCellTemperature;
	CAN_Tx_Data[5] = minCellTemperature;
	CAN_Tx_Data[6] = temperatureInCelsius.BQ_InternalTemp;
	CAN_Tx_Data[7] = temperatureInCelsius.controller_TS4_Temp;

	TxHeader_2.Identifier = (CAN_TransmitBase_ID + 2);			/*Extended transmit ID : 0x1801A2F2 */
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	/********Frame 4********/
	CAN_Tx_Data[0] = (config_File.SD_CardStatus << 5) | (chargeTerminationStatus << 4) | (chargerDetectionFlag << 3) | (IgnitionKeyStatus << 2) | (BQ_ReedBack_DSGFET_Status << 1) | (BQ_ReedBack_CHGFET_Status << 0);
	CAN_Tx_Data[1] = 0;
	CAN_Tx_Data[2] = 0;
	CAN_Tx_Data[3] = (BQ_Faults.PermanentFail << 3) | (BQ_Faults.SafetyStatus << 2) | (highTemperatureAlarmStatus << 1) | (thermalRunawayStatus << 0);
	CAN_Tx_Data[4] = ((BQ_Faults.OTC_Fault << 7) | (BQ_Faults.SCD_Fault << 6) |  (BQ_Faults.OCD_Fault << 5) |  (BQ_Faults.OCC_Fault << 4) | (BQ_Faults.PUV_Fault << 3) | (BQ_Faults.POV_Fault << 2) | (BQ_Faults.CUV_Fault << 1) | BQ_Faults.COV_Fault);
	CAN_Tx_Data[5] = ((BQ_Faults.reverseCurrentFault << 7) | (BQ_Faults.UTF_Fault << 6) | (0 << 5) |  (BQ_Faults.UTD_Fault << 4) | (BQ_Faults.UTC_Fault << 3) | (BQ_Faults.OTINT_Fault << 2) | (BQ_Faults.OTF_Fault << 1) | BQ_Faults.OTD_Fault);

	/*Beyond BQ cell voltage reading limit, the cell voltage is converted to negative as BQ cell voltage reading limit ranges from -0.2 V to 5.5 V*/
	cellDisconnectStatus = ((minCellVoltage < -5800) || (BQ_Faults.SOV_PF == 1)) ? 1 : 0;

	CAN_Tx_Data[6] = ((BQ_Faults.OCDL_PF << 6) |  (BQ_Faults.SCDL_PF << 5) |  (cellDisconnectStatus << 4) | (BQ_Faults.SUV_PF << 3) | (BQ_Faults.SOV_PF << 2) | (BQ_Faults.DFETF_PF << 1) | BQ_Faults.CFETF_PF);
	CAN_Tx_Data[7] = 0;
	TxHeader_2.Identifier = (CAN_TransmitBase_ID + 3);			/*Extended transmit ID : 0x1801A2F3*/
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);

	if(broadcast_ID_Enable == 1)
	{
		sendSlaveMonitoringdata();

		broadcast_ID_Enable = 0;
	}

	return returnStatus;
}

void sendNodeChangeRequest(uint32_t BMS_Node_ID, uint8_t assigned_ID)
{
	CAN_Tx_Data[0] = (BMS_Node_ID & 0xFF);
	CAN_Tx_Data[1] = (BMS_Node_ID >> 8) & 0xff;
	CAN_Tx_Data[2] = (BMS_Node_ID >> 16) & 0xff;
	CAN_Tx_Data[3] = (BMS_Node_ID >> 24) & 0xff;
	CAN_Tx_Data[4] = assigned_ID;
	CAN_Tx_Data[5] = 1;
	CAN_Tx_Data[6] = 0;
	CAN_Tx_Data[7] = 0;

	TxHeader_2.Identifier = 0x18010679;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);
}

void sendNodeChangeResponse(uint32_t BMS_Node_ID, uint8_t requested_ID, uint8_t response)
{
	CAN_Tx_Data[0] = (BMS_Node_ID & 0xFF);
	CAN_Tx_Data[1] = (BMS_Node_ID >> 8) & 0xff;
	CAN_Tx_Data[2] = (BMS_Node_ID >> 16) & 0xff;
	CAN_Tx_Data[3] = (BMS_Node_ID >> 24) & 0xff;
	CAN_Tx_Data[4] = requested_ID;
	CAN_Tx_Data[5] = 0;
	CAN_Tx_Data[6] = response;
	CAN_Tx_Data[7] = 0;

	TxHeader_2.Identifier = 0x18010697;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN_2, (FDCAN_TxHeaderTypeDef *)&TxHeader_2, CAN_Tx_Data);

	/*check for dirty delay to complete the CAN data transfer*/
	returnStatus = check_CAN_2_StatusUsingDirtydelay(CAN_DIRTY_DELAY_WAIT_COUNT, CAN_DIRTY_DELAY_COUNTS);
}
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/
/*******************Auto Addressing Section End********************/

/*******************Customer Specific CAN Broadcast Start****************/
void send_Pylontech_BroadcastMessageThrough_CAN(void)
{
	PylonTech_CAN_Tx_Data[0] = (BQ_Faults.OCD_Fault << 7)| ((BQ_Faults.UTD_Fault || BQ_Faults.UTC_Fault) << 4) | ((BQ_Faults.OTD_Fault || BQ_Faults.OTC_Fault) << 3)
			| ((BQ_Faults.CUV_Fault || BQ_Faults.PUV_Fault) << 2) | ((BQ_Faults.COV_Fault || BQ_Faults.POV_Fault) << 1);
	PylonTech_CAN_Tx_Data[1] = (BQ_Faults.OCC_Fault << 0);
	PylonTech_CAN_Tx_Data[2] = 0x00;
	PylonTech_CAN_Tx_Data[3] = 0x00;
	PylonTech_CAN_Tx_Data[4] = 0x00;
	PylonTech_CAN_Tx_Data[5] = 0;
	PylonTech_CAN_Tx_Data[6] = 0x00;
	PylonTech_CAN_Tx_Data[7] = 0;

	STD_TxHeader.Identifier = 0x359;
	HAL_FDCAN_AddMessageToTxFifoQ(HAL_CAN, (FDCAN_TxHeaderTypeDef *)&STD_TxHeader, PylonTech_CAN_Tx_Data);
}
/*******************Customer Specific CAN Broadcast End****************/
#endif /*CAN_PROTOCOL_FEATURE_STATUS*/
