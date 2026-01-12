/*
 * bms_isr.c
 *
 *  Created on: 26-Apr-2021
 *      Author: Admin
 */

#include "main.h"
#include "bms_config.h"

#include "board_defines.h"
#include "peripherals.h"
#include "state_update.h"

#include "bms_auto_addressing.h"

#include "bodydiode_protection_update.h"
#include "bms_serial_can_communication_update.h"
#include "user_command_process_update.h"
#include "sd_card_update.h"
#include "eeprom_update.h"
#include "m95p32_eeprom_data_retrieve_update.h"
#include "sd_card_data_retrieve_update.h"
#include "precharge_feature_update.h"

#define UART_RX_BUFFER_SIZE			40

volatile uint8_t ADC_ScanComplete = 0;

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
	ADC_ScanComplete = 1;
}

/*******************************RTC related ISR callback starts here ************************************/
void HAL_RTC_AlarmAEventCallback(RTC_HandleTypeDef *hrtc)
{
	UNUSED(hrtc);
}

/*********************************RTC related ISR callback end here *************************************/

/************************* Serial communication related ISR callback start here *************************/
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
	UNUSED(hi2c);
}

void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
	UNUSED(hi2c);
}


static FDCAN_RxHeaderTypeDef RxHeader;

static uint8_t RxData[8];

static volatile int16_t chargerOutputVoltage;
static volatile int16_t chargerOutputCurrent;

extern volatile uint8_t chargerWakeUp;
extern volatile uint16_t charger_ACK_Status;
extern volatile int16_t maxChargerVoltage;
extern volatile int16_t maxChargerCurrent;
extern volatile Struct_Charger_Faults chargerFaults;

extern volatile uint8_t IWDG_RelodeStaus;
static int32_t IWDG_RelodeTimeAccumulator = 0;
extern IWDG_HandleTypeDef hiwdg;

/*written by @HAL_FDCAN_RxFifo0Callback, and read by @charger_CAN_CommunicationSetup*/
volatile uint8_t chargeFrameTransmitStatus = 0;
static int16_t chargerFrameTransmitIntervalAccumulator = -1;

static uint8_t chargerFrameReceiveStatus = 0;
static int16_t chargerFrameReceiveIntervalAccumulator = -1;

volatile uint8_t firmwareUpdateRequestStatus = 0;

extern volatile uint8_t SOC_UserUpdateRequestStatus;
extern volatile int16_t SOC_UserUpdateRequestValue;

extern volatile float CAN_Updated_CC_GainValue;
extern volatile uint8_t CAN_Updated_CC_GainStatus;
extern volatile uint8_t CAN_CC_Gain_ReadRequestStatus;
extern volatile uint8_t cycleCountUpdateRequest;
extern volatile uint32_t cycleCountUpdateValue;

extern volatile uint32_t user_BMS_SerialNumber;
extern volatile uint8_t user_BMS_SerialNumberUpdateStatus;

#if (MICRO_SD_CARD_FEATURE_STATUS == FEATURE_ENABLE)
/*uSD Card data retrieve section start*/
extern volatile Struct_uSD_Card_Status uSD_Card_MasterStatus;
extern volatile uint8_t uSD_CardDataRetrievRequestStatus;
extern volatile int32_t uSD_CardDataRetrieveTimeoutAccumulator;
/*uSD Card data retrieve section end*/
#endif /*MICRO_SD_CARD_FEATURE_STATUS*/

#if (M95P32_EEPROM_FEATURE_STATUS == FEATURE_ENABLE)
/*EEPROM data retrieve section start*/
extern volatile Struct_EEPROM_Status EEPROM_MasterStatus;
extern volatile uint8_t EEPROM_DataRetrievRequestStatus;
extern volatile int32_t EEPROM_DataRetrieveTimeoutAccumulator;
/*EEPROM data retrieve section end*/
#endif /*M95P32_EEPROM_FEATURE_STATUS*/

extern volatile Struct_EEPROM_User_Config_Data tempUserConfig;
extern volatile Struct_CAN_Based_ConfigUpdate CAN_Based_ConfigUpdate;

extern volatile uint8_t IgnitionKeyStatus;
extern volatile uint8_t chargerDetectionFlag;
extern volatile uint8_t CAN_IgnitionKeySignal;
extern volatile uint8_t ignitionControlSignalSource;
extern volatile uint8_t CAN_ChargeDetectSignal;
extern volatile uint8_t chargeControlSignalSource;

extern volatile uint8_t chargerConnectionStatus;

extern volatile int8_t configUpdateFrameIndex;

/*written by @HAL_GPIO_EXTI_Rising_Callback, @HAL_GPIO_EXTI_Falling_Callback  and read by @HAL_TIM_PeriodElapsedCallback, @HAL_GPIO_EXTI_Rising_Callback, @HAL_GPIO_EXTI_Falling_Callback, @checkAndUpdate_MOSFET_InitialStatus*/
volatile uint8_t ignition_1_Status = 0;   /*Ignition switch connected to on-board*/
/*written by @ HAL_TIM_PeriodElapsedCallback and read by @HAL_TIM_PeriodElapsedCallback, @checkAndUpdate_MOSFET_InitialStatus*/
volatile uint8_t ignition_2_Status = 0;   /*Ignition switch connected to OLED display*/

volatile uint8_t M95P32_EEPROM_EraseStatus;
volatile uint8_t userConfig_EraseStatus;

volatile uint8_t CAN_Based_ShutdownCommandFlag;
volatile uint8_t CAN_Based_RestartCommandFlag;

extern volatile Struct_RTC_Data_From_SerialPort RTC_DataFromSerialPort;

extern volatile uint8_t CAN_CommandRequestTransitStatus;

volatile uint8_t CAN_Based_ShutdownCommandFlag;
volatile uint8_t CAN_Based_RestartCommandFlag;

extern volatile Struct_RTC_Data_From_SerialPort RTC_DataFromSerialPort;

extern volatile uint8_t CAN_CommandRequestTransitStatus;

/*******************Auto Addressing Section Start********************/
#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
extern volatile Struct_Auto_Address_Unassigned_Rx_Data autoAddressUnassigned_Rx_Data;
extern volatile Struct_Auto_Address_Node_Data	autoAddressNodeData;
static uint16_t temp_BMS_Address;

volatile uint32_t BMS_NodeAddressRingBuffer[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];
volatile uint8_t BMS_NodeFlag[AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT];
volatile uint8_t BMS_NodeAddressIndex;
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/
/*******************Auto Addressing Section End********************/

void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *hfdcan)
{

}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &RxHeader, RxData);

	/*******************Auto Addressing Section Start********************/
#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
	if((RxHeader.Identifier & 0xFFF00FFF) == 0x180001F0)	/*0x1801A1F0*/
	{
#if 0
		if((autoAddressUnassigned_Rx_Data.remoteNodeRequestFlag == 0) && (autoAddressUnassigned_Rx_Data.dataLockFlag == 0))
		{
			autoAddressUnassigned_Rx_Data.tempNodeSerialNumber =
				(((uint32_t)RxData[3] << 24) | ((uint32_t)RxData[2] << 16) | ((uint32_t)RxData[1] << 8) | (uint32_t)RxData[0]);
			autoAddressUnassigned_Rx_Data.remoteNodeRequestFlag = 1;
		}
#else
		if(autoAddressUnassigned_Rx_Data.dataLockFlag == 0)
		{
			BMS_NodeAddressRingBuffer[BMS_NodeAddressIndex] =
				(((uint32_t)RxData[3] << 24) | ((uint32_t)RxData[2] << 16) | ((uint32_t)RxData[1] << 8) | (uint32_t)RxData[0]);
			BMS_NodeFlag[BMS_NodeAddressIndex] = 1;

			if(BMS_NodeAddressIndex >= (AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT - 1))
			{
				BMS_NodeAddressIndex = 0;
			}
			else
			{
				BMS_NodeAddressIndex ++;
			}

			BMS_NodeAddressRingBuffer[BMS_NodeAddressIndex] = 0;
			BMS_NodeFlag[BMS_NodeAddressIndex] = 0;
		}
#endif
	}
	else if(RxHeader.Identifier == 0x18010679)
	{
		autoAddressUnassigned_Rx_Data.autoAddressRequestMasterSerialNumber =
				(((uint32_t)RxData[3] << 24) | ((uint32_t)RxData[2] << 16) | ((uint32_t)RxData[1] << 8) | (uint32_t)RxData[0]);

		if(user_BMS_SerialNumber == autoAddressUnassigned_Rx_Data.autoAddressRequestMasterSerialNumber)
		{
			autoAddressUnassigned_Rx_Data.autoAddressRequestFromMasterValue	= RxData[4];
			autoAddressUnassigned_Rx_Data.autoAddressRequestFromMasterFlag 	= RxData[5];
		}
	}
	else if(RxHeader.Identifier == 0x18010697)
	{
		autoAddressUnassigned_Rx_Data.autoAddressResponseSlaveSerialNumber =
				(((uint32_t)RxData[3] << 24) | ((uint32_t)RxData[2] << 16) | ((uint32_t)RxData[1] << 8) | (uint32_t)RxData[0]);

		autoAddressUnassigned_Rx_Data.autoAddressResponseFromSlaveValue	= RxData[4];
		autoAddressUnassigned_Rx_Data.autoAddressResponseFromSlaveAck 	= RxData[6];
	}

	if((RxHeader.Identifier & 0xFFF00FFF) == 0x180001F2)	/*0x1801A1F2*/
	{
		temp_BMS_Address = (RxHeader.Identifier >> 12) & 0xFF;

		if((autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED) && (autoAddressUnassigned_Rx_Data.dataLockFlag == 0))
		{
			if((autoAddressNodeData.masterNodeFlag == 1) && (temp_BMS_Address > 0) && (temp_BMS_Address <= AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT))
			{
				autoAddressUnassigned_Rx_Data.nodeCapacity[temp_BMS_Address - 1] = (((int32_t)RxData[3] << 24) | ((int32_t)RxData[2] << 16) |
						((int32_t)RxData[1] << 8) | (int32_t)RxData[0]);
			}
			else if((autoAddressNodeData.masterNodeFlag == 0) && (temp_BMS_Address > 0) && (temp_BMS_Address <= AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT))
			{
				autoAddressUnassigned_Rx_Data.nodeCapacity[temp_BMS_Address] = (((int32_t)RxData[3] << 24) | ((int32_t)RxData[2] << 16) |
						((int32_t)RxData[1] << 8) | (int32_t)RxData[0]);
			}
			else if((autoAddressNodeData.masterNodeFlag == 0) && (autoAddressNodeData.autoAddressSlaveFlag == 1) && (temp_BMS_Address == 0x1A))
			{
				autoAddressUnassigned_Rx_Data.nodeCapacity[0] = (((int32_t)RxData[3] << 24) | ((int32_t)RxData[2] << 16) |
						((int32_t)RxData[1] << 8) | (int32_t)RxData[0]);
			}
		}
	}
	else if((RxHeader.Identifier & 0xFFF00FFF) == 0x180001FC)	/*0x1801A1FC*/
	{
		temp_BMS_Address = (RxHeader.Identifier >> 12) & 0xFF;

		if((autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED) && (autoAddressUnassigned_Rx_Data.dataLockFlag == 0))
		{
			if((autoAddressNodeData.masterNodeFlag == 1) && (temp_BMS_Address > 0) && (temp_BMS_Address <= AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT))
			{
				autoAddressUnassigned_Rx_Data.node_BAT_Voltage[temp_BMS_Address - 1] = (((uint32_t)RxData[1] << 8) | (uint32_t)RxData[0]) * 10;
				autoAddressUnassigned_Rx_Data.nodeCurrent[temp_BMS_Address - 1] =
									(((uint32_t)RxData[5] << 24) | ((uint32_t)RxData[4] << 16) | ((uint32_t)RxData[3] << 8) | (uint32_t)RxData[2]);
			}
			else if((autoAddressNodeData.masterNodeFlag == 0) && (temp_BMS_Address > 0) && (temp_BMS_Address <= AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT))
			{
				autoAddressUnassigned_Rx_Data.node_BAT_Voltage[temp_BMS_Address] = (((uint32_t)RxData[1] << 8) | (uint32_t)RxData[0]) * 10;
				autoAddressUnassigned_Rx_Data.nodeCurrent[temp_BMS_Address] =
									(((uint32_t)RxData[5] << 24) | ((uint32_t)RxData[4] << 16) | ((uint32_t)RxData[3] << 8) | (uint32_t)RxData[2]);
			}
			else if((autoAddressNodeData.masterNodeFlag == 0) && (autoAddressNodeData.autoAddressSlaveFlag == 1) && (temp_BMS_Address == 0x1A))
			{
				autoAddressUnassigned_Rx_Data.node_BAT_Voltage[0] = (((uint32_t)RxData[1] << 8) | (uint32_t)RxData[0]) * 10;
				autoAddressUnassigned_Rx_Data.nodeCurrent[0] = (((uint32_t)RxData[5] << 24) | ((uint32_t)RxData[4] << 16) | ((uint32_t)RxData[3] << 8) | (uint32_t)RxData[2]);
			}
		}
	}
	else if((RxHeader.Identifier & 0xFFF00FFF) == 0x180001FE)	/*0x1801A1FE*/
	{
		temp_BMS_Address = (RxHeader.Identifier >> 12) & 0xFF;

		if((autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED) && (autoAddressUnassigned_Rx_Data.dataLockFlag == 0))
		{
			if((autoAddressNodeData.masterNodeFlag == 1) && (temp_BMS_Address > 0) && (temp_BMS_Address <= AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT))
			{
				autoAddressUnassigned_Rx_Data.node_SOC[temp_BMS_Address - 1] = RxData[4];
			}
			else if((autoAddressNodeData.masterNodeFlag == 0) && (temp_BMS_Address > 0) && (temp_BMS_Address <= AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT))
			{
				autoAddressUnassigned_Rx_Data.node_SOC[temp_BMS_Address] = RxData[4];
			}
			else if((autoAddressNodeData.masterNodeFlag == 0) && (autoAddressNodeData.autoAddressSlaveFlag == 1) && (temp_BMS_Address == 0x1A))
			{
				autoAddressUnassigned_Rx_Data.node_SOC[0] = RxData[4];
			}
		}
	}
	else if((RxHeader.Identifier & 0xFFF00FFF) == 0x18000201)	/*0x1801A1FC*/
	{
		temp_BMS_Address = (RxHeader.Identifier >> 12) & 0xFF;

		if((autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED) && (autoAddressUnassigned_Rx_Data.dataLockFlag == 0))
		{
			if((autoAddressNodeData.masterNodeFlag == 1) && (temp_BMS_Address > 0) && (temp_BMS_Address <= AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT))
			{
				autoAddressUnassigned_Rx_Data.node_CMOS_Status[temp_BMS_Address - 1] = RxData[0];
				autoAddressUnassigned_Rx_Data.node_DMOS_Status[temp_BMS_Address - 1] = RxData[1];
			}
			else if((autoAddressNodeData.masterNodeFlag == 0) && (temp_BMS_Address > 0) && (temp_BMS_Address <= AUTO_ADDRESS_MAXIMUM_BMS_CONN_COUNT))
			{
				autoAddressUnassigned_Rx_Data.node_CMOS_Status[temp_BMS_Address] = RxData[0];
				autoAddressUnassigned_Rx_Data.node_DMOS_Status[temp_BMS_Address] = RxData[1];
			}
			else if((autoAddressNodeData.masterNodeFlag == 0) && (autoAddressNodeData.autoAddressSlaveFlag == 1) && (temp_BMS_Address == 0x1A))
			{
				autoAddressUnassigned_Rx_Data.node_CMOS_Status[0] = RxData[0];
				autoAddressUnassigned_Rx_Data.node_DMOS_Status[0] = RxData[1];
			}
		}
	}
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/
	/*******************Auto Addressing Section End********************/

	/*RTC time update section start*/
	if(RxHeader.Identifier == 0x18000003)
	{
		RTC_DataFromSerialPort.year 		= ((uint16_t)RxData[1] << 8) | RxData[0];
		RTC_DataFromSerialPort.month 		= RxData[2];
		RTC_DataFromSerialPort.date 		= RxData[3];
		RTC_DataFromSerialPort.weekDay 		= RxData[4];

		RTC_DataFromSerialPort.dateUpdateStatus = 1;
	}
	else if(RxHeader.Identifier == 0x18000004)
	{
		RTC_DataFromSerialPort.hour 		= RxData[0];
		RTC_DataFromSerialPort.minutes 		= RxData[1];
		RTC_DataFromSerialPort.seconds 		= RxData[2];
		RTC_DataFromSerialPort.mSeconds 	= ((uint16_t)RxData[4] << 8) | RxData[3];
		RTC_DataFromSerialPort.Hour_Format	= RxData[5];

		RTC_DataFromSerialPort.timeUpdateStatus = 1;
	}
	/*RTC time update section end*/

	/*******************CAN Based Charger Section Start********************/
	if(RxHeader.Identifier == 0x1806B0C0U)
	{
		chargerWakeUp 		= RxData[0];
		maxChargerVoltage 	= ((uint16_t)RxData[1] << 8) | RxData[2];
		maxChargerCurrent 	= ((uint16_t)RxData[3] << 8) | RxData[4];

		chargerFrameReceiveStatus = 1;
		chargerFrameReceiveIntervalAccumulator = -1;
	}
	else if(RxHeader.Identifier == 0x1806B2C2U)
	{
		charger_ACK_Status = ((uint16_t)RxData[1] << 8) | RxData[0];

		chargerFrameReceiveStatus = 1;
		chargerFrameReceiveIntervalAccumulator = -1;
	}
	else if(RxHeader.Identifier == 0x1806B4C4U)
	{
		charger_ACK_Status = 0;
		chargerFrameReceiveStatus = 1;
		chargerFrameReceiveIntervalAccumulator = -1;

		chargerOutputVoltage = ((uint16_t)RxData[0] << 8) | RxData[1];
		chargerOutputCurrent = ((uint16_t)RxData[2] << 8) | RxData[3];

		chargerFaults.hardwareFault 			= (RxData[7] >> 0) & 0x1;
		chargerFaults.temperatureFault 			= (RxData[7] >> 1) & 0x1;
		chargerFaults.inputVoltageFault 		= (RxData[7] >> 2) & 0x1;
		chargerFaults.inputVoltageStatus 		= (RxData[7] >> 3) & 0x1;
		chargerFaults.outputOverCurrent 		= (RxData[7] >> 4) & 0x1;
		chargerFaults.chargingStatus 			= (RxData[7] >> 5) & 0x1;
		chargerFaults.communicationStatus 		= (RxData[7] >> 6) & 0x1;
		chargerFaults.batteryConnectionStatus 	= (RxData[7] >> 7) & 0x1;

		chargerFaults.outputShortCircuit 		= (RxData[6] >> 0) & 0x1;
		chargerFaults.outputOverVoltage 		= (RxData[6] >> 1) & 0x1;
		chargerFaults.outputUnderCurrent 		= (RxData[6] >> 2) & 0x1;
	}
	/*******************CAN Based Charger Section End********************/
	/*******************Firmware Update Section Start********************/
	else if(RxHeader.Identifier == 0x18000200U)
	{
		if((RxData[0] == 1) && (RxData[3] == 0x0A))
		{
			firmwareUpdateRequestStatus = 1;
		}
	}
	/*******************Firmware Update Section end********************/

	/*******************Runtime Configuration Update Section Start********************/
	if(RxHeader.Identifier == 0x18000203U)
	{
		CAN_Updated_CC_GainValue = (float)(((uint32_t)RxData[3] << 24) | ((uint32_t)RxData[2] << 16) | ((uint32_t)RxData[1] << 8) | (uint32_t)RxData[0]) / 1000000;

		/*Code below will keep the limit of 20% error calibration, if it exceeds then it will reject current calibration*/
		if((CAN_Updated_CC_GainValue <= ((float)BMS_CURRENT_GAIN + ((float)BMS_CURRENT_GAIN * 0.21))) && (CAN_Updated_CC_GainValue >= ((float)BMS_CURRENT_GAIN - ((float)BMS_CURRENT_GAIN * 0.21))))
		{
			CAN_Updated_CC_GainStatus = 1;
		}
		else
		{
			CAN_Updated_CC_GainValue = 0;
		}
	}
	else if(RxHeader.Identifier == 0x18000204U)
	{
		CAN_CC_Gain_ReadRequestStatus = 1;
	}

	if(RxHeader.Identifier == 0x18100000U)
	{
	   if((RxData[0] == 0x10) && (RxData[7] == 0x1A) && (RxData[1] <= 100))
	   {
		   SOC_UserUpdateRequestValue = RxData[1];
		   SOC_UserUpdateRequestStatus = 1;
	   }
	}
	else if(RxHeader.Identifier == 0x18100001U)
	{
		cycleCountUpdateRequest = RxData[0];
		cycleCountUpdateValue = (((uint32_t)RxData[4] << 24) | ((uint32_t)RxData[3] << 16) | ((uint32_t)RxData[2] << 8) | (uint32_t)RxData[1]);
	}
	else if(RxHeader.Identifier == 0x18100002U)
	{
		/*Ignition Control*/
		if(RxData[0] == 1)
		{
			ignitionControlSignalSource 		= SIGNAL_FROM_CAN_COMMAND;

			CAN_IgnitionKeySignal 				= RxData[1] & 0x01;

#if (IGITION_ASSERT_ENABLE_FEATURE == FEATURE_ENABLE)
			ignition_1_Status = (ignitionControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? !IGNITION_1_Get() : CAN_IgnitionKeySignal;
#else
			ignition_1_Status = (ignitionControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? IGNITION_1_Get() : CAN_IgnitionKeySignal;
#endif	/*SIGNAL_CONTROL_THROUGH_SERIAL*/
			IgnitionKeyStatus = ((ignition_1_Status == 1) && (ignition_2_Status == 1)) ? 1 : 0;
		}
		/*Serial Number Change*/
		else if(RxData[0] == 2)
		{
			user_BMS_SerialNumberUpdateStatus = 1;
			user_BMS_SerialNumber = (((uint32_t)RxData[7] << 24) | ((uint32_t)RxData[6] << 16) | ((uint32_t)RxData[5] << 8) | (uint32_t)RxData[4]);
		}
		/*M95P32 EEPROM Erase*/
		else if((RxData[0] == 4) && (M95P32_EEPROM_EraseStatus == 0))
		{
			M95P32_EEPROM_EraseStatus = 1;
		}
		/*User Config Erase*/
		else if((RxData[0] == 5) && (userConfig_EraseStatus == 0))
		{
			userConfig_EraseStatus = 1;
		}
		else if((RxData[0] == 10) && (RxData[1] == 1))
		{
			CAN_Based_ShutdownCommandFlag = 1;
		}
		else if((RxData[0] == 10) && (RxData[1] == 2))
		{
			CAN_Based_RestartCommandFlag = 1;
		}

		if((RxData[0] <= 1) && (RxData[2] == 1))
		{
			chargeControlSignalSource 		= SIGNAL_FROM_CAN_COMMAND;
			CAN_ChargeDetectSignal 			= RxData[3] & 0x01;

#if (IGITION_ASSERT_ENABLE_FEATURE == FEATURE_ENABLE)
			chargerDetectionFlag = (chargeControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? !CHG_DETECT_Get() : CAN_ChargeDetectSignal;
#else
			chargerDetectionFlag = (chargeControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? CHG_DETECT_Get() : CAN_ChargeDetectSignal;
#endif	/*SIGNAL_CONTROL_THROUGH_SERIAL*/

		}
	}
	/*******************Runtime Configuration Update Section End********************/

	/*******uSD card data Retrieval functionality section start*******/
#if (MICRO_SD_CARD_FEATURE_STATUS == FEATURE_ENABLE)
	if(RxHeader.Identifier == SD_CARD_SLAVE_STATUS_ID)
	{
		uSD_Card_MasterStatus.connectionStatus 		= RxData[0];
		uSD_Card_MasterStatus.frameAckStatus		= RxData[1];
		uSD_Card_MasterStatus.dataStatus			= RxData[2];
		uSD_Card_MasterStatus.days					= RxData[3];
		uSD_Card_MasterStatus.totalFileSize			= ((uint16_t)RxData[5] << 8) | RxData[4];
		uSD_Card_MasterStatus.transferedFileSize	= ((uint16_t)RxData[7] << 8) | RxData[6];

		uSD_CardDataRetrievRequestStatus = 1;
		uSD_CardDataRetrieveTimeoutAccumulator = 0;
	}
#endif /*MICRO_SD_CARD_FEATURE_STATUS*/
	/*******uSD card data Retrieval functionality section end*******/

	/*******EEPROM data Retrieval functionality section start*******/
#if (M95P32_EEPROM_FEATURE_STATUS == FEATURE_ENABLE)
	if(RxHeader.Identifier == EEPROM_SLAVE_STATUS_ID)
	{
		EEPROM_MasterStatus.connectionStatus 		= RxData[0];
		EEPROM_MasterStatus.frameAckStatus			= RxData[1];
		EEPROM_MasterStatus.dataStatus				= RxData[2];
		EEPROM_MasterStatus.days					= RxData[3];
		EEPROM_MasterStatus.totalFileSize			= ((uint16_t)RxData[5] << 8) | RxData[4];
		EEPROM_MasterStatus.transferedFileSize		= ((uint16_t)RxData[7] << 8) | RxData[6];

		EEPROM_DataRetrievRequestStatus = 1;
		EEPROM_DataRetrieveTimeoutAccumulator = 0;
	}
#endif /*M95P32_EEPROM_FEATURE_STATUS*/
	/*******EEPROM data Retrieval functionality section end*******/

	/*****************Configuration update section start*****************/
	if(CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus == 1)
	{
		if(RxHeader.Identifier == 0x18100005U)
		{
	        tempUserConfig.numberOfCell         	= RxData[0];
	        tempUserConfig.bms_Ah_Capacity      	= (((uint16_t)RxData[1] << 8) | (uint16_t)RxData[2]);
	        tempUserConfig.COV_Threshold        	= (((uint16_t)RxData[3] << 8) | (uint16_t)RxData[4]);
	        tempUserConfig.COV_TriggerDelay     	= RxData[5];
	        tempUserConfig.COV_RecoveryThreshold	= (((uint16_t)RxData[6] << 8) | (uint16_t)RxData[7]);

	        configUpdateFrameIndex = 0;

	        CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameReceiveStart = 1;
		}
		else if(RxHeader.Identifier == 0x18100006U)
		{
			tempUserConfig.COV_RecoveryDelay     = (((uint16_t)RxData[0] << 8) | (uint16_t)RxData[1]);
			tempUserConfig.CUV_Threshold         = (((uint16_t)RxData[2] << 8) | (uint16_t)RxData[3]);
			tempUserConfig.CUV_TriggerDelay      = *((uint8_t *)&RxData[4]);
			tempUserConfig.CUV_RecoveryThreshold = (((uint16_t)RxData[5] << 8) | (uint16_t)RxData[6]);

			configUpdateFrameIndex = 1;

			CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameReceiveStart = 1;
		}
		else if(RxHeader.Identifier == 0x18100007U)
		{
	       	tempUserConfig.cellDeepDischargeThreshold 			= (((uint16_t)RxData[0] << 8) | (uint16_t)RxData[1]);
	       	tempUserConfig.chargeTerminationMinCellThreshold 	= (((uint16_t)RxData[5] << 8) | (uint16_t)RxData[6]);
	       	tempUserConfig.OCC_1_TriggerDelay					= RxData[7];

	       	configUpdateFrameIndex = 2;

	        CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameReceiveStart = 1;
		}
		else if(RxHeader.Identifier == 0x18100008U)
		{
			tempUserConfig.chargeTerminationCurrent	= (((uint16_t)RxData[0] << 8) | (uint16_t)RxData[1]);
			tempUserConfig.OTC_Threshold         	= RxData[2];
			tempUserConfig.OTC_RecoveryThreshold 	= RxData[3];
			tempUserConfig.OTC_TriggerDelay      	= RxData[4];
			tempUserConfig.OTD_Threshold         	= RxData[5];
			tempUserConfig.OTD_RecoveryThreshold 	= RxData[6];
			tempUserConfig.OTD_TriggerDelay      	= RxData[7];

			configUpdateFrameIndex = 3;

	        CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameReceiveStart = 1;
		}
		else if(RxHeader.Identifier == 0x18100009U)
		{
	        tempUserConfig.OTM_Threshold         = RxData[0];
	        tempUserConfig.OTM_RecoveryThreshold = RxData[1];
	        tempUserConfig.OTM_TriggerDelay      = RxData[2];
	        tempUserConfig.UTC_Threshold         = RxData[3];
	        tempUserConfig.UTC_RecoveryThreshold = RxData[4];
	        tempUserConfig.UTC_TriggerDelay      = RxData[5];
	        tempUserConfig.highTempFaultRecoveryThr  = RxData[6];
	        tempUserConfig.temperatureSensorMaxIgnore  = RxData[7];

	        configUpdateFrameIndex = 4;

	        CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameReceiveStart = 1;
		}
		else if(RxHeader.Identifier == 0x1810000AU)
		{
	       	tempUserConfig.UTD_Threshold			= RxData[0];
			tempUserConfig.UTD_RecoveryThreshold	= RxData[1];
			tempUserConfig.UTD_TriggerDelay			= RxData[2];
			tempUserConfig.faultRecoveryDelay		= RxData[3];
			tempUserConfig.SOV_Threshold			= (((uint16_t)RxData[4] << 8) | (uint16_t)RxData[5]);
			tempUserConfig.SUV_Threshold			= (((uint16_t)RxData[6] << 8) | (uint16_t)RxData[7]);

			configUpdateFrameIndex = 5;

	        CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameReceiveStart = 1;
		}
		else if(RxHeader.Identifier == 0x1810000BU)
		{
	        tempUserConfig.CB_maxVoltThreshold   = (((uint16_t)RxData[0] << 8) | (uint16_t)RxData[1]);
	        tempUserConfig.CB_minVoltThreshold   = (((uint16_t)RxData[2] << 8) | (uint16_t)RxData[3]);
	        tempUserConfig.CB_startDelta         = RxData[4];
	        tempUserConfig.CB_stopDelta          = RxData[5];
	        tempUserConfig.CB_balancingON_Time   = RxData[6];
	        tempUserConfig.CB_balancingOFF_Time  = RxData[7];

	        configUpdateFrameIndex = 6;

	        CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameReceiveStart = 1;
		}
		else if(RxHeader.Identifier == 0x1810000CU)
		{
	        tempUserConfig.thermalRunawayMaxTempThreshold   = RxData[0];
	        tempUserConfig.thermalRunaway_dT_Threshold   	= RxData[1];
	        tempUserConfig.thermalRunawayTriggerDelay       = (((uint16_t)RxData[2] << 8) | (uint16_t)RxData[3]);
	        tempUserConfig.highTempFaultThreshold          	= RxData[4];
	        tempUserConfig.highTempFaultTriggerDelay   		= (((uint16_t)RxData[5] << 8) | (uint16_t)RxData[6]);
	        tempUserConfig.thermalRunawayRecoveryThreshold  = RxData[7];

	        configUpdateFrameIndex = 7;

	        CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameReceiveStart = 1;
		}
		else if(RxHeader.Identifier == 0x1810000DU)
		{
			tempUserConfig.CC_Gain_ReadOnly            		= (((uint32_t)RxData[0] << 24) | ((uint32_t)RxData[1] << 16) | ((uint32_t)RxData[2] << 8) | ((uint32_t)RxData[3] << 0));
	        tempUserConfig.SCD_Threshold   					= RxData[4];
	        tempUserConfig.BMS_Series  						= RxData[5];
	        tempUserConfig.configModifyCount   				= RxData[6];
	        tempUserConfig.CRC_8_Data_1   					= RxData[7];

	        configUpdateFrameIndex = 8;

	        CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameReceiveStart = 1;
		}
		else if(RxHeader.Identifier == 0x1810000EU)
		{
	        tempUserConfig.POV_Threshold            = (((uint16_t)RxData[0] << 8) | (uint16_t)RxData[1]);
	        tempUserConfig.POV_RecoveryThreshold    = (((uint16_t)RxData[2] << 8) | (uint16_t)RxData[3]);
	        tempUserConfig.PUV_Threshold   			= (((uint16_t)RxData[4] << 8) | (uint16_t)RxData[5]);
	        tempUserConfig.PUV_RecoveryThreshold    = (((uint16_t)RxData[6] << 8) | (uint16_t)RxData[7]);

			configUpdateFrameIndex = 9;

			CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameReceiveStart = 1;
		}
		else if(RxHeader.Identifier == 0x1810000FU)
		{
	        tempUserConfig.featureControl_1   				= RxData[0];
	        tempUserConfig.PDSG_Time   						= RxData[1];
	        tempUserConfig.clientUniqNumber   				= (((uint16_t)RxData[2] << 8) | (uint16_t)RxData[3]);
	        tempUserConfig.configUpdateCountReadOnly   		= (((uint16_t)RxData[4] << 8) | (uint16_t)RxData[5]);
	        tempUserConfig.featureControl_2					= RxData[6];
	        tempUserConfig.CRC_8_Data_2   					= RxData[7];

			configUpdateFrameIndex = 10;

			CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameReceiveStart = 1;
		}
		else if(RxHeader.Identifier == 0x18100010U)
		{
			tempUserConfig.OCD_1_Threshold      = (((uint16_t)RxData[0] << 8) | (uint16_t)RxData[1]);
			tempUserConfig.OCD_1_TriggerDelay   = RxData[2];
			tempUserConfig.OCD_2_Threshold   	= (((uint16_t)RxData[3] << 8) | (uint16_t)RxData[4]);
			tempUserConfig.OCC_2_Threshold   	= (((uint16_t)RxData[5] << 8) | (uint16_t)RxData[6]);
			tempUserConfig.OCC_1_Threshold 		= RxData[7];

			configUpdateFrameIndex = 11;

			CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameReceiveStart = 1;
		}
	}

	if(RxHeader.Identifier == 0x18100020U)
	{
		CAN_CommandRequestTransitStatus = 1;
		CAN_Based_ConfigUpdate.configurationRequest = RxData[0];
		CAN_Based_ConfigUpdate.requested_BMS_Address = RxData[1];

		configUpdateFrameIndex = 0x20;
		CAN_CommandRequestTransitStatus = 2;
	}
	/*****************Configuration update section end*****************/
}

volatile uint8_t USART_Data_RX_Temp_Buffer;	/*written by @HAL_UART_RxCpltCallback, @start_BMS and read by @HAL_UART_RxCpltCallback*/
#if 0
volatile uint8_t USART_Command_RX_Buffer[UART_RX_BUFFER_SIZE];	/*written by @HAL_UART_RxCpltCallback, @userCommandProcess and read by @HAL_UART_RxCpltCallback, @userCommandProcess*/

volatile uint16_t USART_RX_Counter = 0;			/*written by @HAL_UART_RxCpltCallback, @userCommandProcess and read by @HAL_UART_RxCpltCallback, @userCommandProcess*/

extern volatile Struct_ComandProcessing_Status commandProcessingStatus;
extern volatile Struct_ComandProcessing_Accumulator commandProcessingAccumulator;

volatile int8_t frameStartingIndex = -1;
#endif

/******************UART Generic section start*******************/
#define UART_RX_BUFFER_SIZE_2 100

volatile uint8_t USART_Generic_RX_Buffer[UART_RX_BUFFER_SIZE_2];	/*written by @HAL_UART_RxCpltCallback, @userCommandProcess and read by @HAL_UART_RxCpltCallback, @userCommandProcess*/

volatile uint16_t USART_Generic_RX_Counter = 0;			/*written by @HAL_UART_RxCpltCallback, @userCommandProcess and read by @HAL_UART_RxCpltCallback, @userCommandProcess*/

volatile int8_t USART_GenericFrameStartingIndex = -1;

static uint32_t receiveAddress;

//volatile uint8_t bootloaderModeRequest;
/******************UART Generic section end*******************/
//extern volatile Struct_RTC_Data_From_SerialPort RTC_DataFromSerialPort;
extern volatile Struct_APP_UART_Generic_Frame Struct_APP_UART_Generic_Rx_Frame;

extern UART_HandleTypeDef huart2;

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	huart->Instance->ICR |= USART_ICR_TCBGTCF | USART_ICR_TXFECF | USART_ICR_IDLECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;

	huart->Instance->RDR;
}

#if 0
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	UNUSED(huart);
}
#endif

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	/******************UART Generic section start*******************/
	USART_Generic_RX_Buffer[USART_Generic_RX_Counter] = USART_Data_RX_Temp_Buffer;

	if( (USART_Generic_RX_Counter >= 1) && (USART_Generic_RX_Buffer[USART_Generic_RX_Counter - 1] == UART_GENERIC_FRAME_SOF_BYTE_0) &&
			(USART_Generic_RX_Buffer[USART_Generic_RX_Counter] == UART_GENERIC_FRAME_SOF_BYTE_1))
	{
		USART_GenericFrameStartingIndex = USART_Generic_RX_Counter - 1;
	}

	if((USART_GenericFrameStartingIndex != -1) && (((USART_Generic_RX_Counter + 1) - USART_GenericFrameStartingIndex) == UART_GENERIC_FRAME_TOTAL_BYTE) &&
			(USART_Generic_RX_Buffer[USART_Generic_RX_Counter - 1] == UART_GENERIC_FRAME_EOF_BYTE_14) && (USART_Generic_RX_Buffer[USART_Generic_RX_Counter] == UART_GENERIC_FRAME_EOF_BYTE_15))
	{
		/*Collect data*/
		receiveAddress = ((uint32_t)USART_Generic_RX_Buffer[USART_GenericFrameStartingIndex + 5] << 24) | ((uint32_t)USART_Generic_RX_Buffer[USART_GenericFrameStartingIndex + 4] << 16) |
				((uint32_t)USART_Generic_RX_Buffer[USART_GenericFrameStartingIndex + 3] << 8) | ((uint32_t)USART_Generic_RX_Buffer[USART_GenericFrameStartingIndex + 2] << 0);

		/*Generic UART Frame filter, if previous data is under process, then do not accept the new command*/
		if(Struct_APP_UART_Generic_Rx_Frame.dataStatus == 0)
		{
			Struct_APP_UART_Generic_Rx_Frame.address 			= receiveAddress;
			Struct_APP_UART_Generic_Rx_Frame.data[0] 			= ((uint32_t)USART_Generic_RX_Buffer[USART_GenericFrameStartingIndex + 6 + 0] << 0);
			Struct_APP_UART_Generic_Rx_Frame.data[1] 			= ((uint32_t)USART_Generic_RX_Buffer[USART_GenericFrameStartingIndex + 6 + 1] << 0);
			Struct_APP_UART_Generic_Rx_Frame.data[2] 			= ((uint32_t)USART_Generic_RX_Buffer[USART_GenericFrameStartingIndex + 6 + 2] << 0);
			Struct_APP_UART_Generic_Rx_Frame.data[3] 			= ((uint32_t)USART_Generic_RX_Buffer[USART_GenericFrameStartingIndex + 6 + 3] << 0);
			Struct_APP_UART_Generic_Rx_Frame.data[4] 			= ((uint32_t)USART_Generic_RX_Buffer[USART_GenericFrameStartingIndex + 6 + 4] << 0);
			Struct_APP_UART_Generic_Rx_Frame.data[5] 			= ((uint32_t)USART_Generic_RX_Buffer[USART_GenericFrameStartingIndex + 6 + 5] << 0);
			Struct_APP_UART_Generic_Rx_Frame.data[6] 			= ((uint32_t)USART_Generic_RX_Buffer[USART_GenericFrameStartingIndex + 6 + 6] << 0);
			Struct_APP_UART_Generic_Rx_Frame.data[7] 			= ((uint32_t)USART_Generic_RX_Buffer[USART_GenericFrameStartingIndex + 6 + 7] << 0);
			Struct_APP_UART_Generic_Rx_Frame.dataStatus 		= 1;
			Struct_APP_UART_Generic_Rx_Frame.timeoutAccumulator = -1;
		}

		USART_GenericFrameStartingIndex = -1;
		USART_Generic_RX_Counter = 0;
		USART_Generic_RX_Buffer[USART_Generic_RX_Counter - 1] = 0;	/*Clear \r & \n*/
		USART_Generic_RX_Buffer[USART_Generic_RX_Counter] 	= 0;
	}
	else if(USART_Generic_RX_Counter >= (UART_RX_BUFFER_SIZE_2 - 1))
	{
		USART_GenericFrameStartingIndex = -1;
		USART_Generic_RX_Counter = 0;
	}
	else if(USART_Generic_RX_Counter < (UART_RX_BUFFER_SIZE_2 - 1))
	{
		USART_Generic_RX_Counter++;
	}
	/******************UART Generic section end*******************/

#if 0
	/*@dataReceiveBlockStaus is used to stop receiving data till, the received data is processed, then the status is cleared.*/
	if(commandProcessingStatus.dataReceiveBlockStaus == 0)
	{
		USART_Command_RX_Buffer[USART_RX_Counter] = USART_Data_RX_Temp_Buffer;

		if( (USART_RX_Counter >= 1) && (USART_Command_RX_Buffer[USART_RX_Counter - 1] == USER_COMMAND_START_BYTE) && (USART_Command_RX_Buffer[USART_RX_Counter] == USER_COMMAND_BMS_ADDRESS))
		{
			frameStartingIndex = USART_RX_Counter - 1;
		}

		if( (frameStartingIndex != -1) && (((USART_RX_Counter + 1) - frameStartingIndex) == USER_COMMAND_LENGTH) &&
				(USART_Command_RX_Buffer[USART_RX_Counter] == USER_COMMAND_END_BYTE_0) )
		{
			commandProcessingStatus.dataReceiveBlockStaus = 1;
			frameStartingIndex = -1;
		}
		else if(USART_RX_Counter >= (UART_RX_BUFFER_SIZE - 1))
		{
			frameStartingIndex = -1;
		}

		if(USART_RX_Counter < (UART_RX_BUFFER_SIZE - 1))
		{
			USART_RX_Counter++;
		}
	}
#endif

	/*Error Clear section start*/
	huart->Instance->ICR |= USART_ICR_TCBGTCF | USART_ICR_TXFECF | USART_ICR_IDLECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
	/*Error Clear section end*/

	USART_RECEIVE_IT(&huart2, (uint8_t *)&USART_Data_RX_Temp_Buffer, 1);
}
/*************************** Serial communication related ISR callback end here ***************************/

/*********************************** Timer related ISR callback start here ********************************/

#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_ENABLE)
extern volatile int32_t BQ_AlertTimeoutAccumulator;
#endif

static int32_t PF_BuzzerToggleDelayTimeAccumulator = 0;

extern volatile uint8_t PF_BuzzerAlertFlag;

extern volatile Struct_BQ769xx_Faults BQ_Faults;

//static uint8_t shutDownFlag = 0;   /*Written by @TC0_Handler_Callback , read by @TC0_Handler_Callback*/
//static int32_t shutDownAccumulator = 0;

#if (OLED_DISPLAY_FEATURE_STATUS == FEATURE_ENABLE)
static uint8_t ignition_2_StatusLock  = 0;
#endif

extern volatile uint8_t current_DSGFET_Status;
extern volatile uint8_t new_DSGFET_Status;
extern volatile uint8_t BQ_ReedBack_DSGFET_Status;

extern volatile uint8_t chargeAllowStatus;

extern volatile uint8_t dischargeRelatedFaultStatus;

extern volatile uint8_t BQ_ADC_ScanCompleteFlag;

extern volatile Struct_BQ769xx_Faults BQ_Faults;
extern volatile Struct_FET_Body_Diode_Protection_Status bodyDiodeProtectionStatus;

extern volatile uint32_t SOC_BoardOffsetTimeAccumulator;

extern volatile int8_t BMS_SOC_CalibrationFlag;

/*written by @sendRuntimeDataToSerialMonitor, @HAL_TIM_PeriodElapsedCallback and read by @sendRuntimeDataToSerialMonitor, @HAL_TIM_PeriodElapsedCallback*/
volatile uint8_t configSerialTransferStatus;
volatile uint16_t configSerialTransferTimeAccumulator;

extern volatile uint8_t BQ_FaultAlertTriggerStatus;

#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_DISABLE)
volatile static int32_t BQ_FaultAlertRecoveryAccumulator = -1;

extern volatile int16_t loopTimeCompensationAccumulator;
#endif

extern volatile uint8_t reset_BMS_Status;

extern TIM_HandleTypeDef htim3;

extern volatile int32_t buzzerTurn_OFF_TimePeriod;
extern volatile int32_t buzzerTurn_ON_TimePeriod;

#if(MICRO_SD_CARD_FEATURE_STATUS == FEATURE_ENABLE)
/*SD Card related variable section start*/
static volatile uint8_t FAT_FsCounter = 0;
/*Written by @HAL_TIM_PeriodElapsedCallback and read by @HAL_TIM_PeriodElapsedCallback, @SD_RxDataBlock, @SD_disk_initialize*/
volatile uint8_t Timer1, Timer2;
/*Written by @HAL_TIM_PeriodElapsedCallback, @SD_Card_Initialize and read by @SD_Card_Initialize*/
volatile uint32_t uSD_CardRetryAccumulator;
extern volatile Struct_Config_File config_File;
/*SD Card related variable section end*/
#endif /*MICRO_SD_CARD_FEATURE_STATUS*/

extern volatile uint8_t both_OFF_ControllerSide_BMS_FaultStatus;

extern volatile uint8_t SD_CardProcessStatus;
extern volatile uint8_t skip_SD_CardAccess;
static uint8_t SD_CardFailureUpdateTo_EEPROM_Status;

extern volatile Struct_EEPROM_Runtime_Parameter_Data EEPROM_RuntimeParameter;

volatile uint8_t switchingStateTransitionStatus;
static int32_t switchingStateTransitionAccumulator = -1;

extern volatile uint8_t CHGFET_AllowFlag;
extern volatile int32_t PCHG_LoopSpeedAccumulator;
extern volatile Enum_PCHG_Event_Status PCHG_Event_Status;

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim->Instance == TIM1)	/*2 mSec time interval continuous timer*/
	{
#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_DISABLE)
		loopTimeCompensationAccumulator += 2;
#endif
		/******SD card section start******/
#if (MICRO_SD_CARD_FEATURE_STATUS == FEATURE_ENABLE)
		FAT_FsCounter += 1;
		if(FAT_FsCounter >= 10)
		{
			FAT_FsCounter = 0;

			if(Timer1 > 0)
			{
				Timer1 -=1;
			}

			if(Timer2 > 0)
			{
				Timer2 -=1;
			}
		}

#endif /*MICRO_SD_CARD_FEATURE_STATUS*/
		/******SD card section End******/

		if(PCHG_Event_Status != PCHG_HOLD_STATE)
		{
			PCHG_LoopSpeedAccumulator += (PCHG_LoopSpeedAccumulator == -1) ? 1 : 2;

//			if(PCHG_LoopSpeedAccumulator >= 10)
//			{
//				if(PCHG_Event_Status == PCHG_PENDING_ALLOW)
//				{
//					PCHG_Event_Status = PCHG_PENDING_DONE;
//					PCHG_LoopSpeedAccumulator = 0;
//					pendingPendSVException();
//				}
//			}
		}
	}

	if(htim->Instance == TIM3)	/*80 mSec time interval single pulse timer*/
	{
		HAL_TIM_Base_Stop_IT(&htim3);
#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_ENABLE)
	    if((commandProcessingStatus.BMS_ConfigModeStateStatus == 0) && (CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus == 0))
	    {
			/*set the flag to indicate cell voltage scan complete*/
			BQ_ADC_ScanCompleteFlag = 1;

			pendingPendSVException();
	    }
#endif
	}

	if(htim->Instance == TIM4)	/*100 mSec time interval continuous timer*/
	{
#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_ENABLE)
	    BQ_AlertTimeoutAccumulator += 100;	/*LPIT interrupt trigger in every 100 mSec*/
#else
		/******Alert fault recovery section start******/
		if(BQ_FaultAlertTriggerStatus == 1)
		{
			BQ_FaultAlertRecoveryAccumulator += (BQ_FaultAlertRecoveryAccumulator == -1) ? 1 : 100;

			if(BQ_FaultAlertRecoveryAccumulator >= (int32_t)ALERT_BASED_FAULT_RECOVERY_DELAY)
			{
				BQ_FaultAlertTriggerStatus = 0;
				BQ_FaultAlertRecoveryAccumulator = -1;

				both_OFF_ControllerSide_BMS_FaultStatus = 0;

				if( (dischargeRelatedFaultStatus != 1) && (IgnitionKeyStatus == 1) && (BQ_FaultAlertTriggerStatus == 0))
				{
					new_DSGFET_Status = ENABLE_FET;
				}
				else
				{
					new_DSGFET_Status = DISABLE_FET;
				}
				/*check ignition if key is turn ON, then switch ON the discharge MOSFET*/
				if((bodyDiodeProtectionStatus.discharge_FET_BodyDiodeProtectionStatus == 1) || (new_DSGFET_Status == ENABLE_FET) || (chargeAllowStatus == 1))
				{
					new_DSGFET_Status = ENABLE_FET;
				}
				else
				{
					new_DSGFET_Status = DISABLE_FET;
				}

				if(new_DSGFET_Status != current_DSGFET_Status)
				{
					(new_DSGFET_Status == DISABLE_FET) ? DSG_OFF() : DSG_ON();
	            }

				current_DSGFET_Status = new_DSGFET_Status;
			}
		}
		/******Alert fault recovery section end******/
#endif

#if(MICRO_SD_CARD_FEATURE_STATUS == FEATURE_ENABLE)
	    if(config_File.SD_CardStatus != FR_OK)
	    {
	    	uSD_CardRetryAccumulator += 100;
	    }
	    else
	    {
	    	uSD_CardRetryAccumulator = 0;
	    }

	    /******uSD Card Data Retrieve section start******/
	    if(uSD_CardDataRetrievRequestStatus == 1)
	    {
	    	uSD_CardDataRetrieveTimeoutAccumulator += 100;
	    }
	    /******uSD Card Data Retrieve section end******/
#endif /*MICRO_SD_CARD_FEATURE_STATUS*/

#if(M95P32_EEPROM_FEATURE_STATUS == FEATURE_ENABLE)
	    /******EEPROM Data Retrieve section start******/
	    if(EEPROM_DataRetrievRequestStatus == 1)
	    {
	    	EEPROM_DataRetrieveTimeoutAccumulator += 100;
	    }
	    /******EEPROM Data Retrieve section end******/
#endif/*M95P32_EEPROM_FEATURE_STATUS*/

		/******CAN charger frame transmit allow section start******/
		if(charger_ACK_Status == 0)
		{
			chargerFrameTransmitIntervalAccumulator += (chargerFrameTransmitIntervalAccumulator == -1) ? 1 : 100;

			if(chargerFrameTransmitIntervalAccumulator >= 1000)
			{
				chargeFrameTransmitStatus = 1;
				chargerFrameTransmitIntervalAccumulator = -1;
			}
		}
		else
		{
			chargeFrameTransmitStatus = 0;
			chargerFrameTransmitIntervalAccumulator = -1;
		}
		/******CAN charger frame transmit allow section end******/

		/******CAN charger frame receive section start******/
		if(chargerFrameReceiveStatus == 1)
		{
			chargerFrameReceiveIntervalAccumulator += (chargerFrameReceiveIntervalAccumulator == -1) ? 1 : 100;

			if(chargerFrameReceiveIntervalAccumulator >= 5000)
			{
				charger_ACK_Status = 1;
				maxChargerVoltage = 0;
				maxChargerCurrent = 0;
				chargerOutputVoltage = 0;
				chargerOutputCurrent = 0;

				chargerFrameReceiveStatus = 0;
				chargerFrameReceiveIntervalAccumulator = -1;
			}
		}
		/******CAN charger frame receive section end******/

		/**************Config serial transfer section start**************/
		/*In every 10S interval, after 9.5 sec transfer config data*/
		if((configSerialTransferTimeAccumulator >= 29500) && (configSerialTransferStatus == 0) )
		{
			configSerialTransferStatus = 1;
		}
		else if((configSerialTransferTimeAccumulator < 30000) && (configSerialTransferStatus == 0) )
		{
			configSerialTransferTimeAccumulator += 100;
		}
		/**************Config serial transfer section end**************/

		/****************Buzzer update section start***************/
		if(PF_BuzzerAlertFlag == 1)
		{
			if(PF_BuzzerToggleDelayTimeAccumulator <= (int32_t)buzzerTurn_ON_TimePeriod)
			{
				BUZZER_Set();
			}
			else if(PF_BuzzerToggleDelayTimeAccumulator <= (int32_t)(buzzerTurn_OFF_TimePeriod + buzzerTurn_ON_TimePeriod))
			{
				BUZZER_Clear();
			}
			else
			{
				BUZZER_Clear();
				PF_BuzzerToggleDelayTimeAccumulator = 0;
			}

			PF_BuzzerToggleDelayTimeAccumulator += 100;
		}
		else
		{
			BUZZER_Clear();
			PF_BuzzerToggleDelayTimeAccumulator = 0;
		}
		/****************Buzzer update section end***************/

		/****************RST_SHUTDOWN update section start***************/
#if 0
	    /*Check if RST_IN pin is asserted for @BQ_RST_SHTDWN_TIMEOUT time then send the RST_SHTDWN signal to BQ*/
	    if( (BQ_RST_IN_Get() == 0) && (shutDownAccumulator < (int32_t)BQ_SHTDWN_TIMEOUT))
	    {
	        shutDownAccumulator += 100;

	        if((shutDownAccumulator >= (int32_t)BQ_SHTDWN_TIMEOUT) && (shutDownFlag == 0))
	        {
	            BQ_RST_SHTDWN_Set();  /*After 1sec of this step controller loses it's power as BQ goes to SHUTDWN mode*/
	            shutDownFlag = 1;
	        }
	    }
	    else if( (BQ_RST_IN_Get() == 1) && (shutDownAccumulator > (int32_t)0))
	    {
	        shutDownFlag = 0;
	        shutDownAccumulator = 0;
	    }
#endif
	    if(CAN_Based_ShutdownCommandFlag == 1)
	    {
            BQ_RST_SHTDWN_Set();  /*After 1sec of this step controller loses it's power as BQ goes to SHUTDWN mode*/
	    }
	    /****************RST_SHUTDOWN update section end***************/

	    /****************Ignition update section start***************/
#if (OLED_DISPLAY_FEATURE_STATUS == FEATURE_ENABLE)
	    if(((!IGNITION_2_Get()) == 1) && (ignition_2_StatusLock == 0))
	    {
	        ignition_2_StatusLock = 1;
	        ignition_2_Status ^= 1;

#if SIGNAL_CONTROL_THROUGH_SERIAL == FEATURE_DISABLE)
	        /*check and update final Ignition status*/
	        ((ignition_1_Status == 1) && (ignition_2_Status == 1)) ? (IgnitionKeyStatus = 1) : (IgnitionKeyStatus = 0);
#endif /*SIGNAL_CONTROL_THROUGH_SERIAL*/

	        if((commandProcessingStatus.BMS_ConfigModeStateStatus == 0) && (CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus == 0))
	        {
	        	if( (dischargeRelatedFaultStatus != 1) & (IgnitionKeyStatus == 1) & (BQ_FaultAlertTriggerStatus == 0))
				{
					new_DSGFET_Status = ENABLE_FET;
				}
				else
				{
					new_DSGFET_Status = DISABLE_FET;
				}
				/*check ignition key is turn ON, then switch ON the discharge MOSFET*/
	        	if((bodyDiodeProtectionStatus.discharge_FET_BodyDiodeProtectionStatus == 1) || (new_DSGFET_Status == ENABLE_FET) || (chargeAllowStatus == 1) )
				{
					new_DSGFET_Status = ENABLE_FET;
				}
				else
				{
					new_DSGFET_Status = DISABLE_FET;
				}

				if(new_DSGFET_Status != current_DSGFET_Status)
				{
					(new_DSGFET_Status == DISABLE_FET) ? (DSG_OFF() ) : DSG_ON();
				}

				current_DSGFET_Status = new_DSGFET_Status;
	        }
	    }
	    else if(((!IGNITION_2_Get()) == 0) && (ignition_2_StatusLock == 1))
	    {
	        ignition_2_StatusLock = 0;
	    }
#else
	    ignition_2_Status = 1;
#endif
	    /****************Ignition update section end****************/

	    /****************Charge connection update section start****************/
#if 0
	    if(((CHGFET_AllowFlag == 1) || (chargerConnectionStatus == 1)) && (chargerDetectionFlag == 0))
	    {
	    	chargerDetectionFlag = 1;
	    	ignition_1_Status = 0;

			IgnitionKeyStatus = ((ignition_1_Status == 1) && (ignition_2_Status == 1)) ? 1 : 0;

			switchingStateTransitionStatus = 1;
			switchingStateTransitionAccumulator = -1;
	    }
	    else if(((CHGFET_AllowFlag == 0) && (chargerConnectionStatus == 0)) && (chargerDetectionFlag == 1))
	    {
	    	chargerDetectionFlag = 0;

#if (IGITION_ASSERT_ENABLE_FEATURE == FEATURE_ENABLE)
			ignition_1_Status = (ignitionControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? !IGNITION_1_Get() : CAN_IgnitionKeySignal;
#else
			ignition_1_Status = (ignitionControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? IGNITION_1_Get() : CAN_IgnitionKeySignal;
#endif	/*SIGNAL_CONTROL_THROUGH_SERIAL*/

			IgnitionKeyStatus = ((ignition_1_Status == 1) && (ignition_2_Status == 1)) ? 1 : 0;

			switchingStateTransitionStatus = 1;
			switchingStateTransitionAccumulator = -1;
	    }
#endif
	    if(switchingStateTransitionStatus == 1)
	    {
	    	switchingStateTransitionAccumulator += (switchingStateTransitionAccumulator == -1) ? 1 : 100;

	    	if(switchingStateTransitionAccumulator >= (int32_t)2000)
	    	{
	    		switchingStateTransitionStatus = 0;
	    		switchingStateTransitionAccumulator = -1;
	    	}
	    }

	    /****************Charge connection update section end****************/

		/*****IWDG timer reload section start here*****/
	    if(CAN_Based_RestartCommandFlag == 1)
		{
			;
		}
		else if(IWDG_RelodeStaus == 1)
		{
			/*Reloads IWDG counter*/
			hiwdg.Instance->KR = IWDG_KEY_RELOAD;

			IWDG_RelodeTimeAccumulator = 0;
			IWDG_RelodeStaus = 0;
		}
		else if((IWDG_RelodeStaus == 0) && (IWDG_RelodeTimeAccumulator <= 60000))
		{
			/*Reloads IWDG counter*/
			hiwdg.Instance->KR = IWDG_KEY_RELOAD;

			IWDG_RelodeTimeAccumulator += 100;
		}
		else
		{
			/*After 10 Sec if BMS could not established communication then the Watch-dog fault is triggered and restart the BMS*/
		}

		if((SD_CardProcessStatus == 1) && (IWDG_RelodeTimeAccumulator >= 30000) && (SD_CardFailureUpdateTo_EEPROM_Status == 0))
		{
			skip_SD_CardAccess = 1;
			SD_CardFailureUpdateTo_EEPROM_Status = 1;

			runtimeParamterUpdate((Struct_EEPROM_Runtime_Parameter_Data *)&EEPROM_RuntimeParameter);
		}
		/*****IWDG timer reload section end here*****/

		if((SD_CardProcessStatus == 1) && (IWDG_RelodeTimeAccumulator >= 30000) && (SD_CardFailureUpdateTo_EEPROM_Status == 0))
		{
			skip_SD_CardAccess = 1;
			SD_CardFailureUpdateTo_EEPROM_Status = 1;

			runtimeParamterUpdate((Struct_EEPROM_Runtime_Parameter_Data *)&EEPROM_RuntimeParameter);
		}
		/*****IWDG timer reload section end here*****/

	    /****************RTC time update section start***************/
	    HAL_RTC_GetTime(&hrtc, (RTC_TimeTypeDef *)&RTC_Time, RTC_FORMAT_BIN);
	    HAL_RTC_GetDate(&hrtc, (RTC_DateTypeDef *)&RTC_Date, RTC_FORMAT_BIN);

	    if(RTC_PreviousSec != RTC_Time.Seconds)
	    {
	        RTC_TimeAccumulator++;

	        RTC_PreviousSec = RTC_Time.Seconds;

		    if((BMS_SOC_CalibrationFlag != SOC_INITIALIZED) && (BMS_SOC_CalibrationFlag != SOC_NOT_INITIALIZED))
		    {
		    	SOC_BoardOffsetTimeAccumulator++;
		    }
	    }
	    /****************RTC time update section end***************/

	    /*******section for user command processing start*******/
#if 0
	    if( (commandProcessingStatus.BMS_ConfigModeStateStatus == 1) && (commandProcessingAccumulator.configUpdateModeTimeoutAccumulator < USER_COMMAND_CONFIG_UPDATE_MODE_TIMEOUT) )
	    {
	    	commandProcessingAccumulator.configUpdateModeTimeoutAccumulator += (commandProcessingAccumulator.configUpdateModeTimeoutAccumulator == -1) ? 1 : 100;
	    }
#endif

		/*Timeout handling after partially or corrupted or wrong configuration is received.*/
		if(CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus == 1)
		{
			CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameTimeoutAccumulator +=
					(CAN_Based_ConfigUpdate.CAN_BasedConfigUpdateFrameTimeoutAccumulator == -1) ? 1: 100;

			SF_LED_Toggle();
		}

	    if(((CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus == 1) /*|| (commandProcessingStatus.BMS_ConfigModeStateStatus == 1)*/) && (reset_BMS_Status == 0))
	    {
	    	IWDG_RelodeStaus = 1; /*Set the @IWDG_RelodeStaus if BMS is in config update mode, @PendSV_Handler will not be triggerd, so @IWDG_RelodeStaus can not be updated from @PendSV_Handler*/
	    }
	    /*******section for user command processing end*******/
	}
}
/*********************************** Timer related ISR callback end here ********************************/

/****************************** GPIO PORT related ISR callback start here *******************************/

void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin)
{
	/*check for Ignition pin interrupt*/
	if(GPIO_Pin == IGNITION_1_Pin)
	{
		ignitionControlSignalSource = SIGNAL_FROM_GPIO_PIN;

#if (IGITION_ASSERT_ENABLE_FEATURE == FEATURE_ENABLE)
		ignition_1_Status = (ignitionControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? !IGNITION_1_Get() : CAN_IgnitionKeySignal;
#else
		ignition_1_Status = (ignitionControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? IGNITION_1_Get() : CAN_IgnitionKeySignal;
#endif	/*SIGNAL_CONTROL_THROUGH_SERIAL*/

		IgnitionKeyStatus = ((ignition_1_Status == 1) && (ignition_2_Status == 1)) ? 1 : 0;

	    if(/*(commandProcessingStatus.BMS_ConfigModeStateStatus == 0) &&*/ (CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus == 0))
	    {
	    	if((dischargeRelatedFaultStatus != 1) && (IgnitionKeyStatus == 1) && (BQ_FaultAlertTriggerStatus == 0))
			{
				new_DSGFET_Status = ENABLE_FET;
			}
			else
			{
				new_DSGFET_Status = DISABLE_FET;
			}
			/*check ignition key is turn ON, then switch ON the discharge MOSFET*/
	    	if((bodyDiodeProtectionStatus.discharge_FET_BodyDiodeProtectionStatus == 1) || (new_DSGFET_Status == ENABLE_FET) || (chargeAllowStatus == 1))
			{
				new_DSGFET_Status = ENABLE_FET;
			}
			else
			{
				new_DSGFET_Status = DISABLE_FET;
			}

			if(new_DSGFET_Status != current_DSGFET_Status)
			{
				(new_DSGFET_Status == DISABLE_FET) ? (DSG_OFF() ) : DSG_ON();
			}

			current_DSGFET_Status = new_DSGFET_Status;
	    }
	}
	else if(GPIO_Pin == CHG_DETECT_Pin)
	{
		chargeControlSignalSource 		= SIGNAL_FROM_GPIO_PIN;

#if (IGITION_ASSERT_ENABLE_FEATURE == FEATURE_ENABLE)
		chargerDetectionFlag = (chargeControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? !CHG_DETECT_Get() : CAN_ChargeDetectSignal;
#else
		chargerDetectionFlag = (chargeControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? CHG_DETECT_Get() : CAN_ChargeDetectSignal;
#endif	/*SIGNAL_CONTROL_THROUGH_SERIAL*/
	}
}

extern volatile uint8_t allowPendSV_TriggerStatus;

#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_DISABLE)
extern volatile uint8_t clearAlarmStatus;
#endif

void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin)
{
	/*check for Alert Pin interrupt*/
	if(GPIO_Pin == ALERT_Pin)
	{
		if(allowPendSV_TriggerStatus == 1)
		{
#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_ENABLE)
			HAL_TIM_Base_Start_IT(&htim3);
#else
			BQ_FaultAlertTriggerStatus = 1;
			clearAlarmStatus = 1;
			DSG_OFF();
			current_DSGFET_Status = DISABLE_FET;
#endif
		}
	}

	/*check for Ignition pin interrupt*/
	if(GPIO_Pin == IGNITION_1_Pin)
	{
		ignitionControlSignalSource = SIGNAL_FROM_GPIO_PIN;

#if (IGITION_ASSERT_ENABLE_FEATURE == FEATURE_ENABLE)
		ignition_1_Status = (ignitionControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? !IGNITION_1_Get() : CAN_IgnitionKeySignal;
#else
		ignition_1_Status = (ignitionControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? IGNITION_1_Get() : CAN_IgnitionKeySignal;
#endif	/*SIGNAL_CONTROL_THROUGH_SERIAL*/

		IgnitionKeyStatus = ((ignition_1_Status == 1) && (ignition_2_Status == 1)) ? 1 : 0;

	    if(/*(commandProcessingStatus.BMS_ConfigModeStateStatus == 0) &&*/ (CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus == 0))
	    {
	    	if( (dischargeRelatedFaultStatus != 1) && (IgnitionKeyStatus == 1) && (BQ_FaultAlertTriggerStatus == 0))
			{
				new_DSGFET_Status = ENABLE_FET;
			}
			else
			{
				new_DSGFET_Status = DISABLE_FET;
			}
			/*check ignition key is turn ON, then switch ON the discharge MOSFET*/
	    	if((bodyDiodeProtectionStatus.discharge_FET_BodyDiodeProtectionStatus == 1) || (new_DSGFET_Status == ENABLE_FET) || (chargeAllowStatus == 1))
			{
				new_DSGFET_Status = ENABLE_FET;
			}
			else
			{
				new_DSGFET_Status = DISABLE_FET;
			}

			if(new_DSGFET_Status != current_DSGFET_Status)
			{
				(new_DSGFET_Status == DISABLE_FET) ? (DSG_OFF()) : (DSG_ON());
			}

			current_DSGFET_Status = new_DSGFET_Status;
	    }
	}
	else if(GPIO_Pin == CHG_DETECT_Pin)
	{
		chargeControlSignalSource 		= SIGNAL_FROM_GPIO_PIN;

#if (IGITION_ASSERT_ENABLE_FEATURE == FEATURE_ENABLE)
		chargerDetectionFlag = (chargeControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? !CHG_DETECT_Get() : CAN_ChargeDetectSignal;
#else
		chargerDetectionFlag = (chargeControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? CHG_DETECT_Get() : CAN_ChargeDetectSignal;
#endif	/*SIGNAL_CONTROL_THROUGH_SERIAL*/
	}
}
/****************************** GPIO PORT related ISR callback end here *******************************/

