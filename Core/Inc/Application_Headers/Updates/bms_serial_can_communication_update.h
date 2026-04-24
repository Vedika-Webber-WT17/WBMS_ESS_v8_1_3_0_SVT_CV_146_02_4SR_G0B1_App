/*
 * bms_serial_can_communication_update.h
 *
 *  Created on: Jan 6, 2022
 *      Author: Admin
 */

#ifndef INC_APPLICATION_HEADERS_UPDATES_BMS_SERIAL_CAN_COMMUNICATION_UPDATE_H_
#define INC_APPLICATION_HEADERS_UPDATES_BMS_SERIAL_CAN_COMMUNICATION_UPDATE_H_

#include <stdint.h>
#include "bms_config.h"

#if (CAN_PROTOCOL_FEATURE_STATUS == FEATURE_ENABLE)

#define EXTD_FILTER_ID					0x18000000U
#define EXTD_TX_ID						0x1801A1F0U

#define STD_FILTER_ID					0x180
#define STD_TX_ID						0x180
#define CONFIG_STD_TX_ID				0x205

/**************CAN Charger frame includes start*****************/
#define CHGR_INIT_RESPONSE_EXTD_TX_ID	0x1806C1B1U
#define CHGR_REPEATED_DATA_EXTD_TX_ID	0x1806C3B3U

#define CHGR_EXTD_FILTER_ID_START		0x1806B0C0U
#define CHGR_EXTD_FILTER_ID_END			0x1806B4C4U

/**************CAN Charger frame includes end*****************/

#define CLIENT_DATA_LENGTH				0x08U

#define CAN_DIRTY_DELAY_COUNTS 			500U
#define CAN_DIRTY_DELAY_WAIT_COUNT 		100U

typedef struct
{
	uint32_t client_ID;
	uint8_t indexNumber;
	uint8_t rxData[CLIENT_DATA_LENGTH];

}Struct_Client_Data;

typedef struct
{
	uint8_t hardwareFault;
	uint8_t temperatureFault;
	uint8_t inputVoltageFault;
	uint8_t inputVoltageStatus;
	uint8_t outputOverCurrent;
	uint8_t chargingStatus;
	uint8_t communicationStatus;
	uint8_t batteryConnectionStatus;
	uint8_t outputShortCircuit;
	uint8_t outputOverVoltage;
	uint8_t outputUnderCurrent;

}Struct_Charger_Faults;

typedef struct
{
	uint8_t CAN_BasedConfigUpdateEachFrameStatus[CAN_BASED_CONFIG_UPDATE_TOTAL_FRAME];
	uint8_t CAN_BasedConfigUpdateFrameCounter;
	uint8_t CAN_BasedConfigUpdateFrameReceiveStart;
	int32_t CAN_BasedConfigUpdateFrameTimeoutAccumulator;
	uint8_t commandProcessingError;
	uint8_t configurationRequest;
	uint8_t enterConfigurationUpdateModeStatus;
	uint8_t frameAnalyzeLockStatus;
	uint8_t requested_BMS_Address;

	int32_t AFE_RefreshAccumulator;
}Struct_CAN_Based_ConfigUpdate;

int16_t charger_CAN_Communication(void);

int16_t serial_CAN_Communication(int32_t);

void update_BMS_ConfigurationThrough_CAN(void);
#endif /*CAN_PROTOCOL_FEATURE_STATUS*/

#endif /* INC_APPLICATION_HEADERS_UPDATES_BMS_SERIAL_CAN_COMMUNICATION_UPDATE_H_ */
