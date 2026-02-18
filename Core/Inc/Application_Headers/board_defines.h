/*
 * BQ76952_ProjectHeader.h
 *
 *  Created on: 28-Jan-2021
 *      Author: Admin
 */


#ifndef BOARD_DEFINE_H_
#define BOARD_DEFINE_H_

#include "bms_config.h"
#include "bq769xx.h"
#include "main.h"

#define DSGFET_BIT_POS			0
#define CHGFET_BIT_POS			2
#define ENABLE_FET              0
#define DISABLE_FET             1

//#define BQ_RST_IN_Get()			HAL_GPIO_ReadPin(BQ_RST_IN_GPIO_Port, BQ_RST_IN_Pin)
#define IGNITION_1_Get()		HAL_GPIO_ReadPin(IGNITION_1_GPIO_Port, IGNITION_1_Pin)
#define CHG_DETECT_Get()		HAL_GPIO_ReadPin(CHG_DETECT_GPIO_Port, CHG_DETECT_Pin)
#define DP_1_Get()				HAL_GPIO_ReadPin(DP_1_GPIO_Port, DP_1_Pin)
#define DP_2_Get()				HAL_GPIO_ReadPin(DP_2_GPIO_Port, DP_2_Pin)
#define DP_3_Get()				HAL_GPIO_ReadPin(DP_3_GPIO_Port, DP_3_Pin)

#define BQ_RST_SHTDWN_Set()		HAL_GPIO_WritePin(BQ_RST_SHTDWN_GPIO_Port, BQ_RST_SHTDWN_Pin, GPIO_PIN_SET)
#define BQ_RST_SHTDWN_Clear()	HAL_GPIO_WritePin(BQ_RST_SHTDWN_GPIO_Port, BQ_RST_SHTDWN_Pin, GPIO_PIN_RESET)

#define DSG_ON()				HAL_GPIO_WritePin(DFETOFF_GPIO_Port, DFETOFF_Pin, GPIO_PIN_SET)
#define DSG_OFF()				HAL_GPIO_WritePin(DFETOFF_GPIO_Port, DFETOFF_Pin, GPIO_PIN_RESET)

#define BUZZER_Set()			HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_SET)
#define BUZZER_Clear()			HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, GPIO_PIN_RESET)

#define PF_LED_Set()   			HAL_GPIO_WritePin(PF_LED_GPIO_Port, PF_LED_Pin, GPIO_PIN_SET)
#define PF_LED_Clear() 			HAL_GPIO_WritePin(PF_LED_GPIO_Port, PF_LED_Pin, GPIO_PIN_RESET)
#define PF_LED_Toggle()			HAL_GPIO_TogglePin(PF_LED_GPIO_Port, PF_LED_Pin)

#define HEART_BEAT_LED_Set()    HAL_GPIO_WritePin(HEART_BEAT_LED_GPIO_Port, HEART_BEAT_LED_Pin, GPIO_PIN_SET)
#define HEART_BEAT_LED_Clear()  HAL_GPIO_WritePin(HEART_BEAT_LED_GPIO_Port, HEART_BEAT_LED_Pin, GPIO_PIN_RESET)
#define HEART_BEAT_LED_Toggle()	HAL_GPIO_TogglePin(HEART_BEAT_LED_GPIO_Port, HEART_BEAT_LED_Pin)

#define SF_LED_Set()    		HAL_GPIO_WritePin(SF_LED_GPIO_Port, SF_LED_Pin, GPIO_PIN_SET)
#define SF_LED_Clear()  		HAL_GPIO_WritePin(SF_LED_GPIO_Port, SF_LED_Pin, GPIO_PIN_RESET)
#define SF_LED_Toggle()			HAL_GPIO_TogglePin(SF_LED_GPIO_Port, SF_LED_Pin)

#define BLE_Power_HIGH()        HAL_GPIO_WritePin(BLE_Power_GPIO_Port, BLE_Power_Pin, GPIO_PIN_SET)
#define BLE_Power_LOW()         HAL_GPIO_WritePin(BLE_Power_GPIO_Port, BLE_Power_Pin, GPIO_PIN_RESET)

#define HEART_BEAT_ON()     	HEART_BEAT_LED_Set()
#define HEART_BEAT_OFF()    	HEART_BEAT_LED_Clear()

#define EEPROM_WP_Set()			HAL_GPIO_WritePin(EEPROM_WP_GPIO_Port, EEPROM_WP_Pin, GPIO_PIN_SET)
#define EEPROM_WP_Clear()		HAL_GPIO_WritePin(EEPROM_WP_GPIO_Port, EEPROM_WP_Pin, GPIO_PIN_RESET)

#define EEPROM_HOLD_Set()		HAL_GPIO_WritePin(EEPROM_HOLD_GPIO_Port, EEPROM_HOLD_Pin, GPIO_PIN_SET)
#define EEPROM_HOLD_Clear()		HAL_GPIO_WritePin(EEPROM_HOLD_GPIO_Port, EEPROM_HOLD_Pin, GPIO_PIN_RESET)

#define LDO_POWER_ON()			HAL_GPIO_WritePin(LDO_Control_GPIO_Port, LDO_Control_Pin, GPIO_PIN_SET)
#define LDO_POWER_OFF()			HAL_GPIO_WritePin(LDO_Control_GPIO_Port, LDO_Control_Pin, GPIO_PIN_RESET)

#define CAN_STB_HIGH()          HAL_GPIO_WritePin(CAN_STB_GPIO_Port, CAN_STB_Pin, GPIO_PIN_SET)
#define CAN_STB_LOW()           HAL_GPIO_WritePin(CAN_STB_GPIO_Port, CAN_STB_Pin, GPIO_PIN_RESET)

#define CAN_STB_2_HIGH()        HAL_GPIO_WritePin(CAN_STB_2_GPIO_Port, CAN_STB_2_Pin, GPIO_PIN_SET)
#define CAN_STB_2_LOW()         HAL_GPIO_WritePin(CAN_STB_2_GPIO_Port, CAN_STB_2_Pin, GPIO_PIN_RESET)

#define RS485_RE_DE_HIGH()      HAL_GPIO_WritePin(RS485_RE_DE_GPIO_Port, RS485_RE_DE_Pin, GPIO_PIN_SET)
#define RS485_RE_DE_LOW()       HAL_GPIO_WritePin(RS485_RE_DE_GPIO_Port, RS485_RE_DE_Pin, GPIO_PIN_RESET)

#define USART_TRANSMIT(handler, txBuffer, len, delay) 	(HAL_UART_Transmit(handler, txBuffer, len, delay))
#define USART_RECEIVE_IT(handler, rxBuffer, len)		(HAL_UART_Receive_IT(handler, rxBuffer, len))

typedef struct
{
	uint8_t COV_Fault;
	uint8_t CUV_Fault;
	uint8_t OCD_Fault;
	uint8_t OCDL_Fault;
	uint8_t OCC_Fault;
	uint8_t SCD_Fault;
	uint8_t SCDL_Fault;

	uint8_t OTF_Fault;
	uint8_t UTF_Fault;
	uint8_t OTINT_Fault;
	uint8_t OTD_Fault;
	uint8_t OTC_Fault;
	uint8_t UTINT_Fault;
	uint8_t UTD_Fault;
	uint8_t UTC_Fault;
    uint8_t reverseCurrentFault;

	uint8_t SUV_PF;
	uint8_t SOV_PF;
	uint8_t CFETF_PF;
	uint8_t DFETF_PF;
	uint8_t SCDL_PF;
    uint8_t OCDL_PF;    /*Controller implemented permanent fail*/

    uint8_t POV_Fault;
    uint8_t PUV_Fault;

	uint8_t SafetyStatus;
	uint8_t PermanentFail;

} Struct_BQ769xx_Faults;

typedef enum
{
	SOC_NOT_INITIALIZED		= -1,
	SOC_INITIALIZED			= 0,
	SOC_RESET_ALLOWED		= 1,
	SOC_RESET_NOT_ALLOWED	= 2

}Enum_SOC_Calibration_Initiaization_Status;

typedef enum
{
	SIGNAL_FROM_CAN_COMMAND,
	SIGNAL_FROM_GPIO_PIN
}Enum_Input_Control_Signal_Source;

typedef struct
{
	int16_t cell_1_VoltRef;
	int32_t corruptionRecoveryTriggerDelay;
	uint8_t corruptionStatus;
}Struct_Cell_1_Volt_CorruptionAnalysis;

typedef enum
{
	 USER_CONFIG_NOT_CONFIGURE,
	 USER_CONFIG_FEATURE_ENABLE,
	 USER_CONFIG_FEATURE_DISABLE

}Enum_User_Config_Feature_State;

typedef struct
{
	Enum_User_Config_Feature_State NON_CAN_ChargingFaultFeature;
	Enum_User_Config_Feature_State DOD_ControlFeature;
	Enum_User_Config_Feature_State GPIO_AssertionFeature;
	Enum_User_Config_Feature_State cellBalancingLimitFeature;
	Enum_User_Config_Feature_State parallelContactorFeature;
}Struct_User_Config_Features;

void delay(volatile uint32_t);

void terminalPrintFunction();

void pendingPendSVException(void);		/*Pend the pendsv exception */

int16_t start_BMS(void);			/*project code flow start from this function, Note: call this function only in main function*/

void task_Handler(void);

void checkAndUpdate_MOSFET_InitialStatus(void);		/*Below function control DCHG, DDSG, CFETOFF, DFETOFF during initialization time*/

/*Function filter voltage spike comes due to autonomous balancing*/
uint16_t filterCellVoltage(int16_t cellVoltage[], const uint8_t cellBalanceFlag[] );

void BMS_SOC_Update(int32_t accumulatedCharge, uint8_t chargeTerminationStatus,uint8_t presentStateStatus, int32_t loopSpeed);

void analyzeRegenerationCurrent(int32_t current, int32_t loopSpeed);

void analyzeThermalRunaway(int16_t maxCellTemp, int32_t loopSpeed);

float exponentialSignalFilter(float presentInputSignalValue, int32_t loopSpeed);

void prechargeAnalysis(int32_t inputSignal, int32_t loopSpeed);

void analyse_ADC_BasedPackVoltage(void);

#endif /* BOARD_DEFINE_H_ */
