/************************************************
*	Developer	:Jyoti Ranjan Swain				*
*	Project		:BMS with BQ769xx				*
*	Start		:03-12-2020						*
*												*
*		 										*
*		##WEBBER ELECTRO CORP##					*
*												*
*												*
************************************************/

#include <stdio.h>

#include "main.h"
#include "wec_std_library.h"
#include "board_defines.h"
#include "peripherals.h"

#include "bq769xx.h"
#include "bms_auto_addressing.h"
#include "fault_and_recovery.h"
#include "bms_auto_addressing.h"

#include "state_update.h"
#include "charge_termination_update.h"
#include "cellbalancing_update.h"
#include "permanent_fail_and_safety_status_led_update.h"
#include "bodydiode_protection_update.h"
#include "bq769xx_data_memory_config_update.h"
#include "ssd1306_128_32_oled_display_update.h"
#include "bms_serial_can_communication_update.h"
#include "eeprom_update.h"
#include "user_command_process_update.h"
#include "sop_table_update.h"
#include "sd_card_update.h"
#include "can_charger_cv_control_loop_update.h"
#include "charge_allow_update.h"
#include "sd_card_data_retrieve_update.h"
#include "temperature_sensor_update.h"
#include "m95p32_eeprom_update.h"
#include "m95p32_eeprom_data_retrieve_update.h"
#include "precharge_feature_update.h"

/*written by @checkAndUpdate_MOSFET_InitialStatus, @readFrom_EEPROM_AndUpdate_BMS_Config and read by @readFrom_EEPROM_AndUpdate_BMS_Config, @send_BMS_DataToClientThrough_CAN, @terminalPrintFunction*/
volatile uint16_t BMS_RestartCounter = 0;

/*written by @checkAndUpdate_MOSFET_InitialStatus, @ignition_PIN_Handler and @checkAndUpdate_MOSFET_InitialStatus, read by @terminalPrintFunction,  @start_BMS, @send_BMS_DataToClientThrough_CAN */
volatile uint8_t IgnitionKeyStatus = 0;

/*written by @checkAndUpdate_MOSFET_InitialStatus, @PendSV_Handler, @chargerDetection_PIN_Callback, @ignition_PIN_Callback and read by @PendSV_Handler, @chargerDetection_PIN_Callback, @ignition_PIN_Callback, @send_BMS_DataToClientThrough_CAN*/
volatile uint8_t chargerDetectionFlag = 1;

volatile uint8_t CAN_ChargeDetectSignal;
volatile uint8_t chargeControlSignalSource = SIGNAL_FROM_CAN_COMMAND;

volatile uint8_t CAN_IgnitionKeySignal;
volatile uint8_t ignitionControlSignalSource = SIGNAL_FROM_GPIO_PIN;

/*Written by @PendSV_Handler, @HAL_TIM_PeriodElapsedCallback, @HAL_GPIO_EXTI_Rising_Callback, @HAL_GPIO_EXTI_Falling_Callback,
 * and read by @PendSV_Handler, @HAL_TIM_PeriodElapsedCallback, @HAL_GPIO_EXTI_Rising_Callback, @HAL_GPIO_EXTI_Falling_Callback, @analyzeRegenerationCurrent, @chargeAllowAnalyze*/
volatile uint8_t chargeRelatedFaultStatus;
volatile uint8_t dischargeRelatedFaultStatus;

/*Written by @PendSV_Handler, @HAL_TIM_PeriodElapsedCallback, @HAL_GPIO_EXTI_Rising_Callback and @userCommandProcess,
 * 	 read by @PendSV_Handler @HAL_TIM_PeriodElapsedCallback, @HAL_GPIO_EXTI_Rising_Callback*/
volatile uint8_t current_DSGFET_Status	= DISABLE_FET;
volatile uint8_t current_CHGFET_Status	= DISABLE_FET;
volatile uint8_t new_CHGFET_Status		= DISABLE_FET;
volatile uint8_t new_DSGFET_Status		= DISABLE_FET;

//volatile uint8_t current_PCHGFET_Status	= DISABLE_FET;
//volatile uint8_t new_PCHGFET_Status		= DISABLE_FET;

/*This status is implemented to toggle DSGFET to help in charger detection. when CUV fault is triggered and no other fault is present at that time.
 * written by @PendSV_Handler, and read by @PendSV_Handler, @HAL_TIM_PeriodElapsedCallback, @HAL_GPIO_EXTI_Rising_Callback*/
volatile uint8_t chargeAllowStatus;

/*FET status read back from BQ, variable is used to transmit through CAN bus matrix, written by @PendSV_Handler, @userCommandProcess, read by @send_BMS_DataToClientThrough_CAN, @sendDiagnosticData*/
volatile uint8_t BQ_ReedBack_CHGFET_Status, BQ_ReedBack_DSGFET_Status;

/*Written by @PendSV_Handler, read by @PendSV_Handler*/
static volatile uint32_t switchState, oldSwitchState;	/*Variable is used to hold all faults and manual switch state status and control FET when change is detected.*/

/* variables below written by @PendSV_Handler, read by @PendSV_Handler and @terminalPrintFunction*/
volatile int32_t BQ_AccumulatedChargeIntegralPart;

/*Written by @PendSV_Handler, read by @PendSV_Handler @send_BMS_DataToClientThrough_CAN and @terminalPrintFunction*/
volatile uint8_t read_BQ_SleepStateStatus = 0;      		/* 0 means NORMAL mode, 1 means SLEEP mode*/
static uint8_t sendSleepDisableSubcommandStatus = 0;        /*It is written by @PendSV_Handler, read by @PendSV_Handler*/

volatile uint8_t BQ_ADC_ScanCompleteFlag;		/*It is written by @TC2_Handler_Callback, read by @PendSV_Handler*/

#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_ENABLE)
/*If BQ769xx alert missed for @BQ_ALERT_TIMEOUT_DELAY time controller forcefully call @PendSV_Handler.
 * It is written by @PendSV_Handler and @HAL_TIM_PeriodElapsedCallback, read by @start_BMS*/
volatile int32_t BQ_AlertTimeoutAccumulator = 0;
#endif

static int32_t BMS_LoopSpeed = CORE_RUN_MODE_LOOP_SPEED;      			/*Written by @PendSV_Handler, read by @PendSV_Handler and @terminalPrintFunction*/
static int32_t terminalPrintDelayThreshold   = TERMINAL_PRINT_DELAY;	/*Written by @PendSV_Handler, read by @PendSV_Handler*/
static int32_t terminalPrintDelayAccumulator = TERMINAL_PRINT_DELAY;

/*********************COV Fault**************************/
static uint8_t COV_FaultStatus = 0;                   /*Written by @PendSV_Handler, read by @PendSV_Handler, @start_BMS and @terminalPrintFunction*/

/*It is Written by @PendSV_Handler, @readFrom_EEPROM_AndUpdate_BMS_Config and @BMS_PresentStateCheckAndUpdate, read by @PendSV_Handler and @updateUserConfigTo_EEPROM*/
volatile Struct_Fault_Parameters COV_FaultConfig =
{
	.faultThreshold			= COV_FAULT_THRESHOLD,
	.faultTriggerDelay		= COV_FAULT_TRIGGER_DELAY,

	.recoveryThreshold_1	= COV_FAULT_RECOVERY_THRSHLD_1,
	.recoveryDelay_1		= COV_FAULT_RECOVERY_DELAY_1,

	.recoveryThreshold_2	= COV_FAULT_RECOVERY_THRSHLD_2,
	.recoveryDelay_2		= COV_FAULT_RECOVERY_DELAY_2
};
static Struct_Fault_Accumulators COV_FaultAccumulator = { -1, -1, -1 };

/*********************CUV Fault**************************/
static uint8_t CUV_FaultStatus = 0;                   /*Written by @PendSV_Handler, read by @PendSV_Handler, @start_BMS and @terminalPrintFunction*/

/*It is Written by @PendSV_Handler, @readFrom_EEPROM_AndUpdate_BMS_Config and @BMS_PresentStateCheckAndUpdate, read by @PendSV_Handler  and @updateUserConfigTo_EEPROM*/
volatile Struct_Fault_Parameters CUV_FaultConfig =
{
	.faultThreshold			= CUV_FAULT_THRESHOLD,
	.faultTriggerDelay		= CUV_FAULT_TRIGGER_DELAY,

	.recoveryThreshold_1	= CUV_FAULT_RECOVERY_THRSHLD_1,
	.recoveryDelay_1		= CUV_FAULT_RECOVERY_DELAY_1,

	.recoveryThreshold_2	= CUV_FAULT_RECOVERY_THRSHLD_2,
	.recoveryDelay_2		= CUV_FAULT_RECOVERY_DELAY_2
};

static Struct_Fault_Accumulators CUV_FaultAccumulator = { -1, -1, -1 };

/*********************POV Fault**************************/
/*It is Written by @PendSV_Handler, @readFrom_EEPROM_AndUpdate_BMS_Config, read by @PendSV_Handler, @sendConfigurationData*/
volatile Struct_Fault_Parameters POV_FaultConfig =
{
	.faultThreshold			= POV_FAULT_THRESHOLD,
	.faultTriggerDelay		= POV_FAULT_TRIGGER_DELAY,

	.recoveryThreshold_1	= POV_FAULT_RECOVERY_THRSHLD_1,
	.recoveryDelay_1		= POV_FAULT_RECOVERY_DELAY_1,

	.recoveryThreshold_2	= POV_FAULT_RECOVERY_THRSHLD_2,
	.recoveryDelay_2		= POV_FAULT_RECOVERY_DELAY_2
};
static Struct_Fault_Accumulators POV_FaultAccumulator = { -1, -1, -1 };

/*********************PUV Fault**************************/
/*It is Written by @PendSV_Handler, @readFrom_EEPROM_AndUpdate_BMS_Config, read by @PendSV_Handler, @sendConfigurationData */
volatile Struct_Fault_Parameters PUV_FaultConfig =
{
	.faultThreshold			= PUV_FAULT_THRESHOLD,
	.faultTriggerDelay		= PUV_FAULT_TRIGGER_DELAY,

	.recoveryThreshold_1	= PUV_FAULT_RECOVERY_THRSHLD_1,
	.recoveryDelay_1		= PUV_FAULT_RECOVERY_DELAY_1,

	.recoveryThreshold_2	= PUV_FAULT_RECOVERY_THRSHLD_2,
	.recoveryDelay_2		= PUV_FAULT_RECOVERY_DELAY_2
};

static Struct_Fault_Accumulators PUV_FaultAccumulator = { -1, -1, -1 };

static uint8_t PUV_FaultStatus;

/*********************DOD Control PUV Fault**************************/
static uint8_t PUV_DOD_ControlFaultStatus = 0;                   /*Written by @PendSV_Handler, read by @PendSV_Handler, @start_BMS and @terminalPrintFunction*/

#if (DOD_CONTROL_PUV_FEATURE == FEATURE_ENABLE)
static int32_t DOD_Control_BAT_Voltage;

/*It is Written by @PendSV_Handler, @readFrom_EEPROM_AndUpdate_BMS_Config and @BMS_PresentStateCheckAndUpdate, read by @PendSV_Handler  and @updateUserConfigTo_EEPROM*/
volatile Struct_Fault_Parameters PUV_DOD_ControlFaultConfig =
{
	.faultThreshold			= PUV_DOD_CONTROL_FAULT_THRESHOLD,
	.faultTriggerDelay		= PUV_DOD_CONTROL_FAULT_TRIGGER_DELAY,

	.recoveryThreshold_1	= PUV_DOD_CONTROL_FAULT_RECOVERY_THRSHLD_1,
	.recoveryDelay_1		= PUV_DOD_CONTROL_FAULT_RECOVERY_DELAY_1,

	.recoveryThreshold_2	= PUV_DOD_CONTROL_FAULT_RECOVERY_THRSHLD_2,
	.recoveryDelay_2		= PUV_DOD_CONTROL_FAULT_RECOVERY_DELAY_2
};

static Struct_Fault_Accumulators PUV_DOD_ControlFaultAccumulator = { -1, -1, -1 };
#endif /*DOD_CONTROL_PUV_FEATURE*/

/***************************************************************************/
#if (REVERSE_CURRENT_FAULT_FEATURE == FEATURE_ENABLE)
volatile Struct_Fault_Parameters DSG_Current_WithChargerFaultConfig =
{
	.faultThreshold			= -2000,	/*System may draw some current due to DC-DC converter, cluster, IOT device etc..*/
	.faultTriggerDelay		= 500,

	.recoveryThreshold_1	= DISCHARGE_CURRENT_THRESHOLD,
	.recoveryDelay_1		= BQ_PROT_RECOVERY_TIME,

	.recoveryThreshold_2	= DISCHARGE_CURRENT_THRESHOLD,
	.recoveryDelay_2		= BQ_PROT_RECOVERY_TIME
};

static Struct_Fault_Accumulators DSG_Current_WithChargerFaultAccumulator = { -1, -1, -1 };
#endif /*REVERSE_CURRENT_FAULT_FEATURE*/
/***************************************************************************/

/*********************OCC 1 Fault**************************/
/*written by @readUserConfigAndUpdateTo_BMS_Configuration and read by @task_Handler, @sendConfigurationData, @sendRuntimeDataToSerialMonitor*/
volatile Struct_Fault_Parameters OCC_L1_FaultConfig =
{
	.faultThreshold			= OCC_L1_FAULT_THRESHOLD,
	.faultTriggerDelay		= OCC_L1_FAULT_TRIGGER_DELAY,

	.recoveryThreshold_1	= OCC_L1_FAULT_RECOVERY_THRSHLD_1,
	.recoveryDelay_1		= OCC_L1_FAULT_RECOVERY_DELAY_1,

	.recoveryThreshold_2	= OCC_L1_FAULT_RECOVERY_THRSHLD_2,
	.recoveryDelay_2		= OCC_L1_FAULT_RECOVERY_DELAY_2
};

static Struct_Fault_Accumulators OCC_L1_FaultAccumulator = { -1, -1, -1 };

static uint8_t OCC_L1_FaultStatus = 0;

/*********************no CAN Charger connect Fault**************************/
static uint8_t non_CAN_ChargerFaultStatus = 0;

#if (NON_CAN_BASED_CHARGER_FAULT == FEATURE_ENABLE)
volatile Struct_Fault_Parameters non_CAN_ChargerFaultConfig =
{
	.faultThreshold			= 500,
	.faultTriggerDelay		= 60000,

	.recoveryThreshold_1	= CHARGE_CURRENT_THRESHOLD,
	.recoveryDelay_1		= BQ_PROT_RECOVERY_TIME,

	.recoveryThreshold_2	= CHARGE_CURRENT_THRESHOLD,
	.recoveryDelay_2		= BQ_PROT_RECOVERY_TIME
};

static Struct_Fault_Accumulators non_CAN_ChargerFaultAccumulator = { -1, -1, -1 };
#endif /*NON_CAN_BASED_CHARGER_FAULT*/

/*It is written by @PendSV_Handler, read by @terminalPrintFunction, @PendSV_Handler, @HAL_TIM_PeriodElapsedCallback, @HAL_GPIO_EXTI_Rising_Callback and @start_BMS,
 * @sendDiagnosticData, @send_BMS_DataToClientThrough_CAN, @SOC_LED_Indication, @CUV_FaultChargeAllowCycle*/
volatile Struct_BQ769xx_Faults BQ_Faults;

/*written by @PendSV_Handler and read by @terminalPrintFunction, @PendSV_Handler, @send_BMS_DataToClientThrough_CAN, @SOC_LED_Indication */
volatile Struct_BMS_CellVolt_And_Current cellVoltageAndCurrent;   //pack pin is with offset 3500

/*Variables below are used only for send data in serial communication*/
volatile int16_t serialPrintCellVoltages[BMS_MAX_CELL_CAPACITY];
volatile uint16_t serialPrintBalanceStatus;

/* variables below written by @PendSV_Handler, read by @PendSV_Handler, @terminalPrintFunction, @send_BMS_DataToClientThrough_CAN*/
volatile int16_t maxCellVoltage, minCellVoltage, cellVoltDifference;
volatile int32_t averageCellVoltage = 0;
volatile uint8_t maxCellVoltageIndex, minCellVoltageIndex;

/*written by @PendSV_Handler, and read by @sendRuntimeDataToSerialMonitor, @PendSV_Handler, @send_BMS_DataToClientThrough_CAN*/
volatile float filteredCurrentValue = 0;

volatile uint16_t 	BQ_WriteBalanceFlagFromSubCommand;              /*It is written by @PendSV_Handler and @start_BMS, read by @terminalPrintFunction, @send_BMS_DataToClientThrough_CAN and @sendDiagnosticData*/

volatile Struct_Tempearature_In_Celsius temperatureInCelsius;     /*It is written by @PendSV_Handler, read by @terminalPrintFunction and @PendSV_Handler, @send_BMS_DataToClientThrough_CAN*/

/*Get the reference of all variable that reinitialized to default value while BMS state changes*/
static Struct_Variables_Reinitialize_Pointer variablesReinitializePointer ={
					/*.cellBalanceConfigPointer			= (Struct_Cell_Balance_Config *)&cellBalanceConfig,*/
					.cellBalanceStatusPointer			= (Struct_Cell_Balance_Status *)&cellBalanceStatus
} ;

/*Written by @checkAndUpdate_MOSFET_InitialStatus, @start_BMS, @task_Handler*/
uint8_t buffer[512];		/*The buffer is used for generic data reading and writing purposes*/

static int32_t I2C_FaultTriggerAccumulator;

/*variable below is used to avoid alert interrupt during BQ data memory initialization
 * written by @HAL_GPIO_EXTI_Falling_Callback, @start_BMS and read by @HAL_GPIO_EXTI_Falling_Callback*/
volatile uint8_t allowPendSV_TriggerStatus = 0;

/*Written by @start_BMS, @HAL_TIM_PeriodElapsedCallback and @PendSV_Handler, read by @HAL_TIM_PeriodElapsedCallback*/
volatile uint8_t IWDG_RelodeStaus;

/*writen by @PendSV_Handler, @HAL_TIM_PeriodElapsedCallback, @HAL_GPIO_EXTI_Falling_Callback and read by @PendSV_Handler, @HAL_TIM_PeriodElapsedCallback, @HAL_GPIO_EXTI_Rising_Callback, @HAL_GPIO_EXTI_Falling_Callback*/
volatile uint8_t BQ_FaultAlertTriggerStatus;

//static uint8_t COV_PreviousFault, POV_PreviousFault, OCC_PreviousFault, idleAfterChargeStatePreviousStatus;
volatile uint8_t both_OFF_ControllerSide_BMS_FaultStatus = 0; /*This variable is used to turn OFF DSG MOSFET when charge related faults triggered, for 7000 mSec*/

#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_DISABLE)
volatile uint8_t clearAlarmStatus = 0;	/*written by @PendSV_Handler @HAL_GPIO_EXTI_Falling_Callback, read by @PendSV_Handler*/

/*written by @HAL_TIM_PeriodElapsedCallback, @PendSV_Handler and read by @PendSV_Handler*/
volatile int16_t loopTimeCompensationAccumulator = 0;
static int16_t loopTimeCompensationAccumulatorSnapshot;
#endif

/*Written by @task_habdler and read by @SENATLA_Charger_CAN_CommunicationSetup*/
volatile int32_t charger_CV_SetCurrent = 0;
volatile int32_t charger_MaxCell_CV_SetCurrent = 0;
volatile int32_t charger_MinCell_CV_SetCurrent = 0;

volatile Struct_Cell_1_Volt_CorruptionAnalysis cell_1_Volt_CorruptionAnalysis;

volatile uint8_t SD_CardProcessStatus;
volatile uint8_t skip_SD_CardAccess;

volatile Struct_User_Config_Features userConfigFeatures = {
		.DOD_ControlFeature = DOD_CONTROL_DEFAULT_STATE,
		.NON_CAN_ChargingFaultFeature = NON_CAN_CHARGER_FAULT_DEFAULT_STATE,
		.cellBalancingLimitFeature = LOW_CELL_BALANCING_DEFAULT_STATE
};

static int32_t CHG_ContactorFailureAccumulator = -1;

static int32_t PackPinRaw_ADC_From_AFE_TS1;
static int32_t PackPinVoltageFrom_AFE_TS1;

volatile int16_t AFE_CC3_Current;
/**********extern symbol section start**********/
extern I2C_HandleTypeDef hi2c1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart5;
extern ADC_HandleTypeDef hadc1;
extern RTC_HandleTypeDef hrtc;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;

extern volatile uint32_t BMS_CycleCount;
extern volatile uint8_t cycleCount_EEPROM_UpdateStatus;

extern volatile uint8_t ignition_1_Status;
extern volatile uint8_t ignition_2_Status;

extern volatile uint8_t MCU_SOP_CurrentLimitFaultStatus;
extern volatile uint8_t chargerConnectionStatus;

extern volatile uint8_t regenerationCurrentAllowStatus;
extern volatile uint8_t firmwareUpdateRequestStatus;

extern volatile int16_t maxCellTemperature;
extern volatile uint8_t thermalRunawayStatus;
extern volatile Struct_Fault_Parameters highTemperatureAlarm_Config;
extern volatile Struct_Fault_Accumulators highTemperatureAlarm_Accumulator;
extern volatile uint8_t highTemperatureAlarmStatus;

extern volatile uint8_t userExitConfigUpdateModeRequest;
extern volatile Struct_ComandProcessing_Status commandProcessingStatus;
extern volatile int8_t SOC_ChargePercentage;

extern volatile Struct_EEPROM_User_Config_Data userConfig;
extern volatile Struct_EEPROM_Runtime_Parameter_Data EEPROM_RuntimeParameter;

extern volatile uint8_t USART_Data_RX_Temp_Buffer;
extern volatile uint8_t RS485_Data_RX_Temp_Buffer;

#if (MICRO_SD_CARD_FEATURE_STATUS == FEATURE_ENABLE)
extern volatile Struct_Config_File config_File;
#endif /*MICRO_SD_CARD_FEATURE_STATUS*/

extern volatile Struct_CV_Config CV_MaxCellControlLoopConfig;
extern volatile Struct_CV_RuntimeParameter CV_MaxCellControlLoopRuntimeParameter;
extern volatile Struct_CV_Config CV_MinCellControlLoopConfig;
extern volatile Struct_CV_RuntimeParameter CV_MinCellControlLoopRuntimeParameter;

extern Struct_Settings_Configuration configuration;
extern Struct_Protection_SCD prot_SCD;
extern Struct_Settings_Configuration configurationRead;
extern Struct_Protection_SCD prot_SCD_Read;

extern volatile int8_t BMS_SOC_CalibrationFlag;
extern volatile Struct_CAN_Based_ConfigUpdate CAN_Based_ConfigUpdate;
extern volatile int32_t controllerAccumulatedCharge;
extern volatile int32_t BMS_Max_Ah_Capacity;
extern volatile int32_t BMS_Initial_Ah_Capacity;

extern volatile uint8_t BLE_PowerOFF_Status;
volatile int32_t BLE_PowerRestartAccumulator;
extern volatile uint8_t CAN_Based_RestartCommandFlag;

extern volatile Struct_User_Config_Features userConfigFeatures;
extern volatile uint16_t BMS_ConfigUpdateAccumulator;

extern volatile uint8_t switchingStateTransitionStatus;
extern volatile Struct_PCHG_Control_Data PCHG_Control_Data;
#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
extern volatile Struct_Auto_Address_Node_Data	autoAddressNodeData;
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/
/**********extern symbol section end**********/

int16_t start_BMS(void)
{
	HEART_BEAT_LED_Set();		/*LED is set to indicate that configuration is updating....*/
	LDO_POWER_ON();

	Timer_Initialize();

	/*Clear error of UART*/
	huart2.Instance->ICR |= USART_ICR_TCBGTCF | USART_ICR_TXFECF | USART_ICR_IDLECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
	USART_RECEIVE_IT(&huart2, (uint8_t *)&USART_Data_RX_Temp_Buffer, 1);

	huart5.Instance->ICR |= USART_ICR_TCBGTCF | USART_ICR_TXFECF | USART_ICR_IDLECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF;
	USART_RECEIVE_IT(&huart5, (uint8_t *)&RS485_Data_RX_Temp_Buffer, 1);
	RS485_RE_DE_LOW();

	/*This delay is used to avoid BQ reset continuously in a noisy supply if all cells are removed and BAT pin is connected,
	 *  if reset happens then AFE could not switch to shutdown state because of continuous restart.*/
	HAL_Delay(5000);
	IWDG_RelodeStaus = 1;

    VREF_BUFF_Initialization();		/*USED FOR ADC internal reference voltage*/

#if (CAN_PROTOCOL_FEATURE_STATUS == FEATURE_ENABLE)
    CAN_Initialization();
    CAN_STB_LOW();

    CAN_2_Initialization();
    CAN_STB_2_LOW();
#endif /*CAN_PROTOCOL_FEATURE_STATUS*/

    /*Reset the AFE*/
    BQ_RST_SHTDWN_Set();
    HAL_Delay(100);
    BQ_RST_SHTDWN_Clear();

    HAL_Delay(500);				/*Delay is used for AFE, to make stable it's clock*/

    powerRestartParameterUpdate((Struct_EEPROM_Runtime_Parameter_Data *)&EEPROM_RuntimeParameter, (Struct_EEPROM_User_Config_Data *)&userConfig);

    write_BQ769xx_DataMemorySettings(0);

	read_BQ769xx_DataMemorySettings();

    /*Verify data memory setting is written properly or not*/
    if((configuration.REG12_Config != configurationRead.REG12_Config) || (configuration.vCell_Mode != configurationRead.vCell_Mode)
        || (prot_SCD.threshold != prot_SCD_Read.threshold))
    {
    	SF_LED_Set();			/*Communication is failed*/
    	PF_LED_Set();

        while(1)
        {
             ;
        }
    }

    HEART_BEAT_LED_Clear();		/*LED is cleared to indicate that configuration is done.*/

    checkAndUpdate_MOSFET_InitialStatus();

    sendCommandOnlySubCommand(RESET_PASSQ);

    buffer[0] = (uint8_t)PRODUCTION_DATA_INTIGRITY;
    writeDataFromSubCommand(MANU_DATA, buffer, 1);

#if (OLED_DISPLAY_FEATURE_STATUS == FEATURE_ENABLE)
    SSD1306_Init();
#endif /*OLED_DISPLAY_FEATURE_STATUS*/

#if (MICRO_SD_CARD_FEATURE_STATUS == FEATURE_ENABLE)
    if(skip_SD_CardAccess == 0)
    {
    	SD_CardProcessStatus = 1;
        SF_LED_Set();
        config_File.SD_CardStatus = SD_Card_Initialize();
        SF_LED_Clear();
    	SD_CardProcessStatus = 0;
    }
    else
    {
    	config_File.SD_CardStatus = 21;
    }
#elif (M95P32_EEPROM_FEATURE_STATUS == FEATURE_ENABLE)
    M95P32_EEPROM_Initial_Setup();
#endif /*MICRO_SD_CARD_FEATURE_STATUS*/

    allowPendSV_TriggerStatus = 1;

    writeWithDirectCommand(ALARM_STATUS, 0xFFFF);

	/* Run the ADC calibration */
	if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
	{
    	SF_LED_Set();			/*Error Indication*/
    	PF_LED_Set();

        while(1)
        {
             ;
        }
	}

	PCHG_Control_Data.PCHG_LoopSpeedAccumulator = 0;
	PCHG_Control_Data.PCHG_Event_Status = PCHG_PENDING_ALLOW;

	while(1)
	{
#if (MICRO_SD_CARD_FEATURE_STATUS == FEATURE_ENABLE)
	    if(skip_SD_CardAccess == 0)
	    {
			SD_CardProcessStatus = 1;
			uSD_CardDataRequestHandle();
			SD_CardProcessStatus = 0;
	    }
#endif

#if (M95P32_EEPROM_FEATURE_STATUS == FEATURE_ENABLE)
		EEPROM_DataRequestHandle();
#endif

		update_BMS_ConfigurationThrough_CAN();

#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_ENABLE)
		/*Below section is used for forcefully call the @PendSV_Handler after @BQ_AlertTimeoutAccumulator expires.*/
		if( (BQ_AlertTimeoutAccumulator >= (int32_t)BQ_ALERT_TIMEOUT_DELAY))
		{
			HAL_I2C_Master_Abort_IT(&hi2c1, SLAVE_ADDRESS);
            HAL_I2C_DeInit(&hi2c1);
            HAL_Delay(5);
            HAL_I2C_Init(&hi2c1);

            BQ_AlertTimeoutAccumulator = 0;
			I2C_FaultTriggerAccumulator++;	/*It indicates number of time I2C communication is failed*/

            sendCommandOnlySubCommand(RESET_PASSQ);

            writeWithDirectCommand(ALARM_STATUS, 0xFFFF);			/*Clear Alarm status*/
		}
#else
	    if((commandProcessingStatus.BMS_ConfigModeStateStatus == 0) && (CAN_Based_ConfigUpdate.enterConfigurationUpdateModeStatus == 0))
	    {
	    	task_Handler();
	    }
#endif
	}
	return 0;
}

void pendingPendSVException(void)
{
	uint32_t *cortex_M0_ICSR = (uint32_t *) 0xE000ED04;		/*processor's interrupt control status register*/

	NVIC_SetPriority(PendSV_IRQn, 2);                       /*set the priority, lowest priority level*/

	*cortex_M0_ICSR = (0x1 << 28U);							/*Now pend the pendsv handler*/
}

static void analyzeCell_1_VoltCorruption(int32_t loopSpeed)
{
    if(cell_1_Volt_CorruptionAnalysis.corruptionStatus == 0)
    {
    	/*Initialization only one time*/
    	if(cell_1_Volt_CorruptionAnalysis.cell_1_VoltRef == 0)
    	{
    		cell_1_Volt_CorruptionAnalysis.cell_1_VoltRef = cellVoltageAndCurrent.cellVoltage[0];
    		cell_1_Volt_CorruptionAnalysis.corruptionRecoveryTriggerDelay = -1;
    	}
    	/*During sleep mode and no current is flowing*/
    	else if((cellVoltageAndCurrent.CC2_Current < 250) && (cellVoltageAndCurrent.CC2_Current > -250)
    			&& (read_BQ_SleepStateStatus == 1))
    	{
    		if(((cell_1_Volt_CorruptionAnalysis.cell_1_VoltRef - CELL_VOLT_CORRUPTION_DELTA) >= cellVoltageAndCurrent.cellVoltage[0]) ||
    				((cell_1_Volt_CorruptionAnalysis.cell_1_VoltRef + CELL_VOLT_CORRUPTION_DELTA) <= cellVoltageAndCurrent.cellVoltage[0]))
			{
    			cellVoltageAndCurrent.cellVoltage[0] = cell_1_Volt_CorruptionAnalysis.cell_1_VoltRef;

    			cell_1_Volt_CorruptionAnalysis.corruptionStatus = 1;
    			cell_1_Volt_CorruptionAnalysis.corruptionRecoveryTriggerDelay = -1;
			}
    		else
    		{
    			cell_1_Volt_CorruptionAnalysis.cell_1_VoltRef = cellVoltageAndCurrent.cellVoltage[0];
    		}
    	}
		else
		{
			cell_1_Volt_CorruptionAnalysis.cell_1_VoltRef = cellVoltageAndCurrent.cellVoltage[0];
		}
    }
    else
    {
		if((((cell_1_Volt_CorruptionAnalysis.cell_1_VoltRef - CELL_VOLT_CORRUPTION_DELTA) < cellVoltageAndCurrent.cellVoltage[0]) &&
				((cell_1_Volt_CorruptionAnalysis.cell_1_VoltRef + CELL_VOLT_CORRUPTION_DELTA) > cellVoltageAndCurrent.cellVoltage[0])) ||
				(cellVoltageAndCurrent.CC2_Current >= 250) || (cellVoltageAndCurrent.CC2_Current <= -250)/* || (read_BQ_SleepStateStatus == 0)*/)
		{
			cell_1_Volt_CorruptionAnalysis.corruptionStatus = 0;
			cell_1_Volt_CorruptionAnalysis.cell_1_VoltRef = cellVoltageAndCurrent.cellVoltage[0];
			cell_1_Volt_CorruptionAnalysis.corruptionRecoveryTriggerDelay = -1;
		}
		else
		{
	    	cell_1_Volt_CorruptionAnalysis.corruptionRecoveryTriggerDelay += (cell_1_Volt_CorruptionAnalysis.corruptionRecoveryTriggerDelay == -1) ? 1 : loopSpeed;

	    	if((int32_t)cell_1_Volt_CorruptionAnalysis.corruptionRecoveryTriggerDelay >= (int32_t)CELL_VOLT_CORRUPTION_RECOVERY_DELAY)
	    	{
				cell_1_Volt_CorruptionAnalysis.corruptionStatus = 0;
				cell_1_Volt_CorruptionAnalysis.cell_1_VoltRef = cellVoltageAndCurrent.cellVoltage[0];
				cell_1_Volt_CorruptionAnalysis.corruptionRecoveryTriggerDelay = -1;
	    	}
	    	else
	    	{
	    		cellVoltageAndCurrent.cellVoltage[0] = cell_1_Volt_CorruptionAnalysis.cell_1_VoltRef;
	    	}
		}
    }
}

void analyse_ADC_BasedPackVoltage(void)
{
	getDataFromSubCommand(DASTATUS6, buffer, 32);
	PackPinRaw_ADC_From_AFE_TS1	= *((int32_t *)buffer + 6);

	/*91: Vout = Vin * (R2 + R1 / R2) i.e BQ_ADCVolt = PackVolt * ((900K_Pullup + 10K_PullDown) / 10K_PullUp)*/
	PackPinVoltageFrom_AFE_TS1 = convertDataIntoVolt(PackPinRaw_ADC_From_AFE_TS1) * 91;
	cellVoltageAndCurrent.PACK_PinVoltage = PackPinVoltageFrom_AFE_TS1;
}

static void cellVoltAndCurrentUpdateTask(void)
{
	getVoltageCurrentFromDirectCommand((Struct_BMS_CellVolt_And_Current *)&cellVoltageAndCurrent);
    cellVoltageAndCurrent.CC2_Current       *= BMS_USER_AMP;
    cellVoltageAndCurrent.stackVoltage      *= BMS_USER_VOLT;
    cellVoltageAndCurrent.stackVoltage		+= 100;			/*100 mvolt offset is added*/
    cellVoltageAndCurrent.PACK_PinVoltage   *= BMS_USER_VOLT;

    getDataFromSubCommand(DASTATUS5, buffer, 22);
    AFE_CC3_Current = (int16_t)((int16_t)buffer[20] | ((int16_t)buffer[21] << 8));
    cellVoltageAndCurrent.CC2_Current = AFE_CC3_Current * 10;

    if((cellVoltageAndCurrent.CC2_Current >= -200) && (cellVoltageAndCurrent.CC2_Current <= 100))
    {
    	cellVoltageAndCurrent.CC2_Current = 0;
    }

    analyse_ADC_BasedPackVoltage();

    if(cellVoltageAndCurrent.PACK_PinVoltage <= 300)
    {
    	cellVoltageAndCurrent.PACK_PinVoltage = 0;
    }

    analyzeCell_1_VoltCorruption(BMS_LoopSpeed);

	filterCellVoltage((int16_t *)cellVoltageAndCurrent.cellVoltage, (const uint8_t *)cellBalanceStatus.balanceFlag);

	filteredCurrentValue = exponentialSignalFilter((float)cellVoltageAndCurrent.CC2_Current, BMS_LoopSpeed);

	for(volatile uint8_t counter = 0; counter < activeCells.maxCellCapacity ; counter++)
	{
		if( ( (activeCells.activeCells >> counter) & 0x1 ) == 0x1)
		{
			if(counter == 0)
			{
				/*store first time of every loop 1st cell voltage to take a reference voltage to compare inside the loop*/
				maxCellVoltage = cellVoltageAndCurrent.cellVoltage[0];
				minCellVoltage = cellVoltageAndCurrent.cellVoltage[0];
				maxCellVoltageIndex = 0;
				minCellVoltageIndex = 0;
			}
			else
			{
				if(maxCellVoltage < cellVoltageAndCurrent.cellVoltage[counter])
				{
					maxCellVoltage = cellVoltageAndCurrent.cellVoltage[counter];
					maxCellVoltageIndex = counter;
				}
				if(minCellVoltage > cellVoltageAndCurrent.cellVoltage[counter])
				{
					minCellVoltage = cellVoltageAndCurrent.cellVoltage[counter];
					minCellVoltageIndex = counter;
				}
			}
		}
	}
	averageCellVoltage = 0;

	for(volatile uint8_t counter = 0; counter < activeCells.maxCellCapacity; counter++)
	{
		if( ( (activeCells.activeCells >> counter) & 0x1 ) == 0x1)
		{
			averageCellVoltage += cellVoltageAndCurrent.cellVoltage[counter];
		}
	}
	averageCellVoltage /= activeCells.totalNumberOfCellsUsed;

	cellVoltDifference = maxCellVoltage - minCellVoltage;

	/*Logic below is used to arrange the cell voltages in sequentially in @serialPrintCellVoltages*/
	WEC_STD_Library_memcpy((void *)serialPrintCellVoltages, (const void *)cellVoltageAndCurrent.cellVoltage, activeCells.totalNumberOfCellsUsed * sizeof(int16_t));

	if(activeCells.totalNumberOfCellsUsed < activeCells.maxCellCapacity)
	{
		serialPrintCellVoltages[activeCells.totalNumberOfCellsUsed - 1] = cellVoltageAndCurrent.cellVoltage[activeCells.maxCellCapacity - 1];
		WEC_STD_Library_memset((void *)&serialPrintCellVoltages[activeCells.totalNumberOfCellsUsed], 0, (activeCells.maxCellCapacity - activeCells.totalNumberOfCellsUsed) * sizeof(int16_t));
	}
}

static void BMS_StateUpdateTask()
{
	checkAndUpdateChargeTerminationCondition((uint8_t *)&chargeTerminationStatus, BMS_PresentStateStatus.presentStateStatus,
				cellVoltageAndCurrent.CC2_Current, minCellVoltage, (Struct_Charge_Termination_Config)chargeTerminationConfig, (Struct_Charge_Termination_Accumulator *)&chargeTerminationAccumulator, BMS_LoopSpeed);

	BMS_PresentStateCheckAndUpdate(cellVoltageAndCurrent.CC2_Current, maxCellVoltage, &variablesReinitializePointer, BMS_LoopSpeed);

	/*When BMS is in charge state disable sleep mode*/
	if( (BMS_PresentStateStatus.presentStateStatus == CHARGE_STATE) && (sendSleepDisableSubcommandStatus == 0) )
	{
		sendCommandOnlySubCommand(SLEEP_DISABLE);

		sendSleepDisableSubcommandStatus = 1;
	}
	else if( (BMS_PresentStateStatus.presentStateStatus != CHARGE_STATE) && (sendSleepDisableSubcommandStatus == 1) )
	{
		sendCommandOnlySubCommand(SLEEP_ENABLE);

		sendSleepDisableSubcommandStatus = 0;
	}
}

static void cellBalancingUpdateTask()
{
	/**************Cell balance section start here******************/
	if((BMS_PresentStateStatus.presentStateStatus == CHARGE_STATE) || (BMS_PresentStateStatus.presentStateStatus == IDLE_AFTER_CHG_STATE) || (BMS_PresentStateStatus.presentStateStatus == IDLE_STATE))
	{
		if(BMS_PresentStateStatus.idleBalancingTimeoutStatus == TIMEOUT_TRIGGERED_CELL_BALANCE_ON)
		{
			WEC_STD_Library_memset((uint8_t *)&cellBalanceStatus, 0, (size_t)sizeof(Struct_Cell_Balance_Status));

			BQ_WriteBalanceFlagFromSubCommand = 0;

			writeDataFromSubCommand(CB_ACTIVE_CELLS, (uint8_t *)&BQ_WriteBalanceFlagFromSubCommand, 2);

			/*NOTE: when idle balance timeout trigger, cell balance should turn OFF, but inside @BMS_PresentStateCheckAndUpdate
			 * BQ driver functions are not called to make the @BMS_PresentStateCheckAndUpdate function independent. So inside @BMS_PresentStateCheckAndUpdate only
			 *  @idleAfterChargeBalancingTimeoutStatus flag is set with @TIMEOUT_TRIGGERED_CELL_BALANCE_ON to indicate timeout triggered and here cell balance turn OFF sub-command is send
			 *  and finally @TIMEOUT_TRIGGERED_CELL_BALANCE_OFF value is assigned to @idleBalancingTimeoutStatus*/
			BMS_PresentStateStatus.idleBalancingTimeoutStatus = TIMEOUT_TRIGGERED_CELL_BALANCE_OFF;
		}
		else if((BMS_PresentStateStatus.presentStateStatus == CHARGE_STATE) || (BMS_PresentStateStatus.idleBalancingTimeoutStatus == TIMEOUT_NOT_TRIGGERED) ||
				(BMS_PresentStateStatus.presentStateStatus == IDLE_AFTER_CHG_STATE))
		{
			if(BQ_Faults.PermanentFail == 0)
			{
				balanceCellVoltage((const int16_t *)cellVoltageAndCurrent.cellVoltage,
						(Struct_Cell_Balance_Config *)&cellBalanceConfig, (Struct_Cell_Balance_Status *)&cellBalanceStatus, BMS_LoopSpeed);

				/*variable below must be clear before set any flag to avoid previous flag to start cell balance*/
				BQ_WriteBalanceFlagFromSubCommand = 0;

				for(volatile uint16_t counter = 0; counter < activeCells.maxCellCapacity; counter++)
				{
						BQ_WriteBalanceFlagFromSubCommand |= (cellBalanceStatus.balanceFlag[counter] & 0x1) << counter;
				}

				writeDataFromSubCommand(CB_ACTIVE_CELLS, (uint8_t *)&BQ_WriteBalanceFlagFromSubCommand, 2);
			}
			else
			{
				BQ_WriteBalanceFlagFromSubCommand = 0;
				writeDataFromSubCommand(CB_ACTIVE_CELLS, (uint8_t *)&BQ_WriteBalanceFlagFromSubCommand, 2);
			}
		}
	}
	else if(cellBalanceStatus.cellBalanceActiveFlag == 1)
	{
		WEC_STD_Library_memset((uint8_t *)&cellBalanceStatus, 0, (size_t)sizeof(Struct_Cell_Balance_Status));

		BQ_WriteBalanceFlagFromSubCommand = 0;

		writeDataFromSubCommand(CB_ACTIVE_CELLS, (uint8_t *)&BQ_WriteBalanceFlagFromSubCommand, 2);
	}
	/**************Cell balance section end here********************/

	/*Logic below is used to arrange the cell balance flag in sequentially in @serialPrintBalanceStatus*/
	serialPrintBalanceStatus = BQ_WriteBalanceFlagFromSubCommand;

	if(activeCells.totalNumberOfCellsUsed < activeCells.maxCellCapacity)
	{
		serialPrintBalanceStatus |= (BQ_WriteBalanceFlagFromSubCommand & 0x8000) >> (activeCells.maxCellCapacity - activeCells.totalNumberOfCellsUsed);

	    serialPrintBalanceStatus &= ~(1 << (activeCells.maxCellCapacity - 1));
	}
}

static void faultsUpdateTask()
{
	COV_FaultStatus = analyseOverFault(COV_FaultStatus, maxCellVoltage, COV_FaultConfig, &COV_FaultAccumulator, BMS_LoopSpeed);

    CUV_FaultStatus = analyseUnderFault(CUV_FaultStatus, minCellVoltage, CUV_FaultConfig, &CUV_FaultAccumulator, BMS_LoopSpeed);

    BQ_Faults.POV_Fault = analyseOverFault(BQ_Faults.POV_Fault, cellVoltageAndCurrent.stackVoltage, POV_FaultConfig, &POV_FaultAccumulator, BMS_LoopSpeed);

    PUV_FaultStatus = analyseUnderFault(PUV_FaultStatus, cellVoltageAndCurrent.stackVoltage, PUV_FaultConfig, &PUV_FaultAccumulator, BMS_LoopSpeed);

#if (DOD_CONTROL_PUV_FEATURE == FEATURE_ENABLE)
    /*DOD control logic start*/
    if((userConfigFeatures.DOD_ControlFeature != USER_CONFIG_FEATURE_DISABLE) && ((PUV_DOD_ControlFaultStatus == 1) ||
    		((controllerAccumulatedCharge <= (int32_t)(BMS_Max_Ah_Capacity - BMS_Initial_Ah_Capacity)) && (cellVoltageAndCurrent.CC2_Current <= DISCHARGE_CURRENT_THRESHOLD))))
    {
    	DOD_Control_BAT_Voltage = cellVoltageAndCurrent.stackVoltage;
    }
	else
	{
		/*Not to trigger fault*/
		DOD_Control_BAT_Voltage = PUV_DOD_ControlFaultConfig.faultThreshold + 1000;
	}

	if(PUV_DOD_ControlFaultStatus == 0)
	{
		PUV_DOD_ControlFaultConfig.recoveryThreshold_1 	= cellVoltageAndCurrent.stackVoltage + 500;
		PUV_DOD_ControlFaultConfig.recoveryThreshold_2 	= cellVoltageAndCurrent.stackVoltage + 500;
	}

    PUV_DOD_ControlFaultStatus = analyseUnderFault(PUV_DOD_ControlFaultStatus, DOD_Control_BAT_Voltage, PUV_DOD_ControlFaultConfig, &PUV_DOD_ControlFaultAccumulator, BMS_LoopSpeed);
    /*DOD control logic end*/
#endif /*DOD_CONTROL_PUV_FEATURE*/
    BQ_Faults.PUV_Fault = (PUV_FaultStatus || PUV_DOD_ControlFaultStatus);

    OCC_L1_FaultStatus = analyseOverFault(OCC_L1_FaultStatus, cellVoltageAndCurrent.CC2_Current, OCC_L1_FaultConfig, &OCC_L1_FaultAccumulator, BMS_LoopSpeed);

    highTemperatureAlarmStatus = analyseOverFault(highTemperatureAlarmStatus, maxCellTemperature, (Struct_Fault_Parameters)highTemperatureAlarm_Config,
    		(Struct_Fault_Accumulators *)&highTemperatureAlarm_Accumulator, BMS_LoopSpeed);

	analyzeThermalRunaway(maxCellTemperature, BMS_LoopSpeed);

#if (SOP_TABLE_FEATURE_STATUS == FEATURE_ENABLE)
	analyze_SOP_Table(cellVoltageAndCurrent.CC2_Current, BMS_LoopSpeed);
#endif /*SOP_TABLE_FEATURE_STATUS*/

#if (NON_CAN_BASED_CHARGER_FAULT == FEATURE_ENABLE)
    non_CAN_ChargerFaultStatus = analyseOverFault(non_CAN_ChargerFaultStatus,
    		((userConfigFeatures.NON_CAN_ChargingFaultFeature != USER_CONFIG_FEATURE_DISABLE) && (chargerConnectionStatus == 0)) ? cellVoltageAndCurrent.CC2_Current : 0,
    		non_CAN_ChargerFaultConfig, &non_CAN_ChargerFaultAccumulator, BMS_LoopSpeed);
#endif /*NON_CAN_BASED_CHARGER_FAULT*/

#if (REVERSE_CURRENT_FAULT_FEATURE == FEATURE_ENABLE)
	BQ_Faults.reverseCurrentFault = analyseUnderFault(BQ_Faults.reverseCurrentFault, (chargerConnectionStatus == 1) ? cellVoltageAndCurrent.CC2_Current : 0, DSG_Current_WithChargerFaultConfig, &DSG_Current_WithChargerFaultAccumulator, BMS_LoopSpeed);
#endif /*REVERSE_CURRENT_FAULT_FEATURE*/

	/*Read safety status*/
	readWithDirectCommand(BATTERY_STATUS, buffer, 2);

	BQ_Faults.SafetyStatus 	= ( (buffer[1] >> 3) & 0x1 );
	BQ_Faults.PermanentFail = ( (buffer[1] >> 4) & 0x1 );

	/*Read safety status*/
	readWithDirectCommand(SAFETY_ALERT_A, buffer, 6);

    /*set the @CUV_Fault if any(BQ CUV or controller CUV) of the CUV fault is triggered*/
	BQ_Faults.CUV_Fault 	= ( ((buffer[1] >> 2) & 0x1) || CUV_FaultStatus);

	/*set the @COV_Fault if any(BQ COV or controller COV) of the COV fault is triggered*/
	BQ_Faults.COV_Fault 	= ( ((buffer[1] >> 3) & 0x1) || COV_FaultStatus );

	BQ_Faults.OCC_Fault		= ( (buffer[1] >> 4) & 0x1 ) || OCC_L1_FaultStatus || non_CAN_ChargerFaultStatus;

	BQ_Faults.SCD_Fault		= ( (buffer[1] >> 7) & 0x1 );

	BQ_Faults.OTINT_Fault	= ( (buffer[3] >> 6) & 0x1 );
	BQ_Faults.UTINT_Fault	= ( (buffer[3] >> 2) & 0x1 );

	BQ_Faults.OCDL_Fault	= ( (buffer[5] >> 5) & 0x1 );
	BQ_Faults.SCDL_Fault	= ( (buffer[5] >> 6) & 0x1 );
    BQ_Faults.OCD_Fault 	= ((buffer[5] >> 7) & 0x1) || ((buffer[1] >> 5) & 0x1) || (MCU_SOP_CurrentLimitFaultStatus); // OCD3 or OCD1

	/*Read Permanent fail status*/
	readWithDirectCommand(PF_STATUS_A, buffer, 3);

	BQ_Faults.SUV_PF 		= ( (buffer[0] >> 0) & 0x1 );
	BQ_Faults.SOV_PF 		= ( (buffer[0] >> 1) & 0x1 );

	BQ_Faults.CFETF_PF 		= ( (buffer[2] >> 0) & 0x1 );
	BQ_Faults.DFETF_PF 		= ( (buffer[2] >> 1) & 0x1 );
	BQ_Faults.SCDL_PF		= ( (buffer[2] >> 7) & 0x1 );

	/*The below faults are controlled by the host controller so @SafetyStatus is not set by BQ769x2 for the below faults. So here @SafetyStatus is set if any fault is triggered. */
	if((BQ_Faults.reverseCurrentFault == 1) || (BQ_Faults.OCC_Fault == 1) || (BQ_Faults.OCD_Fault == 1) || (BQ_Faults.COV_Fault == 1) || (BQ_Faults.CUV_Fault == 1) || (BQ_Faults.OTF_Fault == 1) || (BQ_Faults.UTF_Fault == 1) || (BQ_Faults.OTD_Fault == 1) || (BQ_Faults.OTC_Fault == 1) ||
			(BQ_Faults.UTD_Fault == 1) ||(BQ_Faults.UTC_Fault == 1) || (BQ_Faults.POV_Fault == 1) || (BQ_Faults.PUV_Fault == 1) || (thermalRunawayStatus == 1) || (highTemperatureAlarmStatus == 1))
	{
		BQ_Faults.SafetyStatus = 1;
	}

	if((PCHG_Control_Data.CHGFET_AllowFlag == 0) && (PCHG_Control_Data.PCHGFET_AllowFlag == 0) && (current_CHGFET_Status == DISABLE_FET) && (BQ_Faults.CFETF_PF == 0) && (cellVoltageAndCurrent.CC2_Current >= 500))
	{
		CHG_ContactorFailureAccumulator += (CHG_ContactorFailureAccumulator == -1) ? 1 : BMS_LoopSpeed;

		if(CHG_ContactorFailureAccumulator >= 10000)
		{
			BQ_Faults.CFETF_PF = 1;
			CHG_ContactorFailureAccumulator = -1;
		}
	}
	else if(CHG_ContactorFailureAccumulator > -1)
	{
		CHG_ContactorFailureAccumulator = -1;
	}

    /*Controller implemented faults*/
    if( (BQ_Faults.OCDL_Fault ==1) || (BQ_Faults.SCDL_Fault == 1) || (BQ_Faults.CFETF_PF == 1))
    {
        BQ_Faults.PermanentFail = 1;
        BQ_Faults.SCDL_PF = BQ_Faults.SCDL_Fault;
        BQ_Faults.OCDL_PF = BQ_Faults.OCDL_Fault;
    }
    else
    {
        /*@SCDL_PF is updated from BQ so no need to clear @SCDL_PF*/
        BQ_Faults.OCDL_PF = BQ_Faults.OCDL_Fault;
    }

#if 0
    if(((BQ_Faults.COV_Fault == 1) && (BQ_Faults.COV_Fault != COV_PreviousFault)) || ((BQ_Faults.POV_Fault == 1) && (BQ_Faults.POV_Fault != POV_PreviousFault)) ||
		((BQ_Faults.OCC_Fault == 1) && (BQ_Faults.OCC_Fault != OCC_PreviousFault)) || ((BMS_PresentStateStatus.presentStateStatus == IDLE_AFTER_CHG_STATE) && (BMS_PresentStateStatus.presentStateStatus != idleAfterChargeStatePreviousStatus)))
    {
    	COV_PreviousFault 						= COV_FaultStatus;
    	POV_PreviousFault 						= BQ_Faults.POV_Fault;
    	OCC_PreviousFault						= BQ_Faults.OCC_Fault;
    	idleAfterChargeStatePreviousStatus		= BMS_PresentStateStatus.presentStateStatus;

    	both_OFF_ControllerSide_BMS_FaultStatus = 1;
    	BQ_FaultAlertTriggerStatus = 1;
    }
    else
    {
    	COV_PreviousFault 						= COV_FaultStatus;
    	POV_PreviousFault 						= BQ_Faults.POV_Fault;
    	OCC_PreviousFault						= BQ_Faults.OCC_Fault;
    	idleAfterChargeStatePreviousStatus		= BMS_PresentStateStatus.presentStateStatus;
    }
#endif
}

static void outputControlUpdateTask()
{
	prechargeAnalysis(cellVoltageAndCurrent.CC2_Current, PCHG_Control_Data.PCHG_LoopSpeedAccumulator);

#if (IGITION_ASSERT_ENABLE_FEATURE == FEATURE_ENABLE)
			ignition_1_Status = (ignitionControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? !IGNITION_1_Get() : CAN_IgnitionKeySignal;
#else
			ignition_1_Status = (ignitionControlSignalSource == SIGNAL_FROM_GPIO_PIN) ? IGNITION_1_Get() : CAN_IgnitionKeySignal;
#endif	/*SIGNAL_CONTROL_THROUGH_SERIAL*/

    IgnitionKeyStatus = ((ignition_1_Status == 1) && (ignition_2_Status == 1)) ? 1 : 0;

    chargeRelatedFaultStatus = ((BQ_Faults.POV_Fault == 1) || (BQ_Faults.COV_Fault == 1) || (BQ_Faults.OTC_Fault == 1) ||
    		(BQ_Faults.OTF_Fault == 1) || (BQ_Faults.UTF_Fault == 1) || (BQ_Faults.UTC_Fault == 1) || (BQ_Faults.OCC_Fault == 1) || (thermalRunawayStatus == 1) ||
			(highTemperatureAlarmStatus == 1) || (BQ_Faults.reverseCurrentFault == 1) || (BQ_Faults.CFETF_PF == 1));
    dischargeRelatedFaultStatus = ((BQ_Faults.PUV_Fault == 1) || (BQ_Faults.CUV_Fault == 1) || (BQ_Faults.OTD_Fault == 1) || (BQ_Faults.OTF_Fault == 1) ||
    		(BQ_Faults.UTF_Fault == 1) || (BQ_Faults.UTD_Fault == 1) || (BQ_Faults.OCD_Fault == 1) || (thermalRunawayStatus == 1)  || (highTemperatureAlarmStatus == 1) ||
			(BQ_Faults.reverseCurrentFault == 1) || (BQ_Faults.CFETF_PF == 1));

    /*FET status is forcefully checked, to avoid a bug in the code due to which DSGFET is turned OFF without any fault*/
    if((dischargeRelatedFaultStatus == 0) && (BQ_Faults.SCD_Fault == 0) && (BQ_Faults.OTINT_Fault == 0) && (BQ_Faults.PermanentFail == 0) && (BQ_ReedBack_DSGFET_Status == 0))
    {
        current_DSGFET_Status = DISABLE_FET;

        oldSwitchState = switchState ^ 0xFFFFFFFF;	/*@switchState bits are inverted and stored in @oldSwitchState, to enter into the switching control case.*/
    }
    else if((chargeRelatedFaultStatus == 0) && (BQ_Faults.SCD_Fault == 0) && (BQ_Faults.OTINT_Fault == 0) && (BQ_Faults.PermanentFail == 0) &&
    		(BMS_PresentStateStatus.presentStateStatus != IDLE_AFTER_CHG_STATE) && (BQ_ReedBack_CHGFET_Status == 0))
    {
    	current_CHGFET_Status = DISABLE_FET;

        oldSwitchState = switchState ^ 0xFFFFFFFF;	/*@switchState bits are inverted and stored in @oldSwitchState, to enter into the switching control case.*/
    }
    else if((bodyDiodeProtectionStatus.discharge_FET_BodyDiodeProtectionStatus == 0) && (chargeAllowStatus == 0) && (IgnitionKeyStatus == 0) && (BQ_ReedBack_DSGFET_Status == 1))
    {
        current_DSGFET_Status = ENABLE_FET;

        oldSwitchState = switchState ^ 0xFFFFFFFF;	/*@switchState bits are inverted and stored in @oldSwitchState, to enter into the switching control case.*/
    }

	/*here bitwise operator is used to determine any change in the state*/
	switchState = ((BQ_Faults.CFETF_PF << CFET_FAIL) | (switchingStateTransitionStatus << SWITCH_STATE_TRANSITION) | ((thermalRunawayStatus || highTemperatureAlarmStatus) << THERMAL_RUNAWAY) | (chargeAllowStatus << CHARGE_ALLOW)| (BQ_FaultAlertTriggerStatus << ALERT_FAULT_STATUS) |
			(BQ_Faults.reverseCurrentFault << REVERSE_CURRENT_FLOW) | ((PCHG_Control_Data.CHGFET_AllowFlag /*|| chargerDetectionFlag*/) << CHG_DETECTION) |
		(userExitConfigUpdateModeRequest << USER_CONFIG_UPDATE_MODE_REQUEST) | (regenerationCurrentAllowStatus << REGENERATION_ALLOW) | (BQ_Faults.OCC_Fault << OCC_FAULT) | (BQ_Faults.UTF_Fault << UTF_FAULT) | (BQ_Faults.PUV_Fault<< PUV_FAULT) | (BQ_Faults.POV_Fault << POV_FAULT) |
		(bodyDiodeProtectionStatus.discharge_FET_BodyDiodeProtectionStatus << DSG_FET_BODY_DIODE_PROT) | (bodyDiodeProtectionStatus.charge_FET_BodyDiodeProtectionStatus << CHG_FET_BODY_DIODE_PROT) |
		( (BMS_PresentStateStatus.presentStateStatus == IDLE_STATE) ? (1 << SWTCH_STATE_IDLE) : (0 << SWTCH_STATE_IDLE) ) |
		( (BMS_PresentStateStatus.presentStateStatus == CHARGE_STATE) ? (1 << SWTCH_STATE_CHARGE) : (0 << SWTCH_STATE_CHARGE) ) |
		( (BMS_PresentStateStatus.presentStateStatus == DISCHARGE_STATE) ? (1 << SWTCH_STATE_DISCHARGE) : (0 << SWTCH_STATE_DISCHARGE) ) |
		( (BMS_PresentStateStatus.presentStateStatus == IDLE_AFTER_CHG_STATE) ? (1 << SWTCH_STATE_IDLE_AFTER_CHG) : (0 << SWTCH_STATE_IDLE_AFTER_CHG) ) |
		(IgnitionKeyStatus << HW_SWITCH_STATE) | (BQ_Faults.OCD_Fault << OCD_FAULT) |
		(BQ_Faults.OTC_Fault << OTC_FAULT) | (BQ_Faults.OTD_Fault << OTD_FAULT) | (BQ_Faults.OTF_Fault << OTF_FAULT) |
		(BQ_Faults.UTC_Fault << UTC_FAULT) | (BQ_Faults.UTD_Fault << UTD_FAULT) | (BQ_Faults.CUV_Fault<< CUV_FAULT) | (BQ_Faults.COV_Fault << COV_FAULT) );

	if(oldSwitchState != switchState)
	{
        if(userExitConfigUpdateModeRequest == 1)
        {
            current_CHGFET_Status = DISABLE_FET;
            current_DSGFET_Status = DISABLE_FET;
            userExitConfigUpdateModeRequest = 0;
        }

		/*check any charge based fault is not triggered and hardware switch is turn ON, then switch ON the charge MOSFET*/
		if((PCHG_Control_Data.CHGFET_AllowFlag == 1) /*&& (chargerDetectionFlag == 1)*/ && (chargeRelatedFaultStatus != 1) && (BMS_PresentStateStatus.presentStateStatus != IDLE_AFTER_CHG_STATE))
		{
			new_CHGFET_Status = ENABLE_FET;
		}
		else
		{
			new_CHGFET_Status = DISABLE_FET;
		}

        if((((bodyDiodeProtectionStatus.charge_FET_BodyDiodeProtectionStatus == 1) || (new_CHGFET_Status == ENABLE_FET)) || (regenerationCurrentAllowStatus == 1)) && (switchingStateTransitionStatus == 0))
		{
			new_CHGFET_Status = ENABLE_FET;
		}
		else
		{
			new_CHGFET_Status = DISABLE_FET;
		}

		if( (dischargeRelatedFaultStatus != 1) && (IgnitionKeyStatus == 1) && (BQ_FaultAlertTriggerStatus == 0))
		{
			new_DSGFET_Status = ENABLE_FET;
		}
		else
		{
			new_DSGFET_Status = DISABLE_FET;
		}
		/*check ignition if key is turn ON, then switch ON the discharge MOSFET*/
		if(((bodyDiodeProtectionStatus.discharge_FET_BodyDiodeProtectionStatus == 1) || (new_DSGFET_Status == ENABLE_FET) || (chargeAllowStatus == 1)) && (switchingStateTransitionStatus == 0))
		{
			new_DSGFET_Status = ENABLE_FET;
		}
		else
		{
			new_DSGFET_Status = DISABLE_FET;
		}

		if(both_OFF_ControllerSide_BMS_FaultStatus == 1)
		{
			new_DSGFET_Status = DISABLE_FET;
			new_CHGFET_Status = DISABLE_FET;
		}

		/*During transition from charging to discharging state, first turn OFF CHG_FET and then turn ON DSG_FET*/
		if((new_CHGFET_Status == DISABLE_FET) && (new_DSGFET_Status == ENABLE_FET))
		{
			if(new_CHGFET_Status != current_CHGFET_Status)
			{
				buffer[0] = (new_CHGFET_Status << CHGFET_BIT_POS);

				writeDataFromSubCommand(FET_CONTROL, buffer, 1);
			}

			if(new_DSGFET_Status != current_DSGFET_Status)
			{
				(new_DSGFET_Status == DISABLE_FET) ? (DSG_OFF()) : (DSG_ON());	//NOTE: Discharge FET is also controlled from @PORT_IRQHandler
	        }
		}
		/*During transition from discharging to charging state, first turn OFF DSG_FET and then turn ON CHG_FET*/
		else
		{
			if(new_DSGFET_Status != current_DSGFET_Status)
			{
				(new_DSGFET_Status == DISABLE_FET) ? (DSG_OFF()) : (DSG_ON());	//NOTE: Discharge FET is also controlled from @PORT_IRQHandler
	        }

			if(new_CHGFET_Status != current_CHGFET_Status)
			{
				buffer[0] = (new_CHGFET_Status << CHGFET_BIT_POS);

				writeDataFromSubCommand(FET_CONTROL, buffer, 1);
			}
		}

		oldSwitchState = switchState;
		current_CHGFET_Status = new_CHGFET_Status;
		current_DSGFET_Status = new_DSGFET_Status;
	}
}

static void serialCommunicationUpdateTask()
{
	BLE_Restart_Sequence(BMS_LoopSpeed);

	if(terminalPrintDelayAccumulator <= 0)
	{
#if(WEBBER_MATLAB_SERIAL_APP == FEATURE_ENABLE)
	    if(BLE_PowerOFF_Status == 0)
	    {
	    	sendRuntimeDataToSerialMonitor(BMS_LoopSpeed);
	    }
#else
		terminalPrintFunction();
#endif	/*WEBBER_MATLAB_SERIAL_APP*/

#if (MICRO_SD_CARD_FEATURE_STATUS == FEATURE_ENABLE)
	    if(skip_SD_CardAccess == 0)
	    {
			SD_CardProcessStatus = 1;
			config_File.SD_CardStatus = SD_Card_DataUpdate();
			SD_CardProcessStatus = 0;
	    }
#endif /*MICRO_SD_CARD_FEATURE_STATUS*/

		terminalPrintDelayAccumulator = terminalPrintDelayThreshold;
	}
	terminalPrintDelayAccumulator -= BMS_LoopSpeed;

	UART_GenericFrameProcess(BMS_LoopSpeed);

#if (M95P32_EEPROM_FEATURE_STATUS == FEATURE_ENABLE)
		analyzeAndUpdateDataTo_M95P32_EEPROM(BMS_LoopSpeed);
#endif /*M95P32_EEPROM_FEATURE_STATUS*/

    /*I2C error handling section start*/
	if(hi2c1.ErrorCode != HAL_I2C_ERROR_NONE)
    {
        HAL_I2C_Master_Abort_IT(&hi2c1, SLAVE_ADDRESS);
        HAL_I2C_DeInit(&hi2c1);
        HAL_Delay(5);
        HAL_I2C_Init(&hi2c1);

        sendCommandOnlySubCommand(RESET_PASSQ);

        I2C_FaultTriggerAccumulator++;
    }
    /*I2C error handling section end*/

#if (CAN_PROTOCOL_FEATURE_STATUS == FEATURE_ENABLE)
    serial_CAN_Communication(BMS_LoopSpeed);
#endif /*CAN_PROTOCOL_FEATURE_STATUS*/

#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
    BMS_AddressInitizationControl(BMS_LoopSpeed);

    analyseGeneric_CAN_Data(BMS_LoopSpeed);

    //NON_CAN_ChargerLogicAnalysis(BMS_LoopSpeed);
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/

#if (OLED_DISPLAY_FEATURE_STATUS == FEATURE_ENABLE)
    HAL_Delay(2);      /*delay to provide time gap between BQ and display communication*/
    send_BMS_DataTo_SSD1306_OLED_Display(cellVoltageAndCurrent, BQ_Faults, SOC_ChargePercentage, read_BQ_SleepStateStatus, BMS_PresentStateStatus.presentStateStatus, BMS_LoopSpeed);
#endif /*OLED_DISPLAY_FEATURE_STATUS*/

}

//void PendSV_Handler(void)
//{
//	prechargeAnalysis(cellVoltageAndCurrent.CC2_Current, 10);
//}

#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_ENABLE)
void PendSV_Handler(void)
#else
void task_Handler(void)	/*This Function is implemented to compatible the code with alert pendSV trigger.*/
#endif
{

#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_ENABLE)
	if(BQ_ADC_ScanCompleteFlag == 1)
#else
	if(1)
#endif
	{
		HEART_BEAT_ON();
		//TODO: 0 mSec

#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_DISABLE)
		loopTimeCompensationAccumulator = 0;
#endif

		getDataFromSubCommand(MANU_DATA, buffer, 1);

		if((buffer[0] != (uint8_t)PRODUCTION_DATA_INTIGRITY) || (firmwareUpdateRequestStatus == 1))
		{
			PCHG_Control_Data.PCHGFET_AllowFlag = 0;
			PCHG_HW_Control(BMS_LoopSpeed);

//			if(firmwareUpdateRequestStatus == 1)
//			{
//				CAN_Based_RestartCommandFlag = 1;
//			}

			while(1)
			{
				;	/*Restart the controller*/
			}
		}

		permanentFailAndSafetyStatus_LED_And_Buzzer_Indication((Struct_BQ769xx_Faults *)&BQ_Faults);
		//TODO: 7 mSec
#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_ENABLE)
		/*LPIT based Loop speed decide*/
        BMS_LoopSpeed = BQ_AlertTimeoutAccumulator;
        BQ_AlertTimeoutAccumulator = 0;
#endif

		/*Read sleep status*/
		readWithDirectCommand(BATTERY_STATUS, buffer, 2);
		read_BQ_SleepStateStatus =  (buffer[1] >> 7U) & 0x1;

#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_DISABLE)
		BMS_LoopSpeed = ((read_BQ_SleepStateStatus == 1) ? CORE_RUN_MODE_BQ_SLEEP_LOOP_SPEED : CORE_RUN_MODE_LOOP_SPEED);
#endif

		cellVoltAndCurrentUpdateTask();
		//TODO: 7 mSec + 4.82 mSec

		BMS_StateUpdateTask();

		cellBalancingUpdateTask();

#if (CC_CV_LOOP_FEATURE == FEATURE_ENABLE)
#if (PARALLEL_BMS_AUTO_ADDRESSING_FEATURE == FEATURE_ENABLE)
		if(autoAddressNodeData.nodeSummary.maxCellVoltage > maxCellVoltage)
		{
			charger_MaxCell_CV_SetCurrent = CAN_Charger_CV_ControlLoopAnalyze(maxCellVoltage * activeCells.totalNumberOfCellsUsed, CV_MaxCellControlLoopConfig, (Struct_CV_RuntimeParameter *)&CV_MaxCellControlLoopRuntimeParameter, BMS_LoopSpeed);
		}
		else
		{
			charger_MaxCell_CV_SetCurrent = CAN_Charger_CV_ControlLoopAnalyze(autoAddressNodeData.nodeSummary.maxCellVoltage * activeCells.totalNumberOfCellsUsed, CV_MaxCellControlLoopConfig, (Struct_CV_RuntimeParameter *)&CV_MaxCellControlLoopRuntimeParameter, BMS_LoopSpeed);
		}

		if(autoAddressNodeData.nodeSummary.minCellVoltage > minCellVoltage)
		{
			charger_MinCell_CV_SetCurrent = CAN_Charger_CV_ControlLoopAnalyze(minCellVoltage * activeCells.totalNumberOfCellsUsed, CV_MinCellControlLoopConfig, (Struct_CV_RuntimeParameter *)&CV_MinCellControlLoopRuntimeParameter, BMS_LoopSpeed);
		}
		else
		{
			charger_MinCell_CV_SetCurrent = CAN_Charger_CV_ControlLoopAnalyze(autoAddressNodeData.nodeSummary.minCellVoltage * activeCells.totalNumberOfCellsUsed, CV_MinCellControlLoopConfig, (Struct_CV_RuntimeParameter *)&CV_MinCellControlLoopRuntimeParameter, BMS_LoopSpeed);
		}
#else
		charger_MaxCell_CV_SetCurrent = CAN_Charger_CV_ControlLoopAnalyze(maxCellVoltage * activeCells.totalNumberOfCellsUsed, CV_MaxCellControlLoopConfig, (Struct_CV_RuntimeParameter *)&CV_MaxCellControlLoopRuntimeParameter, BMS_LoopSpeed);
		charger_MinCell_CV_SetCurrent = CAN_Charger_CV_ControlLoopAnalyze(minCellVoltage * activeCells.totalNumberOfCellsUsed, CV_MinCellControlLoopConfig, (Struct_CV_RuntimeParameter *)&CV_MinCellControlLoopRuntimeParameter, BMS_LoopSpeed);
#endif /*PARALLEL_BMS_AUTO_ADDRESSING_FEATURE*/

		charger_CV_SetCurrent = (charger_MaxCell_CV_SetCurrent <= charger_MinCell_CV_SetCurrent) ? charger_MaxCell_CV_SetCurrent : charger_MinCell_CV_SetCurrent;
#endif /*CC_CV_LOOP_FEATURE*/

#if (BODY_DIODE_FEATURE_STATUS == FEATURE_ENABLE)
		analyseBodyDiodeProtection(cellVoltageAndCurrent.CC2_Current, (Struct_FET_Body_Diode_Protection_Status *)&bodyDiodeProtectionStatus, BMS_LoopSpeed);
#endif /*BODY_DIODE_FEATURE_STATUS*/
		//TODO: 7 mSec + 4.82 mSec + 1.58 mSec

		read_BQ_TemperatureAndUpdateFaults((Struct_Tempearature_In_Celsius *)&temperatureInCelsius, (Struct_BQ769xx_Faults *)&BQ_Faults, cellVoltageAndCurrent.CC2_Current, BMS_LoopSpeed);
		//TODO: 7 mSec + 4.82 mSec + 1.58 mSec + 14.7 mSec
		/*Read FET status from AFE to transmit through CAN bus and send through user command request.*/
		readWithDirectCommand(FET_STATUS, buffer, 1);
		BQ_ReedBack_CHGFET_Status = ( (buffer[0] >> 0) & 0x1 );
		BQ_ReedBack_DSGFET_Status = ( (buffer[0] >> 2) & 0x1 );

		analyzeRegenerationCurrent(cellVoltageAndCurrent.CC2_Current, BMS_LoopSpeed);

		faultsUpdateTask();
		//TODO: 7 mSec + 4.82 mSec + 1.58 mSec + 14.7 mSec + 4.3 mSec

		getDataFromSubCommand(DASTATUS6, buffer, 4);						/*read the accumulated charge from BQ*/

		BQ_AccumulatedChargeIntegralPart = *(int *)buffer;
        BQ_AccumulatedChargeIntegralPart *= BMS_USER_AMP;

        BMS_SOC_Update(BQ_AccumulatedChargeIntegralPart, chargeTerminationStatus, BMS_PresentStateStatus.presentStateStatus, BMS_LoopSpeed);

        if(cycleCount_EEPROM_UpdateStatus == 1)
        {
        	runtimeParamterUpdate((Struct_EEPROM_Runtime_Parameter_Data *)&EEPROM_RuntimeParameter);

        	cycleCount_EEPROM_UpdateStatus = 0;
        }

		//TODO: 7 mSec + 4.82 mSec + 1.58 mSec + 14.7 mSec + 4.3 mSec + 8.16 mSec

        serialCommunicationUpdateTask();

#if (CHARGE_ALLOW_ON_DURATION != 0)
		chargeAllowStatus = chargeAllowAnalyze(chargeAllowStatus, cellVoltageAndCurrent.CC2_Current, BMS_LoopSpeed);
#endif
		//TODO: 7 mSec + 4.82 mSec + 1.58 mSec + 14.7 mSec + 4.3 mSec + 8.16 mSec + 68.45 mSec
		outputControlUpdateTask();

#if (ADC_SCAN_ALERT_FEATUERE == FEATURE_DISABLE)
		if(clearAlarmStatus == 1)
		{
			writeWithDirectCommand(ALARM_STATUS, 0xFFFF);			/*Clear Alarm status*/
			clearAlarmStatus = 0;
		}

		HEART_BEAT_OFF();

//		HAL_Delay((BMS_LoopSpeed > loopTimeCompensationAccumulator) ? (BMS_LoopSpeed - loopTimeCompensationAccumulator) : 0);
//		loopTimeCompensationAccumulator = 0;

		for(; loopTimeCompensationAccumulator < BMS_LoopSpeed; )
		{
			prechargeAnalysis(cellVoltageAndCurrent.CC2_Current, PCHG_Control_Data.PCHG_LoopSpeedAccumulator);

			loopTimeCompensationAccumulatorSnapshot = BMS_LoopSpeed - loopTimeCompensationAccumulator;

			if(loopTimeCompensationAccumulatorSnapshot < 0)
			{
				loopTimeCompensationAccumulatorSnapshot = 0;
			}

			HAL_Delay((loopTimeCompensationAccumulatorSnapshot > 100) ? 100: loopTimeCompensationAccumulatorSnapshot);

		}
		loopTimeCompensationAccumulator = 0;
		loopTimeCompensationAccumulatorSnapshot = 0;

#else
		writeWithDirectCommand(ALARM_STATUS, 0xFFFF);			/*Clear Alarm status*/
		HEART_BEAT_OFF();
#endif

		IWDG_RelodeStaus = 1;

		BQ_ADC_ScanCompleteFlag = 0;

		writeWithDirectCommand(ALARM_STATUS, 0xFFFF);			/*Clear Alarm status*/
	}
}

void terminalPrintFunction()
{
#if(WEBBER_MATLAB_SERIAL_APP == FEATURE_DISABLE)
    extern volatile int32_t controllerAccumulatedCharge;
    extern volatile uint16_t BMS_CycleCount;
    extern volatile uint16_t timeToCharge;

    extern volatile uint32_t user_BMS_SerialNumber;

    /*
    * Total UART Frame size: 783 bytes
    * 1st Frame size: 211 bytes
    * 2nd Frame size: 173 bytes
    * 3rd Frame size: 248 bytes
    * 4th Frame size: 160 bytes
    */

	sprintf((char *)buffer,"Uptime: %u:%d:%d, Sec_Accum:%u\r\n"
		"C1:%hi, C2:%hi, C3:%hi, C4:%hi, C5:%hi, C6:%hi, C7:%hi, C8:%hi, C9:%hi, C10:%hi, C11:%hi, C12:%hi, C13:%hi, C14:%hi, C15:%hi, C16:%hi\r\n"\
		"BAT:%d mV, Current:%d mA, ",
		(unsigned int)(RTC_TimeAccumulator / 3600), (int)RTC_Time.Minutes, (int)RTC_Time.Seconds, (unsigned int)RTC_TimeAccumulator,
		(short int)cellVoltageAndCurrent.cellVoltage[0], (short int)cellVoltageAndCurrent.cellVoltage[1], (short int)cellVoltageAndCurrent.cellVoltage[2],
		(short int)cellVoltageAndCurrent.cellVoltage[3], (short int)cellVoltageAndCurrent.cellVoltage[4], (short int)cellVoltageAndCurrent.cellVoltage[5],
		(short int)cellVoltageAndCurrent.cellVoltage[6], (short int)cellVoltageAndCurrent.cellVoltage[7], (short int)cellVoltageAndCurrent.cellVoltage[8],
		(short int)cellVoltageAndCurrent.cellVoltage[9], (short int)cellVoltageAndCurrent.cellVoltage[10], (short int)cellVoltageAndCurrent.cellVoltage[11],
		(short int)cellVoltageAndCurrent.cellVoltage[12], (short int)cellVoltageAndCurrent.cellVoltage[13], (short int)cellVoltageAndCurrent.cellVoltage[14],
		(short int)cellVoltageAndCurrent.cellVoltage[15], (int)cellVoltageAndCurrent.stackVoltage, (int)cellVoltageAndCurrent.CC2_Current);

		HAL_UART_Transmit(&huart2, (uint8_t *)buffer, (uint16_t)WEC_STD_Library_strlen((const char *)buffer), HAL_MAX_DELAY);

		sprintf((char *)buffer,"Max_mV:%hi, Min_mV:%hi, Diff_mV:%hi, Avg_mV:%d, Accum_CHG:%d mAh\r\n"\
			"B1:%hi, B2:%hi, B3:%hi, B4:%hi, B5:%hi, B6:%hi, B7:%hi, B8:%hi, B9:%hi, B10:%hi, B11:%hi, B12:%hi, B13:%hi, B14:%hi, B15:%hi, B16:%hi\r\n",
			(short int)maxCellVoltage, (short int)minCellVoltage, (short int)cellVoltDifference, (int)averageCellVoltage,	(int)controllerAccumulatedCharge,
			(short int)((BQ_WriteBalanceFlagFromSubCommand >> 0) & 0x1), (short int)((BQ_WriteBalanceFlagFromSubCommand >> 1) & 0x1), (short int)((BQ_WriteBalanceFlagFromSubCommand >> 2) & 0x1),
			(short int)((BQ_WriteBalanceFlagFromSubCommand >> 3) & 0x1), (short int)((BQ_WriteBalanceFlagFromSubCommand >> 4) & 0x1), (short int)((BQ_WriteBalanceFlagFromSubCommand >> 5) & 0x1),
			(short int)((BQ_WriteBalanceFlagFromSubCommand >> 6) & 0x1), (short int)((BQ_WriteBalanceFlagFromSubCommand >> 7) & 0x1), (short int)((BQ_WriteBalanceFlagFromSubCommand >> 8) & 0x1),
			(short int)((BQ_WriteBalanceFlagFromSubCommand >> 9) & 0x1), (short int)((BQ_WriteBalanceFlagFromSubCommand >> 10) & 0x1), (short int)((BQ_WriteBalanceFlagFromSubCommand >> 11) & 0x1),
			(short int)((BQ_WriteBalanceFlagFromSubCommand >> 12) & 0x1), (short int)((BQ_WriteBalanceFlagFromSubCommand >> 13) & 0x1), (short int)((BQ_WriteBalanceFlagFromSubCommand >> 14) & 0x1),
			(short int)((BQ_WriteBalanceFlagFromSubCommand >> 15) & 0x1));

		HAL_UART_Transmit(&huart2, (uint8_t *)buffer, (uint16_t)WEC_STD_Library_strlen((const char *)buffer), HAL_MAX_DELAY);

		sprintf((char *)buffer,"IgnKey:%hi, CHG_Detect:%hi, BRK: %hi, State:%hi, Charge_Termination:%hi, CB_TimeOut:%hi, Sleep:%hi\r\n"\
			"COV:%hi, CUV:%hi, OCC:%hi, OCD:%hi, OCDL:%hi, SCD:%hi, SCDL:%hi, OTC:%hi, OTD:%hi, OTF:%hi, UTF:%hi, OTINT:%hi, UTC:%hi, UTD:%hi, CHG_UC:%hi, RVS_CR:%hi, POV:%hi, PUV:%hi "\
			"SOV:%hi, SUV:%hi, CFETPF:%hi, DFETPF:%hi, SF:%hi, PF:%hi\r\n",
			(short int)IgnitionKeyStatus, (short int)chargerDetectionFlag, (short int)0,(short int) BMS_PresentStateStatus.presentStateStatus,
			(short int)chargeTerminationStatus, (short int)BMS_PresentStateStatus.idleAfterChargeBalancingTimeoutStatus, (short int)read_BQ_SleepStateStatus,
			(short int)BQ_Faults.COV_Fault, (short int)BQ_Faults.CUV_Fault, (short int)BQ_Faults.OCC_Fault, (short int)BQ_Faults.OCD_Fault, (short int)BQ_Faults.OCDL_Fault, (short int)BQ_Faults.SCD_Fault, (short int)BQ_Faults.SCDL_PF,
			(short int)BQ_Faults.OTC_Fault, (short int)BQ_Faults.OTD_Fault, (short int)BQ_Faults.OTF_Fault, (short int)BQ_Faults.UTF_Fault, (short int)BQ_Faults.OTINT_Fault, (short int)BQ_Faults.UTC_Fault, (short int)BQ_Faults.UTD_Fault, (short int)BQ_Faults.CHG_UC_Fault, (short int)BQ_Faults.reverseCurrentFault,
			(short int)BQ_Faults.POV_Fault, (short int)BQ_Faults.PUV_Fault, (short int)BQ_Faults.SOV_PF, (short int)BQ_Faults.SUV_PF, (short int)BQ_Faults.CFETF_PF, (short int)BQ_Faults.DFETF_PF, (short int)BQ_Faults.SafetyStatus , (short int)BQ_Faults.PermanentFail);

		HAL_UART_Transmit(&huart2, (uint8_t *)buffer, (uint16_t)WEC_STD_Library_strlen((const char *)buffer), HAL_MAX_DELAY);

		sprintf((char *)buffer,"INT:%hi C, T1:%hi C, T2:%hi C, T3:%hi C, TS4:%hi C, TS5:%hi C, TS6:%hi C, TSM: %hi C, SOC:%hi, cCount:%hu, CHG_Time:%hu, RestartCount: %d, BMS_SN: %d, ConfigUpdateCount: %hu, CUV_CHG_Allow:%hu\r\n"\
			"%d %u %u %d %u %d HW_%s SW_%s %dS %s %s %d.%d.%d.%d.%d\r\n\n",
			(short int)temperatureInCelsius.BQ_InternalTemp, (short int)temperatureInCelsius.BQ_CFETOFF_Temp, (short int)temperatureInCelsius.BQ_TS1_Temp, (short int)temperatureInCelsius.BQ_HDQ_Temp,
			(short int)temperatureInCelsius.controller_TS1_Temp, (short int)temperatureInCelsius.controller_TS2_Temp, (short int)temperatureInCelsius.controller_TS3_Temp, (short int)temperatureInCelsius.BQ_TS3_Temp, (short int)SOC_ChargePercentage, BMS_CycleCount, timeToCharge, BMS_RestartCounter, (unsigned int)user_BMS_SerialNumber, (unsigned short int)BMS_ConfigUpdateAccumulator, (unsigned short int)CUV_ChargeAllowStatus,
			(int)BMS_LoopSpeed, (unsigned int)ErrorCounters.RxErrorCnt, (unsigned int)ErrorCounters.TxErrorCnt,
			(int)I2C_FaultTriggerAccumulator, (unsigned int)activeCells.activeCells, (int)BQ_AccumulatedChargeIntegralPart,
			BMS_HW_VERSION, BMS_SW_VERION, TOTAL_NUMBER_OF_USED_CELL, PACK_TYPE, BMS_COMMENT, CLIENT_UNQ_NUMBER, BMS_SERIES, BMS_SOFTWARE_UPDATE, BMS_CONFIG_MODIFY_COUNT, BMS_NUMBER);

		HAL_UART_Transmit(&huart2, (uint8_t *)buffer, (uint16_t)WEC_STD_Library_strlen((const char *)buffer), HAL_MAX_DELAY);
#endif
}

void checkAndUpdate_MOSFET_InitialStatus(void)
{
	/*Initialization of input signals*/
#if (OLED_DISPLAY_FEATURE_STATUS == FEATURE_ENABLE)
    ignition_2_Status = ( IGNITION_2_Get() == 1UL ) ? 0 : 1;
#else
	ignition_2_Status = 1;
#endif	/*OLED_DISPLAY_FEATURE_STATUS*/

#if (IGITION_ASSERT_ENABLE_FEATURE == FEATURE_ENABLE)
    ignition_1_Status = (IGNITION_1_Get() == 1UL) ? 0 : 1;
#else
	ignition_1_Status = (IGNITION_1_Get() == 1UL) ? 1 : 0;
#endif	/*IGITION_ASSERT_ENABLE_FEATURE*/

	IgnitionKeyStatus = ((ignition_1_Status == 1) && (ignition_2_Status == 1)) ? 1 : 0;

	DSG_OFF();						/*Default turn OFF the MOSFET*/

    /*Default disable both the FETs */
    buffer[0] = (DISABLE_FET << CHGFET_BIT_POS) | (ENABLE_FET << DSGFET_BIT_POS);

    writeDataFromSubCommand(FET_CONTROL, buffer, 1);

}

