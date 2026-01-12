/*
 * bms_config.h
 *
 *  Created on: 14-Aug-2021
 *      Author: jyoti.ranjan@webberec.com
 *
 */

#ifndef BMS_CONFIG_H_
#define BMS_CONFIG_H_

/******************BMS Version Info******************/
#define BMS_HW_VERSION							54				/*2 Byte*/

#define BMS_SW_VERSION_MAJOR					7				/*1 Byte*/
#define BMS_SW_VERSION_MINOR					1				/*1 Byte*/
#define BMS_SW_VERSION_PATCH					1				/*2 Byte*/	/*Bug Fix Count*/
#define BMS_SW_VERSION_FEATURE					6				/*1 Byte*/
#define BMS_SW_VERSION_STATUS					'S'				/*1 Byte*/	/*s: Stable, D: Developing Stage*/

#define CLIENT_UNQ_NUMBER						0 								/*2 Byte, Each client has a unique number assigned by Webber*/
#define BMS_SERIES								19 								/*1 Byte*/
#define BMS_SOFTWARE_UPDATE						12//42								/*2 Byte*/
#define BMS_CONFIG_MODIFY_COUNT					0 								/*1 Byte*/
#define BMS_FIRMWARE_MINOR_UPDATE				6//0								/*1 Byte*/

/******************Battery Pack Config******************/
#define BMS_MAX_CELL_CAPACITY					16
#define TOTAL_NUMBER_OF_USED_CELL 				16
#define PRESENT_ACTIVE_CELLS					0xFFFF							/*It indicates used cells, out of max cell capacity of the BMS*/

#define BMS_MAX_MILLIAMPERE_HOUR 				50000							/*In milliampere-hour*/

#define CHARGE_CURRENT_THRESHOLD 				100 							/*In mAmp*/
#define DISCHARGE_CURRENT_THRESHOLD 			-250							/*In mAmp*/

#define IDLE_AFTR_CHG_TO_IDLE_VOLT_BASED_SWITCH	3800							/*In mVolt*/ 	/*LFP = 3250, NMC = 3800*/

/*****************BMS current rating***************/
#define CURRENT_CONTACTOR						0
#define CURRENT_75A								1
#define CURRENT_60A								2
#define CURRENT_45A								3
#define CURRENT_100A							4

#define BMS_CURRENT_CAPACITY					CURRENT_75A

/******************Cell Over Voltage Macros******************/
#define	COV_FAULT_THRESHOLD						3645							/*In mVolt*/	/*LFP = 3645, NMC = 4245*/
#define	COV_FAULT_TRIGGER_DELAY					1000							/*In mSec*/
#define COV_FAULT_RECOVERY_THRSHLD_1			3630							/*In mVolt*/	/*LFP = 3630, NMC = 4230*/
#define COV_FAULT_RECOVERY_DELAY_1				90000   						/*In mSec*/		//1.5 min
#define COV_FAULT_RECOVERY_THRSHLD_2			3630							/*In mVolt*/	/*LFP = 3630, NMC = 4230*/
#define COV_FAULT_RECOVERY_DELAY_2				90000   						/*In mSec*/		//1.5 min

/******************Cell under Voltage Macros******************/
#define	CUV_FAULT_THRESHOLD						2500							/*In mVolt*/	/*LFP = 2500, NMC = 2750*/
#define	CUV_FAULT_TRIGGER_DELAY					3000							/*In mSec*/
#define CUV_FAULT_RECOVERY_THRSHLD_1			2800							/*In mVolt*/	/*LFP = 2800, NMC = 2900*/
#define CUV_FAULT_RECOVERY_DELAY_1				90000   						/*In mSec*/		//1.5 min
#define CUV_FAULT_RECOVERY_THRSHLD_2			2800							/*In mVolt*/	/*LFP = 2800, NMC = 2900*/
#define CUV_FAULT_RECOVERY_DELAY_2				90000   						/*In mSec*/		//1.5 min

/******************Pcak Over Voltage Macros******************/
#define	POV_FAULT_THRESHOLD						56640							/*In mVolt*/		/*LFP = 56640, NMC = 67600*/
#define	POV_FAULT_TRIGGER_DELAY					1000							/*In mSec*/
#define POV_FAULT_RECOVERY_THRSHLD_1			56000							/*In mVolt*/		/*LFP = 56000, NMC = 66400*/
#define POV_FAULT_RECOVERY_DELAY_1				90000   						/*In mSec*/			//1.5 min
#define POV_FAULT_RECOVERY_THRSHLD_2			56000							/*In mVolt*/		/*LFP = 56000, NMC = 66400*/
#define POV_FAULT_RECOVERY_DELAY_2				90000   						/*In mSec*/			//1.5 min

/******************Pcak under Voltage Macros******************/
#define	PUV_FAULT_THRESHOLD						42400							/*In mVolt*/		/*LFP: 42400, NMC:44800*/
#define	PUV_FAULT_TRIGGER_DELAY					3000							/*In mSec*/
#define PUV_FAULT_RECOVERY_THRSHLD_1			43200							/*In mVolt*/		/*LFP: 43200, NMC:47200*/
#define PUV_FAULT_RECOVERY_DELAY_1				90000   						/*In mSec*/			//1.5 min
#define PUV_FAULT_RECOVERY_THRSHLD_2			43200							/*In mVolt*/		/*LFP: 43200, NMC:47200*/
#define PUV_FAULT_RECOVERY_DELAY_2				90000   						/*In mSec*/			//1.5 min

#define	PUV_DOD_CONTROL_FAULT_THRESHOLD				(PUV_FAULT_THRESHOLD + (650 * TOTAL_NUMBER_OF_USED_CELL))				/*In mVolt*/
#define	PUV_DOD_CONTROL_FAULT_TRIGGER_DELAY			3000							/*In mSec*/
#define PUV_DOD_CONTROL_FAULT_RECOVERY_THRSHLD_1	(PUV_FAULT_RECOVERY_THRSHLD_1 + (125 * TOTAL_NUMBER_OF_USED_CELL))	/*In mVolt*/
#define PUV_DOD_CONTROL_FAULT_RECOVERY_DELAY_1		90000   						/*In mSec*/
#define PUV_DOD_CONTROL_FAULT_RECOVERY_THRSHLD_2	(PUV_FAULT_RECOVERY_THRSHLD_1 + (125 * TOTAL_NUMBER_OF_USED_CELL))	/*In mVolt*/
#define PUV_DOD_CONTROL_FAULT_RECOVERY_DELAY_2		90000   						/*In mSec*/

/******************Over Current protection Macros******************/
#define	OCC_L1_FAULT_THRESHOLD					10000							/*In mAmp*/
#define	OCC_L1_FAULT_TRIGGER_DELAY				30000							/*In mSec*/
#define OCC_L1_FAULT_RECOVERY_THRSHLD_1			CHARGE_CURRENT_THRESHOLD		/*In mAmp*/
#define OCC_L1_FAULT_RECOVERY_DELAY_1			90000   						/*In mSec*/		//1.5 min
#define OCC_L1_FAULT_RECOVERY_THRSHLD_2			CHARGE_CURRENT_THRESHOLD		/*In mAmp*/
#define OCC_L1_FAULT_RECOVERY_DELAY_2			90000   						/*In mSec*/		//1.5 min

/******************charge termination macros********************/
#define CHG_TERMINATION_MIN_CELL_VOLT                   3300               		/*In mVolt*/	/*LFP = 3300, NMC = 4175*/
//#define CHG_TERMINATION_CURRENT_TAPERING_THRSHLD		4000					/*In mAmp*/		/*No use, it was used in old logics*/
#define CHG_TERMINATION_TRIGGER_DELAY                   1000                    /*In mSec*/

/************Cell balancing macros*************/
#define MAX_NO_OF_CELL_BALANCE					3
#define CB_TRIGGER_DELAY						10000							/*In mSec*/

#define CB_CHG_MAXTH							3300							/*In mVolt, max cell voltage should be above this threshold*/	/*LFP = 3300, NMC = 3600*/
#define CB_CHG_MINTH							3200							/*In mVolt, min cell voltage should be above this threshold*/	/*LFP = 3200, NMC = 3400*/
#define CB_CHG_START_DELTA						10								/*In mVolt, charge state*/	/*LFP = 10, NMC = 15*/
#define CB_CHG_STOP_DELTA						5								/*In mVolt, charge state*/	/*LFP = 5, NMC = 10*/
#define CHG_BALANCE_ON_TIME						6000							/*In mSec, charge state*/
#define CHG_BALANCE_OFF_TIME					6000							/*In mSec, charge state*/

/*************************Temperature fault related Macros*************************/
#define OTC_FAULT_TRIGGER_THRESHOLD				55								/*In celsius*/
#define OTC_FAULT_TRIGGER_DELAY					5000							/*In mSec*/
#define OTC_FAULT_RECOVERY_THRESHOLD_1			50								/*In celsius*/
#define OTC_FAULT_RECOVERY_THRESHOLD_2			50								/*In celsius*/

#define OTD_FAULT_TRIGGER_THRESHOLD				60								/*In celsius*/
#define OTD_FAULT_TRIGGER_DELAY					5000							/*In mSec*/
#define OTD_FAULT_RECOVERY_THRESHOLD_1			55								/*In celsius*/
#define OTD_FAULT_RECOVERY_THRESHOLD_2			55								/*In celsius*/

#define OTF_FAULT_TRIGGER_THRESHOLD				90								/*In celsius*/
#define OTF_FAULT_TRIGGER_DELAY					5000							/*In mSec*/
#define OTF_FAULT_RECOVERY_THRESHOLD_1			70								/*In celsius*/
#define OTF_FAULT_RECOVERY_THRESHOLD_2			70								/*In celsius*/

#define UTF_FAULT_TRIGGER_THRESHOLD				-10								/*In celsius*/
#define UTF_FAULT_TRIGGER_DELAY					5000							/*In mSec*/
#define UTF_FAULT_RECOVERY_THRESHOLD_1			-8								/*In celsius*/
#define UTF_FAULT_RECOVERY_THRESHOLD_2			-8								/*In celsius*/

#define UTC_FAULT_TRIGGER_THRESHOLD				-2								/*In celsius*/
#define UTC_FAULT_TRIGGER_DELAY					5000							/*In mSec*/
#define UTC_FAULT_RECOVERY_THRESHOLD_1			0								/*In celsius*/
#define UTC_FAULT_RECOVERY_THRESHOLD_2			0								/*In celsius*/

#define UTD_FAULT_TRIGGER_THRESHOLD				-5								/*In celsius*/
#define UTD_FAULT_TRIGGER_DELAY					5000							/*In mSec*/
#define UTD_FAULT_RECOVERY_THRESHOLD_1			-3								/*In celsius*/
#define UTD_FAULT_RECOVERY_THRESHOLD_2			-3								/*In celsius*/

/***********************CAN based Charger Macros**************************/
#define	CAN_CHGR_DEFAULT_SET_CURRENT			200		/*In 0.1 Amp*/
#define	CAN_CHGR_DEFAULT_SET_VOLTAGE			575		/*In 0.1 Volt*/			/*For LFP: 575 & for NMC: 680*/

#define CV_SET_VOLTAGE_AT_MAX_CELL          	55360           /*In mVolt*/	/*For LFP: 55360 & for NMC: 67600*/
#define CV_SET_VOLTAGE_AT_MIN_CELL          	54400           /*In mVolt*/	/*For LFP: 54400 & for NMC: 67520*/

#define CHARGE_ALLOW_ON_DURATION				25000						/*in mSec*/
#define CHARGE_ALLOW_OFF_DURATION				20000						/*in mSec*/

/*****************EEPROM related Macros***************/
#define CYCLE_COUNT_EEPROM_UPDATE_THRESHOLD		3				/*In number*/
#define CYCLE_COUNT_1_PERCENT_SOH_DROP_CYCLE	100				/*In number*/		/*For LFP: 100 & for NMC: 50*/

/*****************BMS feature Macros***************/
#define FEATURE_ENABLE                     		1
#define FEATURE_DISABLE                    		0

#define FEATURE_DEFAULT_STATE_ENABLE			1
#define FEATURE_DEFAULT_STATE_DISABLE			2

#define ADC_SCAN_ALERT_FEATUERE					FEATURE_DISABLE
#define BODY_DIODE_FEATURE_STATUS             	FEATURE_ENABLE
#define	CAN_PROTOCOL_FEATURE_STATUS             FEATURE_ENABLE
#define MICRO_SD_CARD_FEATURE_STATUS			FEATURE_ENABLE
#define M95P32_EEPROM_FEATURE_STATUS			FEATURE_DISABLE
#define OLED_DISPLAY_FEATURE_STATUS             FEATURE_DISABLE
#define SOP_TABLE_FEATURE_STATUS				FEATURE_DISABLE
#define WEBBER_MATLAB_SERIAL_APP				FEATURE_ENABLE
#define NON_CAN_BASED_CHARGER_FAULT				FEATURE_ENABLE
#define DOD_CONTROL_PUV_FEATURE					FEATURE_ENABLE
#define CC_CV_LOOP_FEATURE						FEATURE_ENABLE
#define REVERSE_CURRENT_FAULT_FEATURE			FEATURE_ENABLE
#define IGITION_ASSERT_ENABLE_FEATURE			FEATURE_DISABLE
#define ADC_ERROR_CALIBRATION_FEATURE			FEATURE_ENABLE
#define CELL_BALANCE_LIMIT_FEATURE				FEATURE_ENABLE
#define CELL_VOLTAGE_FILTER_FEATURE				FEATURE_ENABLE
#define TEMPERATURE_SENSOR_FILTER_FEATURE		FEATURE_ENABLE
#define PARALLEL_BMS_AUTO_ADDRESSING_FEATURE	FEATURE_DISABLE//FEATURE_ENABLE

#define NON_CAN_CHARGER_FAULT_DEFAULT_STATE		FEATURE_DEFAULT_STATE_DISABLE
#define DOD_CONTROL_DEFAULT_STATE				FEATURE_DEFAULT_STATE_DISABLE
#define LOW_CELL_BALANCING_DEFAULT_STATE		FEATURE_DEFAULT_STATE_ENABLE

#if (SOP_TABLE_FEATURE_STATUS == FEATURE_ENABLE)
/****************SOP Table related Macros****************/
#define SOP_LEVEL_1_THR							-65000
#define SOP_LEVEL_1_RECOVERY_LT					-500
#define SOP_LEVEL_1_RECOVERY_HT					-500
#define SOP_LEVEL_1_TRG_DELAY_LT				30000	/*@LT: Low temperature*/
#define SOP_LEVEL_1_TRG_DELAY_HT				30000	/*@HT: High temperature*/

#define SOP_LEVEL_2_THR							-70000
#define SOP_LEVEL_2_RECOVERY_LT					-500
#define SOP_LEVEL_2_RECOVERY_HT					-500
#define SOP_LEVEL_2_TRG_DELAY_LT				10000
#define SOP_LEVEL_2_TRG_DELAY_HT				10000
#endif /*SOP_TABLE_FEATURE_STATUS*/

/*****************AFE OTP related Macros***************/
#define OTP_PROGRAMMED                          1
#define OTP_NOT_PROGRAMMED                      0
#define OTP_PROGRAM_STATUS                      OTP_PROGRAMMED                 	/*1 means OTP is written, 0 means OTP is not written*/

/***************************Thermal Runaway Config***************************/
#define THERMAL_RUNAWAY_MAX_TEMP_THRSHLD		80								/*In Degree Celsius*/
#define THERMAL_RUNAWAY_DELTA_TEMP_THR			20								/*In Degree Celsius*/
#define THERMAL_RUNAWAY_RECOVERY_THRESHOLD		55								/*In Degree Celsius*/
#define THERMAL_RUNAWAY_TRIGGER_DELAY			60000							/*In mSeconds*/
#define THERMAL_RUNAWAY_RECOVERY_DELAY			120000							/*In mSeconds*/
#define THERMAL_RUNAWAY_RECOVERY_DELTA_THR		(THERMAL_RUNAWAY_DELTA_TEMP_THR - 2)	/*In Degree Celsius*/

#define HIGH_TEMP_INDICATION_TRGR_THRSHLD		60							/*In Degree Celsius*/
#define HIGH_TEMP_INDICATION_TRGR_DELAY			60000						/*In mSeconds*/
#define HIGH_TEMP_INDICATION_RECOVERY_THRSHLD	58							/*In Degree Celsius*/

/****************Failure sensor warning section start**********************/
#define TEMPERATURE_SENSOR_WARNING_MAX_IGNORE 		2		/*In Number of sensor*/
#define TEMPERATURE_SENSOR_WARNING_TRIGGER_DELAY	3000	/*In mSec*/
#define TEMPERATURE_SENSOR_WARNING_RECOVERY_DELAY	90000	/*In mSec*/

#define FAILURE_SENSOR_ABSOLUTE_MAX_VALUE               127     /*In Degree*/
#define FAILURE_SENSOR_ABSOLUTE_MIN_VALUE               -22     /*In Degree*/
#define FAILURE_SENSOR_NEGATIVE_FLUCTUATION_ACCM_THR    8       /*In Degree*/
#define FAILURE_SENSOR_RECOVERY_OFFSET_WITH_MAX_CELL    4       /*In Degree*/
#define FAILURE_SENSOR_RING_BUFFER_LOOP_COUNT           6

/***************************BMS voltage and current Config***************************/
#define BMS_USER_AMP                            10                             	/*In mAmp*/
#define BMS_USER_VOLT                           10                             	/*in mVolt*/
#define BMS_SENS_RESISTOR_VALUE                 4                              	/* 1/x mOhm format*/
#define BMS_CURRENT_GAIN						32.28110212
#define USER_SCD_THRESHOLD						2

/*------------------ Macros below are not needed to be changed for every project ------------------*/
/*****Cell 1 reading corruption during sleep mode macros*****/
#define CELL_VOLT_CORRUPTION_DELTA				100		/*In mV*/
#define CELL_VOLT_CORRUPTION_RECOVERY_DELAY		60000	/*In mSec*/

/*****************BLE related Macros***************/
#define BLE_RESTART_TIMEOUT						10800000		/*In mSec*/

/*******************Both FET turn OFF during alert related macros*********************/
#define ALERT_BASED_FAULT_RECOVERY_DELAY		7000							/*In mSec*/

/*****************SD Card & EEPROM related Macros***************/
/*#define SD_CARD_UPDATE_LOOP_SPEED				1000*/	/*In mSec*/
#define SD_CARD_BACKUP_TOTAL_DAYS				60		/*In days*/
#define SD_CARD_RETRY_DELAY						120000	/*In mSec*/

#define M95P32_EEPROM_DATA_UPDATE_INTERVAL		90000	/*In mSec*/

/*****************Temperature sensor Macros******************/
#define TOTAL_TEMP_SENSOR						7								/*number*/
#define BQ_ADC_LSB_COUNT_ADCIN_MEASUREMENT      0.241   						/*uV*/
#define EXTERNAL_REF_VOLTAGE                 	2495							/*mVolt*/
#define PULL_UP_RESISTOR                        30000							/*ohm*/
#define STM32_ADC_GAIN_ERROR					1.003							/*in %*/

/***********************user command process Macros***************************/
#define USER_COMMAND_LENGTH                     17                          	/*byte*/
#define USER_COMMAND_CONFIG_UPDATE_MODE_TIMEOUT 600000                      	/*mSec*/

#define USER_COMMAND_START_BYTE					254

#if(BMS_CURRENT_CAPACITY == CURRENT_100A)
#define USER_COMMAND_BMS_ADDRESS                18                          	/*ID*/
#elif(BMS_CURRENT_CAPACITY == CURRENT_75A)
#define USER_COMMAND_BMS_ADDRESS                15                          	/*ID*/
#elif(BMS_CURRENT_CAPACITY == CURRENT_60A)
#define USER_COMMAND_BMS_ADDRESS                14                          	/*ID*/
#elif(BMS_CURRENT_CAPACITY == CURRENT_45A)
#define USER_COMMAND_BMS_ADDRESS                11                          	/*ID*/ /*4SR:11, 3SR:12*/
#elif(BMS_CURRENT_CAPACITY == CURRENT_CONTACTOR)
#define USER_COMMAND_BMS_ADDRESS                16                          	/*ID*/
#endif

#define USER_COMMAND_ORIGIN_ADDRESS				30
#define USER_COMMAND_END_BYTE_2					254
#define USER_COMMAND_END_BYTE_1					13
#define USER_COMMAND_END_BYTE_0					10

#define USER_COMMAND_CONFIG_UPDATE_SUB_FUNCTION_NUMBER	13

#define PRODUCTION_DATA_INTIGRITY				87								/*Number*/

/***********************user CAN command process Macros***************************/
#define CAN_BASED_CONFIG_UPDATE_TOTAL_FRAME				12			/*In number*/
#define CAN_BASED_CONFIG_UPDATE_FRAME_RECEIVE_TIMEOUT	600000		/*In mSec*/

/******************BQ769xx protection Macros******************/
//#define TOTAL_NUMBER_OF_BMS_FAULT               23								/*In Number*/
#define BQ_PROT_RECOVERY_TIME					90000							/*In mSec, this macro is used for OTC, OTD, OTF, UTC, UTD*/
#define BQ_ALERT_TIMEOUT_DELAY					10000							/*In mSec*/

/******Global variables of state change(ex: charge to discharge or discharge to charge)********/
#define STATE_CHANGE_LOOP_COUNT 				3
#define CHG_TO_IDLE_WAIT_TIME					172800000						/*In mSec*/		//48 hrs
#define IDLE_BALANCE_OFF_TIME					172800000						/*In mSec*/		//48 hrs
#define IDLE_AFTR_CHG_TO_IDLE_TIME_BASED_SWITCH	3600000							/*In mSec*/		//1 hr

/*******************BMS accumulated charge offset Macros**********************/
#define BMS_ACCUMULATED_CHARGE_BOARD_OFFSET     20                               /*In mAh*/
#define BMS_ACCUMULATED_CHARGE_OFFSET_TIME      3600                            /*In Sec*/

/************Cell voltage filter macros*************/
#define MAX_NO_OF_FILTER_FOR_EACH_CELL			7								/*In counts*/
#define MIN_FILTER_VOLTAGE_THRESHOLD			10								/*in mVolt*/
#define MAX_FILTER_VOLTAGE_THRESHOLD			500								/*in mVolt*/

/**************Body Diode protection************/
#define	CHG_FET_BODY_DIODE_THRESHOLD			(-3000)							/*In mAmp*/
#define CHG_FET_BODY_DIODE_TRIGGER_DELAY		500								/*In mSec*/
#define	DSG_FET_BODY_DIODE_THRESHOLD			(3000)							/*In mAmp*/
#define DSG_FET_BODY_DIODE_TRIGGER_DELAY		500								/*In mSec*/

/******************permanent fail buzzer Macros******************/
#define PF_BUZZER_ON_TIME						1000							/*In mSec*/
#define PF_BUZZER_OFF_TIME						10000							/*In mSec*/

/******************BQ reset Timeout Macros****************/
#define BQ_SHTDWN_TIMEOUT                       10000                          	/*In mSec*/

/*****************BMS Loop Speed related Macros***************/
#define CORE_RUN_MODE_LOOP_SPEED				500								/*In mSec, current application loop Speed */
#define CORE_RUN_MODE_BQ_SLEEP_LOOP_SPEED		1000							/*In mSec*/

/*****************Terminal Print related Macros***************/
#define TERMINAL_PRINT_DELAY 					500//1000							/*In mSec*/

#endif /* BMS_CONFIG_H_ */
