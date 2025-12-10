/*
 * bq769xx_temperature_sensor.c
 *
 *  Created on: 25-Jun-2021
 *      Author: Admin
 */


#include "main.h"
#include "wec_std_library.h"
#include "peripherals.h"
#include "temperature_sensor_update.h"

/***********************************NXRT15XV103FA1B040 LOOK UP TABLE***************************************/

int32_t resisterTable[] = { 337503, 243332, 177496, 130859, 97428, 73230, 55529, 42467, 32747, 25450, 19932, 15727,
						 	 12498, 10000, 8054, 6529, 5324, 4366, 3601, 2985, 2488, 2083, 1752, 1480, 1256, 1070,
							 916, 787, 679, 588, 512, 446, 391, 343};

int32_t tempTable[]	 = { -40, -35, -30, -25, -20, -15, -10, -5, 0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75,
						 	 80, 85, 90, 95, 100, 105, 110, 115, 120, 125};
/****************************************************************************************/
//TNT-E-10307-LXXX
//int32_t resisterTable[] = { 331491, 238370, 174665, 129555, 96896, 72992, 55192, 42023, 32222, 24914, 19455, 15370,
//						 	 12305, 10000, 8033, 6505, 5303, 4350, 3587, 2974, 2476, 2070, 1737, 1464, 1239, 1051,
//							 897, 767, 659, 568, 512, 446, 391, 343};

/***********************************NCU18XH103F60RB LOOK UP TABLE***************************************/
int32_t NCU18XH_resisterTable[] = {195652, 148171, 113347, 87558, 68236, 53649, 42506, 33892, 27218, 22021, 17925, 14673,
							12080, 10000, 8314, 6947, 5833, 4916, 4160, 3535, 3014, 2586, 2227, 1924, 1668, 1452,
							1268, 1109, 973, 858, 758, 671, 596, 531};

int32_t NCU18XH_tempTable[]	 = {-40, -35, -30, -25, -20, -15, -10, -5, 0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 75,
						 	 80, 85, 90, 95, 100, 105, 110, 115, 120, 125};
/****************************************************************************************/

/*****************OTC Fault****************/
volatile Struct_Fault_Parameters OTC_Config =
{
	.faultThreshold			= OTC_FAULT_TRIGGER_THRESHOLD,
	.faultTriggerDelay		= OTC_FAULT_TRIGGER_DELAY,

	.recoveryThreshold_1	= OTC_FAULT_RECOVERY_THRESHOLD_1,
	.recoveryDelay_1		= BQ_PROT_RECOVERY_TIME,

	.recoveryThreshold_2	= OTC_FAULT_RECOVERY_THRESHOLD_2,
	.recoveryDelay_2		= BQ_PROT_RECOVERY_TIME
};
static Struct_Fault_Accumulators OTC_faultDelayAccumulator =
{
		.faultAccumulatedCounts		 = -1,
		.recoveryAccumulatedCounts_1 = -1,
		.recoveryAccumulatedCounts_2 = -1
};

 /*****************OTD Fault****************/
volatile Struct_Fault_Parameters OTD_Config =
{
	.faultThreshold			= OTD_FAULT_TRIGGER_THRESHOLD,
	.faultTriggerDelay		= OTD_FAULT_TRIGGER_DELAY,

	.recoveryThreshold_1	= OTD_FAULT_RECOVERY_THRESHOLD_1,
	.recoveryDelay_1		= BQ_PROT_RECOVERY_TIME,

	.recoveryThreshold_2	= OTD_FAULT_RECOVERY_THRESHOLD_2,
	.recoveryDelay_2		= BQ_PROT_RECOVERY_TIME
};
static Struct_Fault_Accumulators OTD_faultDelayAccumulator =
{
		.faultAccumulatedCounts		 = -1,
		.recoveryAccumulatedCounts_1 = -1,
		.recoveryAccumulatedCounts_2 = -1
};

/*****************OTF Fault****************/
volatile Struct_Fault_Parameters OTF_Config =
{
	.faultThreshold			= OTF_FAULT_TRIGGER_THRESHOLD,
	.faultTriggerDelay		= OTF_FAULT_TRIGGER_DELAY,

	.recoveryThreshold_1	= OTF_FAULT_RECOVERY_THRESHOLD_1,
	.recoveryDelay_1		= BQ_PROT_RECOVERY_TIME,

	.recoveryThreshold_2	= OTF_FAULT_RECOVERY_THRESHOLD_2,
	.recoveryDelay_2		= BQ_PROT_RECOVERY_TIME
};
static Struct_Fault_Accumulators OTF_faultDelayAccumulator =
{
		.faultAccumulatedCounts		 = -1,
		.recoveryAccumulatedCounts_1 = -1,
		.recoveryAccumulatedCounts_2 = -1
};

/*****************UTF Fault****************/
volatile Struct_Fault_Parameters UTF_Config =
{
	.faultThreshold			= UTF_FAULT_TRIGGER_THRESHOLD,
	.faultTriggerDelay		= UTF_FAULT_TRIGGER_DELAY,

	.recoveryThreshold_1	= UTF_FAULT_RECOVERY_THRESHOLD_1,
	.recoveryDelay_1		= BQ_PROT_RECOVERY_TIME,

	.recoveryThreshold_2	= UTF_FAULT_RECOVERY_THRESHOLD_2,
	.recoveryDelay_2		= BQ_PROT_RECOVERY_TIME
};
static Struct_Fault_Accumulators UTF_faultDelayAccumulator =
{
		.faultAccumulatedCounts		 = -1,
		.recoveryAccumulatedCounts_1 = -1,
		.recoveryAccumulatedCounts_2 = -1
};

/*****************UTC Fault****************/
volatile Struct_Fault_Parameters UTC_Config =
{
	.faultThreshold			= UTC_FAULT_TRIGGER_THRESHOLD,
	.faultTriggerDelay		= UTC_FAULT_TRIGGER_DELAY,

	.recoveryThreshold_1	= UTC_FAULT_RECOVERY_THRESHOLD_1,
	.recoveryDelay_1		= BQ_PROT_RECOVERY_TIME,

	.recoveryThreshold_2	= UTC_FAULT_RECOVERY_THRESHOLD_2,
	.recoveryDelay_2		= BQ_PROT_RECOVERY_TIME
};
static Struct_Fault_Accumulators UTC_faultDelayAccumulator =
{
		.faultAccumulatedCounts		 = -1,
		.recoveryAccumulatedCounts_1 = -1,
		.recoveryAccumulatedCounts_2 = -1
};

/*****************UTD Fault****************/
volatile Struct_Fault_Parameters UTD_Config =
{
	.faultThreshold			= UTD_FAULT_TRIGGER_THRESHOLD,
	.faultTriggerDelay		= UTD_FAULT_TRIGGER_DELAY,

	.recoveryThreshold_1	= UTD_FAULT_RECOVERY_THRESHOLD_1,
	.recoveryDelay_1		= BQ_PROT_RECOVERY_TIME,

	.recoveryThreshold_2	= UTD_FAULT_RECOVERY_THRESHOLD_2,
	.recoveryDelay_2		= BQ_PROT_RECOVERY_TIME
};
static Struct_Fault_Accumulators UTD_faultDelayAccumulator =
{
		.faultAccumulatedCounts		 = -1,
		.recoveryAccumulatedCounts_1 = -1,
		.recoveryAccumulatedCounts_2 = -1
};

/*Written by @read_BQ_TemperatureAndUpdateFaults and read by @read_BQ_TemperatureAndUpdateFaults, @ampere_SOP, @send_BMS_DataToClientThrough_CAN,
 * @permanentFailAndSafetyStatus_LED_And_Buzzer_Indication, @sendRuntimeDataToSerialMonitor, @task_Handler, @analyzeThermalRunaway*/
volatile int16_t maxCellTemperature = 0, minCellTemperature = 0;
volatile uint8_t maxCellTempIndex, minCellTempIndex;
volatile int16_t secondMaxCellTemperature;
static int16_t temperatureSecondMaxArray[TOTAL_TEMP_SENSOR];

static uint32_t channel[] = {ADC_CHANNEL_11, ADC_CHANNEL_1, ADC_CHANNEL_0, /*ADC_CHANNEL_5,*/ ADC_CHANNEL_6};
extern volatile uint8_t ADC_ScanComplete;
extern ADC_HandleTypeDef hadc1;

uint32_t ADC_DataReadTImeoutAccumulator;

Struct_Tempearature_Raw_data temperatureRawData;
volatile static int32_t temperature_ADC_Voltage[TOTAL_TEMP_SENSOR];
volatile static int32_t temperatureResistance[TOTAL_TEMP_SENSOR];
int16_t temperatureArray[TOTAL_TEMP_SENSOR] = { 0 };			/*It holds all temperature sensor value  to find maximum and minimum temperature*/

volatile uint32_t TL413_Raw_ADC_Data, TL413_ReferenceVoltage = EXTERNAL_REF_VOLTAGE;
int32_t TL413_SamplingTimeAccumulator = -1;

/****************Failure sensor warning section start**********************/
/*Written by @readUserConfigAndUpdateTo_BMS_Configuration and read by @temperatureSensorFailureWarningAndValueCompensation*/
volatile uint8_t temperatureSensorMaxIgnore = TEMPERATURE_SENSOR_WARNING_MAX_IGNORE;

volatile uint8_t BMS_WarningFalg = 0;

static uint8_t failureSensorCounter, WorkingSensorCounter, failureSensorReplacedCounter;
static int16_t averageCellTemp;

/*Written by @temperatureSensorFailureWarningAndValueCompensation and read by @temperatureSensorFailureWarningAndValueCompensation, @send_BMS_DataToClientThrough_CAN*/
volatile uint8_t cellTemperatureSensorFailureEventCounter[TOTAL_TEMP_SENSOR - 1];
volatile uint8_t FET_TemperatureSensorFailureEventCounter;

static int32_t	temperatureSensorWarningTriggerAaccumulator[TOTAL_TEMP_SENSOR - 1] = {-1, -1, -1, -1, -1, -1};
static int32_t	temperatureSensorWarningRecoverAaccumulator[TOTAL_TEMP_SENSOR - 1] = {-1, -1, -1, -1, -1, -1};

volatile int16_t tmperatureFluctuationTrackerRingBuffer[TOTAL_TEMP_SENSOR - 1][FAILURE_SENSOR_RING_BUFFER_LOOP_COUNT];
volatile int16_t tmperatureFluctuationAccumulatorBuffer[TOTAL_TEMP_SENSOR - 1];
volatile int16_t tmperatureSensorPreviousValue[TOTAL_TEMP_SENSOR - 1];
volatile uint8_t ringBufferIndexPointer;

static int32_t	MOSFET_TemperatureSensorWarningTriggerAaccumulator = -1;
static int32_t	MOSFET_TemperatureSensorWarningRecoverAaccumulator = -1;

/*Written by @temperatureSensorFailureWarningAndValueCompensation and read by @send_BMS_DataToClientThrough_CAN*/
volatile int16_t MOSFET_TemperatureActualValue;

extern volatile float filteredCurrentValue;

void analyzeCellTemperatureSensorPartialFailure(const int16_t temperatureArray[])
{
	/*Ring buffer index update*/
    ringBufferIndexPointer = (ringBufferIndexPointer >= FAILURE_SENSOR_RING_BUFFER_LOOP_COUNT) ? 0 : ringBufferIndexPointer;

    for(uint8_t counter = 0; counter < (TOTAL_TEMP_SENSOR - 1)/*As one sensor is used for MOSFET*/; counter ++)
	{
	    /*Present negative spikes is verified*/
	    tmperatureFluctuationTrackerRingBuffer[counter][ringBufferIndexPointer] = ((tmperatureSensorPreviousValue[counter] - temperatureArray[counter]) > 0) ?
	        (tmperatureSensorPreviousValue[counter] - temperatureArray[counter]) : 0;

	    tmperatureFluctuationAccumulatorBuffer[counter] = 0;
	    for(uint8_t counter2 = 0; counter2 < FAILURE_SENSOR_RING_BUFFER_LOOP_COUNT; counter2 ++)
	    {
	        tmperatureFluctuationAccumulatorBuffer[counter] += tmperatureFluctuationTrackerRingBuffer[counter][counter2];
	    }

	    /*Previous cell temperature value is updated*/
	    tmperatureSensorPreviousValue[counter] = temperatureArray[counter];
	}

	ringBufferIndexPointer++;
}

void temperatureSensorFailureWarningAndValueCompensation(int16_t temperatureArray[], Struct_Tempearature_In_Celsius * temperatureInCelsius, int32_t loopSpeed)
{
    analyzeCellTemperatureSensorPartialFailure((const int16_t *)temperatureArray);

    /*Loop below is used to check & detect warning if any sensor get failed and also recovered from the warning if any sensor shows correct value*/
	for(volatile uint8_t counter = 0; counter < (TOTAL_TEMP_SENSOR - 1)/*As one sensor is used for MOSFET*/; counter ++)
	{
		/*If warning is not triggered, then code below will find & trigger the warning*/
		if(((BMS_WarningFalg >> counter) & 0x01) == 0)
		{
			if((temperatureArray[counter] <= FAILURE_SENSOR_ABSOLUTE_MIN_VALUE) || (temperatureArray[counter] >= FAILURE_SENSOR_ABSOLUTE_MAX_VALUE) ||
																	(tmperatureFluctuationAccumulatorBuffer[counter] >= FAILURE_SENSOR_NEGATIVE_FLUCTUATION_ACCM_THR))
			{
				temperatureSensorWarningTriggerAaccumulator[counter] += (temperatureSensorWarningTriggerAaccumulator[counter] == -1) ? 1 : loopSpeed;

				if((temperatureSensorWarningTriggerAaccumulator[counter] >= (int32_t)TEMPERATURE_SENSOR_WARNING_TRIGGER_DELAY) ||
				    (tmperatureFluctuationAccumulatorBuffer[counter] >= FAILURE_SENSOR_NEGATIVE_FLUCTUATION_ACCM_THR))
				{
					temperatureSensorWarningTriggerAaccumulator[counter] = -1;
					BMS_WarningFalg |= 1 << counter;
					failureSensorCounter++;

					if(cellTemperatureSensorFailureEventCounter[counter] < 250)
					{
						cellTemperatureSensorFailureEventCounter[counter] += 1;
					}
				}
			}
			else if(temperatureSensorWarningTriggerAaccumulator[counter] != -1)
			{
			    (temperatureSensorWarningTriggerAaccumulator[counter] > -1) ? (temperatureSensorWarningTriggerAaccumulator[counter] -= loopSpeed) : (temperatureSensorWarningTriggerAaccumulator[counter] = -1);
			}
		}
		/*If warning is triggered, then code below will find & recover from the warning*/
		else
		{
			if((temperatureArray[counter] >= (maxCellTemperature - (int16_t)FAILURE_SENSOR_RECOVERY_OFFSET_WITH_MAX_CELL)) &&
					(maxCellTemperature > FAILURE_SENSOR_ABSOLUTE_MIN_VALUE) && (temperatureArray[counter] < FAILURE_SENSOR_ABSOLUTE_MAX_VALUE))
			{
				temperatureSensorWarningRecoverAaccumulator[counter] += (temperatureSensorWarningRecoverAaccumulator[counter] == -1) ? 1 : loopSpeed;

				if(temperatureSensorWarningRecoverAaccumulator[counter] >= (int32_t)TEMPERATURE_SENSOR_WARNING_RECOVERY_DELAY)
				{
					temperatureSensorWarningRecoverAaccumulator[counter] = -1;
					BMS_WarningFalg &= ~(1 << counter);
					failureSensorCounter--;
				}
			}
			else if(temperatureSensorWarningRecoverAaccumulator[counter] != -1)
			{
				temperatureSensorWarningRecoverAaccumulator[counter] = -1;
			}
		}
	}

    /*Average temperature sensor value is calculated only from working cell temperature sensors*/
	averageCellTemp = 0;
	WorkingSensorCounter = 0;
	for(volatile uint8_t counter = 0; counter < (TOTAL_TEMP_SENSOR - 1)/*As one sensor is used for MOSFET*/; counter ++)
	{
		if((((BMS_WarningFalg >> counter) & 0x01) == 0) && (temperatureArray[counter] > FAILURE_SENSOR_ABSOLUTE_MIN_VALUE) &&
								        		(temperatureArray[counter] < FAILURE_SENSOR_ABSOLUTE_MAX_VALUE))
		{
		    WorkingSensorCounter++;
			averageCellTemp += temperatureArray[counter];
		}
	}

	if(WorkingSensorCounter > 0)
	{
	    averageCellTemp /= WorkingSensorCounter;
    }
    else
    {
    	if(temperatureSensorMaxIgnore >= (TOTAL_TEMP_SENSOR - 1))
    	{
    		averageCellTemp = 25;
    	}
    	else
    	{
        	for(volatile uint8_t counter = 0; counter < (TOTAL_TEMP_SENSOR - 1)/*As one sensor is used for MOSFET*/; counter ++)
        	{
        		averageCellTemp += temperatureArray[counter];
        	}

        	averageCellTemp /= failureSensorCounter;

        	if(averageCellTemp < -20)
        	{
        		averageCellTemp = -20;
        	}
    	}

    }

    /*Failure sensor value is replaced by average cell temperature sensor value*/
    failureSensorReplacedCounter = 0;
    if(WorkingSensorCounter > 0)
    {
    	for(volatile uint8_t counter = 0; counter < (TOTAL_TEMP_SENSOR - 1)/*As one sensor is used for MOSFET*/; counter ++)
    	{
            if(((BMS_WarningFalg >> counter) & 0x01) == 1)
            {
                if(failureSensorReplacedCounter < temperatureSensorMaxIgnore)
                {
                    temperatureArray[counter] = averageCellTemp;
                    failureSensorReplacedCounter++;
                }
            }
    	}
    }

	/*Special case for MOSFET sensor*/
	MOSFET_TemperatureActualValue = temperatureInCelsius->controller_TS4_Temp;

	if(((BMS_WarningFalg >> 6) & 0x01) == 0)
	{
		if((temperatureInCelsius->controller_TS4_Temp <= FAILURE_SENSOR_ABSOLUTE_MIN_VALUE) || (temperatureInCelsius->controller_TS4_Temp >= FAILURE_SENSOR_ABSOLUTE_MAX_VALUE))
		{
			MOSFET_TemperatureSensorWarningTriggerAaccumulator += (MOSFET_TemperatureSensorWarningTriggerAaccumulator == -1) ? 1 : loopSpeed;

			if(MOSFET_TemperatureSensorWarningTriggerAaccumulator >= (int32_t)TEMPERATURE_SENSOR_WARNING_TRIGGER_DELAY)
			{
				MOSFET_TemperatureSensorWarningTriggerAaccumulator = -1;
				BMS_WarningFalg |= (1 << 6);

				if(FET_TemperatureSensorFailureEventCounter < 250)
				{
					FET_TemperatureSensorFailureEventCounter += 1;
				}
			}
		}
		else if(MOSFET_TemperatureSensorWarningTriggerAaccumulator != -1)
		{
		    (MOSFET_TemperatureSensorWarningTriggerAaccumulator > -1) ? (MOSFET_TemperatureSensorWarningTriggerAaccumulator -= loopSpeed) : (MOSFET_TemperatureSensorWarningTriggerAaccumulator = -1);
		}
	}
	else
	{
		if(temperatureInCelsius->controller_TS4_Temp >= (temperatureInCelsius->BQ_InternalTemp - (int16_t)10))
		{
			MOSFET_TemperatureSensorWarningRecoverAaccumulator += (MOSFET_TemperatureSensorWarningRecoverAaccumulator == -1) ? 1 : loopSpeed;

			if(MOSFET_TemperatureSensorWarningRecoverAaccumulator >= (int32_t)TEMPERATURE_SENSOR_WARNING_RECOVERY_DELAY)
			{
				MOSFET_TemperatureSensorWarningRecoverAaccumulator = -1;
				BMS_WarningFalg &= ~(1 << 6);
			}
		}
		else if(MOSFET_TemperatureSensorWarningRecoverAaccumulator != -1)
		{
			MOSFET_TemperatureSensorWarningRecoverAaccumulator = -1;
		}

		/*Replace the MOSFET temperature value with AFE temperature*/
		temperatureInCelsius->controller_TS4_Temp = (((temperatureInCelsius->BQ_InternalTemp >= 49) && (temperatureInCelsius->BQ_InternalTemp <= 55)) ? 52: temperatureInCelsius->BQ_InternalTemp) + ((0.13 * ((filteredCurrentValue < 0) ? (filteredCurrentValue * -1) / 1000 : filteredCurrentValue / 1000)) + 5);
	}
}
/****************Failure sensor warning section end**********************/

static void tmperatureOffsetAndGainCalibration(Struct_Tempearature_In_Celsius * temperatureInCelsius)
{
	temperatureInCelsius->BQ_CFETOFF_Temp = (temperatureInCelsius->BQ_CFETOFF_Temp / 10);
	temperatureInCelsius->BQ_HDQ_Temp = (temperatureInCelsius->BQ_HDQ_Temp / 10);
	temperatureInCelsius->BQ_TS3_Temp = (temperatureInCelsius->BQ_TS3_Temp / 10);
	temperatureInCelsius->BQ_InternalTemp = (temperatureInCelsius->BQ_InternalTemp);

	temperatureInCelsius->controller_TS1_Temp = (temperatureInCelsius->controller_TS1_Temp / 10);
	temperatureInCelsius->controller_TS2_Temp = (temperatureInCelsius->controller_TS2_Temp / 10);
	temperatureInCelsius->controller_TS3_Temp = (temperatureInCelsius->controller_TS3_Temp / 10);
	temperatureInCelsius->controller_TS4_Temp = (temperatureInCelsius->controller_TS4_Temp / 10);
}

 uint16_t read_BQ_TemperatureAndUpdateFaults(Struct_Tempearature_In_Celsius * temperatureInCelsius, Struct_BQ769xx_Faults *BQ_Faults, int32_t currentValue, int32_t loopSpeed)
 {
	uint8_t buffer[40];

#if(ADC_ERROR_CALIBRATION_FEATURE == FEATURE_ENABLE)
	/*TL413 reference voltage reading section start*/
	if(TL413_SamplingTimeAccumulator == -1)
	{
		select_ADC_Channel(ADC_CHANNEL_5, ADC_REGULAR_RANK_1);
		HAL_ADC_Start_IT(&hadc1);

		ADC_DataReadTImeoutAccumulator = 0;
		while(ADC_ScanComplete != 1)
		{
			ADC_DataReadTImeoutAccumulator++;
			if(ADC_DataReadTImeoutAccumulator >= 1000)
			{
				ADC_DataReadTImeoutAccumulator = 0;
				break;
			}
		}

		HAL_ADC_Stop_IT(&hadc1);
		ADC_ConversionStop(&hadc1);
		ADC_ScanComplete = 0;

		TL413_Raw_ADC_Data = HAL_ADC_GetValue(&hadc1);
		TL413_ReferenceVoltage = (TL413_Raw_ADC_Data * 1.002 /*ADC Gain*/ * EXTERNAL_REF_VOLTAGE / 4095) * 2;

		if((TL413_ReferenceVoltage >= 2530) || (TL413_ReferenceVoltage <= 2460))
		{
			TL413_ReferenceVoltage = EXTERNAL_REF_VOLTAGE;
		}
	}

	TL413_SamplingTimeAccumulator += (TL413_SamplingTimeAccumulator == -1) ? 1 : loopSpeed;

	if(TL413_SamplingTimeAccumulator >= 3600000 /*Each 1 hour*/)
	{
		TL413_SamplingTimeAccumulator = -1;
	}

	/*TL413 reference voltage reading section end*/
#endif	/*ADC_ERROR_CALIBRATION_FEATURE*/

	/*read the raw temperature data from BQ*/
	getDataFromSubCommand(DASTATUS6, buffer, 32);

	temperatureRawData.BQ_CFETOFF_RawData	= *((int32_t *)buffer + 3);
	//temperatureRawData.BQ_TS1_RawData 		= *((int32_t *)buffer + 6);

	getDataFromSubCommand(DASTATUS7 , buffer, 8);

	temperatureRawData.BQ_TS3_RawData       = *(int32_t *)buffer;
	temperatureRawData.BQ_HDQ_RawData 		= *((int32_t *)buffer + 1);

	readWithDirectCommand(INT_TEMPERATURE, (uint8_t *)buffer, 2);
	temperatureInCelsius->BQ_InternalTemp = *(int16_t *)&buffer[0];
	temperatureInCelsius->BQ_InternalTemp = (((double)temperatureInCelsius->BQ_InternalTemp / 10) - 273.15);

	/*convert raw data to temperature*/
	temperature_ADC_Voltage[0] 				= convertDataIntoVolt(temperatureRawData.BQ_CFETOFF_RawData);
	temperatureResistance[0]				= getResistanceFromVolt(temperature_ADC_Voltage[0]);
	temperatureInCelsius->BQ_CFETOFF_Temp	= getTemperatureFromResistance(temperatureResistance[0]);

	temperature_ADC_Voltage[1] 				= convertDataIntoVolt(temperatureRawData.BQ_HDQ_RawData);
	temperatureResistance[1]				= getResistanceFromVolt(temperature_ADC_Voltage[1]);
	temperatureInCelsius->BQ_HDQ_Temp		= getTemperatureFromResistance(temperatureResistance[1]);

	temperature_ADC_Voltage[2] 				= convertDataIntoVolt(temperatureRawData.BQ_TS3_RawData);
	temperatureResistance[2]				= getResistanceFromVolt(temperature_ADC_Voltage[2]);
	temperatureInCelsius->BQ_TS3_Temp		= getTemperatureFromResistance(temperatureResistance[2]);

	for(uint8_t counter = 0; counter < 4; counter ++)
	{
		select_ADC_Channel(channel[counter], ADC_REGULAR_RANK_1);
		HAL_ADC_Start_IT(&hadc1);

		ADC_DataReadTImeoutAccumulator = 0;
		while(ADC_ScanComplete != 1)
		{
			ADC_DataReadTImeoutAccumulator++;
			if(ADC_DataReadTImeoutAccumulator >= 1000)
			{
				ADC_DataReadTImeoutAccumulator = 0;
				break;
			}
		}

		HAL_ADC_Stop_IT(&hadc1);
		ADC_ConversionStop(&hadc1);
		ADC_ScanComplete = 0;

		if(counter == 0)
		{
			temperatureRawData.Controller_TS1_RawData 	= HAL_ADC_GetValue(&hadc1);
			temperature_ADC_Voltage[3] 					= (temperatureRawData.Controller_TS1_RawData * STM32_ADC_GAIN_ERROR * EXTERNAL_REF_VOLTAGE / 4095);
			temperature_ADC_Voltage[3]					*= (temperature_ADC_Voltage[3] <= 350) ? 0.99 : 1;
			temperatureResistance[3]					= getResistanceFromVolt(temperature_ADC_Voltage[3]);
			temperatureInCelsius->controller_TS1_Temp	= getTemperatureFromResistance(temperatureResistance[3]);
		}
		else if(counter == 1)
		{
			temperatureRawData.Controller_TS2_RawData 	= HAL_ADC_GetValue(&hadc1);
			temperature_ADC_Voltage[4] 					= (temperatureRawData.Controller_TS2_RawData * STM32_ADC_GAIN_ERROR * EXTERNAL_REF_VOLTAGE / 4095);
			temperature_ADC_Voltage[4]					*= (temperature_ADC_Voltage[4] <= 350) ? 0.99 : 1;
			temperatureResistance[4]					= getResistanceFromVolt(temperature_ADC_Voltage[4]);
			temperatureInCelsius->controller_TS2_Temp	= getTemperatureFromResistance(temperatureResistance[4]);
		}
		else if(counter == 2)
		{
			temperatureRawData.Controller_TS3_RawData 	= HAL_ADC_GetValue(&hadc1);
			temperature_ADC_Voltage[5] 					= (temperatureRawData.Controller_TS3_RawData * STM32_ADC_GAIN_ERROR * EXTERNAL_REF_VOLTAGE / 4095);
			temperature_ADC_Voltage[5]					*= (temperature_ADC_Voltage[5] <= 350) ? 0.99 : 1;
			temperatureResistance[5]					= getResistanceFromVolt(temperature_ADC_Voltage[5]);
			temperatureInCelsius->controller_TS3_Temp	= getTemperatureFromResistance(temperatureResistance[5]);
		}
		else if(counter == 3)
		{
			temperatureRawData.Controller_TS4_RawData 	= HAL_ADC_GetValue(&hadc1);
			temperature_ADC_Voltage[6] 					= (temperatureRawData.Controller_TS4_RawData * STM32_ADC_GAIN_ERROR * EXTERNAL_REF_VOLTAGE / 4095);
			temperature_ADC_Voltage[6]					*= (temperature_ADC_Voltage[6] <= 350) ? 0.99 : 1;
			temperatureResistance[6]					= getResistanceFromVolt(temperature_ADC_Voltage[6]);
			temperatureInCelsius->controller_TS4_Temp	= getTemperatureFromResistance_NCU18XH(temperatureResistance[6]);
		}
	}

	tmperatureOffsetAndGainCalibration(temperatureInCelsius);

	temperatureInCelsius->BQ_CFETOFF_Temp = (temperatureInCelsius->BQ_CFETOFF_Temp > (int16_t)127) ? 127 :
										((temperatureInCelsius->BQ_CFETOFF_Temp < (int16_t)-25) ? -25 : temperatureInCelsius->BQ_CFETOFF_Temp);
	temperatureInCelsius->BQ_HDQ_Temp = (temperatureInCelsius->BQ_HDQ_Temp > (int16_t)127) ? 127 :
										((temperatureInCelsius->BQ_HDQ_Temp < (int16_t)-25) ? -25 : temperatureInCelsius->BQ_HDQ_Temp);
	temperatureInCelsius->BQ_TS3_Temp = (temperatureInCelsius->BQ_TS3_Temp > (int16_t)127) ? 127 :
										((temperatureInCelsius->BQ_TS3_Temp < (int16_t)-25) ? -25 : temperatureInCelsius->BQ_TS3_Temp);
	temperatureInCelsius->controller_TS1_Temp = (temperatureInCelsius->controller_TS1_Temp > (int16_t)127) ? 127 :
										((temperatureInCelsius->controller_TS1_Temp < (int16_t)-25) ? -25 : temperatureInCelsius->controller_TS1_Temp);
	temperatureInCelsius->controller_TS2_Temp = (temperatureInCelsius->controller_TS2_Temp > (int16_t)127) ? 127 :
										((temperatureInCelsius->controller_TS2_Temp < (int16_t)-25) ? -25 : temperatureInCelsius->controller_TS2_Temp);
	temperatureInCelsius->controller_TS3_Temp = (temperatureInCelsius->controller_TS3_Temp > (int16_t)127) ? 127 :
										((temperatureInCelsius->controller_TS3_Temp < (int16_t)-25) ? -25 : temperatureInCelsius->controller_TS3_Temp);
	temperatureInCelsius->controller_TS4_Temp = (temperatureInCelsius->controller_TS4_Temp > (int16_t)127) ? 127 :
										((temperatureInCelsius->controller_TS4_Temp < (int16_t)-25) ? -25 : temperatureInCelsius->controller_TS4_Temp);

#if (TEMPERATURE_SENSOR_FILTER_FEATURE == FEATURE_ENABLE)
	/*Filter all temperature sensors*/
	temperatureInCelsius->BQ_CFETOFF_Temp 		= temperatureFluctuationFilter(temperatureInCelsius->BQ_CFETOFF_Temp, 0);
	temperatureInCelsius->BQ_HDQ_Temp 			= temperatureFluctuationFilter(temperatureInCelsius->BQ_HDQ_Temp, 1);
	temperatureInCelsius->BQ_TS3_Temp 			= temperatureFluctuationFilter(temperatureInCelsius->BQ_TS3_Temp, 2);
	temperatureInCelsius->controller_TS1_Temp 	= temperatureFluctuationFilter(temperatureInCelsius->controller_TS1_Temp, 3);
	temperatureInCelsius->controller_TS2_Temp 	= temperatureFluctuationFilter(temperatureInCelsius->controller_TS2_Temp, 4);
	temperatureInCelsius->controller_TS3_Temp 	= temperatureFluctuationFilter(temperatureInCelsius->controller_TS3_Temp, 5);
	temperatureInCelsius->controller_TS4_Temp 	= temperatureFluctuationFilter(temperatureInCelsius->controller_TS4_Temp, 6);
#endif /*TEMPERATURE_SENSOR_FILTER_FEATURE*/

	/*store all cell temperature in one array to find minimum and maximum temperature*/
	temperatureArray[0] = temperatureInCelsius->BQ_CFETOFF_Temp;
	temperatureArray[1] = temperatureInCelsius->BQ_HDQ_Temp;
	temperatureArray[2] = temperatureInCelsius->BQ_TS3_Temp;
	temperatureArray[3] = temperatureInCelsius->controller_TS1_Temp;
	temperatureArray[4] = temperatureInCelsius->controller_TS2_Temp;
	temperatureArray[5] = temperatureInCelsius->controller_TS3_Temp;

	temperatureSensorFailureWarningAndValueCompensation(temperatureArray, temperatureInCelsius, loopSpeed);

	/*Second max temperature sensor calculation section start*/
	temperatureSecondMaxArray[0] = temperatureInCelsius->BQ_CFETOFF_Temp;
	temperatureSecondMaxArray[1] = temperatureInCelsius->BQ_HDQ_Temp;
	temperatureSecondMaxArray[2] = temperatureInCelsius->BQ_TS3_Temp;
	temperatureSecondMaxArray[3] = temperatureInCelsius->controller_TS1_Temp;
	temperatureSecondMaxArray[4] = temperatureInCelsius->controller_TS2_Temp;
	temperatureSecondMaxArray[5] = temperatureInCelsius->controller_TS3_Temp;

	WEC_STD_Library_BubbleSort(temperatureSecondMaxArray, (TOTAL_TEMP_SENSOR - 1));

	secondMaxCellTemperature = temperatureSecondMaxArray[TOTAL_TEMP_SENSOR - 3];
	/*Second max temperature sensor calculation section end*/

	/*find minimum and maximum temperature*/
	for(volatile uint8_t counter = 0; counter < (TOTAL_TEMP_SENSOR - 1)/*As one sensor is used for MOSFET*/; counter ++)
	{
		/*first time store temperature value without compare to get reference temperature*/
		if(counter == 0)
		{
			maxCellTemperature = temperatureArray[counter];
			minCellTemperature	= temperatureArray[counter];
			maxCellTempIndex = 0;
			minCellTempIndex = 0;
		}
		else
		{
			if(temperatureArray[counter] > maxCellTemperature)
			{
				maxCellTemperature	= temperatureArray[counter];
				maxCellTempIndex = counter;
			}
			if(temperatureArray[counter] < minCellTemperature)
			{
				minCellTemperature	= temperatureArray[counter];
				minCellTempIndex = counter;
			}
		}
	}

	/*now check and update the over temperature faults*/

	BQ_Faults->OTC_Fault = analyseOverFault(BQ_Faults->OTC_Fault, maxCellTemperature, OTC_Config, &OTC_faultDelayAccumulator, loopSpeed);

	BQ_Faults->OTD_Fault = analyseOverFault(BQ_Faults->OTD_Fault, maxCellTemperature, OTD_Config, &OTD_faultDelayAccumulator, loopSpeed);

	BQ_Faults->OTF_Fault = analyseOverFault(BQ_Faults->OTF_Fault, temperatureInCelsius->controller_TS4_Temp, OTF_Config, &OTF_faultDelayAccumulator, loopSpeed);


	/*now check and update the under temperature faults*/

	BQ_Faults->UTC_Fault = analyseUnderFault(BQ_Faults->UTC_Fault, minCellTemperature, UTC_Config, &UTC_faultDelayAccumulator, loopSpeed);

	BQ_Faults->UTD_Fault = analyseUnderFault(BQ_Faults->UTD_Fault, minCellTemperature, UTD_Config, &UTD_faultDelayAccumulator, loopSpeed);

	BQ_Faults->UTF_Fault = analyseUnderFault(BQ_Faults->UTF_Fault, temperatureInCelsius->controller_TS4_Temp, UTF_Config, &UTF_faultDelayAccumulator, loopSpeed);

	return 0;
 }

 int32_t convertDataIntoVolt(int32_t ADC_Value)
 {
 	int32_t voltage;

 	voltage = ((double)ADC_Value * (double)BQ_ADC_LSB_COUNT_ADCIN_MEASUREMENT) / 1000;    /*multiply 1000 to convert to millivolt*/

 	return voltage;
 }

 int32_t getResistanceFromVolt(int32_t dataInVolt)
 {
 	int32_t thermResister;

 	/*To protect from overflow*/
 	if(dataInVolt >= TL413_ReferenceVoltage)
 	{
 		dataInVolt = dataInVolt - 5;
 	}

 	/*Voltage divider formula for sense resistor connect to ground and pull up resistor is connected to positive terminal*/
 	thermResister = (PULL_UP_RESISTOR * (((TL413_ReferenceVoltage * 1000) / (TL413_ReferenceVoltage - dataInVolt)) - (1 * 1000))) / 1000;		// multiplying 1000 & dividing 1000 for getting the accuracy in division, so in total result there will be no change

 	thermResister = thermResister - 100; /*ESD resistance value is subtracted*/

 	/*To avoid negative resistance value*/
 	if(thermResister < (int32_t)0)
 	{
 		thermResister = 1;
 	}

 	return thermResister;
 }
 int32_t getTemperatureFromResistance(int32_t thermResister)
 {
 	int32_t  centigradeValue, i,checkTable = 0;     //y=m*x+b is the equation for two point from a line.
 	int32_t b = 0, m1 = 0;
 	for(i = 0; i < 32; i++)		//32 is the limit because final index is 33 and calculate 2 data at a time.so in 32 index we will check 32 and 33 index value
     {
         if((thermResister <= resisterTable[i]) && (thermResister >= resisterTable[i+1]))	//check the range in Lookup table
         {
             /*get slope m=y2-y1/x2-x1, but calculate m1=1/m for accuracy in our calculation*/
             m1 =(resisterTable[i] - resisterTable[i+1]) / (tempTable[i] - tempTable[i+1]);

             /*get interface b=y-m*x; but multiply 10 for getting accuracy*/
             b = (tempTable[i] * 10)-((resisterTable[i] * 10) / m1);

             /*Convert centigrade into deci-centigrade*/
             centigradeValue = ( ((thermResister * 10) / m1) + b);

             /*Make checkTable equal to 1 to indicate that correct data is received*/
             checkTable = 1;

             break;		//Break the loop after getting data from lookup table
         }
     }
     if(checkTable == 0)
     {
         if(thermResister > 337503)
         {
             centigradeValue = -250;		//If we receive wrong value then we give our predefined value to check error in output.
         }
         else
         {
             centigradeValue = 1270;		//If we receive wrong value then we give our predefined value to check error in output.
         }
     }
     return centigradeValue;
 }

 int32_t getTemperatureFromResistance_NCU18XH(int32_t thermResister)
 {
 	int32_t  centigradeValue, i,checkTable = 0;     //y=m*x+b is the equation for two point from a line.
 	int32_t b = 0, m1 = 0;
 	for(i = 0; i < 33; i++)		//33 is the limit because final index is 34 and calculate 2 data at a time.so in 33 index we will check 33 and 34 index value
     {
         if((thermResister <= NCU18XH_resisterTable[i]) && (thermResister >= NCU18XH_resisterTable[i+1]))	//check the range in Lookup table
         {
             /*get slope m=y2-y1/x2-x1, but calculate m1=1/m for accuracy in our calculation*/
             m1 =(NCU18XH_resisterTable[i] - NCU18XH_resisterTable[i+1]) / (NCU18XH_tempTable[i] - NCU18XH_tempTable[i+1]);

             /*get interface b=y-m*x; but multiply 10 for getting accuracy*/
             b = (NCU18XH_tempTable[i] * 10)-((NCU18XH_resisterTable[i] * 10) / m1);

             /*Convert centigrade into deci-centigrade*/
             centigradeValue = (((thermResister * 10) / m1) + b);

             /*Make checkTable equal to 1 to indicate that correct data is received*/
             checkTable = 1;

             break;		//Break the loop after getting data from lookup table
         }
     }
     if(checkTable == 0)
     {
         if(thermResister > 195652)
         {
             centigradeValue = -400;		//If we receive wrong value then we give our predefined value to check error in output.
         }
         else
         {
             centigradeValue = 1270;		//If we receive wrong value then we give our predefined value to check error in output.
         }
     }
     return centigradeValue;
 }

#if (TEMPERATURE_SENSOR_FILTER_FEATURE == FEATURE_ENABLE)
 /*********************Temperature fluctuation filter section start***********************/
  static float previousOutPutSignalValue[TOTAL_TEMP_SENSOR];
  static float previousOutPutSignalValueFractional[TOTAL_TEMP_SENSOR];
  static int8_t exponentialSmoothStartStatus[TOTAL_TEMP_SENSOR];
  static volatile float tempSmoothningFactor = 0.3;

 int16_t temperatureFluctuationFilter(int16_t presentInputSignalValue, uint8_t signalNumber)
 {
	 int16_t presentOutputSignalValue = 0;

	 /*In first time take the forecast data(output signal) directly from demand data(input signal)*/
	 if(exponentialSmoothStartStatus[signalNumber] == 0)
	 {
		presentOutputSignalValue = presentInputSignalValue;
		exponentialSmoothStartStatus[signalNumber] = 1;
	 }
	 else if(((previousOutPutSignalValue[signalNumber] - presentInputSignalValue) <= 15) && ((previousOutPutSignalValue[signalNumber] - presentInputSignalValue) >= -15))
	 {
		 previousOutPutSignalValueFractional[signalNumber] += (tempSmoothningFactor * (presentInputSignalValue - previousOutPutSignalValue[signalNumber])) -
				(int)(tempSmoothningFactor * (presentInputSignalValue - previousOutPutSignalValue[signalNumber]));

		 presentOutputSignalValue = previousOutPutSignalValue[signalNumber] +
			(tempSmoothningFactor * (presentInputSignalValue - previousOutPutSignalValue[signalNumber]));

	 if((previousOutPutSignalValueFractional[signalNumber] >= 1) || (previousOutPutSignalValueFractional[signalNumber] <= -1))
	 {
		presentOutputSignalValue += previousOutPutSignalValueFractional[signalNumber];

		previousOutPutSignalValueFractional[signalNumber] = previousOutPutSignalValueFractional[signalNumber] - (int)previousOutPutSignalValueFractional[signalNumber];
	 }
	 }
	 else
	 {
		presentOutputSignalValue = presentInputSignalValue;
	 }

	 previousOutPutSignalValue[signalNumber] = presentOutputSignalValue;
	 return presentOutputSignalValue;
 }
#endif /*TEMPERATURE_SENSOR_FILTER_FEATURE*/
  /*********************Temperature fluctuation filter section end***********************/
