/*
 * bq769xx_temperature_sensor_update.h
 *
 *  Created on: 07-Jul-2021
 *      Author: Admin
 */

#ifndef APPLICATION_HEADERS_UPDATES_BQ769XX_TEMPERATURE_SENSOR_UPDATE_H_
#define APPLICATION_HEADERS_UPDATES_BQ769XX_TEMPERATURE_SENSOR_UPDATE_H_

#include <stdint.h>

#include "board_defines.h"

#include "fault_and_recovery.h"

/*Full scale range of BQ769xx ADC is 2.08V. When configured for thermistor measurement, the raw ADC counts
have an LSB of approximately (5 / 3 � 1.8 V / 2^23) ? 0.358 ?V. When configured for ADCIN measurement, the raw
ADC counts have an LSB of approximately (5 / 3 � VREF1 / 2^23) ? (5 / 3 � 1.212 V / 2^23) ? 0.241 ?V */

typedef struct
{
	//int32_t BQ_TS1_RawData;
	int32_t BQ_CFETOFF_RawData;
	int32_t BQ_HDQ_RawData;
	int32_t BQ_TS3_RawData;

	int32_t Controller_TS1_RawData;
	int32_t Controller_TS2_RawData;
	int32_t Controller_TS3_RawData;
	int32_t Controller_TS4_RawData;
	int32_t Controller_TS5_RawData;
	int32_t Controller_TS6_RawData;

} Struct_Tempearature_Raw_data;

typedef struct
{
	//int16_t BQ_TS1_Temp;
	int16_t BQ_CFETOFF_Temp;
	int16_t BQ_HDQ_Temp;
	int16_t BQ_TS3_Temp;
	int16_t BQ_InternalTemp;

	int16_t controller_TS1_Temp;
	int16_t controller_TS2_Temp;
	int16_t controller_TS3_Temp;
	int16_t controller_TS4_Temp;
	int16_t controller_TS5_Temp;
	int16_t controller_TS6_Temp;

} Struct_Tempearature_In_Celsius;


int32_t convertDataIntoVolt(int32_t);
int32_t getResistanceFromVolt(int32_t);
int32_t getTemperatureFromResistance(int32_t);
int32_t getTemperatureFromResistance_NCU18XH(int32_t);
uint16_t read_BQ_TemperatureAndUpdateFaults(Struct_Tempearature_In_Celsius * temperatureInCelsius, Struct_BQ769xx_Faults *BQ_Faults, int32_t currentValue, int32_t loopSpeed);

#if (TEMPERATURE_SENSOR_FILTER_FEATURE == FEATURE_ENABLE)
int16_t temperatureFluctuationFilter(int16_t presentInputSignalValue, uint8_t signalNumber);
#endif /*TEMPERATURE_SENSOR_FILTER_FEATURE*/
#endif /* APPLICATION_HEADERS_UPDATES_BQ769XX_TEMPERATURE_SENSOR_UPDATE_H_ */
