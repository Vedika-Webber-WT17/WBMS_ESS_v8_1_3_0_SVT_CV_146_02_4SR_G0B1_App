
#include <stdint.h>

#include "board_defines.h"
#include "bms_config.h"

#include "state_update.h"
#include "charge_termination_update.h"

/*write by @BMS_SOC_Update and @readFrom_EEPROM_AndUpdate_BMS_Config, read by @BMS_SOC_Update*/
volatile int32_t BMS_Max_Ah_Capacity = BMS_MAX_MILLIAMPERE_HOUR;

/*Written by @readUserConfigAndUpdateTo_BMS_Configuration and read by @SOH_Calaculation*/
volatile int32_t BMS_Initial_Ah_Capacity = BMS_MAX_MILLIAMPERE_HOUR;

/*Variable is written by @HAL_TIM_PeriodElapsedCallback and @BMS_SOC_Update, read by @BMS_SOC_Update*/
volatile uint32_t SOC_BoardOffsetTimeAccumulator = 0;
static uint32_t SOC_BoardOffsetTimeThreshold 	 = BMS_ACCUMULATED_CHARGE_OFFSET_TIME;
static int32_t SOC_BoardOffset 				 	 = BMS_ACCUMULATED_CHARGE_BOARD_OFFSET;

/*@SOC_NOT_INITIALIZED or @SOC_INITIALIZED indicates that the controller is not fully charged at least once, since the last rest.
 * It is written by @BMS_SOC_Update and read by @BMS_SOC_Update, @HAL_TIM_PeriodElapsedCallback*/
volatile int8_t BMS_SOC_CalibrationFlag = SOC_NOT_INITIALIZED;

static volatile int32_t controllerAccumulatedDischarge = 0;
/*Written by @BMS_SOC_Update, read by @BMS_SOC_Update, @send_BMS_DataToClientThrough_CAN, @terminalPrintFunction*/
volatile int32_t controllerAccumulatedCharge = 0;

static volatile int32_t BQ_AccumulatedDischargePreviousValue;

/*static volatile uint8_t SOC_IndicateStatusBuffer[5] = {0};*/

static int16_t SOC_DischargePercentage;
/*Variable below is written by @BMS_SOC_Update and read by @terminalPrintFunction, @send_BMS_DataToClientThrough_CAN*/
volatile int16_t SOC_ChargePercentage;

/*variable below is used to store last @CYCLE_COUNT_EEPROM_UPDATE_THRESHOLD cycle count accumulated value, after completion of @CYCLE_COUNT_EEPROM_UPDATE_THRESHOLD cycle the variable is updated to to @BMS_CycleCount and then pushed to EEPROM backup .
 * written by @BMS_SOC_Update and read by send_BMS_DataToClientThrough_CAN, @terminalPrintFunction, @readFrom_EEPROM_AndUpdate_BMS_Config*/
volatile uint32_t cycleCount_PresentAccumulatedDischarge = 0;

/*written by @readFrom_EEPROM_AndUpdate_BMS_Config, @BMS_SOC_Update, read by @send_BMS_DataToClientThrough_CAN*/
volatile uint32_t BMS_CycleCount;
static uint32_t temp_BMS_CycleCount = 0;
/*written by @PendSV_Handler, @readFrom_EEPROM_AndUpdate_BMS_Config, @BMS_SOC_Update, read by @readFrom_EEPROM_AndUpdate_BMS_Config*/
volatile uint8_t cycleCount_EEPROM_UpdateStatus;

/*Total time required to meet the charge termination condition, written by @BMS_SOC_Update and read by @send_BMS_DataToClientThrough_CAN*/
volatile uint16_t timeToCharge = 0;	/*in minutes*/

/*Written by @HAL_FDCAN_RxFifo0Callback, @BMS_SOC_Update and read by @BMS_SOC_Update*/
volatile uint8_t SOC_UserUpdateRequestStatus;
volatile int16_t SOC_UserUpdateRequestValue;

volatile uint16_t SOH_DropPercentage;

float ChargeCoulombicEfficiencyAccumulator;
float DIschargeCoulombicEfficiencyAccumulator;

volatile int32_t EEPROM_AvailableCapacityBackup;
volatile uint8_t EEPROM_SOC_UpdateStatus;

static int32_t SOC_CalibrationAccumulator = -1;

/*Extern section start*/
extern volatile Struct_BMS_CellVolt_And_Current cellVoltageAndCurrent;
extern volatile Struct_BQ769xx_Faults BQ_Faults;
extern volatile uint8_t chargerConnectionStatus;
extern volatile Struct_Charge_Termination_Config chargeTerminationConfig;
extern volatile int16_t averageCellVoltage, minCellVoltage;
/*Extern section end*/

void SOH_Calaculation(void)
{
	SOH_DropPercentage = BMS_CycleCount / CYCLE_COUNT_1_PERCENT_SOH_DROP_CYCLE;
	if(SOH_DropPercentage >= 30)
	{
		SOH_DropPercentage = 30;
	}
	BMS_Max_Ah_Capacity = BMS_Initial_Ah_Capacity - ((BMS_Initial_Ah_Capacity / 100) * SOH_DropPercentage);
}


void BMS_SOC_Update(volatile int32_t BQ_AccumulatedDischarge, volatile uint8_t chargeTerminationStatus, volatile uint8_t presentStateStatus, int32_t loopSpeed)
{
    /*If BQ gets rest(soft) then accumulated charge reads the garbage value, Mostly the garbage value is -32767 */

	if( ((BQ_AccumulatedDischargePreviousValue - BQ_AccumulatedDischarge) >= 500/*mAh*/) || ((BQ_AccumulatedDischargePreviousValue - BQ_AccumulatedDischarge) <= -500/*mAh*/) )
	{
		BQ_AccumulatedDischargePreviousValue = BQ_AccumulatedDischarge;
	}

	SOH_Calaculation();

    if(BMS_SOC_CalibrationFlag == SOC_NOT_INITIALIZED)
    {
		/*Initialize to 40% of BMS capacity, and it is recommended to charge the BMS first time of installation to 100%*/
		controllerAccumulatedDischarge = ( (BMS_Max_Ah_Capacity * 2 ) / 3) * -1;	/* -1 is to indicate amount of discharge*/

		BQ_AccumulatedDischargePreviousValue = BQ_AccumulatedDischarge;

        SOC_DischargePercentage = (controllerAccumulatedDischarge * 100) / BMS_Max_Ah_Capacity;

		/*@SOC_DischargePercentage value shows discharge amount so it shows value in negative and by adding to 100 % it gives remaining charge*/
		SOC_ChargePercentage = 100/*In %*/ + SOC_DischargePercentage;

		BMS_SOC_CalibrationFlag = SOC_INITIALIZED;
    }
    else if((BMS_SOC_CalibrationFlag == SOC_RESET_NOT_ALLOWED) || (BMS_SOC_CalibrationFlag == SOC_RESET_ALLOWED))
    {
    	if((cellVoltageAndCurrent.CC2_Current >= CHARGE_CURRENT_THRESHOLD) || (cellVoltageAndCurrent.CC2_Current <= DISCHARGE_CURRENT_THRESHOLD))
    	{
    		controllerAccumulatedDischarge += (BQ_AccumulatedDischarge - BQ_AccumulatedDischargePreviousValue);
    	}

		if(controllerAccumulatedDischarge >= (int32_t)0)						/*Upper Ah Limit*/
		{
			controllerAccumulatedDischarge = 0;
		}
		else if(controllerAccumulatedDischarge < (-BMS_Initial_Ah_Capacity))	/*Lower Ah Limit*/
		{
			controllerAccumulatedDischarge = BMS_Initial_Ah_Capacity * -1;
		}

        /*check and update BMS board offset value in every @SOC_OffsetTimeThreshold interval*/
        if(SOC_BoardOffsetTimeAccumulator >= SOC_BoardOffsetTimeThreshold)
        {
            SOC_BoardOffsetTimeAccumulator = 0;
            controllerAccumulatedDischarge -= SOC_BoardOffset;
        }

        /*Total BMS cycle count section start*/
        if((BQ_AccumulatedDischarge - BQ_AccumulatedDischargePreviousValue) < 0) /*If discharge happens*/
        {
        	/*converts negative discharge value to positive value to accumulate only in the unsigned integer format*/
        	cycleCount_PresentAccumulatedDischarge += (uint32_t)( - (BQ_AccumulatedDischarge - BQ_AccumulatedDischargePreviousValue));

    		if(temp_BMS_CycleCount != (cycleCount_PresentAccumulatedDischarge / BMS_Initial_Ah_Capacity))
    		{
    			BMS_CycleCount	+= ((cycleCount_PresentAccumulatedDischarge / BMS_Initial_Ah_Capacity) - temp_BMS_CycleCount);
    			temp_BMS_CycleCount = (cycleCount_PresentAccumulatedDischarge / BMS_Initial_Ah_Capacity);
    		}

    		if((cycleCount_PresentAccumulatedDischarge / BMS_Initial_Ah_Capacity) >= CYCLE_COUNT_EEPROM_UPDATE_THRESHOLD)
    		{
    			cycleCount_EEPROM_UpdateStatus = 1;

    			cycleCount_PresentAccumulatedDischarge = 0;
    			temp_BMS_CycleCount = 0;
    		}
        }
        /*Total BMS cycle count section end*/

        /**********Coulombic efficiency section start**********/
        /*charging condition*/
        if(BQ_AccumulatedDischargePreviousValue < BQ_AccumulatedDischarge)
        {
        	ChargeCoulombicEfficiencyAccumulator += (BQ_AccumulatedDischarge - BQ_AccumulatedDischargePreviousValue) * 0.010;

        	if(ChargeCoulombicEfficiencyAccumulator >= (float)5)
        	{
        		controllerAccumulatedDischarge -= 5;
        		ChargeCoulombicEfficiencyAccumulator -= 5;
        	}

        }
        /*discharging condition*/
        else if(BQ_AccumulatedDischargePreviousValue > BQ_AccumulatedDischarge)
        {
        	DIschargeCoulombicEfficiencyAccumulator += (BQ_AccumulatedDischargePreviousValue - BQ_AccumulatedDischarge) * 0.010;

        	if(DIschargeCoulombicEfficiencyAccumulator >= (float)5)
        	{
        		controllerAccumulatedDischarge -= 5;
        		DIschargeCoulombicEfficiencyAccumulator -= 5;
        	}
        }
        /**********Coulombic efficiency section end**********/

		BQ_AccumulatedDischargePreviousValue = BQ_AccumulatedDischarge;

		SOC_DischargePercentage = (controllerAccumulatedDischarge * 100) / BMS_Max_Ah_Capacity;

		/*@SOC_DischargePercentage value shows discharge amount so it shows value in negative and by adding to 100 % it gives remaining charge*/
		SOC_ChargePercentage = 100/*In %*/ + SOC_DischargePercentage;

		SOC_ChargePercentage = (SOC_ChargePercentage > 100) ? 100 : SOC_ChargePercentage;
		SOC_ChargePercentage = (SOC_ChargePercentage < 0) ? 0 : SOC_ChargePercentage;
    }

    /*SOC is forcefully modified due to user request.*/
    if( (BMS_SOC_CalibrationFlag == SOC_INITIALIZED) && (SOC_UserUpdateRequestStatus == 1))
    {
    	SOC_UserUpdateRequestStatus = 0;

    	sendCommandOnlySubCommand(RESET_PASSQ);

		BQ_AccumulatedDischargePreviousValue = 0;

		controllerAccumulatedDischarge = -(BMS_Max_Ah_Capacity - (BMS_Max_Ah_Capacity / 100) * SOC_UserUpdateRequestValue);

		BMS_SOC_CalibrationFlag = SOC_RESET_NOT_ALLOWED;

		SOC_UserUpdateRequestValue = 0;
    }
    else if(SOC_UserUpdateRequestStatus == 1)
    {
    	SOC_UserUpdateRequestStatus = 0;
    	SOC_UserUpdateRequestValue = 0;
    }
    else if(EEPROM_SOC_UpdateStatus == 1)
    {
    	sendCommandOnlySubCommand(RESET_PASSQ);

		BQ_AccumulatedDischargePreviousValue = 0;

		controllerAccumulatedDischarge = -(BMS_Max_Ah_Capacity - EEPROM_AvailableCapacityBackup);

		BMS_SOC_CalibrationFlag = SOC_RESET_NOT_ALLOWED;

		EEPROM_SOC_UpdateStatus = 0;
		EEPROM_AvailableCapacityBackup = 0;
    }
    else if((averageCellVoltage >= 3470) && (minCellVoltage >= chargeTerminationConfig.minCellThreshold) && (SOC_ChargePercentage < 100) &&
    		(cellVoltageAndCurrent.CC2_Current <= (BMS_Max_Ah_Capacity / 10)) && (cellVoltageAndCurrent.CC2_Current >= CHARGE_CURRENT_THRESHOLD))
    {
    	SOC_CalibrationAccumulator += (SOC_CalibrationAccumulator == -1) ? 1 : loopSpeed;

    	if(SOC_CalibrationAccumulator >= 5000)
    	{
        	sendCommandOnlySubCommand(RESET_PASSQ);

    		BQ_AccumulatedDischargePreviousValue = 0;

    		controllerAccumulatedDischarge = -(BMS_Max_Ah_Capacity - (BMS_Max_Ah_Capacity / 100) * 100/*100% set point*/);

    		BMS_SOC_CalibrationFlag = SOC_RESET_NOT_ALLOWED;
    	}
    }
    else if(SOC_CalibrationAccumulator > -1)
    {
    	SOC_CalibrationAccumulator -= (SOC_CalibrationAccumulator <= loopSpeed) ? (SOC_CalibrationAccumulator + 1) : loopSpeed;
    }

    if((BQ_Faults.PUV_Fault == 1) || (BQ_Faults.CUV_Fault == 1) || (chargeTerminationStatus == 1))
	{
		if( (BMS_SOC_CalibrationFlag == SOC_INITIALIZED) || (BMS_SOC_CalibrationFlag == SOC_RESET_ALLOWED) )
		{
			sendCommandOnlySubCommand(RESET_PASSQ);

			BQ_AccumulatedDischargePreviousValue = 0;
			BQ_AccumulatedDischarge 			 = 0;

			if(chargeTerminationStatus == 1)
			{
				controllerAccumulatedDischarge = 0;
			}
			else if((BQ_Faults.CUV_Fault == 1) || (BQ_Faults.PUV_Fault == 1))
			{
				controllerAccumulatedDischarge = BMS_Initial_Ah_Capacity * -1;
			}

			BMS_SOC_CalibrationFlag = SOC_RESET_NOT_ALLOWED;	/*This enum value protect accumulated charge from erase again and again when BMS charge is more than 90%*/
        }
	}

    if((BMS_SOC_CalibrationFlag != SOC_INITIALIZED) && (BQ_Faults.CUV_Fault == 0) && (chargeTerminationStatus == 0) && (BQ_Faults.PUV_Fault == 0))
    {
    	BMS_SOC_CalibrationFlag = SOC_RESET_ALLOWED;
    }

    controllerAccumulatedCharge = BMS_Max_Ah_Capacity + controllerAccumulatedDischarge;

    /*Time to charge estimation section start*/
    if(cellVoltageAndCurrent.CC2_Current > CHARGE_CURRENT_THRESHOLD)
    {
    	timeToCharge = (uint16_t)(((BMS_Max_Ah_Capacity - ((controllerAccumulatedCharge >= BMS_Max_Ah_Capacity) ? BMS_Max_Ah_Capacity : controllerAccumulatedCharge)) * 1000/*To increase accuracy*/) / (cellVoltageAndCurrent.CC2_Current));
    	timeToCharge = (uint16_t)(((uint32_t)timeToCharge * 60) / 1000);	/*convert to minute*/

    	timeToCharge += (timeToCharge >= 20) ? 20 : 10;
    }
    else if(BQ_Faults.COV_Fault == 1)
    {
    	timeToCharge = 10;
    }
    else
    {
    	timeToCharge = 0;
    }
}

