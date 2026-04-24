/*
 * sw2812x_led_update.c
 *
 *  Created on: May 2, 2023
 *      Author: Admin
 */

#include "ws2812x_led_update.h"
#include "board_defines.h"

#include "bms_auto_addressing.h"

extern TIM_HandleTypeDef htim2;
static TIM_HandleTypeDef * LED_Htim = &htim2;

static Struct_WS2812x_LED_Parameters WS2812x_LED_Parameter;

/*Extra 50 byte for sending idle signal after all bytes are transfered*/
static uint32_t PWM_DataBuffer[(24 * MAX_LED_NUMBER) + 50];

/*Each byte of below buffer will indicate the corresponding LED status*/
static uint8_t LED_EnableStatusBuffer[MAX_LED_NUMBER];

/*Written by @HAL_TIM_PWM_PulseFinishedCallback, @sendRawDataBuffer_To_WS28xx_LED and read by @sendRawDataBuffer_To_WS28xx_LED*/
volatile uint8_t PWM_DataTransmitCompleteStatus = 0;
volatile uint8_t HeartBeat_LED_Status = 1;
volatile int32_t LED_State_Transition_Accumulator = -1;
volatile Enum_LED_Display_State LED_State = DISPLAY_NULL;
volatile uint32_t slaveNumberIdndicationValue;

extern volatile uint8_t IgnitionKeyStatus;
extern volatile int32_t SOC_indicationAccumulator;
extern volatile Struct_BQ769xx_Faults BQ_Faults;
extern volatile uint32_t user_BMS_SerialNumber;
extern volatile uint32_t highVolt_BMS_SerialNumber;
extern volatile Struct_Auto_Address_Node_Data	autoAddressNodeData;

/*It is used for segregate the LED for different functionality depending upon the customer requirement.*/
void LED_CustomizePrameterSettings()
{
	for(uint8_t counter = 0; counter < MAX_LED_NUMBER; counter++)
	{
		if((counter == STATUS_LED) || (counter == HEARTBEAT_LED))
		{
			WS2812x_LED_Parameter.green[counter] 	= LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);
			WS2812x_LED_Parameter.red[counter] 		= 0; //LED_EnableStatusBuffer[counter] * (255 - (255 * ((float)(counter + 1) / (MAX_LED_NUMBER - 1)))) * ((float)BRIGHTNESS_CONTROL / 10);
			WS2812x_LED_Parameter.blue[counter] 	= 0/*blue* ((float)brightness / 10)*/; /*For SOC only green and red is used*/
		}
		else if(counter == SF_LED)
		{
			WS2812x_LED_Parameter.green[counter] 	= LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);
			WS2812x_LED_Parameter.red[counter] 		= LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);
			WS2812x_LED_Parameter.blue[counter] 	= 0x00;//(!LED_EnableStatusBuffer[counter]) * 255 * ((float)BRIGHTNESS_CONTROL / 10);
		}
		else if(counter == PF_LED)
		{
			WS2812x_LED_Parameter.green[counter] 	= LED_EnableStatusBuffer[counter] * 0 * ((float)BRIGHTNESS_CONTROL / 10);
			WS2812x_LED_Parameter.red[counter] 		= LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);
			WS2812x_LED_Parameter.blue[counter] 	= 0x00;//(!LED_EnableStatusBuffer[counter]) * 255 * ((float)BRIGHTNESS_CONTROL / 10);
		}
		else /* information LED */
		{
			if(LED_State == DISPLAY_SOC)
			{
			    WS2812x_LED_Parameter.red[counter]   = LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);
			    WS2812x_LED_Parameter.green[counter] = LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);
			    WS2812x_LED_Parameter.blue[counter]  = LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);//(LED_EnableStatusBuffer[counter] ? 0 : 255) * brightness;
			}
			else if(LED_State == DISPLAY_SLAVE_ADDR)
			{
				if(autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED)
				{
				    WS2812x_LED_Parameter.red[counter]   = 0x00;//LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);
				    WS2812x_LED_Parameter.green[counter] = 0x00;//LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);
				    WS2812x_LED_Parameter.blue[counter]  = LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);
				}
				else
				{
				    WS2812x_LED_Parameter.red[counter]   = 0x00;//LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);
				    WS2812x_LED_Parameter.green[counter] = LED_EnableStatusBuffer[counter] * 100 * ((float)BRIGHTNESS_CONTROL / 10);
				    WS2812x_LED_Parameter.blue[counter]  = LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);
				}
			}
			else if(LED_State ==  DISPLAY_NULL)
			{
				WS2812x_LED_Parameter.red[counter]   = 0x00;//LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);
				WS2812x_LED_Parameter.green[counter] = 0x00;//LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);
				WS2812x_LED_Parameter.blue[counter]  = 0x00;//LED_EnableStatusBuffer[counter] * 255 * ((float)BRIGHTNESS_CONTROL / 10);
			}
		}
	}
}

static  int32_t count, count2, count3;
static uint32_t data_24_Bit;

void sendRawDataBuffer_To_WS28xx_LED()
{
	count = 0;

	for(count3 = 0; count3 < MAX_LED_NUMBER; count3++)
	{
		data_24_Bit = ((uint32_t)WS2812x_LED_Parameter.green[count3] << 16) | ((uint32_t)WS2812x_LED_Parameter.red[count3] << 8) | WS2812x_LED_Parameter.blue[count3];

		for(count2 = 23; count2 >= 0; count2--, count++)
		{
			if(data_24_Bit & (1 << count2))
			{
				PWM_DataBuffer[count] = PWM_DUTY_HIGH_SIGNAL;
			}
			else
			{
				PWM_DataBuffer[count] = PWM_DUTY_LOW_SIGNAL;
			}
		}
	}

	for(count2 = 0; count2 < 50; count2++, count++)
	{
		PWM_DataBuffer[count] = 0;
	}

	HAL_TIM_PWM_Start_DMA(LED_Htim, LED_TIM_CHANNEL, (uint32_t *)PWM_DataBuffer, count);

	while(PWM_DataTransmitCompleteStatus != 1)
	{
		;
	}

	PWM_DataTransmitCompleteStatus = 0;
}

void LED_Display_State(int32_t loopspeed)
{
    LED_State_Transition_Accumulator += loopspeed;

    if(LED_State_Transition_Accumulator >= 2000)
    {
        switch(LED_State)
        {
            case DISPLAY_SOC:
                LED_State = DISPLAY_NULL;
                break;

            case DISPLAY_NULL:
                static uint8_t last_state = DISPLAY_SOC;

                if(last_state == DISPLAY_SOC)
                {
                    LED_State = DISPLAY_SLAVE_ADDR;
                    last_state = DISPLAY_SLAVE_ADDR;
                }
                else
                {
                    LED_State = DISPLAY_SOC;
                    last_state = DISPLAY_SOC;
                }
                break;

            case DISPLAY_SLAVE_ADDR:
                LED_State = DISPLAY_NULL;
                break;

            default:
                LED_State = DISPLAY_NULL;
                break;
        }

        LED_State_Transition_Accumulator = 0;
    }
}

void assign_LED_Function(uint8_t display_value)
{
	static uint8_t protectionFlag = 0;

	if((BQ_Faults.PermanentFail == 1) || (BQ_Faults.SafetyStatus == 1))
	{
		protectionFlag ^= 1;
	}

	LED_EnableStatusBuffer[PF_LED] = protectionFlag;
	LED_EnableStatusBuffer[SF_LED] = protectionFlag;

	LED_EnableStatusBuffer[STATUS_LED] = HeartBeat_LED_Status;
	LED_EnableStatusBuffer[HEARTBEAT_LED] = HeartBeat_LED_Status;

	if(LED_State == DISPLAY_SLAVE_ADDR)
	{
		for(uint8_t counter = LED_FUNCTION_1; (display_value != 0) && (counter <= 7); counter++)
		{
			LED_EnableStatusBuffer[counter] = display_value & 0x1;

			display_value = display_value >> 1;
		}
	}
	else if(LED_State == DISPLAY_SOC)
	{
		LED_EnableStatusBuffer[LED_FUNCTION_1] = (display_value > 0);
		LED_EnableStatusBuffer[LED_FUNCTION_2] = (display_value > 25);
		LED_EnableStatusBuffer[LED_FUNCTION_3] = (display_value > 50);
		LED_EnableStatusBuffer[LED_FUNCTION_4] = (display_value > 75);
		LED_EnableStatusBuffer[LED_FUNCTION_5] = (display_value > 90);
	}
}

void WS2812x_LED_Indication(uint8_t SOC_Value, uint8_t BMS_State, int32_t loopSpeed)
{

	if(autoAddressNodeData.autoAddressingState == ADDRESSING_COMPLETED)
	{
		slaveNumberIdndicationValue = autoAddressNodeData.autoAddress_ID;
	}
	else
	{
		if(highVolt_BMS_SerialNumber != 0)
		{
			slaveNumberIdndicationValue = (highVolt_BMS_SerialNumber > 32) ? 32 : highVolt_BMS_SerialNumber;
		}
		else
		{
			slaveNumberIdndicationValue = user_BMS_SerialNumber;
		}
	}
	if(highVolt_BMS_SerialNumber != 0)
	{
		slaveNumberIdndicationValue = highVolt_BMS_SerialNumber;
	}
	else
	{
		slaveNumberIdndicationValue = user_BMS_SerialNumber;
	}

	WEC_STD_Library_memset(LED_EnableStatusBuffer, 0, sizeof(LED_EnableStatusBuffer));

	LED_Display_State(loopSpeed);

	assign_LED_Function((LED_State == DISPLAY_SLAVE_ADDR) ? (uint8_t)user_BMS_SerialNumber : SOC_Value);

	LED_CustomizePrameterSettings();

	sendRawDataBuffer_To_WS28xx_LED();

	HeartBeat_LED_Status = !HeartBeat_LED_Status;
}

