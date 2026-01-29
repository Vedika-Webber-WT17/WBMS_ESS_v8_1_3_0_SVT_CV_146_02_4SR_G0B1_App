/************************************************
*	Developer	:Jyoti Ranjan Swain				*
*	Project		:BMS with BQ769xx				*
*	Start		:05-12-2020						*
*												*
*		 										*
*		##WEBBER ELECTRO CORP##					*
*												*
*												*
************************************************/

#include "wec_std_library.h"
#include "status.h"

#include "stm32g0xx_hal.h"

#include "bq769xx.h"

extern I2C_HandleTypeDef hi2c1;

static I2C_HandleTypeDef * HAL_I2C = &hi2c1;

/*counter & status  variable for dirty delay*/
uint32_t I2C_StatusCheckCounter;
status_t I2C_TransferStatus;
uint32_t bytesRemained;

/*Global buffer is used for all below function to hold data temporarily*/
uint8_t temporaryBuffer[50];

/*********************************************************************************************/

/*wait for transfer complete using dirty delay*/
status_t checkStatusUsingDirtydelay(uint8_t I2C_Instance, uint32_t loopCounts, uint32_t waitCounts)
{
	/*check transfer status using dirty delay*/
	for(I2C_StatusCheckCounter = 0; I2C_StatusCheckCounter < loopCounts; I2C_StatusCheckCounter++)
	{
		I2C_TransferStatus =  HAL_I2C_GetState(HAL_I2C);

		if(I2C_TransferStatus == (status_t)HAL_I2C_STATE_READY )
		{
			return STATUS_SUCCESS;
		}
		else if((I2C_TransferStatus == (status_t)HAL_I2C_STATE_RESET) || (hi2c1.ErrorCode != HAL_I2C_ERROR_NONE))
		{
			return STATUS_ERROR;
		}

		for(volatile int delayCounter = 0; delayCounter < waitCounts; delayCounter++)
		{
				;
		}
	}
	return STATUS_BUSY;
}

uint8_t checkSum(const uint8_t * ptr, uint8_t len)
{
	uint8_t i;
	uint8_t checkSum = 0;

	/*add checksum */
	for(i = 0; i < len; i ++)
	{
		checkSum += ptr[i];
	}

	/*make 1's compliment to store in checksum format*/
	checkSum = 0xff & ~checkSum;

	return checkSum ;
}

uint8_t CRC8(uint8_t *ptr, uint8_t len)
{
	uint8_t i;
	uint8_t crc = 0;
	while(len-- != 0)
	{
		for(i = 0x80; i != 0; i /= 2)
		{
			if((crc & 0x80) != 0)
			{
				crc *= 2;
				crc ^= 0x107;
			}
			else
				crc *= 2;

			if((*ptr & i)!= 0)
				crc ^= 0x107;
		}
		ptr++;
	}
	return(crc);
}

status_t enter_CONFIG_UPDATE_Mode(void)
{
	uint8_t rxbuffer[2];
	status_t returnStatus = 0;

	/*send sub-command to enter Config. update mode*/
	returnStatus = sendCommandOnlySubCommand(SET_CFGUPDATE); //TODO: put some time limit to wait otherwise it may stuck here
	if(returnStatus == STATUS_SUCCESS)
	{
		/*poll till the device enter into config update mode*/
		do
		{
			/*Read the status value*/
			returnStatus = readWithDirectCommand(BATTERY_STATUS, rxbuffer, 2);
		}
		while( ( (rxbuffer[0] & 0x1 ) != 1 ) && (returnStatus == STATUS_SUCCESS));	/*Check till @CFGUPDATE bit is not set*/
	}
	return returnStatus;
}

status_t exit_CONFIG_UPDATE_Mode(void)
{
	uint8_t rxbuffer[2];
	status_t returnStatus = 0;

	/*send sub-command to exit Config. update mode*/
	returnStatus = sendCommandOnlySubCommand(EXIT_CFGUPDATE);
	if(returnStatus == STATUS_SUCCESS)
	{
		/*poll till the device exit from config update mode*/
		do
		{
			/*Read the status value*/
			returnStatus = readWithDirectCommand(BATTERY_STATUS, rxbuffer, 2);
		}
		while( ( (rxbuffer[0] & 0x1 ) != 0 ) && (returnStatus == STATUS_SUCCESS));	/*Check till @CFGUPDATE bit is not clear*/
	}
	return returnStatus;
}

uint16_t readWithDirectCommand(uint8_t command, uint8_t * rxBuffer, uint8_t dataLength)
{
	uint16_t returnStatus = 0;

	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, &command, 1, I2C_FIRST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}

	returnStatus = HAL_I2C_Master_Seq_Receive_IT(HAL_I2C, SLAVE_ADDRESS, rxBuffer, dataLength, I2C_LAST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}

	return STATUS_SUCCESS;
}

uint16_t writeWithDirectCommand(uint8_t command, uint16_t  data)
{
	uint16_t returnStatus = 0;

	/*clear the buffer for further use*/
	WEC_STD_Library_memset(temporaryBuffer, 0, sizeof(temporaryBuffer));

	/*buffer hold command and data to send at a time*/
	temporaryBuffer[0] = command;
	temporaryBuffer[1] = (uint8_t)(data & 0xFF);
	temporaryBuffer[2] = (uint8_t)(data >> 8U);

	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, temporaryBuffer, 3, I2C_FIRST_AND_LAST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}
	return STATUS_SUCCESS;
}

uint16_t readFromDataMemory(uint16_t dataMemoryAddress, uint8_t * rxBuffer, uint8_t dataLength)
{
	uint16_t returnStatus = 0;
	uint8_t  checkSumVerifiedValue;

	uint8_t i;

	/*this variable hold the address from where we read buffer of data*/
	uint8_t receiveBuffAddress = 0x40;

	/*clear the buffer for further use*/
	WEC_STD_Library_memset(temporaryBuffer, 0, sizeof(temporaryBuffer));

	/*buffer contains dataMemoryAddress and address to be send at a time*/
	temporaryBuffer[0] = 0x3E;
	temporaryBuffer[1] = (uint8_t)(dataMemoryAddress & 0xFF);
	temporaryBuffer[2] = (uint8_t)(dataMemoryAddress >> 8U);

	/*checksum address and variable to hold received checksum */
	uint8_t checksumAddress = 0x60;
	uint8_t readCheckSum = 0;

	/*length address and variable to hold received length */
	uint8_t lengthAddress = 0x61;
	uint8_t readLength = 0;

	/*check request buffer length, maximum 32 byte can read*/
	if(dataLength > 32U )
	{
		return STATUS_ERROR;
	}

	/**************************data memory command transmit section start****************************/
	/*4.send data memory address */
	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, temporaryBuffer, 3, I2C_FIRST_AND_LAST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}

	/**************************data memory command transmit section end****************************/
	delay(99999);
	delay(99999);

	/******************Read the length of response from 0x61 start*****************************/
	/*send 0x61 address to read length of response*/
	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, &lengthAddress, 1, I2C_FIRST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}

	returnStatus = HAL_I2C_Master_Seq_Receive_IT(HAL_I2C, SLAVE_ADDRESS, &readLength, 1, I2C_LAST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}
	/******************Read the length of response from 0x61 end*******************************/

	/*************************read data from BQ769xx section start*****************************/

    /*when we reset the BQ769xx using REST pin, we get @readLength zero so controller jump to dev assert mode.
	 * 			So to avoid such cases we check the length received*/
	if((readLength - 4) <= 0)
	{
		return STATUS_ERROR;
	}

	/*10.Send address from where we want to read*/
	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, &receiveBuffAddress, 1, I2C_FIRST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}

	returnStatus = HAL_I2C_Master_Seq_Receive_IT(HAL_I2C, SLAVE_ADDRESS, rxBuffer, (readLength - 4), I2C_LAST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}
	/*************************read data from BQ769xx section end*******************************/

	/***************************request for checksum start*************************************/
	/*send address 0x60 to read checksum*/
	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, &checksumAddress, 1, I2C_FIRST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}

	returnStatus = HAL_I2C_Master_Seq_Receive_IT(HAL_I2C, SLAVE_ADDRESS, &readCheckSum, 1, I2C_LAST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}
	/*****************************request for checksum end**************************************/


	/*******************verify checksum and data length received section start*********************/
	/*verify data length, total read data is = length of buffer data + length of 0x3E and 0x3F +
																			length of 0x60 and 0x61*/
	/*clear the buffer for further use*/
	WEC_STD_Library_memset(temporaryBuffer, 0, sizeof(temporaryBuffer));

	/*store all received data in one buffer to calculate checksum*/
	for(i = 0 ; i < (readLength - 2); i ++) /*(readLength - 2) is because we should not calculate data length byte and checksum byte.*/
	{
		if(i < (readLength - 4))
		{
			temporaryBuffer[i] = rxBuffer[i];		/*store buffer data till given length*/
		}
		else if(i == (readLength - 4))
		{
			temporaryBuffer[i] = (uint8_t)(dataMemoryAddress & 0xFF);		/*store lower byte command*/
		}
		else if(i == (readLength -3))
		{
			temporaryBuffer[i] = (uint8_t)(dataMemoryAddress >> 8U);		/*store higher byte command */
		}
	}

	/*16.calculate checksum*/
	checkSumVerifiedValue = checkSum(temporaryBuffer, (readLength + 2) );
	if( checkSumVerifiedValue != readCheckSum)
	{
		return STATUS_ERROR;
	}
	/*******************verify checksum and data length received section end*********************/
	return STATUS_SUCCESS;
}

uint16_t writeToDataMemory( uint16_t dataMemoryAddress, uint8_t * txBuffer, uint8_t dataLength)
{
	/*********************User variable declaration and definition section start********************/
	uint16_t returnStatus = 0;
	uint8_t count = 0;

	/*clear the buffer for further use*/
	WEC_STD_Library_memset(temporaryBuffer, 0, sizeof(temporaryBuffer));

	/*buffer contains address and dataMemoryAddress to be send at a time*/
	temporaryBuffer[0] = 0x3E;
	temporaryBuffer[1] = (uint8_t)(dataMemoryAddress & 0xFF);
	temporaryBuffer[2] = (uint8_t)(dataMemoryAddress >> 8U);

	/*initialize a buffer to store address, checksum, length.
	 * 			0x60 & 0x61 is the address to write checksum and length respectively*/
	uint8_t writeCheckSumAndDataLengthBuffer[3]  = { 0x60, 0, 0};

	/*check request buffer length, maximum 32 byte can read*/
	if(dataLength > 32U )
	{
		return STATUS_ERROR;
	}
	/*********************User variable declaration and definition section end********************/

	/**************************data memory command transmit section start****************************/
	/*set slave address */
	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, temporaryBuffer, 3, I2C_FIRST_AND_LAST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}
	delay(99999);
	delay(99999);

	/*clear the buffer to store new data.*/
	WEC_STD_Library_memset(temporaryBuffer, 0, sizeof(temporaryBuffer)  );

	temporaryBuffer[0] = 0x40;	//data memory location from where we start write
	for(count = 0; count < dataLength; count++)
	{
		temporaryBuffer[count + 1] = txBuffer[count];
	}

	/* Write the data memory value in little endian format into the transfer buffer (0x40 to 0x5F)*/
    //returnStatus = SERCOM0_I2C_Write(SLAVE_ADDRESS, temporaryBuffer, (dataLength + 1));
	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, temporaryBuffer, (dataLength + 1), I2C_FIRST_AND_LAST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}
	/**************************data memory command transmit section end****************************/

	/***********************checksum and data length transmit section start************************/
	/*store dataMemoryAddress and data in one buffer to calculate checksum
	*	0th index hold dataMemoryAddress lower byte and 1st index hold
	*	dataMemoryAddress higher byte, 2nd index onward data stores */
	temporaryBuffer[0] = (uint8_t)(dataMemoryAddress & 0xFF);
	temporaryBuffer[1] = (uint8_t)(dataMemoryAddress >> 8U);

	for(count = 0; count < dataLength ; count++)
	{
		temporaryBuffer[count + 2] = txBuffer[count];
	}
	/*calculate checksum*/
	writeCheckSumAndDataLengthBuffer[1] = checkSum(temporaryBuffer, (dataLength + 2));

	/*data length is = (length of buffer data + length of 0x3E and 0x3F + length of 0x60 and 0x61 )  */
	writeCheckSumAndDataLengthBuffer[2] = (dataLength + 4);

	/*10.Send checksum and data length*/
    //returnStatus = SERCOM0_I2C_Write(SLAVE_ADDRESS, writeCheckSumAndDataLengthBuffer, 3);
	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, writeCheckSumAndDataLengthBuffer, 3, I2C_FIRST_AND_LAST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}
	/**************************checksum and data length transmit section****************************/
	delay(99999);
	delay(9999);

	return STATUS_SUCCESS;
}

uint16_t sendCommandOnlySubCommand( uint16_t subCommand)
{
	uint16_t returnStatus = 0;

	/*clear the buffer for further use*/
	WEC_STD_Library_memset(temporaryBuffer, 0, sizeof(temporaryBuffer));

	/*buffer contains sub-command and address to send at a time*/
	temporaryBuffer[0] = 0x3E;
	temporaryBuffer[1] = (uint8_t)(subCommand & 0xFF);
	temporaryBuffer[2] = (uint8_t)(subCommand >> 8U);

	/*1.send sub-command */
    //returnStatus = SERCOM0_I2C_Write(SLAVE_ADDRESS, temporaryBuffer, 3);
	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, temporaryBuffer, 3, I2C_FIRST_AND_LAST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}

	//HAL_Delay(2);

	return STATUS_SUCCESS;
}

uint16_t getDataFromSubCommand( uint16_t subCommand, uint8_t * rxBuffer, uint8_t bufferLength)
{
	/**************************variable declaration and definition section start****************************/
	uint16_t returnStatus = 0;
	uint8_t i;

	uint8_t  checkSumVerifiedValue;			/*this variable hold checksum calculated over @bufferForCheckSum*/

	/*check buffer to verify command written or not, initialize with 0*/
	uint8_t checkBuffer[2] = { 0 };

	/*sub-command address variable*/
	uint8_t subcommandAddress = 0x3E;

	/*buffer start address variable*/
	uint8_t bufferAddress = 0x40;

	WEC_STD_Library_memset(temporaryBuffer, 0, sizeof(temporaryBuffer));

	/*buffer contains sub-command and address to send at a time*/
	temporaryBuffer[0] = 0x3E;
	temporaryBuffer[1] = (uint8_t)(subCommand & 0xFF);
	temporaryBuffer[2] = (uint8_t)(subCommand >> 8U);

	/*checksum address and variable to hold received checksum */
	uint8_t checksumAddress = 0x60;
	uint8_t readCheckSum = 0;

	/*length address and variable to hold received length */
	uint8_t lengthAddress = 0x61;
	uint8_t readLength = 0;

	/*counter variable to keep limit to check sub-command written or not*/
	uint32_t checkSubCommandWrittenOrNot = 30; /*value 30  is tested, works properly,
									below 30 their may be problem so don't change the value until properly test*/
	/*check request buffer length*/
	if(bufferLength > 32U )
	{
		return STATUS_ERROR;
	}
	/**************************variable declaration and definition section end****************************/


	/*******************************command with data transmit section start*******************************/
    /*send  sub-command */
    //returnStatus = SERCOM0_I2C_Write(SLAVE_ADDRESS, temporaryBuffer, 3);
	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, temporaryBuffer, 3, I2C_FIRST_AND_LAST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}

	/*wait until data is not written successfully */
	do
	{
        /*5.read address 0x3E and 0x3F and verify */
		returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, &subcommandAddress, 1, I2C_FIRST_FRAME);
		if(returnStatus != HAL_OK)
        {
            return STATUS_ERROR;
        }

		/*check for dirty delay to complete the I2C data transfer*/
		if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
		{
			return STATUS_ERROR;
		}

		returnStatus = HAL_I2C_Master_Seq_Receive_IT(HAL_I2C, SLAVE_ADDRESS, checkBuffer, 2, I2C_LAST_FRAME);
		if(returnStatus != HAL_OK)
		{
			return STATUS_ERROR;
		}

		/*check for dirty delay to complete the I2C data transfer*/
		if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
		{
			return STATUS_ERROR;
		}

		/*time limit check section*/
		checkSubCommandWrittenOrNot --;
		if(checkSubCommandWrittenOrNot == 0)
		{
			return STATUS_ERROR;
		}

	}while( ( checkBuffer[0] != (uint8_t)(subCommand & 0xFF) ) || ( checkBuffer[1] != (uint8_t)(subCommand >> 8U) ) );/*check data written or not*/
	/*******************************command with data transmit section start*******************************/

	/***********************Read the length of response from 0x61 start********************************/
    /*send 0x61 address to read length of response*/
	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, &lengthAddress, 1, I2C_FIRST_FRAME);
    if(returnStatus != HAL_OK)
    {
        return STATUS_ERROR;
    }

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}

	returnStatus = HAL_I2C_Master_Seq_Receive_IT(HAL_I2C, SLAVE_ADDRESS, &readLength, 1, I2C_LAST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}

	/***********************Read the length of response from 0x61 end********************************/

	/**************************write address 0x40 to read the buffer start address****************************/

    /*when we reset the BQ769xx using REST pin, we get @readLength zero so S32K jump to dev assert mode.
	* 			So to avoid such cases we check the length received*/
	if((readLength - 4) <= 0)
	{
		return STATUS_ERROR;
	}

	/*send register address 0x40*/
    /*7.read the data from slave in rxBuffer*/
	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, &bufferAddress, 1, I2C_FIRST_FRAME);
	if(returnStatus != HAL_OK)
    {
        return STATUS_ERROR;
    }

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}

	returnStatus = HAL_I2C_Master_Seq_Receive_IT(HAL_I2C, SLAVE_ADDRESS, rxBuffer, (readLength - 4), I2C_LAST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}
	/**************************write address 0x40 to read the buffer data end****************************/


	/********************************request for checksum start***************************************/
	/*send address 0x60 to read checksum*/
    /*read checksum & length */
    returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, &checksumAddress, 1, I2C_FIRST_FRAME);
    if(returnStatus != HAL_OK)
    {
        return STATUS_ERROR;
    }

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}

	returnStatus = HAL_I2C_Master_Seq_Receive_IT(HAL_I2C, SLAVE_ADDRESS, &readCheckSum, 1, I2C_LAST_FRAME);
	if(returnStatus != HAL_OK)
	{
		return STATUS_ERROR;
	}

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}
	/********************************request for checksum end***************************************/

	/*********************verify checksum and data length received section start*************************/
	/*clear the buffer for further use*/
	WEC_STD_Library_memset(temporaryBuffer, 0, sizeof(temporaryBuffer));
	/*store all received data in one buffer to calculate checksum*/
	for(i = 0 ; i < (readLength - 2); i ++) /*(readLength - 2) is because we should not consider data length byte and checksum byte*/
	{
		if(i < (readLength - 4))
		{
			temporaryBuffer[i] = rxBuffer[i];		/*store buffer data till given length*/
		}
		else if(i == (readLength - 4))
		{
			temporaryBuffer[i] = (uint8_t)(subCommand & 0xFF);		/*store lower byte command*/
		}
		else if(i == (readLength -3))
		{
			temporaryBuffer[i] = (uint8_t)(subCommand >> 8U);		/*store higher byte command */
		}
	}

	/*16.calculate checksum*/
	checkSumVerifiedValue = checkSum(temporaryBuffer, bufferLength + 2);
	if( checkSumVerifiedValue != readCheckSum)
	{
		return STATUS_ERROR;
	}
	/*********************verify checksum and data length received section end*************************/

	return STATUS_SUCCESS;
}


uint16_t writeDataFromSubCommand( uint16_t subCommand, uint8_t * txBuffer, uint8_t dataLength)
{
	/*********************User variable declaration and definition section start********************/
	uint16_t returnStatus = 0;
	uint8_t count = 0;

	/*clear the buffer for further use*/
	WEC_STD_Library_memset(temporaryBuffer, 0, sizeof(temporaryBuffer));
	/*buffer contains address and subCommand to be send at a time*/
	temporaryBuffer[0] = 0x3E;
	temporaryBuffer[1] = (uint8_t)(subCommand & 0xFF);
	temporaryBuffer[2] = (uint8_t)(subCommand >> 8U);

	/*initialize a buffer to store address, checksum, length.
	 * 			0x60 & 0x61 is the address to write checksum and length respectively*/
	uint8_t writeCheckSumAndDataLengthBuffer[3]  = { 0x60, 0, 0};

	/*check request buffer length, maximum 32 byte can read*/
	if(dataLength > 32U )
	{
		return STATUS_ERROR;
	}
	/*********************User variable declaration and definition section end********************/

	/**************************subCommand transmit section start****************************/
	/* Write lower byte of sub-command to 0x3E & Write upper byte of sub-command to 0x3F. */
	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, temporaryBuffer, 3, I2C_FIRST_AND_LAST_FRAME);
    if(returnStatus != HAL_OK)
    {
        return STATUS_ERROR;
    }

	/*check for dirty delay to complete the I2C data transfer*/
	if((returnStatus = checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) ) != STATUS_SUCCESS)
	{
			return STATUS_ERROR;
	}
	/**************************subCommand send section end****************************/

	/**************************data send section starts here****************************/
	/*clear the buffer to store new data but in 0th index address is there so we do not clear it.*/
	WEC_STD_Library_memset(temporaryBuffer, 0, sizeof(temporaryBuffer)  );

	temporaryBuffer[0] = 0x40;	//location from where we start write

	for(count = 0; count < dataLength; count++)
	{
		temporaryBuffer[count + 1] = txBuffer[count];
	}

	/* Write the address 0x40, In this location we start write data continuously with it*/
    //returnStatus = SERCOM0_I2C_Write(SLAVE_ADDRESS, temporaryBuffer, (dataLength + 1));
    returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, temporaryBuffer, (dataLength + 1), I2C_FIRST_AND_LAST_FRAME);
    if(returnStatus != HAL_OK)
    {
        return STATUS_ERROR;
    }

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}

	/**************************data send section end****************************/

	/***********************checksum and data length send section start************************/
	/*store subCommand and data in one buffer to calculate checksum
	*	0th index hold subCommand lower byte and 1st index hold
	*	subCommand higher byte, 2nd index onward data store */
	temporaryBuffer[0] = (uint8_t)(subCommand & 0xFF);
	temporaryBuffer[1] = (uint8_t)(subCommand >> 8U);
	for(count = 0; count < dataLength ; count++)
	{
		temporaryBuffer[count + 2] = txBuffer[count];
	}
	/*calculate checksum*/
	writeCheckSumAndDataLengthBuffer[1] = checkSum(temporaryBuffer, (dataLength + 2));

	/*data length is = (length of buffer data + length of 0x3E and 0x3F + length of 0x60 and 0x61 )  */
	writeCheckSumAndDataLengthBuffer[2] = (dataLength + 4);

	/*10.Send checksum and data length to 0x60 and 0x61 respectively*/
    //returnStatus = SERCOM0_I2C_Write(SLAVE_ADDRESS, writeCheckSumAndDataLengthBuffer, 3);
	returnStatus = HAL_I2C_Master_Seq_Transmit_IT(HAL_I2C, SLAVE_ADDRESS, writeCheckSumAndDataLengthBuffer, 3, I2C_FIRST_AND_LAST_FRAME);
	if(returnStatus != HAL_OK)
    {
        return STATUS_ERROR;
    }

	/*check for dirty delay to complete the I2C data transfer*/
	if(checkStatusUsingDirtydelay(I2C_INSTANCE, I2C_DIRTY_DELAY_WAIT_COUNT, I2C_DIRTY_DELAY_COUNTS) != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}
	/**************************checksum and data length send section****************************/

	return STATUS_SUCCESS;
}

/*************below functions user application can interact*************/

uint16_t getVoltageCurrentFromDirectCommand(Struct_BMS_CellVolt_And_Current * cellVoltageAndCurrent)
{
	uint16_t returnStatus = 0;
	uint8_t  count, countStructCellBufferPos = 0;
    int16_t tempCurrent_16_bitRead = 0;

    WEC_STD_Library_memset(temporaryBuffer, 0, sizeof(temporaryBuffer));

	/*receive data by direct command*/
	returnStatus = readWithDirectCommand(CELL_1_VOLTAGE, temporaryBuffer, 40);
	if(returnStatus != STATUS_SUCCESS)
	{
		return STATUS_ERROR;
	}
	/*3.Below loop store received data in Struct_BMS_CellVolt_And_Current structure in respective order
	 * 	     ##	 NOTE:Here the loop run 20 times because every time two uint8_t data is taken and
	 * 										 store in respective  uint16_t type member of structure*/
	for(count = 0; count < 40; count += 2)
	{
		/*Extract (1-16) cell voltage*/
		if(count < 32)
		{
			cellVoltageAndCurrent->cellVoltage[countStructCellBufferPos] =
					(int16_t)temporaryBuffer[count] /*In LSB*/ | ( ((int16_t)temporaryBuffer[count + 1]) << 8 ) /*In MSB*/;
			countStructCellBufferPos ++;
		}
		/*Extract stack voltage*/
		else if(count == 32)
		{
			cellVoltageAndCurrent->stackVoltage =\
					temporaryBuffer[count] /*In LSB*/ | ( ((uint16_t)temporaryBuffer[count + 1]) << 8 ) /*In MSB*/;
		}
		/*Extract PACK pin voltage*/
		else if(count == 34)
		{
			cellVoltageAndCurrent->PACK_PinVoltage =\
					temporaryBuffer[count] /*In LSB*/ | ( ((uint16_t)temporaryBuffer[count + 1]) << 8 ) /*In MSB*/;
		}
		/*Extract LD pin voltage*/
		else if(count == 36)
		{
			cellVoltageAndCurrent->LD_PinVoltage =\
					temporaryBuffer[count] /*In LSB*/ | ( ((uint16_t)temporaryBuffer[count + 1]) << 8 ) /*In MSB*/;
		}
		/*Extract CC2 current*/
		else if(count == 38)
		{
            tempCurrent_16_bitRead = (int16_t)((int16_t)temporaryBuffer[count] /*In LSB*/ | ( ((int16_t)temporaryBuffer[count + 1]) << 8 ) /*In MSB*/);
            cellVoltageAndCurrent->CC2_Current = (int32_t)tempCurrent_16_bitRead;
        }
	}
	return STATUS_SUCCESS;
}

void delay(volatile uint32_t counter)
{
	while(counter != 0)
	{
		counter --;
	}
}


