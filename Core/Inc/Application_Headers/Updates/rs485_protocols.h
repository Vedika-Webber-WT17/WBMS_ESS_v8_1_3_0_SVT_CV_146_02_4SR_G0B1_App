/*
 * rs485_protocols.h
 *
 *  Created on: Apr 8, 2026
 *      Author: Admin
 */

#ifndef INC_APPLICATION_HEADERS_UPDATES_RS485_PROTOCOLS_H_
#define INC_APPLICATION_HEADERS_UPDATES_RS485_PROTOCOLS_H_
#define RS485_TIMEOUT_DELAY 			300000 /*ms*/
/* ---- Protocol detection states ---- */
typedef enum {
    STATE_IDLE        = 0,
    STATE_HUNTING,        /* SOF seen, collecting bytes  */
	STATE_FRAME_FOUND,    /* complete frame in buffer    */
} ProtoState_t;

/*-----Implemented Protocols---------*/
typedef enum
{
	NONE,
	PYLONTECH,
	VOLTRONIC,
	PACE,
	DEYE
}Protocols;

/*************************PylonTech Section Start**************************/
#define PYLONTECH_USER_CMD_LEN				18
#define PYLONTECH_USER_CMD_START_BYTE		'~'
#define PYLONTECH_USER_CMD_END_BYTE			'\r'

typedef enum
{
	PYLONTECH_FRAME_IDLE,
	PYLONTECH_FRAME_RECEIVED_AT_ISR,
	PYLONTECH_FRAME_FILTER_DONE
}Enum_PylonTech_Frame_Status;

typedef struct
{
    //uint8_t startByte;			/*1 byte*/
    uint8_t protocolVersion[2];	/*1 byte*/
    uint8_t address[2];			/*1 byte*/
    uint8_t CID1[2];			/*1 byte*/
    uint8_t CID2[2];			/*1 byte*/
    uint8_t lengthData[4];		/*2 bytes*/
    uint8_t payloadData[20];	/*10 bytes*/
    uint8_t checkSum[4];		/*2 bytes*/
    //uint8_t endByte;

    Enum_PylonTech_Frame_Status frame_Rx_Status;
}Struct_PylonTech_Rx_Command;

typedef struct
{
    uint8_t protocolVersion;		/*1 byte*/
    uint8_t address;				/*1 byte*/
    uint8_t CID1;					/*1 byte*/
    uint8_t CID2;					/*1 byte*/
    uint16_t length_ID;				/*2 bytes*/
    uint8_t lengthCheckSum;			/*1 byte*/
    uint8_t payloadData[10];		/*10 bytes*/
    uint16_t checkSum;				/*2 bytes*/

    Enum_PylonTech_Frame_Status frame_Rx_Status;
}Struct_PylonTech_Rx_Command_Converted;

typedef enum
{
	PYLONTECH_FRAME_NORMAL,
	PYLONTECH_FRAME_VER_ERROR,
	PYLONTECH_FRAME_CHECKSUM_ERROR,
	PYLONTECH_FRAME_LENGTH_CHECKSUM_ERROR,
	PYLONTECH_FRAME_CID2_ERROR,
	PYLONTECH_FRAME_COMMAND_FORMAT_ERROR,
	PYLONTECH_FRAME_INVALID_ERROR,
	PYLONTECH_FRAME_ADR_ERROR,
	PYLONTECH_FRAME_COMMINICATION_ERROR,
}Enum_PylonTech_Rx_Command_Error;


void Filter_Pylontech_Rx_Command(void);
void Detect_Pylontech(int32_t loopSpeed);
int16_t PylonTech_RS485_FrameFilter(void);
void pylonTechFrameIntegrityCheck(void);
int16_t pylontechQueryResponse(void);
uint16_t pylonTechFrameChecksum(uint8_t dataBuffer[], uint16_t length);
uint8_t pylonTechLengthChecksum(uint16_t data);
void frameHexTo_ASCII_Convertor(uint8_t HexFrame[], uint8_t ASCII_Frame[], uint8_t HexFrameLength);
void frame_ASCII_ToHexConvertor(uint8_t ASCII_Frame[], uint8_t HexFrame[], uint8_t ASCII_FrameLength);
void Hex_32_bit_To_ASCII_Converter(uint32_t data, uint8_t ASCII_Data[], uint8_t byteCount);
uint32_t ASCII_To_Hex_32_bitConvertor(uint8_t ASCII_Data[], uint16_t length);
/*************************PylonTech Section End**************************/

/*************************Voltronic Section Start**************************/
typedef enum
{
	VOLTRONIC_FRAME_NORMAL = 0,
	VOLTRONIC_SLAVE_ID_ERROR,
	VOLTRONIC_COMMAND_TYPE_ERROR,
	VOLTRONIC_CRC_ERROR,
}Enum_Voltronic_Rx_Command_Error;

#define BMS_VOLTRONIC_RS485_SLAVE_ID 			0x01
#define BMS_VOLTRONIC_RS485_COMMAND_TYPE_READ  	0x03
#define BMS_VOLTRONIC_RS485_COMMAND_TYPE_WRITE 	0x10

typedef enum
{
	VOLTRONIC_FRAME_IDLE,
	VOLTRONIC_FRAME_RECEIVED_AT_ISR,
	VOLTRONIC_FRAME_FILTER_DONE
}Enum_Voltronic_Frame_Status;

typedef struct
{
	uint8_t slaveID;
    uint8_t commandType;			/*1 byte*/
    uint8_t startAddress[2];		/*2 byte*/
    uint8_t dataLength[2];			/*2 byte*/
    uint16_t Checksum;				/*2 byte*/

    Enum_Voltronic_Frame_Status frame_Rx_Status;
}Struct_Voltronic_Rx_Command;

void Detect_Voltronic(int32_t loopSpeed);
void Filter_Voltronic_Rx_Command(void);
uint16_t Voltronic_Modbus_CRC16(uint8_t *buf, uint16_t len);
void VoltronicFrameIntegrityCheck(void);
void Voltronic_RS485_FrameFilter(void);
void Voltronic_RS485_Response(void);
/*************************Voltronic Section End**************************/

/************** PACE protocol section start ******************/
// --- PACE RS485 Function Codes --------------------
#define BMS_PACE_RS485_SLAVE_ID 			0x01
#define BMS_PACE_RS485_COMMAND_TYPE_READ  	0x03
#define BMS_PACE_RS485_COMMAND_TYPE_WRITE 	0x10


#define MODBUS_REQUEST_LEN    8

// Max response: 125 regs × 2 + 5 overhead = 255 bytes
#define MODBUS_TX_BUF_SIZE    256

// ============================================================
//  Register Map (matches PACE BMS protocol V1.3)
// ============================================================

// --- Live Data ---
#define REG_CURRENT             0   // INT16,  ×10 mA
#define REG_PACK_VOLTAGE        1   // UINT16, ×10 mV
#define REG_SOC                 2   // UINT8,  %
#define REG_SOH                 3   // UINT8,  %
#define REG_REMAIN_CAPACITY     4   // UINT16, ×10 mAh
#define REG_FULL_CAPACITY       5   // UINT16, ×10 mAh
#define REG_DESIGN_CAPACITY     6   // UINT16, ×10 mAh
#define REG_CYCLE_COUNT         7   // UINT16
#define REG_RESERVED_0008       8
#define REG_WARNING_FLAG        9   // UINT16 bitfield
#define REG_PROTECTION_FLAG     10   // UINT16 bitfield
#define REG_STATUS_FLAG         11   // UINT16 bitfield
#define REG_BALANCE_STATUS      12   // UINT16 bitfield
#define REG_CELL_VOLT_BASE      15   // UINT16 ×16, mV  (0x0015–0x0024)
#define REG_CELL_TEMP_BASE      31   // INT16  ×4,  ×0.1°C (0x0031–0x0034)
#define REG_MOSFET_TEMP         35   // INT16, ×0.1°C
#define REG_ENV_TEMP            36   // INT16, ×0.1°C
#define REG_CHG_VOLT_LIMIT      37   // INT16, ×0.1 V
#define REG_CHG_CURR_LIMIT      38   // INT16, ×0.1 A
#define REG_DISCHG_CURR_LIMIT   39   // INT16, ×0.1 A

// --- Protection Thresholds ---
#define REG_PACK_OV_ALARM       60
#define REG_PACK_OV_PROTECT     61
#define REG_PACK_OV_RELEASE     62
#define REG_PACK_OV_DELAY       63
#define REG_CELL_OV_ALARM       64
#define REG_CELL_OV_PROTECT     65
#define REG_CELL_OV_RELEASE     66
#define REG_CELL_OV_DELAY       67
#define REG_PACK_UV_ALARM       68
#define REG_PACK_UV_PROTECT     69
#define REG_PACK_UV_RELEASE     70
#define REG_PACK_UV_DELAY       71
#define REG_CELL_UV_ALARM       72
#define REG_CELL_UV_PROTECT     73
#define REG_CELL_UV_RELEASE     74
#define REG_CELL_UV_DELAY       75
#define REG_CHG_OC_ALARM        76
#define REG_CHG_OC_PROTECT      77
#define REG_CHG_OC_DELAY        78
#define REG_DISCHG_OC_ALARM     79
#define REG_DISCHG_OC_PROTECT   80
#define REG_DISCHG_OC_DELAY     81
#define REG_DISCHG_OC2_PROTECT  82
#define REG_DISCHG_OC2_DELAY    83
#define REG_CHG_OT_ALARM        84
#define REG_CHG_OT_PROTECT      85
#define REG_CHG_OT_RELEASE      86
#define REG_DISCHG_OT_ALARM     87
#define REG_DISCHG_OT_PROTECT   88
#define REG_DISCHG_OT_RELEASE   89
#define REG_CHG_UT_ALARM        90
#define REG_CHG_UT_PROTECT      91
#define REG_CHG_UT_RELEASE      92
#define REG_DISCHG_UT_ALARM     93
#define REG_DISCHG_UT_PROTECT   94
#define REG_DISCHG_UT_RELEASE   95

#define REG_PACK_FULL_CHG_VLTG  107
#define RED_PACK_FULL_CHG_CRNT	108
#define REG_CHG_OC2_PROTECT		113
#define REG_CHG_OC2_DELAY		114

#define VERSION_INFORMATION		150
#define BMS_MODEL_SN			160
#define PACK_SN					170

typedef enum {
    SLAVE_RX_IDLE      = 0,   // waiting for first byte
    SLAVE_RX_RECEIVING = 1,   // collecting 8-byte request
    SLAVE_RX_READY     = 2,   // full request received, needs processing
} SlaveRxState_t;

typedef enum
{
	PACE_FRAME_NORMAL = 0,
	PACE_ILLEGAL_FUNCTION_CODE,
	PACE_ILLEGAL_REGISTER_ADDRESS,
	PACE_ILLEGAL_DATA_OPERATION_ERROR,
	PACE_CRC_FAILURE
}Enum_PACE_Rx_Command_Error;

typedef enum
{
	PACE_FRAME_IDLE,
	PACE_FRAME_RECEIVED_AT_ISR,
	PACE_FRAME_FILTER_DONE
}Enum_PACE_Frame_Status;

typedef struct
{
	uint8_t slaveID;				/*1 byte*/
    uint8_t functionType;			/*1 byte*/
    uint16_t startAddress;			/*2 byte*/
    uint16_t NumOfRegister;			/*2 byte*/
    uint16_t Checksum;				/*2 byte*/

    Enum_PACE_Frame_Status frame_Rx_Status;
}Struct_PACE_Rx_Command;

void PACE_RS485_FrameFilter(void);
void PACE_RS485_Response(void);
void PACEFrameIntegrityCheck(void);
uint16_t PACE_Modbus_CRC16(volatile uint8_t *buf, uint16_t len);
void Filter_Pace_Rx_Command(void);
/************** PACE protocol section end ******************/

void Detect_RS485_Protocol(int32_t loopSpeed);
void RS485_Protocol_Handler(void);
#endif /* INC_APPLICATION_HEADERS_UPDATES_RS485_PROTOCOLS_H_ */
