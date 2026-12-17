#include <stdint.h>
#include <stddef.h>

#include "platform.h"
#include "drivers/ft483_init.h"
#include "drivers/serial.h"
#include "drivers/time.h"
#include "io/serial.h"

#define FT483_BAUDRATE          115200
#define FT483_BOOT_DELAY_MS     5000U
#define FT483_CMD_INTERVAL_MS   200U

typedef struct ft483Command_s {
    const uint8_t *bytes;
    uint16_t len;
} ft483Command_t;

typedef enum {
    FT483_STATE_WAIT_BOOT = 0,
    FT483_STATE_SEND_CMD,
    FT483_STATE_WAIT_NEXT,
    FT483_STATE_DONE
} ft483State_e;

// Example frames from FT483 manual Section 3 (replace/reorder to match your desired startup state)
static const uint8_t cmdGetVersion[] = {
    0xFF, 0x5A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC7, 0x57
};

static const uint8_t cmdSetContrast80[] = {
    0xFF, 0x5A, 0x00, 0x01, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x50, 0xEB, 0x73
};

static const uint8_t cmdSetPseudoColor5[] = {
    0xFF, 0x5A, 0x00, 0x02, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x05, 0x64, 0x88
};

static const ft483Command_t ft483StartupCommands[] = {
    { cmdGetVersion,      sizeof(cmdGetVersion) },
    { cmdSetContrast80,   sizeof(cmdSetContrast80) },
    { cmdSetPseudoColor5, sizeof(cmdSetPseudoColor5) },
};

#define FT483_CMD_COUNT (sizeof(ft483StartupCommands) / sizeof(ft483StartupCommands[0]))

static serialPort_t *ft483Port = NULL;
static ft483State_e ft483State = FT483_STATE_DONE;
static uint32_t bootTimestampMs = 0;
static uint32_t lastActionMs = 0;
static unsigned int cmdIndex = 0;

// Helper matching Section 1.2 of the FT483 manual if you construct custom frames
uint16_t ft483Crc16Modbus(const uint8_t *data, uint32_t length)
{
    uint16_t crc = 0xFFFF;
    while (length--) {
        crc ^= *data++;
        for (uint8_t i = 0; i < 8; ++i) {
            if (crc & 1) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc = (crc >> 1);
            }
        }
    }
    return crc;
}

void ft483Init(void)
{
    bootTimestampMs = millis();
    lastActionMs = bootTimestampMs;
    cmdIndex = 0;

    // Ensure UART3 is not assigned to another serial function in Betaflight Ports tab
    ft483Port = openSerialPort(
        SERIAL_PORT_UART3,
        FUNCTION_NONE,
        NULL,
        NULL,
        FT483_BAUDRATE,
        MODE_TXRX,
        SERIAL_NOT_INVERTED
    );

    if (ft483Port == NULL || FT483_CMD_COUNT == 0) {
        ft483State = FT483_STATE_DONE;
        return;
    }

    ft483State = FT483_STATE_WAIT_BOOT;
}

void ft483Process(uint32_t currentTimeMs)
{
    switch (ft483State) {
    case FT483_STATE_WAIT_BOOT:
        if ((currentTimeMs - bootTimestampMs) >= FT483_BOOT_DELAY_MS) {
            ft483State = FT483_STATE_SEND_CMD;
        }
        break;

    case FT483_STATE_SEND_CMD:
        if (ft483Port != NULL && cmdIndex < FT483_CMD_COUNT) {
            const ft483Command_t *cmd = &ft483StartupCommands[cmdIndex];
            serialWriteBuf(ft483Port, cmd->bytes, cmd->len);
            lastActionMs = currentTimeMs;
            cmdIndex++;

            if (cmdIndex >= FT483_CMD_COUNT) {
                ft483State = FT483_STATE_DONE;
            } else {
                ft483State = FT483_STATE_WAIT_NEXT;
            }
        } else {
            ft483State = FT483_STATE_DONE;
        }
        break;

    case FT483_STATE_WAIT_NEXT:
        if ((currentTimeMs - lastActionMs) >= FT483_CMD_INTERVAL_MS) {
            ft483State = FT483_STATE_SEND_CMD;
        }
        break;

    case FT483_STATE_DONE:
    default:
        break;
    }
}
