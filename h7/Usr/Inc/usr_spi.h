#ifndef USB2CAN_SPI_H_
#define USB2CAN_SPI_H_

#include "spi.h"
#include <stddef.h>
#include <stdint.h>

#define CHIP_NUMBERS 2u
#define SWERVE_MAGIC 0x31525753u
#define SPI_DATA_SIZE 76u

typedef struct {
    int32_t angle_inc, speed_raw;
} WheelTarget;

typedef struct {
    uint32_t seq, enable;
    WheelTarget wheel[2];
} WheelCommand;

typedef struct {
    int32_t angle_inc, speed_raw;
    uint32_t samples, ready;
} WheelFeedback;

// G474 checks the first 56 bytes. Full-duplex DMA clocks 76 bytes.
typedef struct {
    WheelCommand command;
    uint8_t reserved[24];
    uint32_t magic, checksum;
    uint8_t padding[20];
} SPI_CMD_TypeDef;

typedef struct {
    uint32_t magic, seq;
    WheelFeedback wheel[2];
    uint8_t reserved[32];
    uint32_t checksum;
} SPI_DATA_TypeDef;

_Static_assert(sizeof(SPI_CMD_TypeDef) == SPI_DATA_SIZE &&
               offsetof(SPI_CMD_TypeDef, checksum) == 52, "SPI command layout");
_Static_assert(sizeof(SPI_DATA_TypeDef) == SPI_DATA_SIZE &&
               offsetof(SPI_DATA_TypeDef, checksum) == 72, "SPI feedback layout");

typedef struct {
    SPI_HandleTypeDef *Spi_Channel;
    GPIO_TypeDef *SPI_CS_Port;
    uint16_t SPI_CS_Pin;
    SPI_CMD_TypeDef tx;
    SPI_DATA_TypeDef rx;
} SPI_PROTOCAL_TypeDef;

void init_spi_protocals(void);
SPI_PROTOCAL_TypeDef *get_spi_protocal(uint8_t i);

#endif
