#include "usr_spi.h"
#include <string.h>

static SPI_PROTOCAL_TypeDef spi_protocals[CHIP_NUMBERS] __attribute__((section(".RAM2")));

void init_spi_protocals(void)
{
    memset(spi_protocals, 0, sizeof spi_protocals);
    spi_protocals[0].Spi_Channel = &hspi3;
    spi_protocals[0].SPI_CS_Port = SPI3_CS_GPIO_Port;
    spi_protocals[0].SPI_CS_Pin = SPI3_CS_Pin;
    spi_protocals[1].Spi_Channel = &hspi1;
    spi_protocals[1].SPI_CS_Port = SPI1_CS_GPIO_Port;
    spi_protocals[1].SPI_CS_Pin = SPI1_CS_Pin;
}

SPI_PROTOCAL_TypeDef *get_spi_protocal(uint8_t i)
{
    return &spi_protocals[i];
}
