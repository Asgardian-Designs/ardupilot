#include "SIM_config.h"

#if AP_SIM_JEDEC_W25Q128_ENABLED

#include "SIM_JEDEC_W25Q128.h"

using namespace SITL;

void JEDEC_W25Q128::fill_rdid(uint8_t *buffer, uint8_t len)
{
    buffer[0] = manufacturer;
    buffer[1] = type;
    buffer[2] = density;
}

void JEDEC_W25Q128::fill_rdsr(uint8_t *buffer, uint8_t len)
{
    // we never allow multiple operations at a time
    // hence we can never be busy while reading the status register
    buffer[0] = 0x00;
}

#endif  // AP_SIM_JEDEC_W25Q128_ENABLED
