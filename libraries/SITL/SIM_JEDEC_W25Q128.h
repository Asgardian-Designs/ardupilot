#pragma once

#include "SIM_config.h"

#if AP_SIM_JEDEC_W25Q128_ENABLED

#include "SIM_JEDEC.h"

namespace SITL {

// Winbond W25Q128, 16 MB
class JEDEC_W25Q128 : public JEDEC
{
protected:

    void fill_rdid(uint8_t *buf, uint8_t len) override;
    void fill_rdsr(uint8_t *buf, uint8_t len) override;

    const char *filename() const override { return "blackbox.bin"; }
    uint16_t get_num_blocks() const override { return 256; }
    uint16_t get_page_per_block() const override { return 256; }
    uint8_t get_page_per_sector() const override { return 16; }
    uint16_t get_page_size() const override { return 256; }

private:

    static const uint8_t manufacturer = 0xEF;
    static const uint8_t type = 0x40;
    static const uint8_t density = 0x18;
};

}

#endif  // AP_SIM_JEDEC_W25Q128_ENABLED
