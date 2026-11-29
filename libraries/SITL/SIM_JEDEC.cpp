#include "SIM_JEDEC.h"

#if AP_SIM_JEDEC_ENABLED

#include <errno.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>

#include <AP_HAL_SITL/AP_HAL_SITL.h>

using namespace SITL;

extern const HAL_SITL& hal_sitl;

void JEDEC::open_storage_fd()
{
    if (storage_fd != -1) {
        AP_HAL::panic("Should not have been called");
    }
    const char *filepath = filename();
    if (hal_sitl.get_wipe_storage()) {
        unlink(filepath);
    }
    storage_fd = open(filepath, O_RDWR|O_CREAT, 0644);
    if (storage_fd == -1) {
        AP_HAL::panic("open(%s): %s", filepath, strerror(errno));
    }
    if (ftruncate(storage_fd, get_storage_size()) != 0) {
        AP_HAL::panic("truncate(%s): %s", filepath, strerror(errno));
    }
}

void JEDEC::sector4k_erase (uint32_t addr)
{
    erase(addr, get_page_per_sector()*get_page_size());
}

void JEDEC::block64k_erase (uint32_t addr)
{
    erase(addr, get_page_per_block()*get_page_size());
}

// erase in writes of a 4k sector: with one to a page, a bulk erase of 16 MB
// holds up the IO thread for long enough in a free-running simulation that
// the logger takes it for dead
void JEDEC::erase(uint32_t addr, uint32_t length)
{
    if (addr + length > get_storage_size()) {
        AP_HAL::panic("trying to write outside memory");
    }
    uint8_t fill[4096];
    memset(fill, 0xFF, sizeof(fill));
    while (length > 0) {
        const uint32_t n = MIN(length, sizeof(fill));
        if (pwrite(storage_fd, fill, n, addr) != ssize_t(n)) {
            AP_HAL::panic("erase at %u: %s", unsigned(addr), strerror(errno));
        }
        addr += n;
        length -= n;
    }
}

void JEDEC::bulk_erase()
{
    erase(0, get_storage_size());
}

// as in the chip, programming only clears bits: what is written over
// something not erased first is not what is read back
void JEDEC::program(uint32_t addr, const uint8_t *data, uint32_t length)
{
    uint8_t page[256];
    while (length > 0) {
        const uint32_t n = MIN(length, sizeof(page));
        if (pread(storage_fd, page, n, addr) != ssize_t(n)) {
            AP_HAL::panic("program, read at %u: %s", unsigned(addr), strerror(errno));
        }
        for (uint32_t i=0; i<n; i++) {
            page[i] &= data[i];
        }
        if (pwrite(storage_fd, page, n, addr) != ssize_t(n)) {
            AP_HAL::panic("program at %u: %s", unsigned(addr), strerror(errno));
        }
        addr += n;
        data += n;
        length -= n;
    }
}

uint32_t JEDEC::parse_addr (uint8_t* buffer, uint32_t len)
{
    if (len<4) {
        AP_HAL::panic("address too short");
    }

    // buffer[0] is cmd
    return buffer[1] << 16 | buffer[2] << 8 | buffer[3];
}

void JEDEC::assert_writes_enabled()
{
    if (!write_enabled) {
        AP_HAL::panic("Writes not enabled");
    }
}

int JEDEC::rdwr(uint8_t count, SPI::spi_ioc_transfer *&tfrs)
{
    if (storage_fd == -1) {
        open_storage_fd();
    }

    // commands:
    static const uint8_t JEDEC_RDID             = 0x9f;
    static const uint8_t JEDEC_READ             = 0x03;
    static const uint8_t JEDEC_WREN             = 0x06;
    static const uint8_t JEDEC_WRITE            = 0x02;
    static const uint8_t JEDEC_RDSR             = 0x05;
    static const uint8_t JEDEC_SECTOR4_ERASE    = 0x20;
    static const uint8_t JEDEC_BULK_ERASE       = 0xC7;
    static const uint8_t JEDEC_BLOCK64_ERASE    = 0xD8;

    for (uint8_t i=0; i<count; i++) {
        SPI::spi_ioc_transfer &tfr = tfrs[i];
        uint8_t *tx_buf = (uint8_t*)(tfr.tx_buf);
        uint8_t *rx_buf = (uint8_t*)(tfr.rx_buf);

        switch (state) {
        case State::WAITING: {
            // find a command
            uint8_t command = tx_buf[0];
            switch (command) {
            case JEDEC_RDID:
                state = State::READING_RDID;
                break;
            case JEDEC_READ:
                xfr_addr = parse_addr(tx_buf, tfr.len);
                state = State::READING;
                break;
            case JEDEC_WRITE:
                xfr_addr = parse_addr(tx_buf, tfr.len);
                state = State::WRITING;
                break;
            case JEDEC_WREN:
                write_enabled = true;
                break;
            case JEDEC_RDSR:
                state = State::READING_RDSR;
                break;
            case JEDEC_SECTOR4_ERASE:   {
                xfr_addr = parse_addr(tx_buf, tfr.len);
                assert_writes_enabled();
                sector4k_erase(xfr_addr);
                write_enabled = false;
                break;
            }
            case JEDEC_BULK_ERASE:  {
                assert_writes_enabled();
                bulk_erase();
                write_enabled = false;
                break;
            }
            case JEDEC_BLOCK64_ERASE:   {
                xfr_addr = parse_addr(tx_buf, tfr.len);
                assert_writes_enabled();
                block64k_erase(xfr_addr);
                write_enabled = false;
                break;
            }
            default:
                AP_HAL::panic("Unhandled command received");
            }
            break;
        }
        case State::READING_RDID:
            fill_rdid(rx_buf, tfr.len);
            state = State::WAITING;
            break;
        case State::READING_RDSR:
            fill_rdsr(rx_buf, tfr.len);
            state = State::WAITING;
            break;
        case State::READING: {
            if (xfr_addr + tfr.len > get_storage_size()) {
                AP_HAL::panic("trying to read outside memory");
            }
            if (lseek(storage_fd, xfr_addr, SEEK_SET) == -1) {
                AP_HAL::panic("lseek(): %s", strerror(errno));
            }
            const size_t read_ret = read(storage_fd, rx_buf, tfr.len);
            if (read_ret != tfr.len) {
                AP_HAL::panic("read(): %s (%d/%u)", strerror(errno), (signed)read_ret, (unsigned)tfr.len);
            }
            state = State::WAITING;
            break;
        }
        case State::WRITING: {
            assert_writes_enabled();
            if (xfr_addr + tfr.len > get_storage_size()) {
                AP_HAL::panic("trying to write outside memory");
            }
            program(xfr_addr, tx_buf, tfr.len);
            state = State::WAITING;
            write_enabled = false;
            break;
        }
        }
    }
    return 0;
}

#endif // AP_SIM_JEDEC_ENABLED
