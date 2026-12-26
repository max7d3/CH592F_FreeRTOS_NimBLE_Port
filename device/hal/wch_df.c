/*
 * No switch and no lookup table in this file: a table is a constant in flash, which cannot be read
 * while the command code runs. GCC builds tables from if chains too, hence the options.
 */
#pragma GCC optimize ("no-jump-tables", "no-tree-switch-conversion")

#include "wch_df.h"

#if WCH_DF_CODE_FLASH
#include "../../boot/image.h"
#endif

#include "CH592SFR.h"
#include "core_riscv.h"
#include "system_ch592.h"

/*
 * Register sequences of FLASH_EEPROM_CMD and its FLASH_ROM_* helpers in WCH's libISP592.a:
 * CMD_EEPROM_READ / WRITE / ERASE, CMD_GET_ROM_INFO (GetMACAddress), CMD_FLASH_ROM_SW_RESET, and
 * for the DFU app CMD_FLASH_ROM_ERASE / WRITE.
 *
 * The flash is driven like a SPI NOR flash, one byte at a time, through R8_FLASH_DATA and
 * R8_FLASH_CTRL (bit 7 = busy). Code that runs while the flash is busy is in RAM and calls nothing
 * in flash. The byte helpers and wch_df_flash_idle() are resident (.highcode). wch_df_cmd() and
 * wch_df_spi_wait() are in the overlay at the bottom of the interrupt stack (SYSTEM_OVL_DF,
 * system_ch592.h); wch_df_run() copies it in for each command.
 */

#define WCH_DF_NOINLINE         __attribute__((noinline))
#define WCH_DF_RAM_FN           SYSTEM_OVL_DF_FN

// SPI flash opcodes
#define WCH_DF_OP_PROGRAM       0x02        // page program
#define WCH_DF_OP_READ_STATUS   0x05
#define WCH_DF_OP_WRITE_ENABLE  0x06
#define WCH_DF_OP_FAST_READ     0x0B        // 3 address bytes + 2 dummy bytes
#define WCH_DF_OP_RESET_ENABLE  0x66
#define WCH_DF_OP_RESET         0x99
#define WCH_DF_OP_SECTOR_ERASE  0x20        // 4 KB
#define WCH_DF_OP_PAGE_ERASE    0x81        // 256 bytes
#define WCH_DF_OP_RESET_MODE    0xFF        // sent first, before every command

// FLASH_EEPROM_CMD: EEPROM address -> (0x70000 + addr) | 0x80000
#define WCH_DF_PHYS_BASE        0x70000
#define WCH_DF_PHYS_SEL         0x80000

// ROM_CFG_MAC_ADDR (ISP592.h): the MAC address in the information area
#define WCH_DF_INFO_MAC         0x7F018

#define WCH_DF_WAIT_POLLS       0x80000     // FLASH_ROM_WAIT's loop count

// RAM: 0x20000000..0x200067FF (Link.ld)
#define WCH_DF_RAM_START        0x20000000u
#define WCH_DF_RAM_END          (0x20000000u + 26u * 1024u)

typedef enum
{
    WCH_DF_ACT_READ,
    WCH_DF_ACT_WRITE,
    WCH_DF_ACT_ERASE,
    WCH_DF_ACT_RESET,                   // CMD_FLASH_ROM_SW_RESET, then the chip's software reset
#if WCH_DF_CODE_FLASH
    WCH_DF_ACT_CODE_ERASE,              // CMD_FLASH_ROM_ERASE, one 4 KB sector
    WCH_DF_ACT_CODE_WRITE,              // CMD_FLASH_ROM_WRITE, words within a page
#endif
    WCH_DF_ACT_INFO                     // CMD_GET_ROM_INFO: 8 bytes to a 4-byte aligned buffer

}wch_df_act_t;

// FLASH_ROM_BEG
static __HIGH_CODE void wch_df_spi_begin(uint8_t op)
{
    R8_FLASH_CTRL = 0;
    R8_FLASH_CTRL = 5;
    __asm__ volatile("nop");
    R8_FLASH_DATA = op;
}

// FLASH_ROM_END
static __HIGH_CODE void wch_df_spi_end(void)
{
    while((int8_t)R8_FLASH_CTRL < 0);
    R8_FLASH_CTRL = 0;
}

// FLASH_ROM_IN
static __HIGH_CODE uint8_t wch_df_spi_in(void)
{
    while((int8_t)R8_FLASH_CTRL < 0);
    return R8_FLASH_DATA;
}

// FLASH_ROM_OUT
static __HIGH_CODE void wch_df_spi_out(uint8_t data)
{
    while((int8_t)R8_FLASH_CTRL < 0);
    R8_FLASH_DATA = data;
}

// FLASH_ROM_ADDR: opcode and address. Write, erase: write enable first. Read: 2 dummy bytes after
static __HIGH_CODE void wch_df_spi_addr(uint8_t op, uint32_t addr)
{
    int bytes = 5;

    if((op & 0xBF) != WCH_DF_OP_FAST_READ)
    {
        wch_df_spi_begin(WCH_DF_OP_WRITE_ENABLE);
        wch_df_spi_end();
        bytes = 3;
    }

    wch_df_spi_begin(op);

    while(bytes-- > 0)
    {
        wch_df_spi_out((uint8_t)(addr >> 16));
        addr <<= 8;
    }
}

// FLASH_ROM_WAIT: poll the status register until bit 0 (busy) is 0
static WCH_DF_RAM_FN bool wch_df_spi_wait(void)
{
    uint32_t polls = WCH_DF_WAIT_POLLS;

    wch_df_spi_end();

    while(polls-- > 0)
    {
        uint8_t status;

        wch_df_spi_begin(WCH_DF_OP_READ_STATUS);
        (void)wch_df_spi_in();
        status = wch_df_spi_in();
        wch_df_spi_end();

        if((status & 0x01) == 0)
        {
            return true;
        }
    }

    return false;
}

/*
 * FLASH_EEPROM_CMD for one command: a read, a write within a page, an erase, the information area
 * or the reset. addr is the CPU address for WCH_DF_ACT_INFO and the code flash, else the DataFlash
 * offset. Call under wch_df_lock(). Every PFIC enable is saved and cleared too, as WCH does.
 */
static WCH_DF_RAM_FN wch_df_err_t wch_df_cmd(wch_df_act_t act, uint32_t addr, uint8_t *buf, uint32_t len)
{
    uint32_t ien0 = PFIC->ISR[0];
    uint32_t ien1 = PFIC->ISR[1];
    uint32_t phys = (WCH_DF_PHYS_BASE + addr) | WCH_DF_PHYS_SEL;
    uint8_t rom_cfg = RB_ROM_CODE_WE | RB_ROM_DATA_WE | RB_ROM_CTRL_EN;
    wch_df_err_t err = WCH_DF_OK;

    if(act == WCH_DF_ACT_READ || act == WCH_DF_ACT_INFO || act == WCH_DF_ACT_RESET)
    {
        rom_cfg = RB_ROM_CTRL_EN;
    }

    if(act == WCH_DF_ACT_INFO)
    {
        phys = addr | WCH_DF_PHYS_SEL;
    }

    PFIC->IRER[0] = 0xFFFFFFFF;
    PFIC->IRER[1] = 0xFFFFFFFF;

    R8_SAFE_ACCESS_SIG = SAFE_ACCESS_SIG1;
    R8_SAFE_ACCESS_SIG = SAFE_ACCESS_SIG2;
    R8_GLOB_ROM_CFG |= rom_cfg;

    R8_FLASH_CTRL = 4;
    wch_df_spi_begin(WCH_DF_OP_RESET_MODE);
    wch_df_spi_end();

    if(act == WCH_DF_ACT_RESET)
    {
        // SYS_ResetExecute
        wch_df_spi_begin(WCH_DF_OP_RESET_ENABLE);
        wch_df_spi_end();
        wch_df_spi_begin(WCH_DF_OP_RESET);
        wch_df_spi_end();

        R8_SAFE_ACCESS_SIG = SAFE_ACCESS_SIG1;
        R8_SAFE_ACCESS_SIG = SAFE_ACCESS_SIG2;
        R8_RST_WDOG_CTRL |= RB_SOFTWARE_RESET;

        for(;;);
    }

    if(act == WCH_DF_ACT_READ)
    {
        wch_df_spi_addr(WCH_DF_OP_FAST_READ, phys);

        while(len-- > 0)
        {
            *buf++ = wch_df_spi_in();
        }

        wch_df_spi_end();
    }
    else if(act == WCH_DF_ACT_INFO)
    {
        /*
         * R32_FLASH_DATA holds the last 4 bytes clocked in. WCH reads it after the 4th and the 8th
         * byte, and stores only a halfword of the second word when address bit 13 is set (the MAC
         * address: 4 + 2 bytes).
         */
        uint32_t *out = (uint32_t *)buf;
        uint32_t word;

        wch_df_spi_addr(WCH_DF_OP_FAST_READ, phys);

        for(int i = 0; i < 8; i++)
        {
            (void)wch_df_spi_in();

            if(i == 3)
            {
                out[0] = R32_FLASH_DATA;
            }
        }

        word = R32_FLASH_DATA;

        if((addr & 0x2000) != 0)
        {
            *(uint16_t *)&out[1] = (uint16_t)word;
        }
        else
        {
            out[1] = word;
        }

        wch_df_spi_end();
    }
#if WCH_DF_CODE_FLASH
    else if(act == WCH_DF_ACT_CODE_ERASE || act == WCH_DF_ACT_CODE_WRITE)
    {
        /*
         * The address is used as it is; the caller has checked it. A write goes by words, each
         * clocked out by 4 writes of 0x15 to R8_FLASH_CTRL.
         */
        if(act == WCH_DF_ACT_CODE_ERASE)
        {
            wch_df_spi_addr(WCH_DF_OP_SECTOR_ERASE, addr);
        }
        else
        {
            const uint32_t *w = (const uint32_t *)buf;

            wch_df_spi_addr(WCH_DF_OP_PROGRAM, addr);

            for(len /= 4; len > 0; len--)
            {
                R32_FLASH_DATA = *w++;

                for(int i = 0; i < 4; i++)
                {
                    while((int8_t)R8_FLASH_CTRL < 0);
                    R8_FLASH_CTRL = 0x15;
                }
            }
        }

        if(wch_df_spi_wait() == true)
        {
            wch_df_spi_end();
        }
        else
        {
            err = WCH_DF_ERR_TIMEOUT;
        }
    }
#endif
    else
    {
        if(act == WCH_DF_ACT_WRITE)
        {
            wch_df_spi_addr(WCH_DF_OP_PROGRAM, phys);

            while(len-- > 0)
            {
                wch_df_spi_out(*buf++);
            }
        }
        else
        {
            wch_df_spi_addr(WCH_DF_OP_PAGE_ERASE, phys);
        }

        if(wch_df_spi_wait() == true)
        {
            wch_df_spi_end();
        }
        else
        {
            err = WCH_DF_ERR_TIMEOUT;
        }
    }

    R8_SAFE_ACCESS_SIG = SAFE_ACCESS_SIG1;
    R8_SAFE_ACCESS_SIG = SAFE_ACCESS_SIG2;
    R8_GLOB_ROM_CFG &= RB_ROM_CODE_OFS;

    PFIC->IENR[0] = ien0;
    PFIC->IENR[1] = ien1;

    return err;
}

/*
 * Every interrupt off around wch_df_cmd(). WCH does not do this: an interrupt between its read and
 * its clear of the PFIC enables can change them, and the restore undoes the change. The overlay
 * needs it too, because it is on the interrupt stack.
 */
static inline uint32_t wch_df_lock(void)
{
    uint32_t old;

    __asm__ volatile("csrrc %0, 0x800, %1" : "=r"(old) : "r"(0x88u) : "memory");
    return old & 0x88u;
}

static inline void wch_df_unlock(uint32_t old)
{
    __asm__ volatile("csrs 0x800, %0" : : "r"(old) : "memory");
}

/*
 * The register sequence of wch_df_cmd(WCH_DF_ACT_INFO), its 8 bytes dropped. Resident, not in
 * the overlay: it runs at every Sleep, and the overlay copy would double its time.
 */
__HIGH_CODE void wch_df_flash_idle(void)
{
    uint32_t irq = wch_df_lock();

    R8_SAFE_ACCESS_SIG = SAFE_ACCESS_SIG1;
    R8_SAFE_ACCESS_SIG = SAFE_ACCESS_SIG2;
    R8_GLOB_ROM_CFG |= RB_ROM_CTRL_EN;

    R8_FLASH_CTRL = 4;
    wch_df_spi_begin(WCH_DF_OP_RESET_MODE);
    wch_df_spi_end();

    wch_df_spi_addr(WCH_DF_OP_FAST_READ, WCH_DF_INFO_MAC | WCH_DF_PHYS_SEL);

    for(int i = 0; i < 8; i++)
    {
        (void)wch_df_spi_in();
    }

    wch_df_spi_end();

    R8_SAFE_ACCESS_SIG = SAFE_ACCESS_SIG1;
    R8_SAFE_ACCESS_SIG = SAFE_ACCESS_SIG2;
    R8_GLOB_ROM_CFG &= RB_ROM_CODE_OFS;

    wch_df_unlock(irq);
}

static wch_df_timing_t wch_df_timing;

static void wch_df_max(uint16_t *max, uint32_t ticks)
{
    uint32_t us = ticks / (SystemCoreClock / 1000000u);

    if (us > *max)
    {
        *max = us > 0xFFFFu ? 0xFFFFu : (uint16_t)us;
    }
}

/*
 * One command with every interrupt off: overlay in, command, overlay out (the area is interrupt
 * stack again). Times the section with SysTick, which is read outside the flash command.
 */
static wch_df_err_t wch_df_run(wch_df_act_t act, uint32_t addr, uint8_t *buf, uint32_t len)
{
    uint32_t irq = wch_df_lock();
    uint32_t t0 = systick_now();
    uint32_t t1, t2;
    wch_df_err_t err;

    system_ovl_load(SYSTEM_OVL_DF);
    t1 = systick_now();
    err = wch_df_cmd(act, addr, buf, len);
    t2 = systick_now();
    system_ovl_unload();
    t2 = systick_now() - t2 + (t1 - t0);        // the overlay copies alone
    t1 = systick_now() - t0;                    // the whole section
    wch_df_unlock(irq);

    wch_df_max(&wch_df_timing.ovl_us_max, t2);
    wch_df_max(act == WCH_DF_ACT_WRITE ? &wch_df_timing.write_us_max :
               act == WCH_DF_ACT_ERASE ? &wch_df_timing.erase_us_max : &wch_df_timing.read_us_max, t1);

    return err;
}

const wch_df_timing_t *wch_df_get_timing(void)
{
    return &wch_df_timing;
}

static bool wch_df_in_ram(const void *ptr, uint32_t len)
{
    uint32_t start = (uint32_t)ptr;

    return start >= WCH_DF_RAM_START && start <= WCH_DF_RAM_END && len <= WCH_DF_RAM_END - start;
}

static wch_df_err_t wch_df_check(uint32_t addr, uint32_t len, const void *buf)
{
    if(buf == NULL)
    {
        return WCH_DF_ERR_PARAM;
    }

    if(addr >= WCH_DF_SIZE || len > WCH_DF_SIZE - addr)
    {
        return WCH_DF_ERR_RANGE;
    }

    if(wch_df_in_ram(buf, len) != true)
    {
        return WCH_DF_ERR_BUF;
    }

    return WCH_DF_OK;
}

wch_df_err_t wch_df_read(uint32_t addr, uint32_t len, uint8_t *output)
{
    wch_df_err_t err = wch_df_check(addr, len, output);

    if(err != WCH_DF_OK)
    {
        return err;
    }

    while(err == WCH_DF_OK && len > 0)
    {
        uint32_t chunk = len < WCH_DF_READ_CHUNK ? len : WCH_DF_READ_CHUNK;

        err = wch_df_run(WCH_DF_ACT_READ, addr, output, chunk);

        addr += chunk;
        output += chunk;
        len -= chunk;
    }

    return err;
}

wch_df_err_t wch_df_write(uint32_t addr, uint32_t len, const uint8_t *data)
{
    wch_df_err_t err = wch_df_check(addr, len, data);

    if(err != WCH_DF_OK)
    {
        return err;
    }

    // one page program per piece, as FLASH_EEPROM_CMD does, with interrupts on between the pieces
    while(err == WCH_DF_OK && len > 0)
    {
        uint32_t chunk = WCH_DF_PAGE_SIZE - (addr % WCH_DF_PAGE_SIZE);

        if(chunk > len)
        {
            chunk = len;
        }

        err = wch_df_run(WCH_DF_ACT_WRITE, addr, (uint8_t *)data, chunk);

        addr += chunk;
        data += chunk;
        len -= chunk;
    }

    return err;
}

wch_df_err_t wch_df_erase(uint32_t addr)
{
    if(addr >= WCH_DF_SIZE)
    {
        return WCH_DF_ERR_RANGE;
    }

    if((addr % WCH_DF_PAGE_SIZE) != 0)
    {
        return WCH_DF_ERR_ALIGN;
    }

    return wch_df_run(WCH_DF_ACT_ERASE, addr, NULL, 0);
}

wch_df_err_t wch_df_read_mac(uint8_t mac[6])
{
    uint32_t info[2] = { 0, 0 };
    wch_df_err_t err;

    if(mac == NULL)
    {
        return WCH_DF_ERR_PARAM;
    }

    err = wch_df_run(WCH_DF_ACT_INFO, WCH_DF_INFO_MAC, (uint8_t *)info, 0);

    for(int i = 0; i < 6; i++)
    {
        mac[i] = (uint8_t)(info[i / 4] >> (8 * (i % 4)));
    }

    return err;
}

void wch_df_chip_reset(uint8_t keep)
{
    R8_GLOB_RESET_KEEP = keep;
    (void)wch_df_run(WCH_DF_ACT_RESET, 0, NULL, 0);

    for(;;);
}

#if WCH_DF_CODE_FLASH
static bool wch_cf_in_slot(uint32_t addr, uint32_t len)
{
    return addr >= IMG_APP_ADDR && addr < IMG_DFU_ADDR && len <= IMG_DFU_ADDR - addr;
}

wch_df_err_t wch_cf_erase(uint32_t addr)
{
    if(wch_cf_in_slot(addr, WCH_CF_SECTOR) == false)
    {
        return WCH_DF_ERR_RANGE;
    }

    return (addr % WCH_CF_SECTOR) != 0 ? WCH_DF_ERR_ALIGN : wch_df_run(WCH_DF_ACT_CODE_ERASE, addr, NULL, 0);
}

wch_df_err_t wch_cf_write_page(uint32_t addr, const uint32_t *page)
{
    if(wch_cf_in_slot(addr, WCH_DF_PAGE_SIZE) == false)
    {
        return WCH_DF_ERR_RANGE;
    }

    if((addr % WCH_DF_PAGE_SIZE) != 0)
    {
        return WCH_DF_ERR_ALIGN;
    }

    if(wch_df_in_ram(page, WCH_DF_PAGE_SIZE) != true)
    {
        return WCH_DF_ERR_BUF;
    }

    return wch_df_run(WCH_DF_ACT_CODE_WRITE, addr, (uint8_t *)page, WCH_DF_PAGE_SIZE);
}
#endif
