/*
 * radio_wch.h: CH592 radio primitives, based on
 *   - WCH's BLE library for the chip, the binary blob libCH59xBLE.a, by reverse engineering;
 *   - iSLER.h from ch32fun (https://github.com/cnlohr/ch32fun, MIT, see LICENSE.ch32fun).
 *
 * Each function names the library function it was ported from. The order of the register writes, the
 * granularity of the read-modify-writes and the nop padding follow the library's disassembly.
 *
 * Registers are numbered as in iSLER.h: LL(n) is word n from 0x4000C200, and so on.
 *   LL0   1 = start RX, 2 = start TX, 8 = stop
 *   LL1   bit 0: auto mode (the hardware turns between RX and TX at T_IFS)
 *   LL2   status, write 1 to clear: bits 0..3 packet done, 17 LL25 expired, 20 LL28 expired
 *   LL3   interrupt enable, the bits of LL2
 *   LL20  mode (LL20_*)
 *   LL25  countdown, 0.5 us ticks: settle time, watchdog
 *   LL28  countdown, 0.5 us ticks: timed start
 *   LL30, LL31  TX and RX buffer address
 */
#ifndef RADIO_WCH_H
#define RADIO_WCH_H

#include <stdint.h>
#include "system_ch592.h"
#include "syscfg/syscfg.h"

/* An empty hook for interrupt counters. */
#define WCH_DIAG(x)

#define WCH_BB_BASE   0x4000C100u
#define WCH_LL_BASE   0x4000C200u
#define WCH_AES_BASE  0x4000C300u
#define WCH_RF_BASE   0x4000D000u

/*
 * The base address goes through an empty asm, so GCC keeps it in a register and uses 2-byte
 * c.lw/c.sw. Otherwise it would take 0x4000C000 as the common base of BB, LL and AES, and offsets
 * from 0x100 on do not fit the 0..124 of c.lw/c.sw.
 */
static inline __attribute__((always_inline)) uintptr_t
wch_base(uintptr_t b)
{
    __asm__("" : "+r"(b));
    return b;
}
#define BB(n)   (*(volatile uint32_t *)(wch_base(WCH_BB_BASE)  + 4u * (n)))
#define LL(n)   (*(volatile uint32_t *)(wch_base(WCH_LL_BASE)  + 4u * (n)))
#define AESR(n) (*(volatile uint32_t *)(wch_base(WCH_AES_BASE) + 4u * (n)))
#define RF(n)   (*(volatile uint32_t *)(wch_base(WCH_RF_BASE)  + 4u * (n)))

#define NOP4() __asm__ volatile("nop\n nop\n nop\n nop" ::: "memory")
#define FENCE_I() __asm__ volatile("fence.i" ::: "memory")

#define WCH_ADV_AA        0x8E89BED6u
#define WCH_ADV_CRCINIT   0x555555u

/* LL20 (CTRL_MOD) */
#define LL20_IDLE   0x30000u
#define LL20_RX     0x30158u
#define LL20_TX     0x30258u
#define LL20_TUNE   0x30558u
/* bit 5: the AES packet engine in the data path, for an encrypted link */
#define LL20_RX_ENC 0x30178u
#define LL20_TX_ENC 0x30278u

/*
 * Flags set by the interrupts; in brackets the index in the library's gBleIPPara. b0..b3 are named
 * after the LL2 status bit that sets them:
 *   b0       [1]  RX-first chain, TX done
 *   b1       [3]  TX-first chain, RX done
 *   b2       [0]  RX-first chain, RX done
 *   b3       [2]  TX-first chain, TX done
 *   wd       [4]  LL25 watchdog: 0x80 armed, | 0x40 reloaded at the sync, 1 expired
 *   sync     [5]  access address received (BB interrupt)
 *   aes_cap  [6]  0x80 after a decryptor load; at the sync 0x40 (loaded for this packet) or 0
 */
typedef struct {
    volatile uint8_t b0, b1, b2, b3;
    volatile uint8_t wd;
    volatile uint8_t sync;
    volatile uint8_t aes_cap;
    /* not in WCH's code; of the fields after t_sync the port reads only aes0_dec and t_dec_load */
    volatile uint32_t t_b0, t_b1, t_b2, t_b3, t_sync;   /* SysTick in the interrupt that set the flag */
    volatile uint32_t t_dec_load;   /* SysTick at the end of the last decryptor load */
    volatile uint32_t t_dec_sample; /* t_dec_load at the last AES0 sample */
    volatile uint8_t  aes0_sample;  /* AES0 at the last sync after a decryptor load */
    volatile uint16_t aes_late;     /* samples that came late: bit 6 already clear */
    volatile uint8_t  aes0_dec;     /* mode bits of the last decryptor load: 0x80 | direction << 5 */
    volatile uint32_t n_sync, n_bbabort, n_tmr0, n_ll26wrap;    /* WCH_DIAG() only: stay 0 */
    volatile uint32_t status_or;                                /* WCH_DIAG() only: stays 0 */
} wch_flags_t;

extern wch_flags_t g_wch;
extern volatile uint8_t g_wch_radio_inited;     /* wch_radio_init() has run */

/* LL25 reload at the sync, for the rest of the packet; 0.5 us ticks (BLE_SetPHYRxMode) */
extern volatile uint32_t g_wch_sync_reload;


static inline uint32_t wch_now(void) { return *(volatile uint32_t *)&SysTick->CNT; }

/* ---- initialisation ---- */
void wch_lle_devinit(uint32_t rxbuf);           /* LLE_DevInit */
void wch_rfend_devinit(void);                   /* RFEND_DevInit */
void wch_bb_devinit(uint8_t txpwr);             /* BB_DevInit */
void wch_bb_fast_irq_setup(void);               /* its VTF part: BB_IRQHandler */
void wch_txctune(void);                         /* RFEND_TXCtune */
void wch_txftune(void);                         /* RFEND_TXFtune */
void wch_rxfilter(void);                        /* RFEND_RXFilter */
void wch_rxadc(void);                           /* RFEND_RXAdc */
/* BLE_RegInit: runs all of the above. Radio idle, both radio interrupts off; busy-waits. */
void wch_radio_init(uint8_t txpwr, uint32_t rxbuf);
void wch_irq_enable(void);                      /* the PFIC part of BLE_IPCoreInit */

/* ---- runtime ---- */
void wch_hw_shut(void);                         /* ble_ll_hw_api_shut */
void wch_status_clear(void);                    /* phy_status_clear: stops a running RX or TX */
void wch_set_txpower(uint8_t txpwr);            /* inline in ll_advertise_tx */
void wch_set_phy_tx(uint8_t phy2m, uint8_t len);    /* BLE_SetPHYTxMode (cte = 0) */
void wch_set_phy_rx(uint8_t phy2m, uint8_t maxlen); /* BLE_SetPHYRxMode (param3 = 0) */
void wch_wd_load(uint32_t ticks);               /* LL25 watchdog, 0.5 us ticks */

/* ---- AES (aes.o in libCH59xBLE.a) ---- */

/*
 * The packet engine encrypts the TX PDU or decrypts the RX PDU on the fly (AES-CCM, payload + MIC).
 * It takes the LTK and the SKD and derives the session key itself. ble_phy.c fills these words,
 * wch_aes_pkt() loads them for each packet:
 *   skd   AES6..9     SKD (SKDs, SKDm), MSB-first bytes as little-endian words
 *   ltk   AES10..13   LTK, the same order
 *   iv    AES2, AES3  IVm, IVs as on air
 *   ctr   AES4, AES5  packet counter (39 bits) of the TX or the RX
 *   dir   AES0 bit 5  direction bit: 1 = central -> peripheral
 */
typedef struct {
    uint32_t skd[4];
    uint32_t ltk[4];
    uint32_t iv[2];
    uint32_t ctr_lo, ctr_hi;
    uint32_t dir;
} wch_aes_pkt_t;

/*
 * AES_DevAESEnc: one AES-128 block (ECB), polled. Words as in the registers (key: AES10..13, data
 * in and out: AES6..9). Call with the radio idle and interrupts off: it writes LL20 = 0x80 and
 * stops any radio operation. Returns -1 if the engine never finished.
 */
int wch_aes_ecb_enc(const uint32_t key[4], const uint32_t in[4], uint32_t out[4]);

/*
 * Connection event, RX-first chain (ll_slave_process, state 0xD0): opens the receiver. win_ticks:
 * 0.5 us each; aes: NULL = no encryption; phy2m: the RX PHY, 1 = 2M.
 */
void wch_slave_rx_start(uint8_t chan, uint32_t aa, uint32_t crcinit, uint8_t txpwr,
                        uint8_t maxlen, uint32_t win_ticks, const wch_aes_pkt_t *aes,
                        uint8_t phy2m);

/*
 * The body of WCH's LLE interrupt: acknowledges LL2 and sets the flags. Returns LL2 as read on
 * entry, plus bit 20 if LL28 expired meanwhile.
 */
uint32_t wch_lle_irq_common(void);

/*
 * The inline functions below have one or two call sites each; inlining saves the call on the
 * RX -> TX arm path. wch_aes_pkt(), wch_set_phy_tx/rx() and wch_wd_load() have more call sites and
 * stay functions, to save RAM.
 */

/*
 * AES_DevPktEnc / AES_DevPktDec: loads the packet engine for the next TX (dec = 0) or RX (dec = 1).
 * The two differ only in the flag for the MIC check (aes_cap).
 */
void wch_aes_pkt(const wch_aes_pkt_t *k, int dec);

/*
 * The MIC part of ble_ll_chkcrc, for a received PDU with a payload and a good CRC. The engine leaves
 * a status byte behind the PDU ([header][length][payload][MIC 4][CRC 3][status]; the length is
 * already without the MIC): 000x0001 = good, bit 7 set = wrong MIC.
 *
 * WCH also wants AES0 bit 6 still set when the BB interrupt samples it at the sync. The hardware
 * clears it 3-4 us after the interrupt's normal entry, so a little more latency would make a MIC
 * failure of a good packet and end the link. Here the sample only has to show that the sync came
 * after the decryptor was loaded (aes_cap is not 0x80).
 */
static inline __attribute__((always_inline)) int
wch_rx_mic_ok(const uint8_t *rx)
{
    uint8_t st = rx[rx[1] + 9u];

    return g_wch.aes_cap != 0x80u && (st & 0x6Fu) == 1u && !(st & 0x80u);
}

/* ll_tx_wait_finish(1): the wait for a response after a TX, 223 us on 1M, 203 us on 2M. */
static inline __attribute__((always_inline)) void
wch_wfr_start(void)
{
    wch_wd_load((BB(0) & 0x80u) ? 406u : 446u);
}

/* ll_tx_wait_finish(3): arms the TX that the hardware starts at T_IFS. */
static inline __attribute__((always_inline)) void
wch_tx_arm(void)
{
    BB(0)  |= 0x800000u;
    BB(11) &= ~3u;
}

/*
 * ll_slave_process, state 0xD1 (with ll_slave_action_tx_ready): arms the answer in txbuf. LL0 is not
 * written; the hardware sends at T_IFS. The arm bits are written twice, as in the library.
 * aes: encrypt this PDU, or NULL; phy2m: the TX PHY. len + 4 is at most 255 (a 251-byte payload).
 */
static inline __attribute__((always_inline)) void
wch_slave_tx_arm(uint32_t txbuf, uint8_t len, const wch_aes_pkt_t *aes, uint8_t phy2m)
{
    LL(30)  = txbuf;
    BB(0)  |= 0x800000u;
    BB(11) &= ~3u;
    wch_set_phy_tx(phy2m, (uint8_t)(len + 4u));
    if(aes)
        wch_aes_pkt(aes, 0);
    BB(0) &= ~0x300u;
    BB(0)  = (BB(0) & ~0x300u) | 0x200u;
    RF(2) |= 0x330000u;
    LL(20) = aes ? LL20_TX_ENC : LL20_TX;
    BB(0)  |= 0x800000u;
    BB(11) &= ~3u;
}

/*
 * ll_slave_process, state 0xD2: after TX done, back to RX in the same event. LL0 is not written; the
 * hardware re-enters RX at T_IFS. aes: decrypt the next PDU, or NULL; phy2m: the RX PHY.
 */
static inline __attribute__((always_inline)) void
wch_slave_rx_again(uint8_t maxlen, const wch_aes_pkt_t *aes, uint8_t phy2m)
{
    wch_set_phy_rx(phy2m, maxlen);
    if(aes)
        wch_aes_pkt(aes, 1);
    BB(0) &= ~0x300u;
    BB(0)  = (BB(0) & ~0x300u) | 0x200u;
    RF(2) |= 0x330000u;
    LL(20) = aes ? LL20_RX_ENC : LL20_RX;
    wch_wfr_start();                /* after wch_set_phy_rx(): it reads the PHY from BB0 bit 7 */
}

#endif /* RADIO_WCH_H */
