/*
 * radio_wch.c: CH592 radio primitives, based on WCH's binary BLE library (libCH59xBLE.a) and on
 * iSLER.h from ch32fun. See radio_wch.h.
 */
#include "radio_wch.h"
#include "ch592_place.h"


wch_flags_t g_wch;
volatile uint32_t g_wch_sync_reload;
volatile uint8_t g_wch_radio_inited;

/* ---- initialisation (BLE_RegInit) ---- */

/* LLE_DevInit */
void wch_lle_devinit(uint32_t rxbuf)
{
    LL(5)  = 140;
    LL(7)  = 118;
    LL(9)  = 140;
    LL(11) = 110;
    LL(13) = 140;
    LL(15) = 110;
    LL(17) = 140;
    LL(19) = 118;
    *(volatile uint16_t *)(WCH_LL_BASE + 6u) = 120;     /* LL1[31:16] */
    LL(21) |= 0x80000000u;
    LL(21) = 0x14;
    LL(31) = rxbuf;
    LL(2)  = 0xFFFFFFFFu;
    LL(3)  = 0x1F000Fu;
}

/* RFEND_DevInit */
void wch_rfend_devinit(void)
{
    RF(10) = 0x480;
    RF(15) = (RF(15) & 0xF8FFFFFFu) | 0x02000000u;
    RF(15) = (RF(15) & 0x1FFFFFFFu) | 0x40000000u;
    RF(21) = (RF(21) & ~0xFu) | 9u;
    RF(15) = (RF(15) & 0xFFFF0FFFu) | 0x5000u;
    RF(12) |= 0x700u;
    RF(12) |= 0x7000u;
    RF(12) |= 0x70000u;
    RF(12) = (RF(12) & 0x8FFFFFFFu) | 0x10000000u;
    RF(19) &= ~7u;
    RF(23) &= 0xFFF8FFFFu;
    RF(23) &= 0xFF8FFFFFu;
}

/* RF23[26:24]: the PA range for a TX power code (BB_DevInit, ll_advertise_tx) */
__HIGH_CODE
static void rf23_pa_range(uint8_t txpwr)
{
    int8_t p = (int8_t)txpwr;
    if(p > 58)
    {
        RF(23) |= 0x07000000u;
    }
    else
    {
        uint32_t v = RF(23) & 0xF8FFFFFFu;
        uint32_t r = (p > 34) ? 0x05000000u : (p > 26) ? 0x03000000u : 0x01000000u;
        RF(23) = v | r;
    }
}

extern void BB_IRQHandler(void);

void wch_bb_fast_irq_setup(void)
{
    /* VTF slot 3 = IRQ 20 (BB), as in BB_DevInit */
    PFIC->VTFIDR[3]  = 20;
    PFIC->VTFADDR[3] = ((uint32_t)BB_IRQHandler) | 1u;
}

/* BB_DevInit */
void wch_bb_devinit(uint8_t txpwr)
{
    BB(0)  |= 0x800000u;
    BB(13)  = 0x50;                                   /* BB interrupts: sync (bit 6), abort (bit 4) */
    BB(11) |= 0x80000000u;
    BB(11)  = (BB(11) & 0x81FFFFFFu) | ((uint32_t)(txpwr & 0x3F) << 25);
    rf23_pa_range(txpwr);
    BB(4)   = (BB(4) & ~0x3Fu) | 0xE;
    wch_bb_fast_irq_setup();
}

__HIGH_CODE
void wch_set_txpower(uint8_t txpwr)
{
    BB(11) = (BB(11) & 0x81FFFFFFu) | ((uint32_t)(txpwr & 0x3F) << 25);
    rf23_pa_range(txpwr);
}

/* RFEND_WaitTune: at most 4 ms. In flash: only the tuning calls it, and LL25 times the wait. */
static void wch_wait_tune(void)
{
    LL(25) = 8000;
    while(!(RF(36) & (1u << 26)) || !(RF(36) & (1u << 25)))
    {
        if(LL(25) == 0)
            return;
    }
}

static uint8_t nCO2401, nGA2401, nCO2480, nGA2480, nCO2440, nGA2440;

/* One tuning measurement: f = 0xBF 2401 MHz, 0xD3 2440 MHz, 0xE7 2480 MHz */
static void tune_point(uint32_t f, uint8_t *co, uint8_t *ga)
{
    RF(1) &= ~1u;
    RF(14) = (RF(14) & 0xFFFE00FFu) | (f << 8);
    RF(1) |= 1u;
    wch_wait_tune();
    *co = (uint8_t)(RF(36) & 0x3F);
    *ga = (uint8_t)((RF(37) >> 10) & 0x7F);
}

/* Nibble k of the table at RF40: one read-modify-write per nibble, as in the library */
static void set_nib(unsigned k, uint32_t v, unsigned or8)
{
    volatile uint32_t *r = &RF(40 + (k >> 3));
    unsigned s = (k & 7u) * 4u;
    *r = (*r & ~(0xFu << s)) | (((v & 0xFu) | or8) << s);
}

/*
 * RFEND_TXCtune: measures the tuning at three frequencies and interpolates the table in RF40..RF52.
 * The library's path that skips the measurement (ftuneFlag) is left out.
 */
void wch_txctune(void)
{
    RF(1)  &= ~0x100u;
    RF(10) &= ~0x1000u;
    RF(11) &= ~0x10u;
    RF(2)  |= 0x20000u;
    RF(1)  |= 0x10u;

    tune_point(0xBF, &nCO2401, &nGA2401);
    tune_point(0xE7, &nCO2480, &nGA2480);
    tune_point(0xD3, &nCO2440, &nGA2440);

    int d1 = (int)nCO2401 - (int)nCO2440;
    int d2 = (int)nCO2440 - (int)nCO2480;
    int g1 = (int)nGA2440 - (int)nGA2480;
    int g2 = (int)nGA2401 - (int)nGA2440;

    /* CO, 2401..2440: nibbles 0..39 = d1*(39-k)/39 */
    for(unsigned k = 0; k < 40; k++)
        set_nib(k, (uint32_t)((d1 * (int)(39 - k)) / 39), 0);
    /* CO, 2440..2480: nibbles 40..81 = d2*(j+1)/40 */
    for(unsigned j = 0; j < 42; j++)
        set_nib(40 + j, (uint32_t)((d2 * (int)(j + 1)) / 40), 0);
    /* GA, upper band: RF50 nibbles 2..7 (m=10..5), RF51 nibbles 0..3 (m=4..1), |8 */
    for(int m = 10; m >= 1; m--)
    {
        uint32_t v = (d2 == 0) ? 0xFFFFFFFFu : (uint32_t)((g1 * m) / d2);
        set_nib(82 + (unsigned)(10 - m), v, 8);
    }
    /* RF51 nibble 4 cleared */
    RF(51) &= 0xFFF0FFFFu;
    /* GA, lower band: RF51 nibbles 5..7 (m=1..3), RF52 nibbles 0..6 (m=4..10) */
    for(int m = 1; m <= 10; m++)
    {
        uint32_t v = (d1 == 0) ? 0xFFFFFFFFu : (uint32_t)((g2 * m) / d1);
        set_nib(92u + (unsigned)m, v, 0);           /* m=1 -> RF51 nibble 5 */
    }

    RF(1)  &= ~0x10u;
    RF(1)  &= ~1u;
    RF(10) |= 0x1000u;
    RF(11) |= 0x10u;
    RF(14) = (RF(14) & ~0x3Fu) | (nCO2440 & 0x3F);
    RF(14) = (RF(14) & 0x80FFFFFFu) | ((uint32_t)(nGA2440 & 0x7F) << 24);
}

/* RFEND_TXFtune */
void wch_txftune(void)
{
    RF(1) |= 0x100u;
}

/* RFEND_RXFilter, with the library's nop padding */
void wch_rxfilter(void)
{
    RF(20) &= ~0x10000u;
    RF(2)  |= 0x200000u;
    RF(3)  |= 0x10u;
    RF(3)  &= ~0x10u;
    NOP4();
    RF(3)  |= 0x10u;
    RF(1)  |= 0x1000u;
    LL(25)  = 100;
    while(LL(25) != 0 && !(RF(39) & 0x100u))
        ;
    NOP4();
    uint32_t t = RF(39);
    RF(20) |= 0x10000u;
    RF(20)  = (RF(20) & ~0x1Fu) | (t & 0x1Fu);
    RF(2)  &= 0xFFDFFFFFu;
}

/* RFEND_RXAdc */
void wch_rxadc(void)
{
    RF(22) &= ~0x10000u;
    RF(2)  |= 0x10000u;
    RF(3)  &= ~0x100u;
    RF(1)  &= ~0x10000u;
    RF(3)  |= 0x100u;
    RF(1)  |= 0x10000u;
}

/* BLE_RegInit, and the hardware part of BLE_IPCoreInit */
void wch_radio_init(uint8_t txpwr, uint32_t rxbuf)
{
    wch_status_clear();
    wch_lle_devinit(rxbuf);
    wch_rfend_devinit();
    wch_bb_devinit(txpwr);
    BB(0) |= 0x80u;
    BB(0) &= ~0x300u;
    BB(0)  = (BB(0) & ~0x300u) | 0x200u;
    RF(2) |= 0x330000u;
    LL(20) = LL20_TUNE;
    wch_txctune();
    wch_txftune();
    wch_rxfilter();
    wch_rxadc();
    BB(0)  = (BB(0) & ~0x300u) | 0x100u;
    RF(2) &= 0xFFCDFFFFu;
    LL(20) = LL20_IDLE;
    g_wch_radio_inited = 1;
}

void wch_irq_enable(void)
{
    PFIC->IPRIOR[21] |= 0x80;
    PFIC->IENR[0] = 1u << 20;       /* BB  */
    PFIC->IENR[0] = 1u << 21;       /* LLE */
}

/* ---- runtime ---- */

/* ble_ll_hw_api_shut */
__HIGH_CODE
void wch_hw_shut(void)
{
    LL(20) &= 0xFFFFF8FFu;
    LL(0)  |= 8u;
    if(LL(0) & 8u)
        NOP4();
    BB(0)  = (BB(0) & ~0x300u) | 0x100u;
    RF(2) &= 0xFFCDFFFFu;
    LL(20) = LL20_IDLE;
}

/* phy_status_clear, the hardware part. May run from flash: no caller is time-critical here. */
CH592_T2_FN
void wch_status_clear(void)
{
    if(LL(0) & 3u)
        wch_hw_shut();
}

/* BLE_SetPHYTxMode, without external PA (gPaControl == NULL) and CTE */
__HIGH_CODE
void wch_set_phy_tx(uint8_t phy2m, uint8_t len)
{
    uint32_t air;
    if(phy2m)
    {
        BB(0) |= 0x80u;
        air = ((uint32_t)len + 11u) * 4u;
    }
    else
    {
        BB(0) &= ~0x80u;
        air = ((uint32_t)len + 10u) * 8u;
    }
    uint32_t ie = LL(3);
    LL(3) = ie & 0xFFFDFFFFu;
    FENCE_I();
    LL(2) = 0x20000u;
    g_wch.wd = 0x80;
    LL(25) = (air + 158u) * 2u;
    LL(3) = ie;
}

/* BLE_SetPHYRxMode (param3 = 0) */
__HIGH_CODE
void wch_set_phy_rx(uint8_t phy2m, uint8_t maxlen)
{
    uint32_t r;
    if(phy2m)
    {
        r = ((uint32_t)maxlen + 5u) * 8u;
        BB(0) |= 0x80u;
        BB(6)  = (BB(6) & 0xFFFFFC00u) | 0x13Au;
        *(volatile uint8_t *)(WCH_BB_BASE + 0x13u) = 0x78;
    }
    else
    {
        r = ((uint32_t)maxlen + 5u) * 16u;
        BB(0) &= ~0x80u;
        BB(6)  = (BB(6) & 0xFFFFFC00u) | 0x132u;
        *(volatile uint8_t *)(WCH_BB_BASE + 0x13u) = 0x7F;
    }
    g_wch_sync_reload = r + 60u;
}

/* Loads the LL25 watchdog with its interrupt masked, as every caller in the library does */
__HIGH_CODE
void wch_wd_load(uint32_t ticks)
{
    uint32_t ie = LL(3);
    LL(3) = ie & 0xFFFDFFFFu;
    FENCE_I();
    LL(2) = 0x20000u;
    g_wch.wd = 0x80;
    LL(25) = ticks;
    LL(3) = ie;
}

/* ---- connection event ---- */

/*
 * ll_slave_process, state 0xD0: opens the receiver for the central's first packet, at the moment of
 * the call. LL25 ends the window after win_ticks; at the sync the BB interrupt reloads it for the
 * rest of the packet (g_wch_sync_reload).
 */
__HIGH_CODE
void wch_slave_rx_start(uint8_t chan, uint32_t aa, uint32_t crcinit, uint8_t txpwr,
                        uint8_t maxlen, uint32_t win_ticks, const wch_aes_pkt_t *aes,
                        uint8_t phy2m)
{
    if(LL(0) & 3u)                              /* stop a running RX or TX */
    {
        LL(20) &= 0xFFFFF8FFu;
        LL(0)  |= 8u;
        if(LL(0) & 8u)
            NOP4();
    }
    if(aes)
        wch_aes_pkt(aes, 1);
    wch_set_txpower(txpwr);
    BB(2)  = aa;
    BB(1)  = crcinit;
    LL(1) |= 1u;                                /* auto mode */
    g_wch.b2 = 0;
    wch_set_phy_rx(phy2m, maxlen);
    wch_wd_load(win_ticks);
    RF(11) &= ~2u;
    BB(0)  = (BB(0) & ~0x7Fu) | (chan & 0x7Fu);
    BB(0) &= ~0x300u;
    BB(0)  = (BB(0) & ~0x300u) | 0x200u;
    RF(2) |= 0x330000u;
    LL(20) = aes ? LL20_RX_ENC : LL20_RX;
    g_wch.sync = 0;
    g_wch.b0 = 0;
    LL(0)  = 1;
}

/* ---- AES (aes.o) ---- */

/* AES_DevPktEnc / AES_DevPktDec. AES0 bit 6 (loaded) is set last. */
__HIGH_CODE
void wch_aes_pkt(const wch_aes_pkt_t *k, int dec)
{
    LL(20) |= 0x80u;
    NOP4();
    AESR(0)  = (k->dir << 5) | 0x80u;
    AESR(4)  = k->ctr_lo;
    AESR(5)  = k->ctr_hi;
    AESR(6)  = k->skd[0];
    AESR(7)  = k->skd[1];
    AESR(8)  = k->skd[2];
    AESR(9)  = k->skd[3];
    AESR(10) = k->ltk[0];
    AESR(11) = k->ltk[1];
    AESR(12) = k->ltk[2];
    AESR(13) = k->ltk[3];
    AESR(2)  = k->iv[0];
    AESR(3)  = k->iv[1];
    AESR(0) |= 0x40u;
    if(dec)
    {
        g_wch.aes_cap = 0x80;
        g_wch.aes0_dec = (uint8_t)((k->dir << 5) | 0x80u);
        g_wch.t_dec_load = wch_now();
    }
}

/*
 * AES_DevAESEnc. The library loads its byte arguments as little-endian words; here the caller
 * (ble_hw.c) does that. In flash: no caller is time-critical.
 */
int wch_aes_ecb_enc(const uint32_t key[4], const uint32_t in[4], uint32_t out[4])
{
    uint32_t n;

    LL(20) = 0x80u;
    wch_status_clear();
    AESR(0)  = 0;
    AESR(10) = key[0];
    AESR(11) = key[1];
    AESR(12) = key[2];
    AESR(13) = key[3];
    AESR(6)  = in[0];
    AESR(7)  = in[1];
    AESR(8)  = in[2];
    AESR(9)  = in[3];
    AESR(1) &= ~2u;
    AESR(1) |= 1u;
    AESR(0) |= 1u;
    /*
     * WCH polls bit 0, and its BB interrupt clears bits 1 and 0 when the block is done. The caller
     * has the interrupts off, so the loop does that itself, and it gives up after a bound.
     */
    for(n = 0; AESR(1) & 1u; n++)
    {
        if((AESR(1) >> 1) & 1u)
        {
            AESR(1) &= ~2u;
            AESR(1) &= ~1u;
        }
        if(n > 10000u)
            return -1;
    }
    out[0] = AESR(6);
    out[1] = AESR(7);
    out[2] = AESR(8);
    out[3] = AESR(9);
    return 0;
}

/* ---- interrupts ---- */

/* LLE_IRQSubHandler, plus time stamps. Called by LLE_IRQHandler (ble_phy.c). */
__HIGH_CODE
uint32_t wch_lle_irq_common(void)
{
    uint32_t now = wch_now();
    uint32_t seen = LL(2);
    WCH_DIAG(g_wch.status_or |= seen);

    if((LL(3) & (1u << 18)) && (LL(2) & (1u << 18)))
    {
        LL(26) = 0xFFFFFFFFu;
        WCH_DIAG(g_wch.n_ll26wrap++);
        LL(2) = 0x40000u;
    }
    if(LL(2) & 8u)
    {
        g_wch.b3 |= 1;
        g_wch.wd = 0x80;
        g_wch.t_b3 = now;
        LL(2) = 8u;
    }
    if(LL(2) & 1u)
    {
        g_wch.b0 |= 1;
        g_wch.t_b0 = now;
        LL(2) = 1u;
    }
    if((LL(2) & 4u) || (LL(2) & 2u))
    {
        g_wch.sync = 0;
        if(!(LL(2) & 4u))
        {
            g_wch.b1 |= 1;
            g_wch.t_b1 = now;
            LL(2) = 2u;
        }
        else
        {
            g_wch.b2 |= 1;
            g_wch.t_b2 = now;
            LL(2) = 4u;
        }
        BB(11) = (BB(11) & ~3u) | 1u;
    }
    if(LL(2) & 0x10000u)
        LL(2) = 0x10000u;
    if(LL(2) & 0x20000u)
    {
        if(g_wch.wd & 0x80)
            g_wch.wd = 1;
        WCH_DIAG(g_wch.n_tmr0++);
        LL(2) = 0x20000u;
    }
    if(LL(2) & 0x80000u)
        LL(2) = 0x80000u;
    if(LL(2) & 0x100000u)
    {
        seen |= 0x100000u;
        LL(2) = 0x100000u;
    }
    return seen;
}

/* BB_IRQLibHandler */
__HIGH_CODE __INTERRUPT_DIRECT     /* VTF slot 3: entered directly, not through freertos_irq_entry */
void BB_IRQHandler(void)
{

    if((BB(14) >> 6) & 1u)                  /* access address matched */
    {
        BB(14) = 0x60;
        if(g_wch.aes_cap == 0x80)           /* AES_DevPktDec ran for this RX */
        {
            uint8_t a0 = (uint8_t)AESR(0);

            /*
             * WCH: aes_cap = AES0 & 0x40, "loaded" (wch_aes_pkt sets bit 6 last). This handler can
             * run a few us late, because a context switch turns every interrupt off; by then the
             * engine has started on the packet and cleared bit 6 (AES0: 0xE0 on time, 0xA1 or 0xA0
             * late). A late sample counts as loaded if AES0 still holds the mode bits of the last
             * decryptor load (0x80, and the direction in bit 5). wch_rx_mic_ok() takes the verdict
             * on the MIC from the engine's status byte and refuses only 0x80 (no sample).
             */
            if(a0 & 0x40u)
            {
                g_wch.aes_cap = 0x40u;
            }
            else if((a0 & 0xA0u) == g_wch.aes0_dec)
            {
                g_wch.aes_cap = 0x40u;
                g_wch.aes_late++;
            }
            else
            {
                g_wch.aes_cap = 0x00u;
            }
            g_wch.aes0_sample = a0;
            g_wch.t_dec_sample = g_wch.t_dec_load;
        }
        g_wch.t_sync = wch_now();
        WCH_DIAG(g_wch.n_sync++);
        if(!(g_wch.wd & 0x40))
        {
            g_wch.sync = 1;
            LL(2) = 0x20000u;
            g_wch.wd = 0xC0;
            LL(25) = g_wch_sync_reload;
        }
    }
    if((BB(14) >> 4) & 1u)                  /* RX aborted (assumed meaning) */
    {
        BB(14) |= 0x10u;
        LL(25) = 0;
        g_wch.wd = 1;
        WCH_DIAG(g_wch.n_bbabort++);
    }
    if((AESR(1) >> 1) & 1u)                 /* ECB block done */
    {
        AESR(1) &= ~2u;
        AESR(1) &= ~1u;
    }
}
