/*
 * ble_phy.c: NimBLE PHY driver for the CH592 radio, on the register sequences of radio_wch.c, which
 * are based on WCH's binary BLE library and on iSLER.h from ch32fun (radio_wch.h).
 * Supported: advertising (scheduled TX, the request's RX, the answer), the peripheral's connection
 * event, LE encryption, the 1M and 2M PHY, PDUs with up to 251 bytes of payload.
 * Not supported: ble_phy_rx() (scanning, initiating), BLE_PHY_TRANSITION_TX_TX, the Coded PHY.
 *
 * The LLE and the RTC (scheduler) interrupt share one priority, so they never preempt each other;
 * the controller relies on that. The BB interrupt is above both: it takes the packet's sync time
 * and reloads the LLE's watchdog (radio_wch.c).
 */
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "syscfg/syscfg.h"
#include "os/os.h"
#include "os/os_cputime.h"
#include "nimble/ble.h"
#include "controller/ble_phy.h"
#include "controller/ble_ll.h"
#include "controller/ble_hw.h"
#include "controller/ble_ll_conn.h"
#include "radio_wch.h"
#include "ble_phy_ch592.h"
#include "ch592_place.h"
#include "ch592_port.h"

/*
 * Packet chains
 *   Every operation runs in the LLE's auto mode (LL1 bit 0): after a packet the hardware turns to
 *   the other direction by itself, at T_IFS.
 *     TX first, LL0 = 2 (advertising):       TX done = LL2 bit 3, RX done = LL2 bit 1
 *     RX first, LL0 = 1 (connection event):  RX done = LL2 bit 2, TX done = LL2 bit 0
 *   Where no turn is wanted (BLE_PHY_TRANSITION_NONE, no answer), the radio is shut down at once.
 *   There is no "header received" event, so ble_ll_rx_start() and ble_ll_rx_end() are both called
 *   at RX done. The LL answers with ble_phy_tx() from inside ble_ll_rx_end(). This only fills the
 *   buffer and arms the TX, without a write to LL0; it must be done ~126 us after the RX-done
 *   interrupt at the latest.
 *
 * Timed start ("first preamble bit at RTC tick T + rem_us")
 *   The RTC is too coarse (30.5 us), and the LLE's timers (2 MHz) and SysTick (core clock) are not
 *   related to it. phy_set_start_time():
 *     1. waits for the next RTC tick edge and samples SysTick there,
 *     2. converts the remaining time to a SysTick target,
 *     3. sets the LLE timer LL28 to interrupt PHY_START_WAKE_LEAD_US before the target.
 *   The LL28 interrupt prepares the radio, spins on SysTick until the target (TX:
 *   PHY_TX_LATENCY_US before it) and writes LL0.
 */

#ifndef PHY_START_WAKE_LEAD_US
#if CH592_RAM_TIERS >= 3
/*
 * From the LL28 interrupt to the start, with phy_start_isr() in flash: ~10 us until it runs, 5-6 us
 * up to the settle write, 40 us synthesizer settle, PHY_TX_LATENCY_US; ~5 us are left for the
 * precise wait.
 */
#define PHY_START_WAKE_LEAD_US  65
#else
#define PHY_START_WAKE_LEAD_US  50      /* phy_start_isr() in RAM: setup + 40 us settle */
#endif
#endif
#ifndef PHY_TX_LATENCY_US
#define PHY_TX_LATENCY_US       4       /* LL0 = 2 -> first preamble bit; estimated */
#endif
#define PHY_MIN_LEAD_US         (PHY_START_WAKE_LEAD_US + 10)   /* a closer start is refused */
#ifndef PHY_RX_SYNC_DELAY_US
/*
 * End of the access address on air -> BB interrupt. Not measured: every RX timestamp, and with it
 * the connection's anchor, is late by the real delay.
 */
#define PHY_RX_SYNC_DELAY_US    0
#endif
#define PHY_RX_MAXLEN           0x25    /* advertising, as WCH: BLE_SetPHYRxMode(0, 37) */
/*
 * Connection events, as WCH: BLE_SetPHYRxMode(phy, max RX octets + 4). It sets the watchdog's
 * reload at the sync (the time for the rest of the packet); the hardware has no length limit.
 */
#define PHY_CONN_MAXLEN         (MYNEWT_VAL(BLE_LL_MAX_PKT_SIZE) + 4)
_Static_assert(PHY_CONN_MAXLEN <= 255, "BLE_SetPHYRxMode takes an 8-bit length");
#ifndef PHY_RX_EARLY_US
/*
 * The receiver is switched on (LL0 = 1) this long before the time NimBLE asks for. It catches no
 * preamble that starts less than ~72 us after LL0 = 1. NimBLE's earliest legal packet (the central
 * early by the full window widening) starts at the requested time, so at least 72 is needed; 100
 * leaves ~28 us. phy_set_start_time() shortens it when the scheduler runs late.
 */
#define PHY_RX_EARLY_US         100
#endif
/*
 * WCH's receive window is (window + 73 + 2 * widening) us on 1M, + 53 on 2M (ll_slave_process,
 * state 0xD0). NimBLE's wfr_usecs already holds the window and 2 * widening.
 */
#define PHY_RX_WIN_EXTRA_US     73
#define PHY_RX_WIN_2M_LESS_US   20
/* Preamble + access address on air: 1M (1 + 4) bytes of 8 us, 2M (2 + 4) bytes of 4 us. */
#define PHY_SYNC_WORD_US(phy2m) ((phy2m) ? 24u : 40u)

#define LLE_IRQ_PRIO            0x80    /* the same as the RTC's (hal_timer.c) */
#define BB_IRQ_PRIO             0x00    /* above FreeRTOS's mask: the handler must not call FreeRTOS */

#define PHY_BUF_BYTES           0x110   /* the size of WCH's radio buffers */
/*
 * An answer to a decrypted PDU with a payload is armed no earlier than this after RX done (WCH's
 * code has no such limit). Of the answers armed at 48-59 us, ~0.17 % are never sent (TX watchdog;
 * the central retransmits); from 60 us on, none is lost. Encrypted answers are ready after 60 us
 * anyway; empty ones wait ~14 us longer.
 */
#define PHY_ARM_AFTER_DECRYPT_US 64

static uint32_t s_txbuf[PHY_BUF_BYTES / 4];
static uint32_t s_rxbuf[PHY_BUF_BYTES / 4];

struct phy_state {
    uint8_t  state;                 /* BLE_PHY_STATE_* */
    uint8_t  wfr;                   /* waiting for a packet, the window's watchdog runs */
    uint8_t  chan;
    uint8_t  transition;            /* BLE_PHY_TRANSITION_* after the current TX */
    uint8_t  auto_mode;             /* LL1 bit 0 is used; not read */
    uint8_t  tx_len;                /* payload length of the PDU in s_txbuf */
    uint8_t  tx_ready;              /* PDU in s_txbuf for the pending start */
    uint8_t  start_pending;         /* LL28 is set for a timed start */
    uint8_t  tx_phy_mode, rx_phy_mode;  /* BLE_PHY_MODE_* */
    uint8_t  tx_2m, rx_2m;          /* the same as WCH's phy argument: 1 = 2M */
    int8_t   txpwr_dbm;
    uint8_t  txpwr_code;            /* WCH's code for it (s_pwr) */
    uint32_t access_addr;
    uint32_t crcinit;
    uint32_t start_systick;         /* SysTick of the pending start: TX first bit, RX LL0 = 1 */
    ble_phy_tx_end_func txend_cb;
    void    *txend_arg;

    /* RX, and the answer to it */
    uint8_t  rx_started;            /* inside ble_ll_rx_end() */
    uint8_t  rsp_ok;                /* ble_ll_rx_start() > 0: the LL may answer at T_IFS */
    uint8_t  rsp;                   /* the current TX is such an answer */
    uint8_t  rx_len;                /* payload length of the last received PDU */
    uint32_t t_rsp_in, t_rsp_cb;    /* unused */
    uint32_t anc_rtc, anc_st;       /* an RTC tick edge and SysTick there (phy_set_start_time) */
    uint32_t t_txend;               /* SysTick at the last TX done; not read */
    uint32_t t_rxend;               /* SysTick at RX done (interrupt entry) */
    struct ble_mbuf_hdr rxhdr;

    /* RX-first chain (connection event) */
    uint8_t  rx_first;              /* the current chain started with LL0 = 1 */
    uint8_t  start_rx;              /* the pending timed start is an RX */
    uint8_t  rxw_first;             /* waiting for the event's first packet */
    uint8_t  ev_pkts;               /* packets received in this event; not read */
    uint32_t wfr_usecs;             /* ble_phy_wfr_enable(RX): window from "receiver on" */
    uint32_t t_rxon;                /* SysTick at LL0 = 1 */
    uint32_t win_us;                /* length of the window opened there */
    uint32_t t_rxon_prev;           /* unused */
    uint8_t  cd_slot;               /* unused */
    uint8_t  cd_have_prev;          /* unused */

    /* LE encryption */
    uint8_t  enc_on;                /* ble_phy_encrypt_enable() .. _disable() */
    uint8_t  rx_dec;                /* the current RX goes through the decryptor */
    uint8_t  tx_enc;                /* the current TX goes through the encryptor */
};

/*
 * NimBLE's LL reads received advertising PDUs (at most 2 + 37 bytes) and control PDUs as one flat
 * buffer, from the first mbuf of the chain that ble_phy_rxpdu_copy() fills. If the tail lands in a
 * second mbuf, the LL reads beyond the first one: a CONNECT_IND then has wrong parameters.
 */
#define PHY_FIRST_MBUF_ROOM (MYNEWT_VAL(MSYS_1_BLOCK_SIZE) - (int)sizeof(struct os_mbuf) - \
                             (int)sizeof(struct os_mbuf_pkthdr) - (int)sizeof(struct ble_mbuf_hdr) - 4)
_Static_assert(PHY_FIRST_MBUF_ROOM >= 2 + 37,
               "MSYS_1_BLOCK_SIZE too small: received PDUs must fit in one mbuf");
/* Data PDUs may span several mbufs. Control PDUs have at most 27 bytes (no ISO, no PAST). */
_Static_assert(PHY_FIRST_MBUF_ROOM >= 2 + 27,
               "MSYS_1_BLOCK_SIZE too small for a control PDU");
#if MYNEWT_VAL(BLE_ISO) || MYNEWT_VAL(BLE_LL_CFG_FEAT_LL_PERIODIC_ADV_SYNC_TRANSFER)
#error "longer control PDUs (BLE_LL_CTRL_MAX_PDU_LEN): check PHY_FIRST_MBUF_ROOM"
#endif

static struct phy_state g_phy;
static wch_aes_pkt_t s_aes;         /* the packet engine's key material, counter, direction */

/* controller/ble_phy.h declares it only with the 2M or Coded PHY; ble_phy_init() always calls it. */
void ble_phy_mode_set(uint8_t tx_phy_mode, uint8_t rx_phy_mode);

/* STAT() and CD_INC() are empty statistics hooks. */
#define STAT(x)         ((void)0)
#define CD_INC(x)       ((void)0)
#define RX_EARLY_US     ((uint32_t)PHY_RX_EARLY_US)
#define RX_EXTRA_US     ((uint32_t)PHY_RX_WIN_EXTRA_US)

/* For a function that must stay in flash: GCC may not inline it into a caller in RAM. */
#define PHY_FLASH_CODE __attribute__((noinline))

/*
 * Placement (ch592_place.h, CH592_RAM_TIERS):
 *   RAM always   LLE_IRQHandler, phy_rx_end_isr and its checks, phy_tx_response, phy_tx_go,
 *                ble_phy_disable, phy_systick_to_cputime: the RX -> TX arm path and the TX start
 *   CH592_T1_FN  phy_wfr_timeout_isr, phy_tx_wd_isr (the window or the TX is over), the
 *                encryption setters (called from NimBLE's flash code)
 *   CH592_T2_FN  phy_start_isr, phy_rx_first_start: they end in a wait on the start time
 *   CH592_T3_FN  phy_tx_end_isr. Its deadline is the load for the event's next RX
 *                (wch_slave_rx_again): on an encrypted link under 124 us after the TX-done
 *                interrupt. It takes 12-13 us from RAM, an estimated 6-10 us more from flash.
 */

static inline uint32_t
cycles_per_us(void)
{
    return SystemCoreClock / 1000000u;
}

/* ---- TX power ---- */

/* WCH's TX power codes (LL_TX_POWEER_* in CH59xBLE_LIB.h), ascending */
static const struct { int8_t dbm; uint8_t code; } s_pwr[] = {
    {-20, 0x01}, {-15, 0x03}, {-10, 0x05}, {-8, 0x07}, {-5, 0x0B}, {-3, 0x0F},
    {-1, 0x13}, {0, 0x15}, {1, 0x1B}, {2, 0x23}, {3, 0x2B}, {4, 0x3B},
};

int
ble_phy_tx_power_round(int dbm)
{
    int i;

    if (dbm <= s_pwr[0].dbm) {
        return s_pwr[0].dbm;
    }
    for (i = (int)(sizeof(s_pwr) / sizeof(s_pwr[0])) - 1; i >= 0; i--) {
        if (s_pwr[i].dbm <= dbm) {
            return s_pwr[i].dbm;
        }
    }
    return s_pwr[0].dbm;
}

int
ble_phy_tx_power_set(int dbm)
{
    int i;

    dbm = ble_phy_tx_power_round(dbm);
    for (i = 0; i < (int)(sizeof(s_pwr) / sizeof(s_pwr[0])); i++) {
        if (s_pwr[i].dbm == dbm) {
            g_phy.txpwr_code = s_pwr[i].code;
        }
    }
    g_phy.txpwr_dbm = (int8_t)dbm;
    return 0;
}

int
ble_phy_tx_power_get(void)
{
    return g_phy.txpwr_dbm;
}

/* ---- initialisation, channel, PHY mode ---- */

/*
 * WCH's BLE_RegInit: the registers of the LLE, the RF and the BB, then the tuning of TX, RX filter
 * and RX ADC. Runs at boot (ble_phy_init) and periodically (ch592_port_cal), only with the radio
 * idle. Busy-waits, with both radio interrupts off.
 */
void
ble_phy_ch592_calibrate(void)
{
    PFIC_DisableIRQ(BLEL_IRQn);
    PFIC_DisableIRQ(BLEB_IRQn);

    wch_radio_init(g_phy.txpwr_code, (uint32_t)s_rxbuf);

    PFIC->IPRIOR[BLEB_IRQn] = BB_IRQ_PRIO;
    PFIC->IPRIOR[BLEL_IRQn] = LLE_IRQ_PRIO;
    wch_irq_enable();
}

int
ble_phy_init(void)
{
    memset(&g_phy, 0, sizeof(g_phy));
    ble_phy_mode_set(BLE_PHY_MODE_1M, BLE_PHY_MODE_1M);
    ble_phy_tx_power_set(0);
    ble_phy_ch592_calibrate();
    return 0;
}

int
ble_phy_setchan(uint8_t chan, uint32_t access_addr, uint32_t crcinit)
{
    if (chan >= BLE_PHY_NUM_CHANS) {
        return BLE_PHY_ERR_INV_PARAM;
    }
    g_phy.chan = chan;
    g_phy.access_addr = access_addr;
    g_phy.crcinit = crcinit;
    return 0;
}

uint8_t
ble_phy_chan_get(void)
{
    return g_phy.chan;
}

uint32_t
ble_phy_access_addr_get(void)
{
    return g_phy.access_addr;
}

/*
 * With the 2M PHY built in, NimBLE calls it before every advertising and connection event. It never
 * asks for Coded, which is not in the feature set.
 */
void
ble_phy_mode_set(uint8_t tx_phy_mode, uint8_t rx_phy_mode)
{
    g_phy.tx_phy_mode = tx_phy_mode;
    g_phy.rx_phy_mode = rx_phy_mode;
    g_phy.tx_2m = tx_phy_mode == BLE_PHY_MODE_2M;
    g_phy.rx_2m = rx_phy_mode == BLE_PHY_MODE_2M;
}

void
ble_phy_set_txend_cb(ble_phy_tx_end_func txend_cb, void *arg)
{
    g_phy.txend_cb = txend_cb;
    g_phy.txend_arg = arg;
}

/* ---- stop ---- */

__HIGH_CODE void
ble_phy_disable(void)
{
    uint32_t sr = ble_npl_hw_enter_critical();

    g_phy.start_pending = 0;
    g_phy.tx_ready = 0;
    g_phy.wfr = 0;
    g_phy.rsp_ok = 0;
    g_phy.rsp = 0;
    g_phy.rx_started = 0;
    g_phy.rx_first = 0;
    g_phy.start_rx = 0;
    g_phy.rxw_first = 0;
    wch_hw_shut();
    g_wch.b0 = g_wch.b1 = g_wch.b2 = g_wch.b3 = 0;
    g_wch.wd = 0;
    g_phy.state = BLE_PHY_STATE_IDLE;

    ble_npl_hw_exit_critical(sr);
}

/* ---- timed start ---- */

/*
 * Sets LL28 for a start at cputime + rem_us. early_us (RX only): start this much before it, or as
 * much of it as there is time for. Returns 0, or -1 when the time is past or too close.
 * Call with interrupts off. Waits for the next RTC tick edge, up to 31 us; if the RTC has stopped,
 * ch592_port_lf_stopped() resets the chip.
 */
PHY_FLASH_CODE static int
phy_set_start_time(uint32_t cputime, uint8_t rem_us, uint32_t early_us)
{
    uint32_t t0, t1, st, s = wch_now();
    int32_t dticks;
    uint32_t delta_us;

    /* 1. an RTC tick edge, and SysTick there */
    t0 = os_cputime_get32();
    do {
        t1 = os_cputime_get32();
        st = wch_now();
        if (st - s > CH592_PORT_LF_STOP_CYCLES) {
            ch592_port_lf_stopped();
        }
    } while (t1 == t0);

    /* 2. the time from that edge to the start */
    dticks = (int32_t)(cputime - t1);
    if (dticks < 0) {
        STAT(rej_past);
        return -1;
    }
    if (dticks > 32768) {
        STAT(rej_far);
        return -1;
    }
    delta_us = os_cputime_ticks_to_usecs((uint32_t)dticks) + rem_us;
    if (delta_us < PHY_MIN_LEAD_US) {
        STAT(rej_close);
        return -1;
    }
    if (delta_us - PHY_MIN_LEAD_US < early_us) {
        early_us = delta_us - PHY_MIN_LEAD_US;
    }
    delta_us -= early_us;
    g_phy.start_systick = st + delta_us * cycles_per_us();
    g_phy.anc_rtc = t1;
    g_phy.anc_st = st;

    /* 3. the wake-up: LLE timer LL28 (2 MHz, LL2 bit 20) */
    g_phy.start_pending = 1;
    LL(2) = 0x100000u;
    LL(28) = (delta_us - PHY_START_WAKE_LEAD_US) * 2u;
    return 0;
}

int
ble_phy_tx_set_start_time(uint32_t cputime, uint8_t rem_usecs)
{
    int rc;
    uint32_t sr = ble_npl_hw_enter_critical();

    STAT(set_start_calls);
    if (g_phy.state != BLE_PHY_STATE_IDLE) {
        wch_hw_shut();
        g_phy.state = BLE_PHY_STATE_IDLE;
        g_phy.wfr = 0;
    }
    g_phy.tx_ready = 0;
    g_phy.start_rx = 0;
    rc = phy_set_start_time(cputime, rem_usecs, 0);
    ble_npl_hw_exit_critical(sr);

    if (rc) {
        STAT(tx_late);
        ble_phy_disable();
        return BLE_PHY_ERR_TX_LATE;
    }
    return 0;
}

/*
 * Receiver on at cputime + rem_usecs, for a connection event. The channel is already set;
 * ble_phy_wfr_enable(RX) follows with the length of the window.
 */
int
ble_phy_rx_set_start_time(uint32_t cputime, uint8_t rem_usecs)
{
    int rc;
    uint32_t sr = ble_npl_hw_enter_critical();

    STAT(rxw_calls);
    CD_INC(CD.calls);
    if (g_phy.state != BLE_PHY_STATE_IDLE) {
        wch_hw_shut();
        g_phy.state = BLE_PHY_STATE_IDLE;
        g_phy.wfr = 0;
    }
    g_phy.tx_ready = 0;
    g_phy.wfr_usecs = 0;
    rc = phy_set_start_time(cputime, rem_usecs, RX_EARLY_US);
    if (!rc) {
        g_phy.start_rx = 1;
    }
    ble_npl_hw_exit_critical(sr);

    if (rc) {
        /*
         * NimBLE's nrf5x PHY starts the RX anyway. The peripheral ends the event on any error, so
         * nothing is started here.
         */
        STAT(rxw_late);
        CD_INC(CD.late);
        ble_phy_disable();
        return BLE_PHY_ERR_RX_LATE;
    }
    return 0;
}

int
ble_phy_rx(void)
{
    STAT(rx_unsupported);
    return BLE_PHY_ERR_RADIO_STATE;     /* immediate RX (scanning): not supported */
}

void
ble_phy_restart_rx(void)
{
}

/* ---- TX ---- */

/*
 * The answer to a received packet: fills the TX buffer and arms the TX. The hardware is already
 * turning round and sends it at T_IFS; LL0 is not written. noinline: it must stay a function in RAM
 * when ble_phy_tx() (flash) calls it.
 */
__HIGH_CODE __attribute__((noinline)) static int
phy_tx_response(ble_phy_tx_pducb_t pducb, void *pducb_arg, uint8_t end_trans)
{
    uint8_t *buf = (uint8_t *)s_txbuf;
    uint8_t hdr = 0;
    uint8_t len;

    if (!g_phy.rsp_ok || end_trans == BLE_PHY_TRANSITION_TX_TX) {
        STAT(tx_bad_state);
        ble_phy_disable();
        return BLE_PHY_ERR_RADIO_STATE;
    }

    len = pducb(&buf[2], pducb_arg, &hdr);
    buf[0] = hdr;
    buf[1] = len;
    g_phy.tx_len = len;
    g_phy.transition = end_trans;

    if (g_phy.rx_first) {
        /* connection event (ll_slave_process 0xD1) */
        if (g_phy.rx_dec && g_phy.rx_len) {
            uint32_t until = g_phy.t_rxend + PHY_ARM_AFTER_DECRYPT_US * cycles_per_us();

            while ((int32_t)(wch_now() - until) < 0) {
            }
        }
        /* only a PDU with a payload is encrypted, as in WCH's code */
        g_phy.tx_enc = g_phy.enc_on && len;
        wch_slave_tx_arm((uint32_t)s_txbuf, len, g_phy.tx_enc ? &s_aes : NULL, g_phy.tx_2m);
    } else {
        /* advertising (ll_advertise_legacy_rx) */
        wch_set_phy_tx(g_phy.tx_2m, len);   /* TX watchdog: airtime + 158 us */
        wch_tx_arm();
    }

    g_phy.rsp_ok = 0;
    g_phy.rsp = 1;
    g_phy.state = BLE_PHY_STATE_TX;
    return 0;
}

/* In flash: only the answer is time-critical, and that is phy_tx_response() (RAM). */
int
ble_phy_tx(ble_phy_tx_pducb_t pducb, void *pducb_arg, uint8_t end_trans)
{
    uint8_t *buf = (uint8_t *)s_txbuf;
    uint8_t hdr = 0;
    uint8_t len;

    if (g_phy.state == BLE_PHY_STATE_RX && g_phy.rx_started) {
        /* called from inside ble_ll_rx_end(): an answer at T_IFS */
        return phy_tx_response(pducb, pducb_arg, end_trans);
    }

    if (!g_phy.start_pending || g_phy.state != BLE_PHY_STATE_IDLE) {
        /* any other TX must be a scheduled one */
        STAT(tx_bad_state);
        ble_phy_disable();
        return BLE_PHY_ERR_RADIO_STATE;
    }
    if (end_trans == BLE_PHY_TRANSITION_TX_TX) {
        STAT(tx_bad_state);
        ble_phy_disable();
        return BLE_PHY_ERR_RADIO_STATE;
    }

    /* the layout the LLE's DMA expects: [header][length][payload] */
    len = pducb(&buf[2], pducb_arg, &hdr);
    buf[0] = hdr;
    buf[1] = len;

    g_phy.tx_len = len;
    g_phy.transition = end_trans;
    g_phy.tx_ready = 1;
    return 0;
}

/* empty statistics hooks of the receive window */
static inline void cdiag_open(uint32_t cpu) { (void)cpu; }
static inline void cdiag_hit(uint32_t sync_us) { (void)sync_us; }
static inline void cdiag_timeout(void) { }

/*
 * LL28 expired for a timed RX: opens the receive window at the planned time (ll_slave_process,
 * state 0xD0). WCH starts right at the LL28 expiry; here a spin on SysTick sets the time. LL0 = 1
 * follows the spin by the run time of wch_slave_rx_start() (RAM), which PHY_RX_EARLY_US covers.
 */
CH592_T2_FN static void
phy_rx_first_start(void)
{
    uint32_t cpu = cycles_per_us();
    uint32_t now, win_us;

    win_us = RX_EARLY_US + g_phy.wfr_usecs + RX_EXTRA_US;
    if (g_phy.rx_2m) {
        win_us -= PHY_RX_WIN_2M_LESS_US;        /* + 53 instead of + 73 */
    }

    g_phy.rx_first = 1;
    g_phy.rxw_first = 1;
    g_phy.ev_pkts = 0;
    g_phy.auto_mode = 1;
    g_phy.transition = BLE_PHY_TRANSITION_NONE;
    g_wch.b0 = g_wch.b1 = g_wch.b2 = g_wch.b3 = 0;

    now = wch_now();
    while ((int32_t)(now - g_phy.start_systick) < 0) {
        now = wch_now();
    }
    g_phy.rx_dec = g_phy.enc_on;
    wch_slave_rx_start(g_phy.chan, g_phy.access_addr, g_phy.crcinit, g_phy.txpwr_code,
                       PHY_CONN_MAXLEN, win_us * 2u, g_phy.rx_dec ? &s_aes : NULL, g_phy.rx_2m);
    g_phy.t_rxon = wch_now();
    g_phy.win_us = win_us;
    g_phy.state = BLE_PHY_STATE_RX;
    g_phy.wfr = 1;

    STAT(rxw_started);
    cdiag_open(cpu);
}

/*
 * The exact TX start: waits for the SysTick target, then ll_tx_wait_finish(0). In RAM, because
 * LL0 = 2 must follow the set of BB0 bit 23 (START_TX) at once: a gap between them garbles the
 * packet. Returns SysTick at the end of the wait.
 */
__HIGH_CODE __attribute__((noinline)) static uint32_t
phy_tx_go(uint32_t target)
{
    uint32_t now = wch_now();

    while ((int32_t)(now - target) < 0) {
        now = wch_now();
    }
    wch_set_phy_tx(g_phy.tx_2m, g_phy.tx_len);  /* also loads the TX watchdog */
    BB(0)  |= 0x800000u;
    BB(11) &= ~3u;
    g_wch.sync = 0;
    LL(0) = 2;
    return now;
}

/*
 * LL28 expired: starts the timed RX, or runs WCH's TX prologue (ll_advertise_tx) and starts the TX
 * at the exact time. It may run from flash: the wait on the start time absorbs the slower code.
 */
CH592_T2_FN static void
phy_start_isr(void)
{
    uint32_t cpu = cycles_per_us();
    uint32_t target, now;

    if (!g_phy.start_pending) {
        return;
    }
    STAT(start_fired);
    g_phy.start_pending = 0;
    if (g_phy.start_rx) {
        g_phy.start_rx = 0;
        phy_rx_first_start();
        return;
    }
    g_phy.rx_first = 0;
    if (!g_phy.tx_ready) {
        STAT(start_no_pdu);
        ble_phy_disable();
        if (g_phy.txend_cb) {
            g_phy.txend_cb(g_phy.txend_arg);
        }
        return;
    }
    g_phy.tx_ready = 0;
    g_phy.auto_mode = 1;

    /* ll_advertise_tx, the same register order */
    wch_status_clear();
    LL(25) = 0x50;                              /* 40 us synthesizer settle */
    BB(11) = (BB(11) & ~3u) | 1u;
    BB(0) &= ~0x300u;
    BB(0)  = (BB(0) & ~0x300u) | 0x200u;
    RF(2) |= 0x330000u;
    LL(20) = LL20_TX;
    RF(11) &= ~2u;
    BB(0)  = (BB(0) & ~0x7Fu) | (g_phy.chan & 0x7Fu);
    LL(1) |= 1u;                                /* auto mode */
    wch_set_txpower(g_phy.txpwr_code);
    BB(2) = g_phy.access_addr;
    BB(1) = g_phy.crcinit;
    g_wch.b0 = g_wch.b1 = g_wch.b2 = g_wch.b3 = 0;
    g_wch.wd = 0;
    LL(30) = (uint32_t)s_txbuf;
    while (LL(25) != 0) {
    }

    target = g_phy.start_systick - PHY_TX_LATENCY_US * cpu;
    now = phy_tx_go(target);
    g_phy.state = BLE_PHY_STATE_TX;

    STAT(tx_started);
    (void)now;
}

/* TX done; also the end of a TX whose watchdog expired (phy_tx_wd_isr). */
CH592_T3_FN static void
phy_tx_end_isr(void)
{
    uint8_t transition = g_phy.transition;

    STAT(tx_done);
    if (g_phy.rx_first) {
        if (g_phy.rsp) {
            g_phy.rsp = 0;
        }
        g_phy.t_txend = g_wch.t_b0;
        if (transition == BLE_PHY_TRANSITION_TX_RX) {
            /*
             * The event goes on: the hardware re-enters RX at T_IFS (ll_slave_process, state 0xD2).
             * NimBLE's TX-end callback comes first: on an encrypted link it sets the packet counter
             * for that RX, or switches the decryption on or off (ble_ll_conn_continue_rx_encrypt,
             * _start_rx_encrypt, _start_rx_unencrypt). With TX_RX it never ends the event.
             */
            STAT(c_txrx);
            g_wch.b2 = 0;
            g_wch.sync = 0;
            if (g_phy.txend_cb) {
                g_phy.txend_cb(g_phy.txend_arg);
            }
            g_phy.rx_dec = g_phy.enc_on;
            wch_slave_rx_again(PHY_CONN_MAXLEN, g_phy.rx_dec ? &s_aes : NULL, g_phy.rx_2m);
            g_phy.state = BLE_PHY_STATE_RX;
            g_phy.wfr = 1;
            return;
        }
        wch_hw_shut();
        g_phy.state = BLE_PHY_STATE_IDLE;
        g_phy.rx_first = 0;
        if (g_phy.txend_cb) {
            g_phy.txend_cb(g_phy.txend_arg);
        }
        return;
    }

    if (g_phy.rsp) {
        g_phy.rsp = 0;
    }
    g_phy.t_txend = g_wch.t_b3;

    if (transition == BLE_PHY_TRANSITION_TX_RX) {
        /*
         * The hardware turns to RX by itself; WCH's set-up of the wait for a response
         * (ll_advertise_process, state 0x9B).
         */
        g_wch.b1 = 0;
        g_wch.sync = 0;
        g_phy.rx_dec = 0;
        wch_set_phy_rx(g_phy.rx_2m, PHY_RX_MAXLEN);
        wch_wfr_start();
        g_phy.state = BLE_PHY_STATE_RX;
        g_phy.wfr = 1;
    } else {
        wch_hw_shut();
        g_phy.state = BLE_PHY_STATE_IDLE;
    }

    if (g_phy.txend_cb) {
        g_phy.txend_cb(g_phy.txend_arg);
    }
}

/*
 * SysTick value -> os_cputime tick + remainder (us), from the RTC tick edge that the event's
 * phy_set_start_time() has sampled.
 */
__HIGH_CODE static void
phy_systick_to_cputime(uint32_t st, uint32_t *ticks_out, uint32_t *rem_out)
{
    uint32_t us = (st - g_phy.anc_st) / cycles_per_us();
    uint32_t ticks = os_cputime_usecs_to_ticks(us);
    uint32_t rem = us - os_cputime_ticks_to_usecs(ticks);

    if (rem >= 31) {
        rem = 0;
        ticks++;
    }
    *ticks_out = g_phy.anc_rtc + ticks;
    *rem_out = rem;
}

/* The receive window ended without a packet (or with a late one: phy_rx_isr_late). */
CH592_T1_FN static void
phy_wfr_timeout_isr(void)
{
    wch_hw_shut();
    g_phy.wfr = 0;
    g_phy.state = BLE_PHY_STATE_IDLE;
    if (g_phy.rxw_first) {
        STAT(rxw_timeout);                      /* the central's first packet never came */
        cdiag_timeout();
    } else if (g_phy.rx_first) {
        STAT(c_wfr_timeout);
        CD_INC(CD.rxl_timeout);
    } else {
        STAT(wfr_timeout);
    }
    g_phy.rx_first = 0;
    g_phy.rxw_first = 0;
    ble_ll_wfr_timer_exp(NULL);
}

/* An empty statistics hook, called after the answer is armed. */
static inline void phy_rx_done_stats(uint8_t first, int8_t rssi, uint8_t crc_ok) { (void)first; (void)rssi; (void)crc_ok; }

/*
 * A packet whose interrupts came late (held off by an interrupts-off section) is dropped as if never
 * received: one event is lost, the central retransmits. Used, it could cost the link:
 *   - A late sync time (g_wch.t_sync) moves NimBLE's anchor. Off by more than the window widening,
 *     every later window opens after the central's packet.
 *   - At a late RX done the buffer and the decryptor may already hold something else, which looks
 *     like a MIC failure.
 * Late: the event's first sync lies outside its window, or RX done comes later after the sync than
 * the longest packet takes; both with PHY_RX_LATE_MARGIN_US to spare.
 */
#define PHY_RX_LATE_MARGIN_US   100
volatile uint32_t g_phy_rx_late;    /* packets dropped as late */

__HIGH_CODE static int
phy_rx_isr_late(void)
{
    uint32_t cpu = cycles_per_us();
    uint32_t us_per_byte = g_phy.rx_2m ? 4u : 8u;
    uint32_t maxlen = g_phy.rx_first ? PHY_CONN_MAXLEN : PHY_RX_MAXLEN;
    int32_t d;

    if (g_phy.rxw_first) {
        d = (int32_t)(g_wch.t_sync - g_phy.t_rxon);
        if (d < -(int32_t)(PHY_RX_LATE_MARGIN_US * cpu) ||
            d > (int32_t)((g_phy.win_us + PHY_RX_LATE_MARGIN_US) * cpu)) {
            return 1;
        }
    }
    /* sync -> RX done: header, payload, CRC */
    d = (int32_t)(g_phy.t_rxend - g_wch.t_sync);
    return d < 0 || d > (int32_t)(((2u + maxlen + 3u) * us_per_byte + PHY_RX_LATE_MARGIN_US) * cpu);
}

#if MYNEWT_VAL(BLE_LL_CFG_FEAT_LE_ENCRYPTION)
/*
 * A workaround for NimBLE: during the encryption start ble_ll_conn_rx_data_pdu() checks whether a
 * PDU is allowed before it checks for a retransmission. A central that misses the ack of its
 * LL_ENC_REQ sends it again, and NimBLE ends the link with a MIC failure (0x3D), where the core
 * specification ignores the PDU.
 * So a retransmitted non-empty PDU goes to NimBLE as a CRC error, which it ignores. The ack in it is
 * lost too: our last PDU is sent again. Retransmitted = its SN is not next_exp_seqnum, the test of
 * ble_ll_conn_rx_isr_end().
 */
extern struct ble_ll_conn_sm *g_ble_ll_conn_cur_sm;

__HIGH_CODE static int
phy_enc_start_dup(const uint8_t *rx)
{
    struct ble_ll_conn_sm *c = g_ble_ll_conn_cur_sm;

    return g_phy.rx_first && c != NULL && rx[1] != 0 &&
           c->enc_data.enc_state >= CONN_ENC_S_ENC_RSP_TO_BE_SENT &&
           ((rx[0] & BLE_LL_DATA_HDR_SN_MASK) != 0) != (c->next_exp_seqnum != 0);
}
#endif

/*
 * RX done. The hardware is already turning to TX, so everything up to the arm of the answer is
 * time-critical (~126 us after the interrupt).
 */
__HIGH_CODE static void
phy_rx_end_isr(void)
{
    struct ble_mbuf_hdr *hdr = &g_phy.rxhdr;
    uint8_t *rx = (uint8_t *)s_rxbuf;
    uint32_t pkt_st;
    uint8_t first = 0;                          /* first packet of the event */
    uint8_t crc_ok = 0;
    int8_t rssi;
    int rc;

    g_phy.t_rxend = g_phy.rx_first ? g_wch.t_b2 : g_wch.t_b1;
    if (phy_rx_isr_late()) {
        g_phy_rx_late++;
        phy_wfr_timeout_isr();              /* as if nothing came */
        return;
    }
    g_phy.wfr = 0;
    g_wch.wd = 0;                               /* the window's watchdog is done */
    if (g_phy.rx_first) {
        STAT(c_rx_done);
        if (g_phy.rxw_first) {
            g_phy.rxw_first = 0;
            first = 1;
        }
        ++g_phy.ev_pkts;
    } else {
        STAT(rx_done);
    }
    g_phy.rx_len = rx[1];
    rssi = (int8_t)(BB(12) >> 15);

    /* the mbuf header, filled as in NimBLE's nrf5x PHY */
    hdr->rxinfo.flags = ble_ll_state_get();
    hdr->rxinfo.channel = g_phy.chan;
    hdr->rxinfo.handle = 0;
    hdr->rxinfo.rssi = rssi;
    hdr->rxinfo.phy = g_phy.rx_2m ? BLE_PHY_2M : BLE_PHY_1M;
    hdr->rxinfo.phy_mode = g_phy.rx_phy_mode;
    /* first preamble bit = access-address sync - (preamble + AA) */
    pkt_st = g_wch.t_sync - (PHY_SYNC_WORD_US(g_phy.rx_2m) + PHY_RX_SYNC_DELAY_US) * cycles_per_us();
    phy_systick_to_cputime(pkt_st, &hdr->beg_cputime, &hdr->rem_usecs);

    rc = ble_ll_rx_start(rx, g_phy.chan, hdr);
    if (rc < 0) {
        /* not wanted (the LL already ended its event) */
        STAT(rx_abort);
        ble_phy_disable();
        phy_rx_done_stats(first, rssi, !(BB(14) & 0x20u));
        return;
    }

    if (!(BB(14) & 0x20u)                       /* CRC ok (ble_ll_chkcrc) */
#if MYNEWT_VAL(BLE_LL_CFG_FEAT_LE_ENCRYPTION)
        && !phy_enc_start_dup(rx)
#endif
        ) {
        crc_ok = 1;
        hdr->rxinfo.flags |= BLE_MBUF_HDR_F_CRC_OK;
        if (g_phy.rx_dec && rx[1] != 0) {       /* ... and the MIC (empty PDUs have none) */
            STAT(enc_rx);
            if (!wch_rx_mic_ok(rx)) {
                hdr->rxinfo.flags |= BLE_MBUF_HDR_F_MIC_FAILURE;
                STAT(mic_fail);
            }
        }
        if (!g_phy.rx_first && (rx[0] & 0x0Fu) == 0x05u) {
            STAT(conn_ind);                     /* CONNECT_IND */
        }
    } else if (g_phy.rx_first) {
        STAT(c_crc_err);
    } else {
        STAT(rx_crc_err);
    }

#if MYNEWT_VAL(BLE_LL_CFG_FEAT_LL_PRIVACY)
    /*
     * A CONNECT_IND gets no answer: stop the chain before ble_ll_rx_end(). That resolves the
     * address with one AES per IRK. With the radio off it can use the AES engine; software AES
     * could outlast the hardware's turn to TX.
     */
    if (crc_ok && !g_phy.rx_first && (rx[0] & 0x0Fu) == 0x05u) {
        ble_phy_disable();
        rc = 0;                                 /* no answer */
    }
#endif

    g_phy.rx_started = 1;
    g_phy.rsp_ok = rc > 0;
    rc = ble_ll_rx_end(rx, hdr);                /* may arm an answer with ble_phy_tx() */
    g_phy.rx_started = 0;
    g_phy.rsp_ok = 0;

    (void)rc;   /* < 0 disable, > 0 already disabled: without an answer the radio goes off */
    if (!g_phy.rsp) {
        /* no answer: stop before the hardware turns to TX, as WCH does */
        if (g_phy.rx_first) {
            STAT(c_noresp);
            CD_INC(CD.noresp);
        } else {
            STAT(rx_noresp);
        }
        ble_phy_disable();
    }
    phy_rx_done_stats(first, rssi, crc_ok);
}

/* The TX watchdog (airtime + 158 us) expired without TX done: the packet is lost. */
CH592_T1_FN static void
phy_tx_wd_isr(void)
{
    uint8_t was_txrx = g_phy.transition == BLE_PHY_TRANSITION_TX_RX;
    uint8_t conn = g_phy.rx_first;      /* phy_tx_end_isr() clears it */

    g_wch.wd = 0;
    if (g_phy.rsp) {
        if (g_phy.rx_first) {
            STAT(c_rsp_timeout);
            CD_INC(CD.rsp_timeout);
        } else {
            STAT(rsp_timeout);
        }
        g_phy.rsp = 0;
    } else {
        STAT(tx_timeout);
    }
    g_phy.transition = BLE_PHY_TRANSITION_NONE;
    phy_tx_end_isr();
    if (was_txrx && (conn || !g_phy.txend_cb)) {
        /*
         * The LL expects an RX after this TX: end the event as "nothing received". In a connection
         * event this does not depend on txend_cb, because on an encrypted link that callback only
         * sets the RX counter (ble_ll_conn_continue_rx_encrypt) and leaves the event open.
         */
        ble_ll_wfr_timer_exp(NULL);
    }
}

__HIGH_CODE __INTERRUPT void
LLE_IRQHandler(void)
{
    uint32_t seen = wch_lle_irq_common();

    if (seen & 0x100000u) {                     /* LL28 expired */
        phy_start_isr();
    }

    /* the done flags of each chain: "Packet chains" above */
    if (g_phy.state == BLE_PHY_STATE_TX) {
        if (g_phy.rx_first ? (g_wch.b0 & 1) : (g_wch.b3 & 1)) {
            if (g_phy.rx_first) {
                g_wch.b0 = 0;
            } else {
                g_wch.b3 = 0;
            }
            phy_tx_end_isr();
        } else if (g_wch.wd == 1) {
            phy_tx_wd_isr();
        }
    } else if (g_phy.state == BLE_PHY_STATE_RX && g_phy.wfr) {
        if (g_phy.rx_first ? (g_wch.b2 & 1) : (g_wch.b1 & 1)) {
            g_wch.b1 = 0;
            g_wch.b2 = 0;
            phy_rx_end_isr();
        } else if (g_wch.wd == 1) {
            g_wch.wd = 0;
            phy_wfr_timeout_isr();
        }
    }
}

/* ---- LE encryption ---- */

/*
 * WCH's packet engine (radio_wch.h) derives the session key itself, from the LTK and the SKD; NimBLE
 * hands the PHY a finished one. Its connection code always passes
 * connsm->enc_data.enc_block.cipher_text, and that struct (ble_encryption_block: key, plain_text,
 * cipher_text) holds the LTK and the SKD right before it, in the engine's byte order. The PHY takes
 * them from there, so NimBLE stays unmodified.
 *
 * As in ll_slave_process, the engine is loaded per packet: with encryption on, every RX of a
 * connection event is decrypted and every answer with a payload is encrypted. NimBLE sets the
 * counter and the direction bit before each (ble_phy_encrypt_counter_set).
 */
_Static_assert(offsetof(struct ble_encryption_block, cipher_text) == 32 &&
               offsetof(struct ble_encryption_block, plain_text) == 16 &&
               offsetof(struct ble_encryption_block, key) == 0,
               "ble_phy_encrypt_enable() finds the LTK and SKD before the session key");

void
ble_phy_encrypt_enable(const uint8_t *key)
{
    const struct ble_encryption_block *b = (const struct ble_encryption_block *)
        (key - offsetof(struct ble_encryption_block, cipher_text));
    uint32_t sr = ble_npl_hw_enter_critical();

    memcpy(s_aes.skd, b->plain_text, 16);
    memcpy(s_aes.ltk, b->key, 16);
    g_phy.enc_on = 1;
    ble_npl_hw_exit_critical(sr);
}

void
ble_phy_encrypt_iv_set(const uint8_t *iv)
{
    memcpy(s_aes.iv, iv, 8);            /* IVm, IVs */
}

/* NimBLE calls it on the RX -> TX answer path (ble_ll_conn_tx_pdu). */
CH592_T1_FN void
ble_phy_encrypt_counter_set(uint64_t counter, uint8_t dir_bit)
{
    s_aes.ctr_lo = (uint32_t)counter;
    s_aes.ctr_hi = (uint32_t)(counter >> 32);
    s_aes.dir = dir_bit;
}

CH592_T1_FN void
ble_phy_encrypt_disable(void)
{
    g_phy.enc_on = 0;
}

void
ble_phy_encrypt_header_mask_set(uint8_t mask)
{
    (void)mask;                         /* ISO (BIS) only; for data PDUs the hardware has its own mask */
}

/* ---- other calls of the PHY API ---- */

/*
 * Copies the received PDU ([header][length][payload]) into the mbuf chain of ble_ll_rxpdu_alloc(),
 * with the chain walk of NimBLE's nrf5x PHY: whole words into each block, the remainder into the
 * last mbuf. Runs in the RX-done interrupt: on a connection after the answer is armed, on the
 * advertising path before the SCAN_RSP is.
 */
void
ble_phy_rxpdu_copy(uint8_t *dptr, struct os_mbuf *rxpdu)
{
    uint32_t rem_len, copy_len, block_len, block_rem_len;
    uint8_t *dst;
    const uint8_t *src = dptr;
    struct os_mbuf *om = rxpdu;

    block_len = rxpdu->om_omp->omp_databuf_len;
    rem_len = OS_MBUF_PKTHDR(rxpdu)->omp_len;
    copy_len = block_len - rxpdu->om_pkthdr_len - 4;    /* first mbuf: pkthdr + leading word */

    for (;;) {
        block_rem_len = copy_len;
        copy_len = copy_len < rem_len ? copy_len : rem_len;
        copy_len &= ~3u;

        dst = om->om_data;
        om->om_len = copy_len;
        rem_len -= copy_len;
        block_rem_len -= copy_len;
        memcpy(dst, src, copy_len);
        dst += copy_len;
        src += copy_len;

        if ((rem_len < 4) && (block_rem_len >= rem_len)) {
            break;
        }
        om = SLIST_NEXT(om, om_next);
        copy_len = block_len;
    }

    om->om_len += rem_len;
    memcpy(dst, src, rem_len);

    /* the BLE mbuf header: RSSI, CRC flag, channel, timestamp */
    memcpy(BLE_MBUF_HDR_PTR(rxpdu), &g_phy.rxhdr, sizeof(struct ble_mbuf_hdr));
}

int
ble_phy_state_get(void)
{
    return g_phy.state;
}

int
ble_phy_rx_started(void)
{
    return g_phy.rx_started;
}

uint8_t
ble_phy_xcvr_state_get(void)
{
    return g_phy.state;
}

uint8_t
ble_phy_max_data_pdu_pyld(void)
{
    return BLE_LL_DATA_PDU_MAX_PYLD;
}

/*
 * RX: the window of the timed RX that ble_phy_rx_set_start_time() has just set up; it opens in the
 * LL28 interrupt. TX_RX: ignored, the PHY loads WCH's fixed wait at TX done (223 us, 203 us on 2M).
 */
void
ble_phy_wfr_enable(int txrx, uint8_t tx_phy_mode, uint32_t wfr_usecs)
{
    (void)tx_phy_mode;
    if (txrx == BLE_PHY_WFR_ENABLE_RX) {
        g_phy.wfr_usecs = wfr_usecs;
    }
}

int
ble_phy_ch592_busy(void)
{
    return g_phy.start_pending || g_phy.state != BLE_PHY_STATE_IDLE;
}

/*
 * Around a sleep of the chip (ch592_sleep.c), as WCH's tmos_proces_idle does it: RF2 bits 0x330000
 * off before, on after. After the Sleep mode (slept = 1) LLE_DevInit and BB_DevInit run again: the
 * LLE and the BB lose their registers there, the RF configuration (RB_PWR_EXTEND) and the tuning do
 * not. Both functions do nothing before the radio is initialised.
 */
void
ble_phy_ch592_sleep_enter(void)
{
    if (g_wch_radio_inited) {
        RF(2) &= 0xFFCCFFFFu;
    }
}

void
ble_phy_ch592_sleep_exit(int slept)
{
    if (!g_wch_radio_inited) {
        return;
    }
    if (slept) {
        wch_lle_devinit((uint32_t)s_rxbuf);
        wch_bb_devinit(g_phy.txpwr_code);
    }
    RF(2) |= 0x330000u;
}

void
ble_phy_rfclk_enable(void)
{
}

void
ble_phy_rfclk_disable(void)
{
}

/* ---- LL privacy ---- */

/*
 * The CH592 has no address resolver. The LL asks for the match of a received RPA from inside
 * ble_ll_rx_end(), and it is computed there: one AES-128 per IRK in the list (ble_hw_ch592_resolv).
 * Only for a CONNECT_IND: phy_rx_end_isr() has switched the radio off, nothing is sent after it, and
 * the connection's first event is >= 1.25 ms away. A SCAN_REQ is answered at T_IFS, too soon for the
 * AES; it stays unresolved, which matters only if the advertiser filters scan requests.
 */
void
ble_phy_resolv_list_enable(void)
{
}

void
ble_phy_resolv_list_disable(void)
{
}

int
ble_hw_resolv_list_match(void)
{
    const uint8_t *rx = (const uint8_t *)s_rxbuf;

    if ((rx[0] & BLE_ADV_PDU_HDR_TYPE_MASK) == BLE_ADV_PDU_TYPE_CONNECT_IND) {
        return ble_hw_ch592_resolv(rx + BLE_LL_PDU_HDR_LEN);
    }
    return -1;
}
