/*
 * ble/xcvr.h: CH592 transceiver timing for the NimBLE controller scheduler.
 */
#ifndef H_BLE_XCVR_
#define H_BLE_XCVR_

#ifdef __cplusplus
extern "C" {
#endif

#include <syscfg/syscfg.h>

/* Synthesizer settle before the radio starts, as in WCH's ll_advertise_tx and ll_master_process. */
#define XCVR_RX_RADIO_RAMPUP_USECS  (40)
#define XCVR_TX_RADIO_RAMPUP_USECS  (40)

/*
 * From the scheduler's callback (RTC interrupt) to the radio start: ble_phy_*_set_start_time() waits
 * for an RTC tick edge (up to 31 us), then needs PHY_MIN_LEAD_US up to the start; a receive starts
 * another PHY_RX_EARLY_US earlier (ble_phy.c).
 */
#define XCVR_PROC_DELAY_USECS       (200)

#define XCVR_RX_START_DELAY_USECS   (XCVR_RX_RADIO_RAMPUP_USECS)
#define XCVR_TX_START_DELAY_USECS   (XCVR_TX_RADIO_RAMPUP_USECS)
#define XCVR_TX_SCHED_DELAY_USECS   (XCVR_TX_START_DELAY_USECS + XCVR_PROC_DELAY_USECS)
#define XCVR_RX_SCHED_DELAY_USECS   (XCVR_RX_START_DELAY_USECS + XCVR_PROC_DELAY_USECS)

/* No hardware whitelist (BLE_HW_WHITELIST_ENABLE = 0). */
#define BLE_HW_WHITE_LIST_SIZE      (0)

#ifdef __cplusplus
}
#endif

#endif /* H_BLE_XCVR_ */
