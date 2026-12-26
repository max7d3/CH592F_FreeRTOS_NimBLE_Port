/*
 * NimBLE functions that run from RAM. Link.ld includes this file in .highcode, which comes before
 * .text, so these input sections go to RAM instead of flash.
 *
 * Only small helpers that run several times per packet on the RX -> TX path: mbuf and mempool,
 * cputime, the event queue with its task wake-up (npl_wake), the LL state, and libc's memcpy,
 * memset and memcmp. NimBLE's large functions on that path (ble_ll_rx_start/end,
 * ble_ll_conn_rx_isr_end, ble_ll_ctrl_tx_start, ...) run from flash.
 *
 * The NAME.* patterns match the clones GCC makes (NAME.constprop.0, NAME.part.0, NAME.isra.0).
 * Without them a different inlining decision moves a function to flash.
 */
*(.text.ble_ll_state_get .text.ble_ll_state_get.*)
*(.text.ble_ll_state_set .text.ble_ll_state_set.*)
*(.text.ble_ll_rxpdu_alloc .text.ble_ll_rxpdu_alloc.*)
*(.text.ble_ll_ctrl_is_terminate_ind .text.ble_ll_ctrl_is_terminate_ind.*)
*(.text.ble_ll_pdu_us .text.ble_ll_pdu_us.*)
*(.text.ble_ll_tmr_add_u .text.ble_ll_tmr_add_u.*)
*(.text.ble_ll_tmr_u2t .text.ble_ll_tmr_u2t.*)
*(.text.ble_ll_event_add .text.ble_ll_event_add.*)
*(.text.ble_npl_eventq_put .text.ble_npl_eventq_put.*)
*(.text.npl_wake .text.npl_wake.*)
*(.text.ble_phy_set_txend_cb .text.ble_phy_set_txend_cb.*)
*(.text.os_cputime_get32 .text.os_cputime_get32.*)
*(.text.os_cputime_usecs_to_ticks .text.os_cputime_usecs_to_ticks.*)
*(.text.os_cputime_ticks_to_usecs .text.os_cputime_ticks_to_usecs.*)
*(.text.os_memblock_get .text.os_memblock_get.*)
*(.text.os_memblock_put .text.os_memblock_put.*)
*(.text.os_memblock_put_from_cb .text.os_memblock_put_from_cb.*)
*(.text.os_msys_find_pool .text.os_msys_find_pool.*)
*(.text.os_msys_get .text.os_msys_get.*)
*(.text.os_msys_get_pkthdr .text.os_msys_get_pkthdr.*)
*(.text.os_mbuf_get .text.os_mbuf_get.*)
*(.text.os_mbuf_get_pkthdr .text.os_mbuf_get_pkthdr.*)
*(.text.os_mbuf_free .text.os_mbuf_free.*)
*(.text.os_mbuf_free_chain .text.os_mbuf_free_chain.*)
*(.text.os_mbuf_copydata .text.os_mbuf_copydata.*)
*(.text.put_le16 .text.put_le16.*)
*libc_nano.a:libc_a-memcpy-asm.o(.text .text.*)
*(.text.memcmp .text.memcmp.*)
*libc_nano.a:libc_a-memset.o(.text .text.*)
