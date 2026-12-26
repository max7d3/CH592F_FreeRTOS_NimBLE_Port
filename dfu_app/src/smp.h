#pragma once

/*
 * Sets up the DFU app's BLE service (SMP). Call it after ch592_port_init() and before
 * ch592_port_start(). Returns 0 or NimBLE's error.
 */
int smp_init(void);
