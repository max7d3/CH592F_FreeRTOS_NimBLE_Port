# dfu_app

The DFU app: started by stage-0 instead of the application, advertises as
`CH592_DFU`, takes an image over SMP (the protocol of nRF Connect Device
Manager) and writes it to the app slot. `../tools/build.py` builds it with
each example; it is the same for all of them.

- `src/smp.c`: advertising, the SMP service and its commands, the 3 min time-out
- `src/image.c`: the app slot: header check, erase, write, CRC
- `../device/hal/wch_df.c` with `WCH_DF_CODE_FLASH` (`project.toml`): the code flash;
  it refuses every address outside the app slot

Per board, before the first flash (the DFU app cannot be updated over the air):

- Pins that must not be pulled up: `src/main.c`, after step 1b.
- No 32 kHz crystal: `CH592_LF_LSI: 1` in `syscfg.yml`, here and in your
  application. Without it the DFU app starts too, after waiting 5 s for the crystal.
