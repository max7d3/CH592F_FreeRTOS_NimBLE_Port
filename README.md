# NimBLE and FreeRTOS on the WCH CH592F

A Bluetooth LE peripheral for the CH592F without WCH's binary BLE library: Apache NimBLE, host and
controller, on FreeRTOS, with the radio driver as source code. With low-power sleep and firmware updates
over the air, from a phone or a PC.

Done as a hobby project and a test of AI capabilities. Works on my board (WeAct CH592F) and three devices I tested (Linux PC/laptop and Android smartphone). I haven't used it in any actual project beyond a few examples in this repository yet. If I do (I plan to) and find any issues, I will try to address them and update the port, but so far, everything seems fine.

If you are interested in how to use it, read [Technical Details](#technical-details). If you are interested in how I did it, read [Story Time](#story-time).

## Technical Details

- **BLE peripheral:** one connection, GATT server, Just Works pairing, 4 bonds kept in flash.
- **Low power:** the chip sleeps between radio events by itself. `lowpower_sensor` advertises every
  second at 23 uA on average (WeAct board, 4.4 uA between the adverts).
- **Updates over BLE** with nRF Connect Device Manager or `tools/dfu_upload.py`: ~120 KB in ~8 s from
  a PC. A broken-off update leaves the board reachable for the next try.
- **Plain build:** Python scripts and WCH's GCC. No IDE.

This is a hobby project. It runs well on the author's board; read [Limits](#limits) before you put
it into a product.

| Folder | What it is |
|---|---|
| `minimal_peripheral/` | the smallest useful example: one characteristic. Start here |
| `lowpower_sensor/` | battery, temperature and clock, with standard services that phones understand |
| `led_button_demo/` | everything together: LED, button, own service, FreeRTOS task and queue |
| `dfu_app/` | the program that takes an update and writes it |
| `device/` | what all of them share: the port, NimBLE, FreeRTOS, the start-up code and the linker script |
| `boot/` | stage-0, which decides at each reset what starts, and the image format |
| `tools/` | build, flash, update |

### Quick start

You need:
- a CH592F board. Tested: [WeAct CH592F](https://github.com/WeActStudio/WeActStudio.WCH-BLE-Core),
  with a 32.768 kHz crystal;
- Python 3.11 or newer;
- WCH's GCC and WCH's OpenOCD, from [MounRiver Studio](http://www.mounriver.com/download). Tested:
  GCC 15 on Linux. Another RISC-V GCC does not work: the radio's interrupt uses an attribute of WCH's;
- a WCH-LinkE for the first flash.

1. **Set up.** If the tools are not on the PATH, copy `config.example.toml` to `config.toml` and
   write their folders into it.

       python3 -m pip install -r requirements.txt

2. **Build.** Without a name it builds all three examples.

       python3 tools/build.py lowpower_sensor

   This writes in `lowpower_sensor/build/`: `full_flash.bin` / `.hex` (everything, for the first
   flash) and `update.img` (the update).
3. **Flash**, once per board:

       python3 tools/flash.py lowpower_sensor

   The chip sleeps most of the time and the probe cannot attach then, so the script tries until it
   catches it. This takes up to a minute. Without a probe, over USB (not tested): hold BOOT while
   plugging in, then [`wchisp`](https://github.com/ch32-rs/wchisp) `flash
   lowpower_sensor/build/full_flash.hex`.

   **Never flash `firmware.elf` alone:** it has no image header, so it does not start.
4. **Update from a PC** (Linux with BlueZ):

       python3 tools/dfu_upload.py lowpower_sensor/build/update.img --app CH592_Sensor

   `--app` is the name or address of the running application.
5. **Update from a phone:**
   - nRF Connect: connect, write `DF` to the characteristic `46d56f4a-...`. The board disconnects.
   - nRF Connect Device Manager: pick `CH592_DFU`, choose `update.img`, start.

### Your own device

Copy `minimal_peripheral/` to a new folder next to it: a project uses `../device` and `../boot`.
`build.py` finds every folder with a `project.toml`. Then:

- **The application:** `src/app_ble.c` (services), `src/main.c` (start-up, your tasks). NimBLE runs
  all callbacks on its own task, which has the highest priority: keep them short, and give your
  tasks a lower one.
- **Names, bonds, buffer sizes:** `syscfg.yml`, NimBLE's configuration.
- **Defines, more source files, the version:** `project.toml`.

Before the first flash, because neither stage-0 nor the DFU app can be updated over the air:

- **Change `IMG_PRODUCT` in `boot/image.h`.** This word keeps another device's firmware out.
- **Pins, in both `src/main.c`:** the application and the DFU app switch every pin to input with
  pull-up at boot. Set a pin that must not be pulled up (a MOSFET gate, an enable input) right after
  that block. The DFU app runs for a whole update, and as long as there is no valid application.
- **No 32 kHz crystal on the board:** set `CH592_LF_LSI` to 1 in `syscfg.yml` of both the DFU app
  and the application. Without this it works too, but each start waits 5 s for the crystal.

In an existing project, updates need `src/ota.[ch]`, the call of `ota_init()` at the end of
`app_ble_init()`, `device/linker/Link.ld`, `device/hal/wch_df.[ch]` and `NIMBLE_ARENA_SIZE` in
`project.toml`.

### How it works

    0x00000   4 KB   stage-0: at each reset, checks the application and starts it
    0x01000  316 KB  the application: 64-byte header, code (linked to 0x1040), trailer
    0x50000  128 KB  the DFU app
    DataFlash        the bonds: an update does not touch them

The examples use ~120 KB of flash and 18-19 of the 26 KB of RAM, all stacks included.

**Updates**

- Stage-0 starts the DFU app when the application asked for it, or when there is no valid
  application (magic, product word, length, CRC-32). The check takes ~160 ms per start.
- There is one slot: an update overwrites the application. If it breaks off, the DFU app stays and
  waits for another try. A wrong file is refused before anything is erased.
- If nobody connects for 3 minutes, the board goes back to the application. Without a valid one, the
  DFU app keeps advertising, asleep in between.
- The DFU app's address is the application's + 1 (the last byte shown), because phones remember a
  device's services by its address.

**The 32 kHz clock** times the radio and the sleep.

- It is the crystal. If the crystal does not start within 5 s, the internal RC oscillator (LSI) is
  used, calibrated every 2 minutes.
- If the crystal stops later, the chip resets and chooses again. A finger on the crystal's pins is
  enough: on the WeAct board they are next to the BOOT button.
- Only the clock itself and the pins end a Sleep. If the crystal stops during one, the chip notices
  when the clock runs again or a pin wakes it.

**Low power:** `CH592_PORT_SLEEP` in `inc/FreeRTOSConfig.h`. The default, 3, is the chip's Sleep mode
between events; `device/nimble_port/include/ch592_port.h` explains all levels. In Sleep mode only the
32 kHz clock runs: the other timers and the watchdog pause. On a board with the DC-DC inductor add
`DCDC_ENABLE=1` to the `defines` in `project.toml`: ~30 % less current on average.

**Bonds:** up to 4, each with up to 4 subscriptions (`BLE_STORE_DF_CCCDS`; GATT's Service Changed is
one of them). With 4 bonds a fifth phone is refused. The application can clear them with
`ble_store_clear()`, on the NimBLE task only.

**More detail:** `device/nimble_port/include/ch592_port.h` (the port: interrupts, stacks,
calibration, statistics), `device/FreeRTOS/README.md` (the FreeRTOS port and its rules for interrupt
handlers).

### Limits

- **No signature on updates.** Anyone in range can start one and install any firmware with your
  product word. To let only paired phones start it, add `BLE_GATT_CHR_F_WRITE_ENC` in `src/ota.c`;
  with Just Works any phone can pair. The DFU app itself never asks for pairing.
- **Encryption keys are predictable.** The chip has no random number generator, so by default the
  seed is the boot timing. A product that relies on the encryption needs an entropy source
  (`.entropy` in `src/main.c`).
- **Stage-0 checks that an image is complete, not that it works.** A new version that crashes at
  start, or no longer offers the update request, needs the probe. Try an update on your desk first.
- **Not supported:** scanning and the central role, more than one connection, extended advertising,
  the Coded PHY, LE Secure Connections.
- **Flashing with the probe erases the bonds.** Remove the board from the phone's list afterwards.
- **A bonded phone may remember the old services** after an update changed them (Android does):
  delete the bond. BlueZ found the new ones by itself.
- **Some connection requests get no answer** and the central repeats them: 1 of 187 in one test, more
  in a few others. The cause is not known, most likely interferences (tests in a flat, on top of that close to a Wi-Fi router).

### Tested

On one WeAct CH592F board, in December 2026.

| | |
|---|---|
| Connection of 625 s at a 15 ms interval | held; 0.09 % of the events had to be repeated |
| Without the crystal: 250 s at 30 ms, 66 s at 1 s | held; 0.70 % and none repeated |
| Crystal stopped by software and by a finger | reset, running again within seconds |
| Update: wrong product, no image, flipped bit, lost data, broken off, reset in the middle | refused or finished at the next try; the board stayed reachable, the bonds stayed |
| 12 updates in a row between the examples (BlueZ) | 12 good |
| Update from an Android phone | once, with a development build |
| Update speed | 14-15 kB/s from a PC, ~12 kB/s from a phone |
| Current of `lowpower_sensor`, with `DCDC_ENABLE=1` | 23 uA average, 4.4 uA between adverts, 11 mA peak |

Not tested: temperatures far from room temperature, Windows and macOS, other boards.

### Where the code comes from

| Part | Source | Licence |
|---|---|---|
| `device/nimble/` | [Apache NimBLE](https://github.com/apache/mynewt-nimble), commit `b15b419f` (2026-10-30), unmodified; some top folders left out | Apache-2.0 (`LICENSE`, `NOTICE` there) |
| `device/FreeRTOS/` | FreeRTOS Kernel V11.3.0, unmodified | MIT |
| `device/FreeRTOS/portable/` | derived from WCH's port in the CH592 EVT | Apache-2.0 |
| `device/tinycrypt/` | Intel's TinyCrypt | BSD-3-Clause (`LICENSE` there) |
| `device/headers/`, `device/startup/`, `device/linker/`, `device/hal/` | WCH's CH592 EVT: headers as they are, the rest derived from it | WCH allows the use on its own microcontrollers (`core_riscv.h`) |
| `device/nimble_port/radio_wch.[ch]` | the radio's register sequences, based on WCH's binary library `libCH59xBLE.a` (reverse engineered) and on `iSLER.h` from [ch32fun](https://github.com/cnlohr/ch32fun) | `iSLER.h`: MIT (`LICENSE.ch32fun` there) |

## Story Time
So, at the beginning of 2026, I had an idea for a project that could use BLE. I decided to give a try to the WCH CH592F, as I could get a cheap devboard for it, as well as the chips themselves for around $0.50 per piece. Of course, I bought them before any research beyond *looking briefly through the datasheet*.

When the devboard arrived, I opened MounRiver Studio, looked at the example project, saw TMOS, and decided: NOPE. I'm not touching this.

I did some research about, e.g., using FreeRTOS, because there was FreeRTOS in the examples, but with a disclaimer that BLE won't work when using an RTOS. Great.

Anyway, eventually I did the project without BLE in the end, and decided maybe one day I would use the stack of those chips I got as glorified 555 timers or simply "normal" MCUs.

---

Fast forward ~10 months into the future: I'm out of my lair, at my family home for the weekend, bored in the evening. I decided to clean up a bit my stuff that I hoard there... Honestly, never mind. The point is: the CH592F came into my hands. The TMOS example flashes behind my eyes, BUT also I got an idea: everyone is reverse engineering everything with AI recently. Could it handle this?

Or more like: could it handle it mostly blind, because my all gear here consists of this devboard that thankfully has a bootloader, and a laptop? I decided to give it a try. I had a Claude subscription, so I used it for this whole project.

First, I did research on what it looks like since I last checked on the state of things. No real changes. But I also had Claude do the research, and it found out about iSLER from the ch32fun project.

So, somebody already partially figured it out, great. Next, I asked it how feasible it would be to expand it to a whole BLE stack. "Few weeks with a dedicated team..." Sure, buddy. I didn't like the answer, so I ignored those pessimistic words and got to work with my own game plan.

First, getting the iSLER beacon working to see if it really works and can be detected by the laptop's BLE. That was easy, a 10-minute job, and it worked.

Next, I installed Ghidra, downloaded WCH's examples, the BLE blob, and basically prompted Opus in Claude Code to figure this shi... *stuff* out, also based on what ch32fun already had to not start from zero.

Of course, I didn't let it loose blindly. The first target was to find the hardware responsible for the RX/TX switch in the Inter Frame Space time (150 µs). When the AI had a theory and test firmware, I uploaded it for a test, and well, it worked on the first try.

Also, Claude itself, when informed about the constraints (you have a devboard with a bootloader only and a laptop's BLE, good luck), figured out to put some magical debug values in the beacon, and on the chip itself also everything looked fine. Sorry for the lack of details here, but I was doing it at 2 AM and didn't think to note anything, and now I roughly remember. But it was mostly timing info, e.g., how accurate the IFS switch time is.

---

The next day, I moved to NimBLE. For now bare-metal only, just recreating the scan-response beacon with an actual BLE stack. Here a few problems came out, most notably: the laptop could see the beacon with the scan response, the Android phone couldn't.

Reason: the beacon announced itself as scannable but could not answer scans yet and Android was not tolerant of it.

Overall, it was mainly my fault due to my lazy oversight. When I saw that the AI got things right without a need for too many details, I more and more briefly read what it wanted to do next and confirmed to proceed. Eventually, it got lost with testing the scan-response beacon first without the response implemented yet, and couldn't see the issue by itself later, and I also didn't notice it.

After that and tightening the scope and requirements of the next steps, things went smoothly. FreeRTOS based on WCH's example, encryption, and storing bonds in flash were added, and the first version of the LED + button example was born.

Also, I found out that the flash memory of this chip is garbage. It's probably a 512K SPI flash chip stacked upon the main MCU die without any, even minimal, cache. All the jumps take a ridiculous amount of CPU just waiting for the instructions, resulting in a need to put a lot of BLE-critical functions in RAM, which isn't that large.

Thankfully, with AI, it was easy to determine the exact hot paths that need to be in RAM and what will still work from the slow flash.

With that, I decided to move on to expanding capabilities, so a larger MTU. And here things went sideways.

---

After adding a larger MTU, the board responded with random freezes at random times, probably one of the funniest bugs that can be encountered. With my limited test setup, I couldn't find the reason at first. Claude proposed adding some records in .noinit RAM and sending a raw beacon with debug info after reset. It never worked, because there was no reset, which, huh, honestly is a data point in itself: it's nothing like, e.g., a hard fault. (Which, honestly, I should have realised sooner, I don't remember what I was thinking.)

Next, I turned on the WDT and fed it from an IRQ and... It crashed with a reset. So, interrupts just froze completely at some point. Also, Claude's counters recorded nothing again xD. Anyway, I moved its focus to something else: "It's probably something with IRQ handling, here is the CPU's datasheet, look for anything weird..."

And well, because the findings might apply to other WCH chips as it's about the nested IRQs duct-taped over RISC-V. TL;DR: 3-instruction pipeline race condition straight from WCH's own FreeRTOS example. If you want more details here is a clean explanation from Claude, happy reading: [IRQ BUG](IRQ_BUG.md)

---

So, after the bug was fixed, before adding any more features, I decided to take on optimization of the RAM consumption of the low-level code to avoid a later situation of having to redesign everything due to major changes in the lowest layers.

I did it mostly by a few passes of the AI with fresh context, noting its good ideas, ignoring bad ones, and adding some myself, e.g., using the IRQ's stack for code that needs to execute from RAM at boot (clock change).

After applying all the optimizations, the free RAM of the example app, so button + LED, went up from ~6 kB to ~10 kB, and the test scripts still behaved the same. Here the project came to a little pause, because I didn't know how much really worked and how much was just tolerance of the laptop's BLE and dumb luck. I wanted to do some better verification before proceeding, and I could do it only back in my lab.

---

When I was finally back in my cave, I prepared a little setup for Claude consisting of:
- WCH-LinkE
- nRF52 as a BLE sniffer
- Logic analyzer
- ESP32 (free to use for the AI, presumably for BLE stuff, but also a few GPIOs were connected to the CH592F. It could also cut DUT power)

I didn't use any MCP servers for anything from that, the AI used everything via the command line or Python scripts.

With this upgraded setup, the first thing was verifying all the previous work. It was mostly alright, e.g., an important thing like IFS timing was fine, but the sniffer found out that the MCU didn't answer some encrypted packets. It turned out that the new code was too fast, and HW AES had issues with arming responses earlier than ~60 µs after receiving.

Next was a list of features to add and tortures of the board, and thanks to the test setup, Claude could handle it all autonomously. Sometimes it worked for a few hours after I sent the prompt: adding a feature, verifying, failing, fixing, failing, and so on until it got it right. Because of the feedback loop, it could be mostly trusted to not hallucinate.

When I was looking at the AI's work, I saw it losing 'focus' sometimes, but compacting the context usually steered it back on track. It liked a lot to get carried away with worrying about security (even when told that it's a hobby project). It seems like Opus has a personal issue with WCH not implementing a hardware RNG in that chip. It constantly whined about the need to add an RNG source with more entropy.

It also tortured the board a lot with power cuts during flash writes, bad packets, suddenly cut connections, etc.

After all of that, the final test was to simply let it run for a few days, connecting and disconnecting often, seeing if nothing breaks due to some counter overflow. Claude was, of course, supervising that for 50 hours (it was normal Claude Code that run Python scripts and set a timer that woke it up every 30 minutes, also constatly said to itself: 'remember to set next timer') and... Everything turned out alright.

---

Low power and OTA updates were next on my to-do list. In short, the low-power stuff was more painful than I expected, but thanks to the hardware-in-the-loop, Claude took most of it on itself. There were mostly timing issues: you can't turn off interrupts before `wfi`, because the chip will never wake up (although RISC-V generally should), but if you don't turn them off, something might prevent sleep.

The solution was to turn IRQs on just before the `wfi`, but what if a wake-up IRQ fires exactly here? Deadlock, because the next wake-up is not planned yet. So, the solution for that was to just arm wake-up a few times in a short period to be sure the chip woke up, as well as moving the IRQ return address past the `wfi` if it fires just before it.

Anyway, after dealing with that, the average current consumption when advertising once per second, measured with a PPK2, is 23 µA. The deep sleep current is ~4 µA (and ~2 µA is probably the WeAct devboard LDO's), the peak is ~10 mA, and the average when doing advertising is around 5 mA. All values are with the on-chip DC-DC converter.

---

While doing the sleep testing, there was also a strange 'bug' with the RTC crystal losing ticks or stalling, which turned out to not be a bug, but me touching the button as well as the GPIO pins where the crystal is connected.

While investigating this, I already touched on the topic of the internal LSI, so I carried on with that to do it right and add temperature calibration to it.

I tested it by freezing the chip with a compressed air can, and in low temperatures it works, so it should as well work in high temperatures...  right? (I didn't put it in a oven yet, feel free to be first)

---

In the case of OTA, it was solved in a rather simple way. There is a stage-0 bootloader that checks if the app is valid, and if it's not, it runs DFU. Or the app itself can leave a magic value for it to read and reset the chip, then it triggers DFU too.

DFU is a whole app with its own copy of the BLE stack and everything, it's not shared. Not very memory efficient, to be honest it fits in 128 kB, leaving >300 kB for the app, it's much more convenient this way.

The updater uses SMP just like Nordic's chips. The app on the CH592 can be even updated using Nordic's app.

There is no verification of the firmware beyond the CRC. Also, in DFU mode, anyone can connect to the device, so beware of hackers and men in black going after your weather station (Claude obviously freaked out about this to a comedic degree).

---

And yeah... The last step was a cleanup of weird or stale Claude's comments in the code (as it loves writing 'it was X, then Y, now it's Z' and then get lost itself in it), a last pass of "find and list all the bugs" and fixing the sensible ones, and that would be it.

I probably skipped some details unconsciously (this project took ~2 months with major breaks as I was busy with something else), as well as on purpose to avoid writing a novel. But I hope I included everything important and it was a nice, somewhat useful read.

Also thanks to the ch32fun project, whose work on WCH's radios made this one easier.

Bye.

P.S.

Because somebody for sure will ask and I forgot to mention: I used Opus 5.5 set to xhigh on the standard $20 subscription. Few times I had to wait for 5-hour reset, but overall this project was doable within the $20 sub limits. 
