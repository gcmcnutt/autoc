#pragma once

// 039 bench hardening (post 2026-07-12 alignment-fault incident): watchdog +
// fault breadcrumb. A HardFault used to leave the board playing dead —
// interrupts masked in mbed's spin handler, USB and LED gone — until a power
// cycle, with no trace of why. Two guarantees now:
//
//  1. WATCHDOG: the nRF52840 WDT reboots a wedged/faulted firmware within
//     kWdtTimeoutS. Armed at the END of setup() — i.e., sequenced AFTER the
//     8 s console-reconnect delay, which must stay ahead of it — fed once per
//     loop() and inside the long QSPI erase waits. CONFIG.HALT=0 so the dog
//     pauses while a debugger has the core halted. nRF52 gotcha: once started
//     the WDT keeps counting through soft reset (incl. the UF2 bootloader
//     during DFU — the Adafruit-lineage bootloader feeds a running WDT).
//
//  2. BREADCRUMB: fault vectors are re-pointed (RAM vector table — mbed owns
//     the flash handlers) at a capture handler that stores pc/lr/cfsr/hfsr/
//     bfar + IPSR into .noinit RAM (survives soft reset) and SystemResets.
//     faultGuardReport() prints it on the next boot, after the console is up.

#include <stdint.h>

// Watchdog period. Control loop is 50 ms; worst legitimate stall between
// feeds is a 64 KB QSPI block erase (~2 s spec max), fed per-operation.
// 30 s, NOT shorter: the nRF52 WDT keeps counting through the 1200-baud-touch
// soft reset into the UF2 bootloader, and this board's bootloader does NOT
// feed it (bench 2026-07-12: a 4 s dog killed USB DFU mid-write — RESETREAS
// DOG set, app region left erased). 30 s covers a full ~24 s DFU. In-flight
// cost is small: INAV's MSP-RC failsafe hands the pilot control as soon as
// the xiao goes quiet; the dog only bounds time-to-recovery of autoc.
constexpr uint32_t kWdtTimeoutS = 30;

// FIRST line of setup(): install capture vectors, snapshot + clear the
// .noinit fault record and POWER->RESETREAS. Must run before anything that
// can fault; does not print (console isn't up yet).
void faultGuardInstall();

// After the console is usable: print why the previous run rebooted, if bad.
void faultGuardReport();

// END of setup(): start the WDT (unstoppable from then on).
void faultGuardArmWatchdog();

// Feed. Called once per loop() and from inside long blocking flash ops.
void faultGuardFeed();

// Previous-boot nRF52840 POWER->RESETREAS snapshot (for L2 reboot logging).
uint32_t faultGuardResetReason();

// 045 L6: record a control-loop stall breadcrumb in .noinit RAM and reset.
// Safe to call from an mbed::Ticker ISR when no 20 Hz tick completes for >= 1 s
// while engaged; L2's EngageLatch then blocks re-engage on reboot.
void faultGuardTriggerStallReset(uint32_t last_tick_ms, uint32_t now_ms);
