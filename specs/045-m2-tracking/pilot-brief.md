# Pilot brief: 045 firmware and configuration (Article 1 acceptance flight)

Applies to: Article 1, INAV fork `64c4ee39` with the 045 configuration ([`xiao/inav-hb1.cfg`](../../xiao/inav-hb1.cfg): `rc_expo = 65` ACRO / `manual_rc_expo = 0` MANUAL, `inav_default_alt_sensor = GPS_ONLY`, `inav_max_eph_epv = 3000`, `gps_ublox_use_galileo = ON` / `glonass = OFF`, `align_mag = 1730/0/900`), Xiao v7 firmware (`F-01` semantic failsafe, `L2` armed-reboot latch, `L3` output/stale guard, `L4` neutral motor-off stop frames, `L6` 1 s stall watchdog), `failsafe_procedure` DROP, `failsafe_delay` 10. Timings are bench-verified on Article 1 ([11-13](bench-results-20261113.md), [11-18](bench-results-20261118.md), [12-05](bench-results-20261205.md)). Details: [fault-timelines.md](fault-timelines.md).

1. **Your escape is RC9 (override) off.** With the TX link up, INAV stops using the xiao's channels within about one receiver
   frame (~40 ms), whatever the xiao is doing (verified in INAV's source, research R8). Your sticks and your RC6 mode switch are live again
   at once. *(Pilot MANUAL stays 100% linear — `manual_rc_expo = 0`. ACRO uses `rc_expo = 65`: softer around center, full ±360/±240 °/s at ends. Note `C1` priming: flipping RC9 ON takes ~0.8 s before autoc takes the surfaces.)*

2. **RC6 MANUAL does nothing while autoc is engaged.** The xiao holds RC6 at ACRO. Flip RC9 off first; then RC6 works.

3. **RC8 RTH / POSHOLD works only with a valid position estimate.** With a bad estimate INAV refuses it without telling you, or
   goes to an emergency landing. Do not count on it as an escape.

4. **L4 — Clean neutral, motor-off hand-back on normal stops (NEW in 045, bench-verified 12-01/12-05):**
   On every clean stop (path end, 60 s timeout, failsafe, bad output, mid-span disarm), the Xiao sends a 4-tick (200 ms) **zero-rate (`1500/1500`) and minimum-throttle (`1000`, motor off)** stop burst before going quiet. For the ~1.4 s override timeout window, INAV holds **zero rotation rate with motor off** instead of the last full-throttle command, then hands back your sticks. *(Only an ungraceful Xiao hard crash/power-cut still holds the last command for ~1.4 s before handing back your sticks.)*

5. **L2 — No surprise re-engage after an in-flight Xiao reboot (NEW in 045, bench-verified 12-05 for 21.8 s):**
   If the Xiao resets or trips its 1 s stall watchdog (`L6`) while INAV is armed, it boots latched **blocked** and refuses to re-engage even if RC9 is still high — your sticks stay in control until a full **disarm → re-arm** cycle. Still flip RC9 off after any Xiao glitch as good discipline.

6. **The DROP re-arm sequence (unchanged):** If the TX link is lost for ~1.2 s or more, INAV disarms in the air (`DROP`), the motor stops, and Xiao immediately sees `rxOK=N` + `fs=Y` (`F-01`) and stops. INAV never re-arms by itself, and autoc stays out after a re-arm until RC9 goes low then high. From the first good frame after the link returns, your sticks steer (motor still off). Then:
   1. RC9 off.
   2. Throttle low.
   3. ARM switch off.
   4. Wait: at least ~4 s after the link came back (INAV needs 0.7 s + 3 s of good link, with ARM off).
   5. Roll and pitch sticks centred, ARM switch on.
   6. Throttle up.

   If after the re-arm the roll and pitch sticks do nothing, and raising the throttle pitches the nose up with no motor, INAV has
   gone into launch mode (it does this only when the GPS has no heading). Disarm and glide on the sticks.
