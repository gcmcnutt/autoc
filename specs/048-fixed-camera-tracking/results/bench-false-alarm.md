# 048 Cluttered-Scene & 200 W Incandescent Lamp Stress Test (`T038` / `T058`)

## Setup
- **Scene:** `beaconpi5` OV9281 + 1.26 mm + 850 nm bandpass (`320×200 @ 287.89 fps`, `150 µs` pinned, `gain = 8×`, `max_cands = 48`).
- **Stimulus:** `54–55'` (`~16.5 m`, `~40 m` flight-power equivalent) `50.8 mA` Code B emitter positioned **1–2 px (`0.55–1.2°`) directly in front of a blazing 200 W incandescent lamp** (`231–236 ADU` static filament peak + visible `120.0 Hz` AC filament ripple — worst-case broadband 850 nm IR clutter & sun-disk transit).

## Results
1. **Static `2.2 px` (`1.2°`) adjacent to blazing 200 W lamp ([plots/11_lamp55_check.png](plots/11_lamp55_check.png)):**
   - `gain = 1×`: **`47 / 50 (94.0%)` lock**, `q = 0.929`
   - `gain = 4×`: **`42 / 50 (84.0%)` lock**, `q = 0.830`
   - `gain = 8×`: **`49 / 50 (98.0%)` lock**, `q = 0.901`
   - Zero false locks on the 200 W bulb or its 120 Hz AC halo.
2. **90 s live pendulum swing directly across the 200 W bulb (`/data/lamp55_swing.bcnr`, [plots/12_lamp55_sun_transit_swing.png](plots/12_lamp55_sun_transit_swing.png)):**
   - **Capture & RT timing:** `25,911 / 25,911` written (`1.66 GB`, `O_DIRECT=1`, **`0` DROPPED**), **`0 / 1,800` deadline misses** (`min/p1/med = 16.6 / 30.3 / 32.9 ms`).
   - **False-alarm immunity:** **`0` Code A swaps**, **`0` far-clutter false locks (`0.00%` < `1.0%` gate)** across all 1,800 ticks despite blazing 120 Hz AC lamp + room reflections.
   - **Real multipath discovery (lampshade reflection 1 foot behind beacon):** FFT & Gold-31 correlation on the bright lampshade directly above the bulb (`M2 = +19, -15`) confirmed both `120.0 Hz` AC mains ripple AND genuine reflected Gold-31 Code B harmonics (`11.71 Hz = 3×f_word`, `27.25 Hz = 7×f_word`, peak `q = 0.924` at `2.9%` modulation depth `19.7 / 684.6`). The tracker stayed cleanly locked (`73.7%` locked / `66.8%` measured fix) while hopping occasionally between the direct beacon (`y = -5`) and its own real code reflection on the shade (`y = -15`).

## Key Takeaway for Outdoor Flights
- Pure `120 Hz` incandescent/solar clutter (`0.75 Hz` from our `120.75 Hz` chip rate) produces **`0.0%` false locks** even `1–2 px` from a `236 ADU` source.
- Real code multipath reflections only occur on bright surfaces within ~1 ft of the emitter (irrelevant at outdoor flight altitude; ground reflections below the aircraft are already handled by `bank.c`'s upper-track `MULTIPATH_SUSPECT` rule).
