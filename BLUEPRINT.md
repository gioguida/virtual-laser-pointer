# Virtual Laser Pointer — Project Blueprint

Embedded Systems Mini-Project, AS 2026 · STM32L476RG + PBL shield (LSM6DSV16BX IMU)
Version 1.5 · 2026-12-11 · the long, explained version is `private_docs/Project_Guide.pdf`; the step-by-step build guide (lab-handout style) is `private_docs/Implementation_Handout.pdf` (both local, git-ignored) · **all decisions D1–D16 confirmed on 2026-12-11**; implementation refinements R1–R9 in §11 (confirmed with them)

This file is the single source of truth for *what* we build and *why*. Code agents implement against it;
they do not change a decision on their own. To change a decision: edit it here, note the reason, and log
the prompt that led to it in `prompts/`.

---

## 0. Requirements → how this design meets them

| Brief / kickoff requirement | How the design meets it | Where |
|---|---|---|
| Sensor data at a fixed sample rate and window | IMU-paced sampling at 120 Hz; 1 s window (120 samples) used as the reporting/energy period | D1, §4 |
| Two processing algorithms, simple vs complex, same input | A: accelerometer tilt + EMA. B: gyro+accel complementary filter. Both can run on the same sample stream | D3–D5 |
| Actuation via LED and/or UART | Pointer coordinates streamed over UART to a PC overlay; LEDs show mode/state; console commands | D8, D13, D16 |
| Active mode and sleep mode | Fine-grained: CPU sleeps (WFI) between samples. Coarse: no motion for 5 s → Stop 2, IMU wake-up interrupt wakes it | D9 |
| Cycle profiling of both algorithms at a recorded clock | DWT cycle counter around the algorithm call only, 80 MHz | D10, D11 |
| Energy estimate: 0.5 mW/MHz active, 15 µW sleep; active vs sleep vs total per period | Energy script fed with measured times; per-window and per-usage-scenario tables | §4 |
| Validated algorithms | PC replay of logged data against a Python reference + physical tests (V1–V8) | §5 |
| Report ≤1.5 pages + 2 snippets (≤12 lines), video ≤60 s, source code | §8 maps results to report sections; video storyboard | §8 |

**What the registered proposal promised** (keep these, or say in the report why not): two methods
(tilt; complementary filter with gyro yaw), gyro bias calibration at startup, recenter button,
on-IMU fusion (SFLP game rotation vector) "used as a reference", cycles and time at 80 MHz, energy
estimate, WFI between samples, Stop mode on inactivity with IMU wake-up, DMA for UART "if time allows".
The proposal said 100 Hz; see D1.

**Grading arithmetic.** 4.0 base + A 0.5 + fusion 0.75 + DMA 1.0 + originality 1.0 = 7.25 → capped at 6.0.
So the extra-sensor bonus is unnecessary, and the SFLP reference / frequency sweep are insurance, not requirements.
Priority order: baseline deliverables → both algorithms validated + profiled → DMA → everything else.

---

## 1. System overview

```
                        SPI2 (PB13 SCK, PC3 MOSI, PB14 MISO, PB12 CS)
 ┌───────────────┐  ◄────────────────────────────────►  ┌──────────────────────────────────────┐
 │ LSM6DSV16BX   │  INT1 = data-ready  ──► PA12 (EXTI12)│ STM32L476RG @ 80 MHz                  │
 │ acc ±4 g      │  INT2 = wake-up     ──► PA11 (EXTI11)│                                       │
 │ gyro ±500 dps │                                      │  imu driver → algo A | B → mapping    │
 │ ODR 120 Hz    │                                      │  → link (USART2 TX via DMA, RX IT)    │
 └───────────────┘                                      │  buttons (polled), LEDs, power mgr    │
                                                        └──────────────┬───────────────────────┘
                                                                       │ USART2 PA2/PA3 → ST-LINK VCP (USB)
                                                        ┌──────────────▼───────────────────────┐
                                                        │ PC (Python)                          │
                                                        │  serial reader → overlay (red dot)   │
                                                        │                → console (commands)  │
                                                        │                → CSV logger → analysis│
                                                        └──────────────────────────────────────┘
```

**Per-sample pipeline (every 8.33 ms):**
IMU raises INT1 → MCU wakes from WFI → burst-read 12 bytes (gyro + accel) over SPI → run algorithm →
map angles to screen coordinates → poll buttons → format a ~20-byte line → start DMA → WFI until the next
data-ready.

**Estimated budget per sample** (to be replaced by measured values in `docs/measurements.md`):

| Step | Estimate | Note |
|---|---|---|
| SPI burst read (13 bytes incl. address) | ~20–40 µs | depends on SPI prescaler (IMU max 10 MHz) |
| Algorithm A / B | ~10²–10³ cycles each, i.e. ~5–20 µs | FPU; atan2f/sqrtf dominate |
| Formatting + DMA start | a few µs | integer formatting, no float printf |
| UART transfer of ~20 bytes @115200 | 1.74 ms | 20 × 10 bit / 115200; CPU-free with DMA |
| CPU idle (WFI) | ≈ 99 % of the period with DMA, ≈ 78 % without | this is the energy story |

The serial link, not the math, dominates active time unless TX runs on DMA. That is the main
engineering point of the report (§4).

---

## 2. Decisions

Each decision: what, why, what was rejected. Mark **confirmed** once you agree.

### D1 — Sample at 120 Hz, paced by the IMU's data-ready interrupt · confirmed
- **Why 120 Hz:** the LSM6DSV family's output data rates are 7.5, 15, 30, 60, 120, 240 … Hz; 100 Hz does not
  exist. 120 Hz is above a 60 Hz display refresh, so the dot moves smoothly, and a shorter step
  reduces gyro integration error.
- **Why IMU-paced:** a single clock defines the sample instants. Polling a 120 Hz sensor with a 100 Hz
  timer would skip 20 samples per second and give an irregular time step (8.3 or 16.7 ms).
- **Why not 240 Hz:** the MCU could easily do it (≈99 % idle at either rate), but nothing improves: a 60 Hz screen
  shows only 1 in 4 positions, hand motion is below ~10–12 Hz, and the sampling delay (max 8.3 → 4.2 ms) is small
  next to USB + OS + display. The cost doubles: active energy per second (DMA ≈ 0.25 → 0.49 mJ) and UART load
  (21 % → 42 %); the IMU also draws more at higher ODR.
- **Kept switchable:** `IMU_ODR_HZ` is the only place the rate is set; Δt is derived from it. A measured
  60/120/240 Hz comparison (energy, jitter) is a cheap optional extra result.
- **Rejected:** TIM interrupt + polling at 100 Hz (above); 60 Hz (visibly laggy pointer).
- Report wording: "fixed sample rate 120 Hz, window 1 s = 120 samples".

### D2 — Bare-metal, interrupt-driven main loop; no FreeRTOS · confirmed
- **Why:** there is one periodic pipeline and nothing concurrent to schedule. A superloop with
  `WFI` gives deterministic timing, clean cycle measurements and trivial sleep handling.
  FreeRTOS would add tick interrupts that wake the CPU (or require tickless-idle configuration) and
  context-switch overhead inside the measured active time.
- **Rejected:** FreeRTOS tasks + queue as in LAB09. It would be the right choice if more independent
  activities were added (e.g. audio + IMU).

### D3 — Algorithm A (simple): accelerometer tilt + exponential low-pass · confirmed
- roll = atan2(a_y, a_z), pitch = atan2(−a_x, √(a_y² + a_z²)); EMA on the angles with factor β.
- Mapping: roll → X, pitch → Y ("tilt mode").
- **Why:** an absolute angle with no drift, the cheapest meaningful estimator, and the natural baseline.
- **Known limits (they are results, not bugs):** cannot see yaw (rotation about gravity), so
  real "aiming" is impossible; hand acceleration is mistaken for tilt; β trades jitter against lag.

### D4 — Algorithm B (complex): complementary filter, gyro yaw for X · confirmed
- Pitch/roll: θ ← α·(θ + ω·Δt) + (1−α)·θ_acc with α ≈ 0.98 at Δt = 1/120 s (time constant ≈ 0.4 s).
- Yaw: ψ ← ψ + ω_z·Δt (no absolute reference exists, see D7).
- Mapping: yaw → X, pitch → Y, so it aims like a real pointer.
- **Why:** gives true pointing, rejects short linear accelerations, has one tunable parameter, and
  fits in ≤12 lines for the report snippet. It also counts as "sensor fusion" (+0.75).
- **Rejected:** Mahony/Madgwick quaternion filters (more cycles and harder to explain in 1.5 pages;
  their advantage, no gimbal lock, is irrelevant because a pointer stays well within ±60° pitch);
  Kalman filter (noise-model tuning effort with no visible benefit at this scale).
- Yaw is integrated about the sensor z axis. This is accurate while the board is held roughly flat;
  tilt-compensating it is a possible refinement, not a requirement.

### D5 — Same input for both algorithms; selectable at runtime · confirmed
- Normal mode runs only the selected algorithm (this is what the energy numbers describe).
- Compare/log mode runs **both** on every sample and streams raw IMU data + both outputs, giving a
  like-for-like comparison and the data set for validation.
- Profiling measures each algorithm separately (D11).

### D6 — Angles → normalised screen coordinates on the MCU · confirmed
- Output x, y as integers in [−1000, 1000] (clipped), linear gain: ±20° yaw (or roll) = full width,
  ±12° pitch = full height (tunable; the potentiometer can set the gain as a stretch item).
- **Why on the MCU:** the coordinate is the system's actuation output, and the PC stays a thin display.
  Normalised units make it independent of screen resolution.
- **Why linear and not tan():** a real laser hits a wall at d·tan(angle). At the ±20° edge the difference is
  about 4 % (tan 20° = 0.364 vs 0.349 rad), less towards the centre, and hard to see on screen, and the linear map is cheaper.

### D7 — Gyro bias calibration at boot + recenter button · confirmed
- Boot: hold still for 1 s (120 samples) → bias = mean gyro. If the variance is too high (the board
  moved), retry and show it on an LED.
- Recenter: a button press stores the current yaw/pitch as the screen centre.
- **Why:** with no magnetometer, yaw drift cannot be removed, only slowed. Removing the bias reduces it
  from the raw offset to the residual; recentering is what commercial air mice do.

### D8 — Link: USART2 via ST-LINK VCP, ASCII lines, TX by DMA · confirmed
- 115200 baud baseline (can be raised later; the VCP supports more).
- Stream line `P,<seq>,<x>,<y>,<flags>\n`. Example: `P,042,-0123,+0456,1\n` = 20 bytes.
  `seq` is a wrapping sample counter, so the PC detects dropped samples.
- Other line types: `I,…` info/log text, `S,…` profiling stats, `R,…` raw IMU (log mode), `E,…` errors.
- Commands from the PC: single characters received by interrupt: `a`/`b` select algorithm, `m` compare/log
  mode, `c` recalibrate, `r` recenter, `s` print stats, `z` force sleep, `h` help.
- **Why ASCII:** readable in any terminal (the lab `just uart_monitor` works as-is), trivial to parse,
  and the bandwidth is enough: 120 × 20 B = 2.4 kB/s ≈ 21 % of 115200 baud.
- **Why DMA:** blocking TX keeps the CPU busy ≈1.74 ms out of every 8.33 ms, which is wasted active energy.
  DMA lets the CPU sleep during the transfer. It is also the "+1.0 beyond the exercises" item.
- **Implementation detail:** a compile-time switch `LINK_TX_MODE = BLOCKING | DMA`, so both can be
  measured. Start in BLOCKING (easier to debug) and switch to DMA once the pipeline works.
- **No float printf:** newlib-nano needs `-u _printf_float` and it is slow; format scaled integers.
- **Rejected:** binary framed packets (smaller, but unreadable while debugging and not needed for bandwidth).

### D9 — Two levels of low power · confirmed
- **Level 1, while pointing:** `WFI` (Sleep mode) between data-ready interrupts and during DMA transfers.
- **Level 2, idle:** if |ω| stays below a threshold for 5 s → configure the IMU wake-up interrupt on INT2
  → enter **Stop 2** → wake on PA11 EXTI → restore the clock tree (`SystemClock_Config()`) →
  resume with the stored gyro bias.
- **Why Stop 2:** the lowest L476 mode that keeps SRAM and registers and can wake on a GPIO EXTI.
  Standby would reset the MCU, so the bias and state would be lost and need recalibration.
- **Why detect idle on the MCU:** a threshold and timeout in C are easy to tune and to show in the console.
  The IMU's own wake-up block is used only for waking.
- **Mapping to the brief's "active, then sleep for some seconds":** in use, every 8.3 ms period is one
  active burst plus sleep; when put down, it sleeps for seconds or minutes until moved.
- **Report caveat:** the brief's model charges sleep at 15 µW. In reality, Sleep mode (WFI with clocks on)
  draws far more than Stop 2. Say that you use the brief's number and what that assumption hides.
- **Practical:** call `HAL_DBGMCU_EnableDBGStopMode()` during development, or the debugger drops when
  the MCU enters Stop.

### D10 — Core clock 80 MHz · confirmed
- **Why:** the brief's reference frequency; also the shortest active time per sample.
- **Insight for the report:** with P = 0.5 mW/MHz × f and t = cycles/f, processing energy =
  0.5 nJ × cycles, **independent of f**. Under this model, frequency only changes latency. A measured
  frequency sweep (stretch S2) checks whether cycle counts change with flash wait states.

### D11 — Profiling with DWT CYCCNT · confirmed
- Measure only the algorithm function (not SPI, not UART), over ≥1000 consecutive samples; report
  min / mean / max cycles and time at 80 MHz.
- Separately measure SPI read time and CPU time for TX (blocking vs DMA) for the energy model.
- Interrupts can preempt the measured section: report the minimum, and confirm once with interrupts disabled
  around the call.
- "Operations": count floating-point operations and library calls per call by hand from the C code,
  and give operations/cycle as the brief asks. Optional: Tonbandgerät trace (LAB10) for a timeline figure.

### D12 — Code architecture: lab (LAB09) layout, HAL-free algorithm files · confirmed
```
Project/  (= GitHub repo virtual-laser-pointer, private until after 24 Dec)
├── BLUEPRINT.md            this file
├── AGENTS.md               rules for code agents (read by Claude Code and agy)
├── prompts/                log of every relevant prompt (see prompts/README.md)
├── private_docs/           git-ignored: course brief, proposal draft, explained guide
├── firmware/LaserPointer/  CubeMX CMake project, same layout as the labs (built with `just`)
│   ├── Core/, Drivers/, cmake/   CubeMX-generated; edit only inside USER CODE blocks
│   │                       (main.c calls app_init() / app_loop(), like task() in LAB11)
│   ├── Application/        ALL our code, like LAB09's Application/:
│   │   ├── app.c/h         state machine + main loop
│   │   ├── imu.c/h, link.c/h, buttons.c/h, power.c/h, profile.h, config.h   (use the HAL)
│   │   └── tilt.c/h, compfilter.c/h, mapping.c/h, calib.c/h               (pure C99, no HAL)
│   ├── Libs/               third-party code, only if needed (like RTOS/ in LAB09, Libs/ in LAB11)
│   ├── CMakeLists.txt      our files listed under target_sources, as in the labs
│   └── justfile            unchanged from the labs
├── host/                   pointer.py (overlay + console), logger.py, algo_ref.py, analysis/
├── tests/                  algorithm files compiled with gcc on the PC + replay tests against algo_ref.py
├── docs/                   measurements.md (every number with date, commit and conditions), figures/
└── report/                 report source + snippets (written by you)
```
- **Why the LAB09 layout:** same project files, build commands and folder name as the labs, so it is familiar
  to you and to the TAs, while our code stays visibly separate from the generated code.
- **Why the algorithm files contain no HAL:** they can be compiled and tested on the PC without the board, so
  agents can verify their work; the profiled function boundary is clean; the report snippets come straight
  from them. This is a file rule (no `main.h` include), checked by the host tests.
- **Rejected:** everything in `Core/Src` (LAB11 style: own and generated files mixed, agent rules fuzzy);
  separate `App/` + `Algo/` folders (works, but matches no lab).
- **Base project:** `firmware/LaserPointer/LaserPointer.ioc` is a copy of the plain `LAB10_LowPowerModes.ioc`
  (80 MHz from MSI+PLL, USART2 on PA2/PA3, LED1 PB6, LED2 PC7, PC13 EXTI, SysTick), renamed. `justfile`,
  `.clang-format`, `.clangd`, `.editorconfig` are copied unchanged from the labs. Everything else (`Core/`, `Drivers/`,
  `cmake/`, `CMakeLists.txt`, `CMakePresets.json`, startup file, linker script) is produced by CubeMX "Generate Code".
- **CubeMX setup (you do it, M0):**
  1. SPI2 Full-Duplex Master, hardware NSS off; pins **PB13** SCK, **PB14** MISO, **PC3** MOSI (pick these explicitly);
     8 bit, MSB first, prescaler 16 (5 Mbit/s), CPOL low, CPHA 1 edge (same as LAB00_SelfTest).
  2. PB12 GPIO_Output `IMU_CS`, initial level **High**; PB11 GPIO_Output `MATRIX_RCK`, level Low.
  3. PA12 GPIO_EXTI12 `IMU_INT1`, PA11 GPIO_EXTI11 `IMU_INT2`, both rising edge; EXTI15_10 interrupt stays enabled.
  4. PC13 from GPIO_EXTI13 to GPIO_Input `BTN_UP`; PC9 GPIO_Input `BTN_DOWN`; PC1 GPIO_Input `BTN_R` (no pull, as in the labs).
  5. USART2 115200 8N1; DMA request USART2_TX (DMA1 Channel 7, memory→peripheral, normal, byte); enable USART2 global
     interrupt (DMA1 channel 7 interrupt is added automatically).
  6. Keep toolchain CMake; Generate Code.
  7. After generating: list `Application/*.c` under `target_sources` and `Application` under
     `target_include_directories` in `CMakeLists.txt`; call `app_init()` / `app_loop()` from `main.c` USER CODE blocks.
- The IMU read code in `LAB00_SelfTest/Tests/src/test_imu.c` is the reference for the SPI driver.
- You make the CubeMX changes yourself; agents only list settings. Generated code stays reproducible.

### D13 — Host app: Python + pyserial + PySide6 overlay · confirmed
- A frameless, translucent, always-on-top, **click-through** full-screen window draws the dot, so slides stay
  usable underneath. A console thread sends commands and prints `I/S/E` lines. The logger writes CSV.
- **Why PySide6:** you are on Windows; Qt does transparency and click-through
  (`WindowTransparentForInput`) reliably. tkinter's transparent colour key cannot pass clicks through
  without win32 calls.
- **Fallback:** move the OS cursor instead (pyautogui) if the overlay misbehaves (multi-monitor, DPI scaling).

### D14 — Sensor configuration · confirmed
- Accelerometer ±4 g, gyroscope ±500 dps (hand rotations stay well below), both 120 Hz high-performance mode,
  block data update on, auto-increment on, data-ready on INT1.
- **Why:** ±4 g keeps resolution while allowing for hand jerks. ±500 dps gives 17.5 mdps/LSB, plenty for
  a pointer; ±250 dps could clip on fast swings.

### D15 — SFLP reference (on-IMU fusion) is a stretch goal · confirmed
- The mandatory validation is the PC replay + physical tests (§5). The game rotation vector from the IMU's
  SFLP block needs FIFO configuration and quaternion decoding. Do it only after M3, as an extra comparison
  line ("fusion on sensor vs on MCU"). The proposal mentions it, so either do it or state briefly why it was dropped.

### D16 — Board UI · confirmed
- Buttons are **polled once per sample** (120 Hz): BTN_UP (PC13) = recenter, BTN_DOWN (PC9) = laser on/off,
  BTN_R (PC1) = switch A/B.
- **Why polling:** it debounces for free at the sample rate, and it avoids an EXTI conflict (BTN_L on PB0
  and BTN_ENTER on PH0 share EXTI line 0).
- LED1 = algorithm (off A / on B), LED2 = calibrating (blink) / error (fast blink).
- Do not toggle the LED-matrix latch (PB11, RCK) while using SPI2; the matrix shift register shares MOSI/SCK.

---

## 3. Firmware behaviour

```
 BOOT ──► INIT (clocks, SPI, IMU, UART) ──► CALIBRATE (1 s still) ──► ACTIVE ◄────────────┐
                                               ▲   fail: retry           │ |ω|<thr for 5 s │
                                               │                         ▼                 │
                                          'c' command               ENTER_STOP2            │
                                                                         │ INT2 wake-up    │
                                                                         ▼                 │
                                                                    RESUME (clocks) ───────┘
```

Main loop (ACTIVE), in outline:
```c
for (;;) {
    while (!imu_drdy_flag) __WFI();          // sleep until the IMU has a sample
    imu_drdy_flag = 0;
    imu_read(&s);                              // 12-byte SPI burst
    PROFILE_BEGIN();
    algo_step(active_algo, &s, &angles);       // A or B (or both in compare mode)
    PROFILE_END(active_algo);
    mapping(&angles, &xy);
    buttons_poll(); handle_commands();
    link_send_position(seq++, &xy);            // blocking or DMA (D8)
    power_check_idle(&s);                      // may enter Stop 2 (D9)
}
```

---

## 4. Energy model (fill in with measured numbers)

Brief: P_active = 0.5 mW/MHz × f = 40 mW at 80 MHz; P_sleep = 15 µW; E = P × t.

**View 1 — one 1 s window while pointing (120 samples):**
- t_active = 120 × (t_spi + t_algo + t_tx_cpu); t_sleep = 1 s − t_active
- E = 40 mW × t_active + 15 µW × t_sleep; compute separately for A and B, and for BLOCKING vs DMA TX.
- Expected shape (model, not measured): blocking TX → t_active ≈ 120 × 1.79 ms ≈ 0.215 s → ≈ 8.6 mJ per window.
  DMA → t_active ≈ 120 × ~50 µs ≈ 6 ms → ≈ 0.25 mJ. The algorithm choice A vs B changes this by only
  a few µJ. Showing this ordering with real numbers is the core result.

**View 2 — usage scenario:** e.g. a 60 s period with 40 s pointing and 20 s idle (5 s timeout, then Stop 2).
Shows what the inactivity sleep is worth.

`host/analysis/energy.py` takes the measured times from `docs/measurements.md` and prints both tables,
so the numbers in the report are reproducible.

---

## 5. Validation and measurement plan

| ID | Test | Procedure | Metric |
|---|---|---|---|
| V1 | Static noise | board on the table, 30 s, both algorithms (compare mode) | std of x, y (screen %) |
| V2 | Hand-held jitter | aim at a fixed target, 10 s | std of x, y |
| V3 | Angle accuracy | known tilts (phone inclinometer or a wedge): 0°, ±15°, ±30° | error in degrees |
| V4 | Responsiveness | quick step tilt; time to reach 90 % of the final value | ms (A's EMA lag vs B) |
| V5 | Yaw drift | still for 120 s after calibration, with and without bias removal | °/min |
| V6 | Linear-acceleration rejection | slide the board sideways without rotating it | false pointer motion A vs B (good demo moment) |
| V7 | Implementation correctness | replay logged raw data through algo_ref.py and the gcc-built algorithm files | max abs difference |
| V8 | Link integrity | 10 min stream, check `seq` | dropped samples |
| P1 | Algorithm cycles | DWT, ≥1000 samples, 80 MHz | min/mean/max cycles, µs, ops/cycle |
| P2 | Pipeline times | DWT around SPI read and TX (blocking vs DMA) | µs |
| S1 | *(stretch)* SFLP reference | stream the IMU game rotation vector next to B | angle difference |
| S2 | *(stretch)* Frequency sweep | 16 / 32 / 48 / 80 MHz: cycles and energy | measured energy vs frequency (+1.0 item) |

Every result goes into `docs/measurements.md` with date, firmware commit, clock, mode and a one-line procedure.

---

## 6. Milestones (today is Thu 10 Dec; Q&A Mon 14 Dec; submission Thu 24 Dec 23:59)

| # | When | Goal | Definition of done | You decide / do | Agent does |
|---|---|---|---|---|---|
| M0 | Thu 10 – Fri 11 | Bring-up | Raw IMU at 120 Hz on the PC, `seq` without gaps, ~1 g at rest, gyro ≈ 0 | CubeMX config; confirm D1, D2, D8, D14 | IMU driver, DRDY ISR, link (blocking), raw plot script |
| M1 | Fri 11 – Sat 12 | Algorithm A + display | Dot follows tilt; console commands work; host tests pass for A | gains, β | tilt.c, mapping.c, pointer.py, tests |
| M2 | Sat 12 – Sun 13 | Algorithm B + profiling | B aims with yaw; calibration + recenter; P1 numbers; first energy table | α for B, idle threshold | compfilter.c, calib.c, profile.h, energy.py |
| Q&A | Mon 14 | Show demo + numbers | Ask: is WFI-per-sample OK as "sleep"? Is charging WFI at 15 µW acceptable? | you | — |
| M3 | Mon 14 – Thu 17 | DMA + Stop 2 + validation | DMA vs blocking measured; Stop 2 wake-up works; V1–V8 done | which results go in the report | DMA link, power.c, analysis scripts |
| M4 | Thu 17 – Sat 19 | Stretch (optional) | S1 and/or S2, potentiometer gain | whether to do any | implementation |
| M5 | Sat 19 – Tue 22 | Report + video | Report ≤1.5 pages + snippets; video ≤60 s | **write the report yourself** | figures, tables, number checks only |
| — | Wed 23 – Thu 24 | Buffer + submission | Uploaded to Moodle | you | — |

If M2 slips past the Q&A, cut M4 entirely before touching M3.

---

## 7. Working with agents

- One milestone per session; start each session by pointing the agent at `BLUEPRINT.md` and `AGENTS.md`.
- Every prompt that produces code, a decision or a number is logged in `prompts/` (format in `prompts/README.md`).
- The agent must explain any deviation from a decision and wait for you, rather than changing it silently.
- You review every diff in the algorithm files (`tilt.c`, `compfilter.c`, `mapping.c`, `calib.c`) line by line. It is what you defend in the report and at Q&A.
- The brief says LLM-generated report text earns no points: agents produce numbers, plots and checks, never report prose.

---

## 8. Report and video map

**Report (≤1.5 pages):**
1. Goal & setup: pointer; LSM6DSV16BX over SPI; 120 Hz, 1 s window; 80 MHz; UART/DMA to the PC. (D1, D8, D10)
2. Algorithms: A and B and why (D3, D4); one sentence on rejected options.
3. Results: validation V1/V4/V5/V6 in one small table; P1 cycles/time/ops-per-cycle; energy View 1 (A vs B, blocking vs DMA) and View 2.
4. Discussion: the link dominates energy, not the math; A cannot aim; yaw drift without a magnetometer; which method to ship and why.
Snippets: the core of `tilt_step()` and `cf_step()` (in `compfilter.c`), ≤12 lines each.

**Video (≤60 s, from the kickoff slide):** 0–10 s goal · 10–40 s live: tilt mode, then switch to B with the
button/console, sideways slide (V6), put it down → sleep → pick it up → wake · 40–55 s one table: cycles A/B, energy
blocking vs DMA · 55–60 s takeaway.

---

## 9. Risks

| Risk | Mitigation |
|---|---|
| Debugger disconnects in Stop mode | `HAL_DBGMCU_EnableDBGStopMode()` during development |
| Clocks wrong after Stop 2 wake | Call `SystemClock_Config()` first thing after wake; UART baud check |
| SPI shared with the LED matrix | Keep RCK (PB11) idle; CS (PB12) high at init |
| Float printf missing/slow | Integer formatting only |
| Overlay issues (DPI, multiple monitors) | Qt logical coordinates; cursor-move fallback (D13) |
| Yaw drift larger than expected (temperature) | Recenter button; report it honestly as a limitation |
| Time | Strict priority order (§0); M4 is the first thing cut |

---

## 10. Open questions — answered 2026-12-11

1. 120 Hz instead of the proposal's 100 Hz: **confirmed** (D1). Mention it in the report.
2. Gains: start with ±20° horizontal / ±12° vertical = full screen; tune by hand (D6, `config.h`).
3. Idle timeout 5 s; the idle threshold is set from measured table vs hand-held gyro data (R9); wake-up threshold 62.5 mg, tuned by hand.
4. S1 (SFLP reference): optional, M4 only, via the lab driver (R2). If dropped, say so in one sentence in the report.
5. Git: done — `Project/` is the `virtual-laser-pointer` repo. Commit after each part/agent session.

---

## 11. Implementation refinements (added with the implementation handout, confirmed 2026-12-11)

These do not change any decision above; they fix the details an implementation needs. The handout explains each one.

- **R1 — IMU registers.** Software reset first (the IMU survives MCU resets), then `CTRL3=0x44` (BDU, IF_INC),
  `CTRL4=0x02` (**pulsed** data-ready, so a missed read cannot freeze the edge-triggered EXTI), `CTRL6=0x02` (±500 dps),
  `CTRL8=0x01` (±4 g), `CTRL1=CTRL2=IMU_ODR_CODE` (high-performance, 120 Hz), `INT1_CTRL=0x02` (gyro data-ready on INT1).
  One 12-byte burst from 0x22 per sample. **The accelerometer outputs are stored Z, Y, X** (0x28–0x2D) on this part.
- **R2 — Own minimal SPI driver** (`imu.c`, ~10 registers) with addresses taken from the lab driver
  (`Labs/LAB09_Queues/.../Drivers/lsm6dsv16bx`). The full lab driver is copied into `Libs/` only for S1 (SFLP + FIFO).
- **R3 — Axes and signs live in `config.h`, never in the algorithms.** Shared pure types and the raw→unit conversion are in
  `algo_types.h`. `mapping.c` takes a horizontal and a vertical angle; `app.c` picks them per algorithm and per nose axis
  (`MAP_NOSE_AXIS`, `MAP_SIGN_H_A`, `MAP_SIGN_H_B`, `MAP_SIGN_V`, determined experimentally). One `map_t` (centre) per algorithm.
- **R4 — Link: one transmission per sample.** The P/R line plus as many *complete* queued text lines as fit in
  `LINK_FRAME_BYTES = LINK_BAUD/10/IMU_ODR_HZ − 8` (88 B). `printf` → `_write()` → text queue, so it is safe in DMA mode.
  DMA uses two frame buffers; if the previous frame is still sending, the new one is dropped and counted (never wait).
  `seq` counts stream lines. P-line flags: bit 0 laser visible, bit 1 algorithm B, bit 2 sample missed. Extra command `l` (laser).
- **R5 — Log mode** streams `R,seq,gx,gy,gz,ax,ay,az,rollA,pitchA,rollB,pitchB,yawB` (raw LSB, gyro without bias,
  angles in 0.01°; ≤83 B) instead of P lines, and prints `I,bias,…` (mdps) when entered, so every log can be replayed on the PC.
- **R6 — Stop 2 sequence.** Drain the link; data-ready off, gyro off, latched wake-up (slope filter) on INT2
  (`TAP_CFG0=0x01`, `WAKE_UP_THS=8` → 62.5 mg, `FUNC_EN=0x80`, `MD2_CFG=0x20`, read `ALL_INT_SRC`); clear EXTI and NVIC pending;
  LEDs off; suspend tick; Stop 2; `SystemClock_Config()`; resume tick; disarm (read `ALL_INT_SRC`), gyro and data-ready on.
  After wake: drop settle samples, re-anchor both filters from the accelerometer, **recenter** both maps; bias kept.
- **R7 — Profiling.** Reported numbers come from the Release build (`-Os`, `cmake --preset Release`); Debug (`-O0`) once as a side
  result. ISR cost is measured with DWT hooks in the IRQ handlers' USER CODE blocks. Sleep between samples uses a race-free
  `__disable_irq(); while(!new) { __WFI(); __enable_irq(); __disable_irq(); }` loop with plain `__WFI()`
  (not LAB10's `PWR_LOWPOWERREGULATOR_ON`, which selects low-power run, illegal at 80 MHz).
- **R8 — `app_loop()` is one pass** (one sample or event), called from the CubeMX `while(1)`; `app_init()` from USER CODE 2.
- **R9 — Data-driven thresholds.** `CALIB_MAX_STD_DPS` ≈ 5× the measured static gyro std; `IDLE_GYRO_DPS` between the measured
  table and hand-held distributions of max |ω|. Filter coefficients derive from time constants: β = Δt/(τ_A+Δt), α = τ_B/(τ_B+Δt).
