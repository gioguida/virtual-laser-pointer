# Virtual Laser Pointer

STM32L476RG + PBL shield (LSM6DSV16BX IMU @ 120 Hz) streaming orientation over UART to a PC display.
Design decisions and milestones live in [`BLUEPRINT.md`](BLUEPRINT.md).

## Layout

- `firmware/LaserPointer/` — STM32 CubeMX + CMake firmware (`Application/` holds our code)
- `host/` — Python tools (`uv`-managed): serial link, logger, overlay, analysis scripts
- `tests/` — Host C/Python algorithm replay tests
- `docs/` — Measurements log (`docs/measurements.md`) and figures
- `report/` — Final report and code snippets

## Firmware

From `firmware/LaserPointer/`:

```powershell
just configure          # configure Debug build
just build              # build Debug
just flash              # build and flash over ST-LINK
```

Release build (`-Os`, used for profiling):

```powershell
cmake --preset Release
cmake --build --preset Release
```

## Host tools (`uv`)

From `host/`:

```powershell
uv sync                                                      # install deps into .venv
uv run logger.py COM4 -o logs/still_60s.csv --seconds 60     # log stream (close other COM monitors first)
uv run analysis/plot_raw.py logs/still_60s.csv               # plot accel/gyro and print stats
```

Find the ST-LINK port on Windows (PowerShell):

```powershell
Get-CimInstance Win32_PnPEntity | Where-Object { $_.Name -match 'COM\d+' } | Select-Object Name
```

## Serial protocol (115200 8N1)

- **Lines from board:** `P` pointer `(seq, x, y, flags)`, `R` raw/compare log, `I` info, `S` stats, `E` errors.
- **Commands (single key):** `h` help, `s` stats, `a`/`b` algorithm A/B, `m` log mode, `c` calibrate, `r` recenter, `l` laser on/off, `z` Stop 2 sleep.
