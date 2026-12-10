# m1807ha-thermal-guard

Minimal, zero-dependency **vanilla C11** thermal governor and emergency watchdog for the **ASUS Vivobook 18 M1807HA** (AMD Ryzen 7 260 / Radeon 780M, HawkPoint1) on Linux.

- **~35 KB binary**, ~250 KB RSS, libc-only (no Python, no runtime, no dynamic allocation in the poll loop).
- **Zero steady-state disk/journal writes** (logs only startup, mode/clock changes, errors, and shutdown).

## The Hardware Bug

On BIOS `M1807HA.323` / EC `3.22`, sustained heavy 3D/iGPU load in `balanced` mode causes a sudden, unlogged hardware power cut:

- The EC caps the fan at **3600 RPM** even while `Tctl` sits flat at `95.5 °C` (`acpitz = 95.0 °C`, well below `TZ01`'s `_HOT = 100 °C` / `_CRT = 110 °C`, so Linux never receives an ACPI thermal trip).
- ASUS leaves `sppt_apu_only = 54 W` in every `platform_profile` (even `quiet`), so heavy iGPU loads keep dumping ~38–54 W into the chassis while internal heat-soak (proxied by DDR5 `spd5118`) climbs past `71–74 °C` until an unexposed EC/VRM hardware trip cuts power instantly.
- Meanwhile, the DSDT already implements a 4th Vivobook fan mode (`DEVS(0x00110019, 3)`, "Full-Speed") that unlocks up to **6400 RPM** (`+2800 RPM` over Balanced), and `amdgpu`'s `smu_v13_0_4` exposes direct SMU iGPU clock capping via `pp_od_clk_voltage` (`SMU_MSG_SetSoftMaxGfxClk`) without hurting `FCLK` memory bandwidth.

## How It Works

Polls DDR5 `spd5118` (`hwmon*/temp1_input`) every 2 seconds:

| Mode | Trigger | Action |
|---|---|---|
| **NORMAL** | `< 58.0 °C` (exit `<= 54.5 °C`) | Stock `auto` GPU (`800–2700 MHz`), CPU `boost=1`, `AUTO` fan |
| **GOVERN** | `>= 58.0 °C` | Engages Full-Speed fan (up to **6400 RPM**) via `pwm1_enable=0` (with automatic debugfs `DEVS(0x00110019, 3)` fallback on stock kernels), disables CPU boost spikes (`boost=0`), and runs a 14 s closed-loop GPU `SCLK` governor (`2100 MHz` start, `1100–2500 MHz` range, full `FCLK` kept intact) targeting `65.5–66.5 °C` DDR5 equilibrium |
| **EMERGENCY** | `>= 68.5 °C` (exit `<= 66.5 °C`) | Forces `amdgpu` `power_dpm_force_performance_level=low` (`800 MHz` + min `FCLK`/`SOCCLK`) + CPU `1.6 GHz` (~11–12 W) while keeping Full-Speed fan |
| **POWEROFF** | `>= 70.0 °C` (x2 samples) or `>= 71.0 °C` | Keeps clamps engaged, calls `sync()`, runs `systemctl poweroff --ignore-inhibitors --no-block` (with `--force` and direct `reboot(POWER_OFF)` fallbacks) before the EC can yank power |

### Measured Result (14 min continuous UE5 load on M1807HA)
- **Before:** Fan stuck at `3600 RPM`, `Tctl = 95.5 °C`, unlogged hard power cut within minutes.
- **After:** Fan ramps to `5400–6400 RPM`, GPU holds **`1900–2500 MHz`**, `Tctl` drops to **`61–75 °C`**, DDR5 holds **`64–67 °C`**, **0 power cuts**.

## Build, Self-Test & Install

```bash
make
./m1807ha-thermal-guard --dry-run --once
sudo ./m1807ha-thermal-guard --self-test   # safely exercises all actuators & restores defaults
sudo make install
sudo systemctl daemon-reload
sudo systemctl enable --now m1807ha-thermal-guard
```

Check status / transitions:
```bash
systemctl status m1807ha-thermal-guard
journalctl -u m1807ha-thermal-guard -b --no-pager
```

## Related Upstream Kernel Patches

This daemon pairs cleanly with three upstream Linux kernel patches developed on the same machine:
1. `ACPI: battery`: report discharging when `_BST` `state == 0` with nonzero rate on battery (Kernel Bugzilla `#222304`).
2. `platform/x86/amd/pmf`: fix out-of-bounds STT limit read in `SLIDER_OP_GET`.
3. `platform/x86: asus-wmi`: expose Vivobook full-speed fan (`0x00110019` mode `3`) via `pwm1_enable=0` (when present, this daemon uses `pwm1_enable` directly without touching debugfs).

## License

MIT
