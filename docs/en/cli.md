# CLI Guide (`motor_cli`)

<!-- channel-compat-note -->
## Channel Compatibility (PCAN + CANable candleLight/gs_usb + MCU Serial Bridge + Damiao Serial Bridge + DM_Device)

- Linux SocketCAN uses prepared interfaces directly: `can0`, `can1`. For CANable, use candleLight/gs_usb firmware so it appears as a SocketCAN interface such as `can0`.
- Use PCAN or CANable candleLight/gs_usb for standard CAN.
- Damiao-only CAN-FD transport is available in CLI (`--transport socketcanfd`), independent from classic `socketcan`.
- Damiao-only adapter transports are available in CLI: serial bridge (`--transport dm-serial --serial-port /dev/ttyACM0 --serial-baud 921600`) and DM_Device SDK (`--transport dm-device --dm-device-type usb2canfd|usb2canfd-dual|linkx4c --dm-channel 0|1|2|3`; Damiao motors only; adapter must be in USB mode).
- Generic MCU UART-to-CAN bridge: `--transport mcu-serial --serial-port /dev/ttyACM0 --serial-baud 921600`. Note this is a different protocol from the Damiao-only `dm-serial` bridge: `mcu-serial` relays classic CAN frames through the bridge firmware, while `dm-serial` carries the Damiao serial protocol. It covers all classic-CAN vendors (damiao / robstride / myactuator / hightorque / huayi; hexfellow is CAN-FD-only and not supported); the bridge firmware proactively reports structured link status on bus-off / TX failure / RX drop, and all four frontends (motor_abi / Python / motor_cli / ws_gateway) support it.
- On Linux SocketCAN, do not append bitrate in `--channel` (for example `can0@1000000` is invalid).
- On Windows (PCAN backend), `can0/can1` map to `PCAN_USBBUS1/2`; optional `@bitrate` suffix is supported.

Transport legend:
- `[STD-CAN]` => `--transport auto|socketcan`
- `[CAN-FD]` => `--transport socketcanfd`
- `[MCU-SERIAL]` => `--transport mcu-serial`
- `[DM-SERIAL]` => `--transport dm-serial`
- `[DM-DEVICE]` => `--transport dm-device`

`[CAN-FD]` note: integrated transport path, but motor validation matrix is not declared yet.

## Debugging Guide

- For deterministic PCAN + CANable candleLight/gs_usb troubleshooting, see [can_debugging.md](can_debugging.md).

## Build

```bash
cargo build -p motor_cli --release
```

## Common

- `--vendor damiao|robstride|hightorque|myactuator|hexfellow|huayi|all`
- `--transport auto|socketcan|socketcanfd|mcu-serial|dm-serial|dm-device` (`dm-serial`/`dm-device` are Damiao-only; `mcu-serial` is the generic MCU UART-to-CAN bridge covering classic-CAN vendors; `socketcanfd` required for Hexfellow; Huayi is classic-CAN only: `auto|socketcan|mcu-serial`)
- `--channel can0`
- `--serial-port /dev/ttyACM0 --serial-baud 921600` (used with `--transport mcu-serial` or `--transport dm-serial`)
- `--dm-device-type usb2canfd|usb2canfd-dual|linkx4c --dm-channel 0|1|2|3` (used with `--transport dm-device`; in scan mode, omit `--dm-channel` to scan all channels on the selected adapter)
- `--motor-id <id>`
- `--loop <n> --dt-ms <ms>`

## Damiao

```bash
cargo run -p motor_cli --release -- \
  --vendor damiao --channel can0 --model 4340P --motor-id 0x01 --feedback-id 0x11 \
  --mode mit --pos 0 --vel 0 --kp 20 --kd 1 --tau 0 --loop 50 --dt-ms 20
```
`[STD-CAN]`

```bash
# Damiao over serial bridge
cargo run -p motor_cli --release -- \
  --vendor damiao --transport dm-serial --serial-port /dev/ttyACM1 --serial-baud 921600 \
  --model 4310 --motor-id 0x04 --feedback-id 0x14 \
  --mode mit --verify-model 0 --ensure-mode 0 \
  --pos 0.5 --vel 0 --kp 20 --kd 1 --tau 0 --loop 80 --dt-ms 20
```
`[DM-SERIAL]`

```bash
# Generic MCU UART-to-CAN bridge scan (XIAO-C5 style USB-serial CAN bridge; a different protocol from Damiao dm-serial)
cargo run -p motor_cli --release -- \
  --vendor robstride --transport mcu-serial --serial-port /dev/ttyACM0 --serial-baud 921600 \
  --mode scan --start-id 1 --end-id 16
```
`[MCU-SERIAL]`

```bash
# Damiao over dedicated CAN-FD transport
cargo run -p motor_cli --release -- \
  --vendor damiao --transport socketcanfd --channel can0 \
  --model 4310 --motor-id 0x04 --feedback-id 0x14 \
  --mode mit --verify-model 0 --ensure-mode 0 \
  --pos 0.5 --vel 0 --kp 20 --kd 1 --tau 0 --loop 80 --dt-ms 20
```
`[CAN-FD]`

## Hexfellow

```bash
# Hexfellow scan (CAN-FD path)
cargo run -p motor_cli --release -- \
  --vendor hexfellow --transport socketcanfd --channel can0 \
  --mode scan --start-id 1 --end-id 32
```
`[CAN-FD]`

```bash
# Hexfellow status query
cargo run -p motor_cli --release -- \
  --vendor hexfellow --transport socketcanfd --channel can0 \
  --model hexfellow --motor-id 1 --feedback-id 0 \
  --mode status
```
`[CAN-FD]`

## RobStride

```bash
cargo run -p motor_cli --release -- \
  --vendor robstride --channel can0 --model rs-00 --motor-id 127 --mode ping
```

```bash
cargo run -p motor_cli --release -- \
  --vendor robstride --channel can0 --model rs-00 --motor-id 127 \
  --mode mit --ensure-strict 1 --pos 0.5 --vel 0 --kp 20.0 --kd 0.5 --tau 0 --loop 100 --dt-ms 20
```

```bash
cargo run -p motor_cli --release -- \
  --vendor robstride --channel can0 --model rs-00 --motor-id 127 \
  --mode pos-vel --pos 1.5 --vlim 1.0 --loc-kp 5.0 --loop 1 --dt-ms 20
```

## HighTorque (native `ht_can` v2.0.0)

Supported modes:

- `scan`
- `read` / `ping`
- `mit` (unified interface)
- `pos` / `vel` / `tqe` (torque mode `05 13`: `--tau <Nm>` physical units, model torque-coeff compensated)
- `pos-vel-tqe`
- `pos-vel-acc` (trapezoid `07 2d`, firmware v4.6.0+): `--pos <rad> --vlim <rad/s> --acc <rad/s^2>`
- `volt` (DQ voltage mode `01 00 08 05 1B`): `--volt <V>` (0.1 V/LSB, Q component only per protocol)
- `cur` (DQ current mode `01 00 09 05 1C`): `--cur <A>` (0.1 A/LSB)
- `set-mode` (run mode switch `01 00 <mode>`): `--run-mode <0-17>` (table 2; 0 = stop & clear error, 8 = DQ voltage, 9 = DQ current, 10 = position, 15 = brake)
- `read-reg` (generic register read, `17` family): `--addr <hex|dec>` required, `--count` (1-3, default 1); since 2026-10-22 reads are **fixed Int16** (`--ty` removed, passing it errors out) and return **converted physical values** (pos/vel/acc in rad-family units, torque in N·m via model k, current/voltage/temperature/PWM/PID per their scales; unclassified registers return raw 1:1); each output line carries that row's register name and unit; the address must be in the parameter table (the 43 xlsx-listed registers within 0x00-0x45) — missing (缺号) and out-of-table addresses are rejected for both read and write
- `write-reg` (generic register write `05 <addr> <val16>`): `--addr` required (must also be in the parameter table; missing/out-of-table addresses are rejected), `--value <int16>`, `--config` (0/1; 1 = config class via extended frame, default 0 via the control channel)
- `periodic-report` (periodic status report `05 B4 02 <t_ms>`): `--period-ms` (>=1 enables the motor-initiated status stream, 0 stops; `timed-read` remains a legacy alias)
- `stop` / `brake` (run mode 15, all phases shorted damping brake) / `rezero` / `conf-write`

Unit interface (aligned with other vendors):

- `--pos` in `rad`
- `--vel` in `rad/s`
- `--tau` in `Nm`
- `--kp`, `--kd` are packed into the v2.0.0 MIT bit-packed frame (firmware v4.6.0+; ranges kp ±400, kd ±100; values beyond range saturate)

Raw interface (debug, position/velocity only):

- `--raw-pos`, `--raw-vel` (torque/voltage/current are physical-only `--tau`/`--volt`/`--cur`; encoding is vendor-side)

Per-loop state feedback (2026-11-13, default on): HT control frames carry no status reply (the motor ACKs with an empty DLC=0 frame), so after each send of a control-target mode (`pos`/`vel`/`tqe`/`mit`/`volt`/`cur`/`pos-vel-tqe`/`pos-vel-acc`/`stop`/`brake`) the CLI issues the vendor's two-read synthesized state query (`17 01` pos/vel/tq + `16 0E` temp/fault, ~1.5ms on the bus) and prints a **DM/RS-aligned single `#i` line**: state + command echo (`cmd_*`) + error fields (`e_pos`/`e_vel`/`e_tau`), e.g. `#0 id=2 arb=0x200 pos=+0.123 vel=+0.499 torq=+0.050 status=0 fault=0 temp=31.0C cmd_vel=+0.500 e_vel=+0.001` (`arb` is the reply frame's arbitration ID: motor id in the high byte, destination host in the low byte — motor 2 replies as 0x200; the query frames' send ID, extended `0x8000|id`, never appears here). `--feedback 0` restores the send-only behavior (still one `#i cmd_*` echo line per iteration); `--feedback-timeout-ms` (default 200) bounds each wait. HT has a single temperature register, so the state line prints one `temp` field (no t_mos/t_rotor pair).

Auto-stop after the loop (2026-11-13, DM/RS-aligned): control-target modes (`pos`/`vel`/`tqe`/`mit`/`volt`/`cur`/`pos-vel-tqe`/`pos-vel-acc`) disable the motor (run mode 0) before the CLI exits — HT motion commands are latched targets, so without this, `--mode vel --loop 40` leaves the motor spinning the last target after exit. `stop`/`brake` already leave a safe state, and query/config modes (ping/read/read-reg/write-reg/set-mode/rezero/conf-write/periodic-report) must not fire a surprise stop frame — those exit with a bus-only teardown.

Examples:

```bash
# Scan IDs
cargo run -p motor_cli --release -- \
  --vendor hightorque --channel can0 --mode scan --start-id 1 --end-id 32
```

```bash
# Read status (prints pos_rad / vel_rad_s)
cargo run -p motor_cli --release -- \
  --vendor hightorque --channel can0 --motor-id 1 --mode read
```

```bash
# Move to +180 deg (pi rad), with velocity/torque limits
cargo run -p motor_cli --release -- \
  --vendor hightorque --channel can0 --motor-id 1 \
  --mode mit --pos 3.1415926 --vel 0.8 --tau 0.8
```

```bash
# Stop
cargo run -p motor_cli --release -- \
  --vendor hightorque --channel can0 --motor-id 1 --mode stop
```

```bash
# Trapezoid move to +90 deg, vlim 1 rad/s, acc 2 rad/s^2
cargo run -p motor_cli --release -- \
  --vendor hightorque --channel can0 --motor-id 1 \
  --mode pos-vel-acc --pos 1.5708 --vlim 1.0 --acc 2.0
```

```bash
# Read 3 consecutive registers (pos/vel/torque; fixed Int16, returns converted physical values rad/rad·s⁻¹/N·m)
cargo run -p motor_cli --release -- \
  --vendor hightorque --channel can0 --motor-id 1 \
  --mode read-reg --addr 0x01 --count 3
```

## MyActuator

```bash
cargo run -p motor_cli --release -- \
  --vendor myactuator --channel can0 --model X8 --motor-id 1 --feedback-id 0x241 \
  --mode status --loop 20 --dt-ms 50
```

```bash
# Set current position as zero (power-cycle actuator to apply persistently)
cargo run -p motor_cli --release -- \
  --vendor myactuator --channel can0 --model X8 --motor-id 1 --feedback-id 0x241 \
  --mode set-zero --loop 1
```

## Huayi (CANopen/CiA402 over classic CAN)

`motor_id` is the CANopen node id (1..=127); `model` is a label only (default `huayi-joint`); `feedback_id` defaults to 0 (reuses the node id).

Supported modes:

- `scan` (node scan): `--start-id` (default 1) / `--end-id` (default 127)
- `status` (full query: 6041h/6061h/603Fh + 6064h/606Ch/6077h)
- `enable` / `disable` / `stop` (controlled stop) / `quick-stop` (CW bit2) / `clear-error`
- `mit` / `mit-compressed` (RPDO4 compressed fast path; first call auto-remaps RPDO4, reads the 2004h ranges and SDO-seeds the control word before the enable edge — the power-on 0x0 word would lunge the motor; after any compressed command the `mit` slow path auto-restores the 2003h source) / `pos-vel` / `vel` / `torque` (`--tau <Nm>`)
- `zero` / `set-zero` / `preset` (3001h position preset: `zero` is an alias of `set-zero` and auto-disables first; `preset` takes `--preset-rev <±0.5>`)
- `save` / `restore` (1010h store / 1011h restore)
- `set-node-id`: `--set-motor-id <1..=127>` (2001h; applies after store + power cycle)
- `history` (1003h error-history walk, printed as `0x{:04X}`)
- `report`: `--period-ms` (>=1 enables the TPDO status stream, 0 stops)
- `nmt`: `--nmt-cmd 0x01|0x02|0x80|0x81|0x82 --nmt-node <0..=127>` (0 broadcasts)
- `read-obj` / `write-obj`: `--index 0x6041 --sub 0x00 --ty u8|i8|u16|i16|u32|i32|f32 [--value ...]` (`--index` accepts hex/dec)

Control modes (`mit` / `mit-compressed` / `pos-vel` / `vel` / `torque`) activate the TPDO stream automatically while looping (10 ms event timer) and print one cached-state line per iteration (`#i node=1 pos=+0.123 vel=+0.456 ... status=0x0237(MIT 5) ...`) — same loop-output shape as dm/rs. CANopen decouples commands from feedback, so state comes from the background stream, not from a per-command reply.

Mode switches between control modes need no manual `disable`: while Operation Enabled a `6060h` write is SDO-acked but ignored by the drive, so the vendor layer runs disable → `6060h` latch → re-enable → `6061h` verify inside `ensure_mode`/the send paths. Only zeroing/preset (`3001h`) still requires the disable-first rule.

Examples:

```bash
# Scan the bus for Huayi nodes
cargo run -p motor_cli --release -- \
  --vendor huayi --channel can0 --mode scan --start-id 1 --end-id 127
```

```bash
# Status query
cargo run -p motor_cli --release -- \
  --vendor huayi --channel can0 --motor-id 1 --mode status
```

```bash
# MIT run (pos/vel/tau in rad/rad/s/Nm; **kp/kd in drive wire units Nm/Rev
# passed through with no conversion**, factory 2004h window 0..100 / 0..20,
# out-of-range values are silently clamped)
cargo run -p motor_cli --release -- \
  --vendor huayi --channel can0 --motor-id 1 \
  --mode mit --pos 1.5 --vel 0 --kp 20 --kd 0.5 --tau 0 --loop 100 --dt-ms 20
```

```bash
# Zero (auto-disables, then 3001h preset; save persists)
cargo run -p motor_cli --release -- \
  --vendor huayi --channel can0 --motor-id 1 --mode zero
cargo run -p motor_cli --release -- \
  --vendor huayi --channel can0 --motor-id 1 --mode save
```

```bash
# Read an object-dictionary entry (e.g. peak torque 6076h)
cargo run -p motor_cli --release -- \
  --vendor huayi --channel can0 --motor-id 1 \
  --mode read-obj --index 0x6076 --sub 0x00 --ty i16
```

## Unified scan

```bash
cargo run -p motor_cli --release -- \
  --vendor all --channel can0 --mode scan --start-id 1 --end-id 255
```

RobStride focused scan:

```bash
cargo run -p motor_cli --release -- \
  scan --vendor robstride --channel can0 --start-id 1 --end-id 127 \
  --feedback-ids 0xFD,0xFF,0xFE,0x00,0xAA
```

For RobStride, `probe` / `device_id` is the motor ID. `feedback_id` / `host_id` (for example `0xFD`) is the host-side ID, not the motor ID.
RobStride `motor_id` / `device_id` values are validated as `1..255`; `feedback_id` / `host_id` values are validated as `0..255`.
