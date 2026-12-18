# ABI Guide (`motor_abi`)

## Build

```bash
cargo build -p motor_abi --release
```

Artifacts:

- Linux: `target/release/libmotor_abi.so`, `libmotor_abi.a`
- Windows: `target/release/motor_abi.dll`, `motor_abi.lib`
- Header: `motor_abi/include/motor_abi.h`

## Unified Surface

The ABI keeps one unified control surface across vendors.

## ABI Metadata

- `motor_abi_version()` returns the loaded ABI library version string.
- `motor_abi_capabilities_json()` returns a stable JSON capability document
  describing supported transports, vendors, controller lifecycle operations,
  control modes, and vendor-specific features.
- Python exposes the same information through `motorbridge.abi_version()` and
  `motorbridge.abi_capabilities()`.
- C++ exposes the same information through `motorbridge::abi_version()` and
  `motorbridge::abi_capabilities_json()`.
- Binding parity is tracked in `bindings/api_surface.json`.

Unified mode IDs (`motor_handle_ensure_mode`):

- `1 = MIT`
- `2 = POS_VEL`
- `3 = VEL`
- `4 = FORCE_POS`

Unified control units:

- position: `rad`
- velocity: `rad/s`
- torque: `Nm`

Common control/state APIs:

- `motor_handle_enable`
- `motor_handle_disable`
- `motor_handle_clear_error`
- `motor_handle_set_zero_position`
- `motor_handle_ensure_mode`
- `motor_handle_send_mit`
- `motor_handle_send_pos_vel`
- `motor_handle_send_vel`
- `motor_handle_send_force_pos`
- `motor_handle_request_feedback`
- `motor_handle_set_can_timeout_ms`
- `motor_handle_store_parameters`
- `motor_handle_get_state`
- `motor_handle_get_state_snapshot`

`motor_handle_get_state_snapshot` returns the same state as
`motor_handle_get_state` plus its age in nanoseconds and a per-motor sequence
number. The age uses the host monotonic clock. The sequence advances only when
MotorBridge processes a complete state update; parameter, ping, and fault-only
replies do not make cached feedback appear fresh.

## Vendor Entry Points

- Damiao: `motor_controller_add_damiao_motor(...)`
- Hexfellow: `motor_controller_add_hexfellow_motor(...)` (CAN-FD path via `socketcanfd`)
- RobStride: `motor_controller_add_robstride_motor(...)`
- RobStride MIT (standard-frame `F_CMD=2`): `motor_controller_add_robstride_mit_motor(...)`
- MyActuator: `motor_controller_add_myactuator_motor(...)`
- HighTorque: `motor_controller_add_hightorque_motor(...)`

## Unified Mode to Native Protocol Mapping

| Unified mode | Damiao native | Hexfellow native | RobStride native | MyActuator native | HighTorque native |
|---|---|---|---|---|---|
| `MIT` | `Mit` | mode `5` | `Mit` | not available | mapped to native pos+vel+tqe |
| `POS_VEL` | `PosVel` | mode `1` | mapped to `Position` (`run_mode=1`, `limit_spd=0x7017`, `loc_ref=0x7016`) | `Position` setpoint flow | mapped to native pos+vel+tqe |
| `VEL` | `Vel` | not available | `Velocity` | `Velocity` setpoint flow | mapped to native velocity command |
| `FORCE_POS` | `ForcePos` | not available | not available | not available | mapped to native pos+vel+tqe |

Behavior rule:

- Unsupported calls return non-zero and a readable message via `motor_last_error_message()`.
- Signatures stay stable even when a vendor ignores part of a signature.
- Example: HighTorque accepts `send_mit(pos, vel, kp, kd, tau)` for interface consistency, but native protocol does not use `kp/kd`.
- Hexfellow ABI path supports MIT and POS_VEL, and reports `VEL` / `FORCE_POS` as unsupported.
- RobStride supports MIT / POS_VEL / VEL on unified APIs; torque/current remains parameter-level (`robstride_write_param_*`), not a unified mode.
- Damiao set-zero sequence rule: call `motor_handle_disable` before `motor_handle_set_zero_position`; otherwise set-zero is rejected by core guard.
- Damiao set-zero settle rule: core applies an internal fixed settle (`~20ms`) after successful `set_zero_position` (no extra ABI parameter).

## Vendor-Specific Extensions

Damiao register APIs:

- `motor_handle_write_register_f32`
- `motor_handle_write_register_u32`
- `motor_handle_get_register_f32`
- `motor_handle_get_register_u32`

RobStride extensions:

- `motor_handle_robstride_ping`
- `motor_handle_robstride_ping_host_id`
- `motor_handle_robstride_set_device_id`
- `motor_handle_robstride_set_active_report`
- `motor_handle_robstride_get_fault_report`
- `motor_handle_robstride_get_param_f32_host_id`
- `motor_handle_robstride_write_param_i8/u8/u16/u32/f32`
- `motor_handle_robstride_get_param_i8/u8/u16/u32/f32`

RobStride MIT (standard-frame protocol, classic CAN):

- `feedback_id` is the host ID the motor answers on (`0xFD` by default). All
  motors of a bus may share it: replies are routed by the motor ID in their
  first byte.
- `motor_handle_send_mit` only sends, packed over the model's ranges (`rs-00`:
  ±33 rad/s, ±14 N·m; `rs-01`/`rs-02`: ±44 rad/s, ±17 N·m), and rejects NaN and
  infinite values. It also rejects a command that would pack to a management
  command (enable, stop, zero, ...): position, velocity and kp at the top of
  their ranges with kd above 4.98. The motor's reply updates the state snapshot.
- Position is packed over ±12.57 rad, except by `rs-02-p12.5` (±12.5 rad), the
  model for RS02 firmware up to 0.2.2.11. The protocol has no firmware version
  query, so the caller picks the model.
- `motor_handle_enable`, `motor_handle_disable` and
  `motor_handle_set_zero_position` wait up to 250 ms for the motor's feedback
  and fail without it.
- State: `status_code` is the mode state (0 reset, 1 calibration, 2 run),
  `fault_code` holds the feedback flags (bit 0 fault, bit 1 warning) and
  `t_rotor` is the winding temperature; `t_mos` is 0, as the protocol reports no
  driver temperature.
- `motor_handle_request_feedback` is a no-op: the protocol has no state query
  without a side effect. `motor_handle_clear_error` clears faults and is
  answered with feedback; ask for the fault word first.
- `motor_handle_robstride_mit_request_fault` asks for the fault word without
  clearing it, and `motor_handle_robstride_mit_get_fault` reads the latest one
  with its age and count, and whether it came in legacy firmware's five-byte
  format.
- `motor_handle_robstride_mit_get_run_mode` reads the run mode (0 is MIT).
- Legacy firmware (before RS00 0.0.3.27 and RS02 0.2.3.32) answers the fault
  query with five bytes, which is handled; it does not answer the run mode
  read (`out_has_value = 0`) and leaves `status_code` at 0, so torque state
  cannot be confirmed from feedback on those motors.

## Typical Call Flow

1. Transport constructor:
   - `motor_controller_new_socketcan(channel)` (general path)
   - `motor_controller_new_socketcanfd(channel)` (CAN-FD path; required by Hexfellow)
   - `motor_controller_new_dm_serial(serial_port, baud)` (Damiao-only serial bridge; cross-platform, e.g. `/dev/ttyACM0` or `COM3`)
   - `motor_controller_new_dm_device(dm_device_type, dm_channel)` (Damiao-only DM_Device SDK path; e.g. `usb2canfd` + `0`, `usb2canfd-dual` + `0|1`, or `linkx4c` + `0|1|2|3`)
2. `motor_controller_add_<vendor>_motor`
3. optional: `motor_controller_enable_all`
4. optional: `motor_handle_ensure_mode`
5. send control commands / read state / vendor-specific operations
6. `motor_controller_shutdown`
   - or `motor_controller_close_bus` when only closing the local session/bus
7. `motor_handle_free`
8. `motor_controller_free`

## Examples

- C ABI demo: `examples/c/c_abi_demo.c`
- C++ ABI demo: `examples/cpp/cpp_abi_demo.cpp`
- Python ctypes demo: `examples/python/python_ctypes_demo.py`
