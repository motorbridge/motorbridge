# CLI 指南（`motor_cli`）

<!-- channel-compat-note -->
## 通道兼容说明（PCAN + CANable candleLight/gs_usb + MCU 串口转 CAN 桥 + Damiao 串口桥 + DM_Device）

- Linux SocketCAN 直接使用已初始化的接口名：`can0`、`can1`。CANable 请刷 candleLight/gs_usb 固件，让系统识别为 `can0` 这类 SocketCAN 接口。
- 标准 CAN 推荐 PCAN 或 CANable candleLight/gs_usb。
- 仅 Damiao 可选独立 CAN-FD 链路：`--transport socketcanfd`（与经典 `socketcan` 并存）。
- 仅 Damiao 可选两类适配器链路：串口桥 `--transport dm-serial --serial-port /dev/ttyACM0 --serial-baud 921600`，以及 DM_Device SDK `--transport dm-device --dm-device-type usb2canfd|usb2canfd-dual|linkx4c --dm-channel 0|1|2|3`。DM_Device 链路当前只配 Damiao 电机协议使用，适配器需处于 USB 模式。
- 通用 MCU 串口转 CAN 桥：`--transport mcu-serial --serial-port /dev/ttyACM0 --serial-baud 921600`。注意与 Damiao 专用串口桥 `dm-serial` 是两种协议：`mcu-serial` 由桥固件透传经典 CAN 帧，`dm-serial` 承载 Damiao 串口协议。适配经典 CAN 全品牌（damiao / robstride / myactuator / hightorque / huayi；hexfellow 仅 CAN-FD 不适用）；桥固件在 bus-off / 发送失败 / 接收丢弃时会主动上报结构化链路状态；四个前端（motor_abi / Python / motor_cli / ws_gateway）均支持。
- Linux SocketCAN 下 `--channel` 不要带 `@bitrate`（例如 `can0@1000000` 无效）。
- Windows（PCAN 后端）中，`can0/can1` 映射 `PCAN_USBBUS1/2`，可选 `@bitrate` 后缀。

传输标识：
- `[STD-CAN]` => `--transport auto|socketcan`
- `[CAN-FD]` => `--transport socketcanfd`
- `[MCU-SERIAL]` => `--transport mcu-serial`
- `[DM-SERIAL]` => `--transport dm-serial`
- `[DM-DEVICE]` => `--transport dm-device`

`[CAN-FD]` 说明：目前是“链路已接入”，电机验证矩阵尚未声明完成。

## 调试入口

- PCAN + CANable candleLight/gs_usb 专业排障见：[can_debugging.md](can_debugging.md)。

## 构建

```bash
cargo build -p motor_cli --release
```

## 通用参数

- `--vendor damiao|robstride|hightorque|myactuator|hexfellow|huayi|all`
- `--transport auto|socketcan|socketcanfd|mcu-serial|dm-serial|dm-device`（`dm-serial`/`dm-device` 仅 Damiao；`mcu-serial` 为通用 MCU 串口转 CAN 桥，覆盖经典 CAN 品牌；`socketcanfd` 用于 Hexfellow；Huayi 仅支持经典 CAN：`auto|socketcan|mcu-serial`）
- `--channel can0`
- `--serial-port /dev/ttyACM0 --serial-baud 921600`（配合 `--transport mcu-serial` 或 `--transport dm-serial`）
- `--dm-device-type usb2canfd|usb2canfd-dual|linkx4c --dm-channel 0|1|2|3`（配合 `--transport dm-device`；扫描模式不传 `--dm-channel` 会扫描所选适配器全部通道）
- `--motor-id <id>`
- `--loop <n> --dt-ms <ms>`

## Damiao 示例

```bash
cargo run -p motor_cli --release -- \
  --vendor damiao --channel can0 --model 4340P --motor-id 0x01 --feedback-id 0x11 \
  --mode mit --pos 0 --vel 0 --kp 20 --kd 1 --tau 0 --loop 50 --dt-ms 20
```
`[STD-CAN]`

```bash
# Damiao 串口桥链路
cargo run -p motor_cli --release -- \
  --vendor damiao --transport dm-serial --serial-port /dev/ttyACM1 --serial-baud 921600 \
  --model 4310 --motor-id 0x04 --feedback-id 0x14 \
  --mode mit --verify-model 0 --ensure-mode 0 \
  --pos 0.5 --vel 0 --kp 20 --kd 1 --tau 0 --loop 80 --dt-ms 20
```
`[DM-SERIAL]`

```bash
# 通用 MCU 串口转 CAN 桥扫描（XIAO-C5 一类 USB 串口转 CAN 桥；注意与 Damiao dm-serial 是两种协议）
cargo run -p motor_cli --release -- \
  --vendor robstride --transport mcu-serial --serial-port /dev/ttyACM0 --serial-baud 921600 \
  --mode scan --start-id 1 --end-id 16
```
`[MCU-SERIAL]`

```bash
# Damiao 独立 CAN-FD 链路
cargo run -p motor_cli --release -- \
  --vendor damiao --transport socketcanfd --channel can0 \
  --model 4310 --motor-id 0x04 --feedback-id 0x14 \
  --mode mit --verify-model 0 --ensure-mode 0 \
  --pos 0.5 --vel 0 --kp 20 --kd 1 --tau 0 --loop 80 --dt-ms 20
```
`[CAN-FD]`

## Hexfellow 示例

```bash
# Hexfellow 扫描（CAN-FD 链路）
cargo run -p motor_cli --release -- \
  --vendor hexfellow --transport socketcanfd --channel can0 \
  --mode scan --start-id 1 --end-id 32
```
`[CAN-FD]`

```bash
# Hexfellow 状态查询
cargo run -p motor_cli --release -- \
  --vendor hexfellow --transport socketcanfd --channel can0 \
  --model hexfellow --motor-id 1 --feedback-id 0 \
  --mode status
```
`[CAN-FD]`

## RobStride 示例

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

## HighTorque（原生 `ht_can` v2.0.0）

支持模式：

- `scan`
- `read` / `ping`
- `mit`（统一接口）
- `pos` / `vel` / `tqe`（力矩模式 `05 13`，`--tau <Nm>` 物理量，型号力矩系数补偿）
- `pos-vel-tqe`
- `pos-vel-acc`（梯形 `07 2d`，固件 v4.6.0+）：`--pos <rad> --vlim <rad/s> --acc <rad/s^2>`
- `volt`（DQ 电压模式 `01 00 08 05 1B`）：`--volt <V>`（0.1 V/LSB，协议只定义 Q 分量）
- `cur`（DQ 电流模式 `01 00 09 05 1C`）：`--cur <A>`（0.1 A/LSB）
- `set-mode`（运行模式切换 `01 00 <mode>`）：`--run-mode <0-17>`（表2；0=停止并清错，8=DQ 电压，9=DQ 电流，10=位置，15=刹车）
- `read-reg`（通用寄存器读 `17` 族）：`--addr <hex|dec>` 必填、`--count`（1-3，默认 1）；2026-10-22 起读取**固定按 Int16**（`--ty` 已删除，显式传入会报错），返回**换算后物理量**（位置/速度/加速度→rad 族、力矩→N·m 套型号 k、电流/电压/温度/PWM/PID 按各自 scale；无换算关系的寄存器 1:1），每行打印该行地址的寄存器名与单位；地址须在寄存器表（0x00-0x45 中 xlsx 列出的 43 个）内，缺号/表外地址读/写均报错
- `write-reg`（通用寄存器写 `05 <addr> <val16>`）：`--addr` 必填（同样须在寄存器表内，缺号/表外拒绝）、`--value <int16>`、`--config`（0/1，1=配置类走扩展帧，缺省 0 走控制通道）
- `periodic-report`（周期上报 `05 B4 02 <t_ms>`）：`--period-ms`（≥1 开启电机主动状态流，0 停止；`timed-read` 为旧名别名）
- `stop` / `brake`（模式 15，三相短接阻尼刹车）/ `rezero` / `conf-write`

统一单位接口（与其他电机保持一致）：

- `--pos`：弧度（rad）
- `--vel`：弧度每秒（rad/s）
- `--tau`：扭矩（Nm）
- `--kp`、`--kd`：打包进 v2.0.0 MIT 位打包帧（固件 v4.6.0+；量程 kp ±400、kd ±100，超界饱和）

底层原始接口（调试，仅位置/速度）：

- `--raw-pos`、`--raw-vel`（力矩/电压/电流已统一为物理量 `--tau`/`--volt`/`--cur`，由 vendor 侧编码）

逐周期状态回读（2026-11-13，默认开启）：HT 控制帧不带状态回报（电机只回 DLC=0 空 ACK），因此控制类模式（`pos`/`vel`/`tqe`/`mit`/`volt`/`cur`/`pos-vel-tqe`/`pos-vel-acc`/`stop`/`brake`）每次发送后会补发 vendor 的两帧合成状态查询（`17 01` 位置/速度/力矩 + `16 0E` 温度/故障，总线占用约 1.5ms），输出格式与 DM/RS 对齐为**单行 `#i`**：状态 + 指令回显（`cmd_*`）+ 误差（`e_pos`/`e_vel`/`e_tau`），例如 `#0 id=2 arb=0x200 pos=+0.123 vel=+0.499 torq=+0.050 status=0 fault=0 temp=31.0C cmd_vel=+0.500 e_vel=+0.001`（`arb` 为回复帧仲裁 ID：电机 ID 在高字节、目的主机在低字节，电机 2 即 0x200；查询帧的发送 ID 是扩展帧 `0x8000|id`，不会出现在这里）。`--feedback 0` 恢复纯发送行为（每周期仍打印一行 `#i cmd_*` 指令回显）；`--feedback-timeout-ms`（默认 200）限制每次等待。HT 只有一个温度寄存器，状态行只打印一个 `temp` 字段（无 t_mos/t_rotor 之分）。

循环结束自动停机（2026-11-13，与 DM/RS 对齐）：控制目标类模式（`pos`/`vel`/`tqe`/`mit`/`volt`/`cur`/`pos-vel-tqe`/`pos-vel-acc`）循环结束后 CLI 自动 disable（run mode 0）再退出——HT 运动指令是锁存目标，不主动停的话 `--mode vel --loop 40` 结束后电机会带着最后一条目标速度继续转。`stop`/`brake` 本身已处于安全状态、查询/配置类模式（ping/read/read-reg/write-reg/set-mode/rezero/conf-write/periodic-report）不应有额外停机副作用，这些模式退出时只关总线不发停机帧。

示例：

```bash
# 扫描 ID
cargo run -p motor_cli --release -- \
  --vendor hightorque --channel can0 --mode scan --start-id 1 --end-id 32
```

```bash
# 读状态（输出包含 pos_rad / vel_rad_s）
cargo run -p motor_cli --release -- \
  --vendor hightorque --channel can0 --motor-id 1 --mode read
```

```bash
# 转到 +180 度（pi 弧度），并限制速度/力矩
cargo run -p motor_cli --release -- \
  --vendor hightorque --channel can0 --motor-id 1 \
  --mode mit --pos 3.1415926 --vel 0.8 --tau 0.8
```

```bash
# 停止
cargo run -p motor_cli --release -- \
  --vendor hightorque --channel can0 --motor-id 1 --mode stop
```

```bash
# 梯形运动到 +90 度，限速 1 rad/s、加速度 2 rad/s^2
cargo run -p motor_cli --release -- \
  --vendor hightorque --channel can0 --motor-id 1 \
  --mode pos-vel-acc --pos 1.5708 --vlim 1.0 --acc 2.0
```

```bash
# 读 3 个连续寄存器（位置/速度/转矩，固定 Int16，返回换算后物理量 rad/rad·s⁻¹/N·m）
cargo run -p motor_cli --release -- \
  --vendor hightorque --channel can0 --motor-id 1 \
  --mode read-reg --addr 0x01 --count 3
```

## MyActuator 示例

```bash
cargo run -p motor_cli --release -- \
  --vendor myactuator --channel can0 --model X8 --motor-id 1 --feedback-id 0x241 \
  --mode status --loop 20 --dt-ms 50
```

```bash
# 将当前位置设为零点（持久生效需断电重启）
cargo run -p motor_cli --release -- \
  --vendor myactuator --channel can0 --model X8 --motor-id 1 --feedback-id 0x241 \
  --mode set-zero --loop 1
```

## Huayi 示例（CANopen/CiA402，经典 CAN）

`motor_id` 即 CANopen 节点号（1..=127）；`model` 仅为标签（默认 `huayi-joint`）；`feedback_id` 缺省 0（沿用节点号）。

支持模式：

- `scan`（节点扫描）：`--start-id`（默认 1）/ `--end-id`（默认 127）
- `status`（6041h/6061h/603Fh + 6064h/606Ch/6077h 全量查询）
- `enable` / `disable` / `stop`（受控停止）/ `quick-stop`（CW bit2 快停）/ `clear-error`
- `mit` / `mit-compressed`（RPDO4 压缩快速通道；首次调用自动重映射 RPDO4、读 `2004h` 量程并在使能沿之前 SDO 种子控制字——上电 0x0 压缩字会使电机猛冲；任何压缩命令后 `mit` 慢速路径自动恢复 `2003h` 源）/ `pos-vel` / `vel` / `torque`（`--tau <Nm>`）
- `zero` / `set-zero` / `preset`（3001h 位置预设：`zero` 等同 `set-zero`，自动先 disable；`preset` 用 `--preset-rev <±0.5>` 指定预设值）
- `save` / `restore`（1010h store / 1011h restore）
- `set-node-id`：`--set-motor-id <1..=127>`（2001h；store + 断电重启生效）
- `history`（1003h 错误历史遍历，`0x{:04X}` 格式）
- `report`：`--period-ms`（≥1 开启 TPDO 状态流，0 停止）
- `nmt`：`--nmt-cmd 0x01|0x02|0x80|0x81|0x82 --nmt-node <0..=127>`（0 为广播）
- `read-obj` / `write-obj`：`--index 0x6041 --sub 0x00 --ty u8|i8|u16|i16|u32|i32|f32 [--value ...]`（`--index` 支持 hex/dec）

控制模式（`mit` / `mit-compressed` / `pos-vel` / `vel` / `torque`）循环时自动激活 TPDO 状态流（10 ms 事件计时器）并在每次迭代打印一行缓存状态（`#i node=1 pos=+0.123 vel=+0.456 ... status=0x0237(MIT 5) ...`），与 dm/rs 的循环输出同构——CANopen 命令与反馈是解耦通道，状态来自后台流而非命令应答。

控制模式之间切换无需手动 `disable`：运行中（Operation Enabled）写 `6060h` 会被 SDO 应答但忽略，vendor 层在 `ensure_mode`/发送路径内部执行 disable → `6060h` 锁存 → 重新使能 → `6061h` 校验。只有置零/预设（`3001h`）仍要求先 disable。

示例：

```bash
# 扫描总线上的 Huayi 节点
cargo run -p motor_cli --release -- \
  --vendor huayi --channel can0 --mode scan --start-id 1 --end-id 127
```

```bash
# 状态查询
cargo run -p motor_cli --release -- \
  --vendor huayi --channel can0 --motor-id 1 --mode status
```

```bash
# MIT 运行（pos/vel/tau 为 rad/rad/s/Nm；**kp/kd 为驱动器原始单位 Nm/Rev
# 直接透传不换算**，出厂 2004h 窗口 0..100 / 0..20，越界静默钳位）
cargo run -p motor_cli --release -- \
  --vendor huayi --channel can0 --motor-id 1 \
  --mode mit --pos 1.5 --vel 0 --kp 20 --kd 0.5 --tau 0 --loop 100 --dt-ms 20
```

```bash
# 置零（自动先 disable，再 3001h 预设；save 落盘）
cargo run -p motor_cli --release -- \
  --vendor huayi --channel can0 --motor-id 1 --mode zero
cargo run -p motor_cli --release -- \
  --vendor huayi --channel can0 --motor-id 1 --mode save
```

```bash
# 读对象字典（如峰值力矩 6076h）
cargo run -p motor_cli --release -- \
  --vendor huayi --channel can0 --motor-id 1 \
  --mode read-obj --index 0x6076 --sub 0x00 --ty i16
```

## 全品牌扫描

```bash
cargo run -p motor_cli --release -- \
  --vendor all --channel can0 --mode scan --start-id 1 --end-id 255
```

RobStride 单独扫描：

```bash
cargo run -p motor_cli --release -- \
  scan --vendor robstride --channel can0 --start-id 1 --end-id 127 \
  --feedback-ids 0xFD,0xFF,0xFE,0x00,0xAA
```

RobStride 输出中，`probe` / `device_id` 是电机 ID；`feedback_id` / `host_id`（如 `0xFD`）是上位机侧 ID，不是电机 ID。
RobStride `motor_id` / `device_id` 会校验为 `1..255`；`feedback_id` / `host_id` 会校验为 `0..255`。
