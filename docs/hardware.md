# Microduck Unitree: hardware and hookup

The hardware for the reworked Microduck: Unitree J288 servos in place of the Dynamixel XL330s, a Radxa CM4 compute module in the head, an STM32G474 bridge that owns the servo bus and the trunk IMU, a BMI088 head IMU beside the ToF sensor, a 6S LiPo, and two carrier PCBs of our own in place of the Pollen HAT: head_ext for the CM4 in the head (`head-pcb.md`) and the bridge carrier in the trunk (`bridge-pcb.md`). For each subsystem this document gives the design we are building and, as reference, how the shipped Pollen robot does it and where that is known from.

Date: 22/11/2026. Revised in place since the 16/09/2026 revision; sections 18 to 22 record the changes. The 16/09/2026 revision superseded the 15/09/2026 revision (section 17), the 09/09/2026 revision (section 16) and the 07/09/2026 revision, which kept the Radxa Zero 3W, an RP2350 bridge and a carrier board derived from the HAT (section 15).

## 1. Sources and confidence

Pollen does not publish a wiring guide for the shipped robot. The reference material here is reconstructed from three kinds of source, and each section says which one it leans on.

- Firmware and provisioning code in the `microduck` repository (sibling folder `../microduck`). Device-tree overlays, udev rules, driver code and comments give the bus, address and pin for almost every part.
- The open HAT design, `pollen-robotics/elec_RPI_Robot_HAT` on GitHub (KiCad 9, rev C1, BOM and production schematic PDF). Reference only in this revision: the HAT is not used.
- Vendor documentation: the Radxa CM4 product brief and schematic v1.20, the Radxa CM4 device trees in Radxa's 6.1 kernel tree, the Waveshare CM4-NANO-A wiki, the STM32G474 reference manual and the WeAct core board schematic, the ST LSM6DSV16X datasheet and SparkFun breakout guide, the Bosch BMI088 datasheet and the `bmi088-rs` driver source, the MAX98357A and INMP441 datasheets, Unitree's J288 pages, and the J288 manual and notes in `docs/datasheets/`.

Two things about the shipped robot are not public: the `imu_to_dxl` board design, and the RAM and eMMC fitted to Pollen's development boards. Neither affects the rework.

Pin functions quoted for the Radxa CM4 on Pi-standard connector positions come from the pinmux table in Radxa's schematic, read from a text extraction. The mapping for Pi GPIO12 and GPIO13 was hard to read from that layout; neither is used here, but confirm against the PDF before relying on them.

## 2. Design decisions

| | Shipped Pollen alpha | This rework |
|---|---|---|
| Servos | 15 x Dynamixel XL330-M288-T, TTL bus at 1 Mbps | 15 x Unitree J288, single-wire bus at 6 Mbps, four segments |
| Servo bus master | RK3566 UART2 through the HAT's TTL buffer | STM32G474 bridge, USART in single-wire half-duplex mode |
| Compute | Radxa Zero 3W (RK3566) in the trunk | Radxa CM4 (RK3576, 2 GB, 32 GB eMMC) on our head_ext carrier PCB, in the head. The Waveshare CM4-NANO-A carrier it started on stays on the bench for flashing |
| Compute to bridge link | Dynamixel Protocol 2.0 on `/dev/ttyS2` | Our own framed protocol, one round trip per tick, full-duplex UART down the neck, 2 Mbps to start |
| Trunk IMU | LSM6DSV16X on the `imu_to_dxl` board, emulating a Dynamixel device at ID 200 | LSM6DSV16X breakout soldered to the bridge carrier PCB, on the bridge's SPI, in the trunk, a 14-byte data block (the shipped 12-byte block until 08/12/2026) delivered inside the state frame |
| Head IMU | BMI088 on the head module, I2C3 through the HAT's Qwiic port, read by `tofd`, off by default | BMI088 module soldered to head_ext, on I2C8 with the ToF, at 0x18 and 0x68 (found by the driver fork, section 6.2), same `tofd` code path, off by default |
| Firmware seam | `DynamixelIo` implements `RobotIo` | New `BridgeIo` implements `RobotIo`; everything above it unchanged |
| Battery | NP-F550 2S Li-ion, 6.6 to 8.2 V | 6S LiPo, 21.0 to 25.2 V |
| 5 V supply | HAT buck (AP63205) in the trunk | Two 25 V to 5 V bucks: one on head_ext for the CM4 and the amplifier, a small one on the bridge carrier for the bridge |
| Carrier board | RPI Robot HAT rev C1 | Two of our own, assembled and tested 24/10/2026: the bridge carrier in the trunk (`bridge-pcb.md`, rev B: fuses, soft power switch, buck, pack divider, segment and head connectors) and head_ext in the head (`head-pcb.md`). No HAT |
| Audio | HAT codec TLV320AIC3104, PAM8406 amplifier, MEMS mic | MAX98357A I2S amplifier (on head_ext) and INMP441 I2S microphone in the head, on the RK3576's SAI2, no codec driver |
| Camera | IMX219 on the Zero 3W's 22-pin CSI | Same sensor on head_ext's 15-pin CSI connector (the NANO-A's on the bench), 2-lane, short cable |
| ToF | VL53L8CX on I2C3 via the HAT's Qwiic port | Same sensor on I2C8 (head_ext's ToF header; header pins 3 and 5 on the NANO-A), in the head, sharing the bus with the BMI088 |
| Radios | AIC8800 on the Zero 3W | AIC8800 on the CM4 module, external antenna in the head |
| Expression outputs | None under software control | Eye: one WS2812-type RGB LED, data from SPI1 MOSI on header pin 19. Head fan: 2-wire 5 V fan on a low-side MOSFET, PWM1 channel 2 on header pin 11. Both driven by `expressd`; see `express-setup.md` |

No Dynamixel emulation anywhere. The bridge speaks J288 frames to the servos and our protocol to the compute module. The reasons are in section 5.4.

## 3. System overview

![Dukki hardware: the CM4 on the head_ext carrier PCB with its peripherals in the head, the bridge carrier PCB in the trunk (STM32G474, trunk IMU, fuses, soft power switch, 5 V buck and pack voltage divider), and the fifteen J288 servos on four bus segments](pictures/dukki-hardware.svg)

The diagram is generated by `scripts/docs/hardware_diagram.py`; edit and rerun it rather than the SVG. Pin-level detail is in section 4.6 (compute module), section 5.8 (bridge), `bridge-pcb.md` and `head-pcb.md`.

Neck harness, trunk to head: servo segment D (data, fused +BATT and GND for the five neck and head servos) on a 3-pin PH 2.0, and the head bundle (fused +BATT for the head buck, GND, and bridge link TX and RX) on a 4-pin PH 2.0. The head bundle's ground is both the head buck's return and the link's reference. Section 11.3.

## 4. Compute module and carrier

### 4.1 Radxa CM4

Rockchip RK3576: four Cortex-A72 at 2.2 GHz and four Cortex-A53 at 1.8 GHz, Mali-G52 MC3, a 6 TOPS INT8 NPU driven by the same rknn toolchain as the RK3566, hardware H.264 and H.265 encode and decode through Rockchip MPP, a Rockchip ISP, two MIPI CSI receivers (one 4-lane, one 2-lane) and two PCIe 2.0 x1 lanes. Radxa packages it as a 55 x 40 mm module with three 100-pin board-to-board connectors. The first two connectors are the Raspberry Pi CM4 pair with the Pi pin assignment; the third carries UFS, the second PCIe lane, SATA and DisplayPort, none of which this robot uses. Wi-Fi 6 and Bluetooth 5.4 are on the module (AIC8800 over USB) with an IPEX antenna connector; a no-radio variant exists. The module has its own maskrom button on the component side, at the right edge beside the eMMC.

Why this module rather than the Zero 3W: the same Rockchip software family, so `duck-detect`'s rknn path, `mediad`'s MPP and rkisp pipeline and the Armbian-based provisioning carry over with edits rather than rewrites; roughly twice the CPU and seven times the NPU for perception work; and a CM4-standard footprint that off-the-shelf carriers already serve. Nothing about the control loop needed the change: policy inference is under a millisecond on either SoC and the servo bus sits behind the bridge on both.

Source: Radxa CM4 product brief and schematic v1.20, Radxa docs, sbc-bench results for RK3566 and RK3576 boards.

### 4.2 RAM and storage

2 GB LPDDR4x, the variant available at time of writing, and 32 GB of eMMC.

- The shipped robot runs the full stack (ONNX Runtime at 50 Hz, GStreamer hardware H.264 and WebRTC, the NPU detector, five daemons) on a 1 GB Zero 3W, so 2 GB has headroom for a second or larger vision model on the NPU. Provision from a minimal CLI image, not a desktop one.
- The updater is application-level: versioned release directories with an atomic symlink swap and a health gate, no A/B root partitions. A minimal root, the release directory, models and the voice bank fit in a few gigabytes of the 32 GB with room for a rollback release and logs.
- Expect the vendor kernel to reserve some tens of megabytes of CMA for the NPU and VPU. Keep journald capped as the deploy configuration already does.

Source: `microduck/docs/design/updater-design.md`, Radxa CM4 product brief.

### 4.3 Carrier: Waveshare CM4-NANO-A

On the robot the module has sat on head_ext since 24/10/2026 (`head-pcb.md`), which takes the same RK3576 functions this section and section 4.6 describe. The NANO-A is the bench and flashing board.

55 x 40 mm, the same footprint as the module. It provides the Pi 40-pin header (supplied loose, to be soldered), one 15-pin MIPI CSI connector wired as the Pi's CAM0, one USB 2.0 Type-A, a USB-C for 5 V and flashing, a microSD socket (unused with an eMMC module), power and activity LEDs, and a BOOT switch. The 3.3 V rail comes from an AMS1117 linear regulator good for about 1 A.

Why this carrier: every RK3576 function this design needs is on the header, including a second full UART for the bridge and an I2S port with MCLK for audio, and its BOOT switch does the right thing for the Radxa module (section 4.5). Radxa lists the sibling CM4-NANO-B as a tested carrier; the A is a strict subset of it electrically, minus the Ethernet, HDMI, DSI and the 3.5 mm jack whose PWM filter would have loaded the I2S clock pins.

Notes:

- Feed 5 V into header pins 2 and 4 from the head buck, not through the USB-C. The module can draw more than the USB-C's 2.5 A rating under load, and the USB-C stays free for flashing. Verify on the NANO-A schematic that nothing sits between header 5 V and the module's 5 V input.
- Power nothing hungry from the header's 3.3 V pins. The ToF, I2C pull-ups and the microphone are fine; the bridge has its own regulator.
- The header I2C pins almost certainly have no pull-ups on this carrier. Section 9.

Source: Waveshare CM4-NANO-A and CM4-NANO-B wiki, Radxa CM3J carrier compatibility note.

### 4.4 Operating system

Two workable images; pick one and pin it.

- Armbian. There is a supported `radxa-cm4-io` board config (vendor kernel only, Rockchip 6.1, top support tier, rebuilt August and September 2026). It boots Radxa's CM4 IO board device tree, and Armbian's kernel tree builds only that RK3576 Radxa DTB. For the NANO-A, carry Radxa's Pi-carrier device tree `rk3576-radxa-cm4-rpi-cm4-io.dts` in as an Armbian patch, or select it via `fdtfile` if a later Armbian kernel adds it. This keeps `setup-board.sh`'s Armbian shape and the `radxa-aic8800` Wi-Fi extension.
- Radxa Debian 12 for the CM4. Radxa's own image, `rsetup` for overlays, the same 6.1 vendor kernel. Radxa's dedicated Pi-IO image for the CM4 is a single test build from 27/11/2024; the CM4 IO board image is the maintained one.

Either way the vendor kernel is required: the rknpu driver, rkisp, MPP and the SAI audio controller live there. Mainline RK3576 support exists but lacks the NPU, encoder and CSI, and an open-source NPU driver appeared only in mid 2026 via Mesa rather than rknn.

Overlays this design needs beyond the base Pi-carrier tree: `uart7` on M0 pins for the bridge link, `i2c8` on M1 pins for the ToF, `sai2` on M0 pins with a dummy-codec sound card for audio, and IMX219 on CSI1 with its control I2C on I2C6 (M3 pins, the Pi ID_SD and ID_SC positions) for the camera. The debug console stays on UART0 at header pins 8 and 10, so the console-removal step in `setup-board.sh` is no longer needed.

Source: Armbian `config/boards/radxa-cm4-io.conf`, Armbian `linux-rockchip` rk-6.1-rkr5.1 DTB list, Radxa kernel `linux-6.1-stan-rkr5.1`.

### 4.5 Flashing

The RK3576 selects boot mode from an ADC divider on SARADC_VIN0. Radxa brings that node out on the Pi nRPIBOOT connector position through 22 Ω, so grounding nRPIBOOT at power-on forces USB maskrom mode, the same polarity Pi carriers use. The NANO-A's BOOT switch grounds that line and routes the module's USB OTG0, the RK3576 download port, to the carrier's USB-C.

Procedure: BOOT switch on, apply 5 V, connect the USB-C to a PC, confirm with `rkdeveloptool ld`, write the eMMC with `rkdeveloptool` or RKDevTool, switch BOOT off, power cycle. The Pi `rpiboot` tool and `config.txt` steps in Waveshare's wiki do not apply. The module's own maskrom button does the same job if reachable under the heatsink.

The full procedure, with scripts that build the tools, inject first-boot presets and an SSH key, and write the eMMC, is in `compute-setup.md` and `scripts/compute/`. Verified 19/09/2026 on a 32 GB module.

Source: Radxa CM4 schematic sheet 5 (boot mode config), Radxa CM4 maskrom guide.

### 4.6 Header pins in use

NANO-A header pin, Pi GPIO name, RK3576 function on the Radxa CM4, and what sits there.

| Header pin | Pi GPIO | RK3576 signal | Use |
|---|---|---|---|
| 1, 17 | +3.3 V out | carrier AMS1117 | ToF, BMI088, I2C pull-ups, INMP441 |
| 2, 4 | +5 V in | module 5 V | from the head buck; also feeds the eye LED and the head fan |
| 3 | GPIO2 | I2C8_SDA_M1 (GPIO1_C7) | ToF and BMI088 SDA, add pull-up |
| 5 | GPIO3 | I2C8_SCL_M1 (GPIO1_C6) | ToF and BMI088 SCL, add pull-up |
| 7 | GPIO4 | GPIO1_C3 | spare; used for the first on/off fan test, label `PIN_7` verified |
| 8 | GPIO14 | UART0_TX_M0 | debug console TX |
| 10 | GPIO15 | UART0_RX_M0 | debug console RX |
| 11 | GPIO17 | PWM1_CH2_M1 (GPIO1_C2) | head fan MOSFET gate, see `express-setup.md`. Radxa's device tree labels this line `PIN_33` (see the note below the table) |
| 12 | GPIO18 | SAI2_SCLK_M0 (GPIO1_D1) | I2S bit clock to amplifier and mic |
| 16 | GPIO23 | UART7_TX_M0 (GPIO2_B6) | bridge link, compute TX |
| 18 | GPIO24 | UART7_RX_M0 (GPIO2_B7) | bridge link, compute RX |
| 27, 28 | ID_SD, ID_SC | I2C6_M3 | camera control I2C: the NANO-A's CSI connector SCL and SDA land here, with 4.7 kΩ pull-ups on the carrier. Other addresses on this bus are still free |
| 19 | GPIO10 | SPI1_MOSI_M0 | eye LED data in (WS2812-type, clocked out of SPI), see `express-setup.md` |
| 21, 23 | GPIO9, 11 | SPI1_MISO_M0, SPI1_CLK_M0 | claimed by the SPI1 pin group, unused |
| 24, 26 | GPIO8, 7 | SPI1_CSN0_M0, SPI1_CSN1_M0 | spare (left as GPIO) |
| 29, 37 | GPIO5, 26 | CAN1_M3 | spare |
| 33 | GPIO13 | GPIO1_C4 | spare, no PWM function. Radxa's device tree labels this line `PIN_11` |
| 35 | GPIO19 | SAI2_LRCK_M0 (GPIO1_D2) | I2S frame clock to amplifier and mic |
| 36 | GPIO16 | SAI2_MCLK_M0 (GPIO1_D4) | unused, available |
| 38 | GPIO20 | SAI2_SDI_M0 (GPIO1_D3) | mic data in |
| 40 | GPIO21 | SAI2_SDO_M0 (GPIO1_D0) | amplifier data out |

Radxa's `gpio-line-names` for the header are not all right on this module and carrier: GPIO1_C2 is named `PIN_33` and GPIO1_C4 `PIN_11`, but they reach header pins 11 and 33 respectively (measured 03/10/2026, `express-setup.md` section 3). Measure a pin before relying on its label, and never find one by requesting GPIO lines in bulk: requesting a line remuxes the pin, and a scan that way cut the eMMC off.

Pins 12 and 40 also carry UART10 as an alternate, which is why audio and a third UART cannot both live on this header. Audio wins; the bridge has UART7.

Source: Radxa CM4 schematic v1.20, connector J3A and the RK3576 pinmux table; Pi CM4 pinout for the GPIO positions.

### 4.7 Reference: the shipped Radxa Zero 3W

Rockchip RK3566, four Cortex-A55 at 1.6 GHz, 0.8 TOPS NPU, 1 to 8 GB LPDDR4, optional eMMC, 65 x 30 mm, 22-pin CSI, AIC8800D80 Wi-Fi 6 and BT 5.4 over SDIO and UART HCI. Pollen ships the 1 GB, 32 GB variant with the HAT on its header. Armbian with the `linux-image-vendor-rk35xx` kernel, overlays `uart2-m0` (Dynamixel bus on header pins 8 and 10, console removed from it), `i2c3-pihat` (ToF and codec on pins 3 and 5) and `aic3104-i2c3` (codec). The RK3566's I2S3 bit clock is on header pin 11 where the HAT expects it on pin 12, a mismatch that no longer matters.

Source: Radxa docs, `microduck/README.md`, `microduck/scripts/setup-board.sh`, `microduck/deploy/audio/*.dts`.

## 5. Servos and the bridge

### 5.1 The Unitree J288 bus

From the manual in `docs/datasheets/`, Unitree's product page and the J288/S288 section of Unitree's support site (section 14).

| | Dynamixel XL330-M288-T (shipped) | Unitree J288 (rework) |
|---|---|---|
| Physical layer | TTL single-wire half duplex | TTL single-wire half duplex ("1-Wire", TTL multi-point bus) |
| Baud | 1 Mbps, configurable | 6 Mbps, fixed, 8N1 |
| Protocol | Dynamixel Protocol 2.0, register map, sync read/write | Fixed frames: 20-byte command (0xFE 0xEE header), 26-byte reply (0xFC 0xEE), CRC32 |
| Addressing | IDs 0 to 252, broadcast 254 | IDs 0 to 14, broadcast 15 (no reply). Maximum 15 servos per bus |
| Control | goal position, PID gains in registers | hybrid: tau = tau_ff + kp (p_des - p) + kd (w_des - w), rotor-side units, gear ratio 288.35. The PD closes on the rotor encoder |
| Supply | 3.7 to 6 V rated (run at 2S) | 6.4 to 25.2 V, 25.2 V recommended |
| Feedback | position, velocity, current, voltage, temperature | rotor position, speed and torque, 13-bit output encoder, case and winding temperature, voltage in 0.5 V steps, fault flags |
| Connector | JST EH 3-pin | PH 2.0 3-pin: GND, VCC, SIGNAL from pin 1 (found 23/10/2026; `bridge-pcb.md` section 1) |
| Size, mass | 20 x 34 x 26 mm, 18 g | 20 x 34 x 26 mm, 39 g |
| Stall torque | 0.52 N·m at 5 V | 1.5 N·m, specified with torque opposite to speed (braking). Measured peak driving torque at the output: about 0.55 to 0.6 N·m (section 5.1.1) |
| Max speed | | 35 rad/s at 25.2 V, 16.5 rad/s at 12 V, no load |
| Torque constant | | 0.554 N·m/A |
| Current | | 0.45 A no load at 25.2 V, 1.92 A maximum line current |
| Gearbox | | steel spur gears, 288.35:1, backdrivable. Unitree measures about 0.04 N·m at the output to overcome static friction |

Behaviour that matters to the bridge firmware and the actuator model, from the support site:

- Working modes, set by the 3-bit status field: 0 locked or stopped, 1 FOC closed loop, 6 clear faults (sent with tor_des = -256 and the other fields zero), 7 reset (about 0.3 s during which commands are ignored). Mode 0 brakes: measured, it shorts the windings (section 5.1.1). Unitree's recipes: torque control is mode 1 with kp = kd = 0, damping is mode 1 with kp = 0, w_des = 0, tau_ff = 0 and kd set.
- The servo replies only when it receives a command addressed to it, so the poll rate is bounded by the round trip.
- Timeout protection, when its bit is set, stops the servo after about 1 s without a command. Once communication returns, the timeout state has to be cleared by sending the bit as 0 before the servo can be re-enabled.
- Faults latch until a clear command or a reset, and some need a reset or power cycle (overcurrent, rotor encoder, stored data). Power-on takes about 1.3 s.
- Gains are rotor-side. Output-side kp and kd are the rotor values times 288.35 squared. Unitree's quick-start example uses an output-side kp of 0.5 N·m/rad with a small kd, close to the effective kp of 0.55 N·m/rad that the RL project's XL330 model uses today.
- The PD loop reads the rotor encoder, on the motor side of the gear play. The 13-bit output encoder is reported but does not feed the loop. Backlash can be measured directly by comparing rotor position divided by 288.35 with the output encoder.
- The published constants do not agree with an ideal motor: no-load speed gives about 0.72 V per rad/s at the output, against a torque constant of 0.554 N·m/A. Treat both as starting points for identification, not as model parameters.

#### 5.1.1 Measured on the bench

One servo on a 4S supply, 27/09/2026. Tests, tables and method are in `j288-testing.md`; the tools are in `scripts/j288/`.

| | Measured |
|---|---|
| Round trip, one servo on Unitree's USB module | 0.21 ms median, 0.30 ms worst |
| Mode 0 | Shorted windings: a viscous brake of 0.148 N·m·s/rad. A limp joint is damped, not free |
| Reported torque | The motor's current-based torque, before gearbox losses. Within 0.005 N·m of the command |
| Reported speed | Filtered in the servo, first order, about 15 ms. The firmware's kd term uses the filtered speed |
| Torque response | Within 1 ms |
| Motor torque limit | Hard clamp at 1.00 N·m |
| Output torque when driving | Peak at the output about 0.55 to 0.6 N·m, from the pendulum identification. The first scale tests read 0.45 to 0.49 N·m, about 20% low |
| BAM model | M6, bundled in the bam fork as `unitree_j288`; 0.028 rad position error on a held-out load (`j288-testing.md` section 15) |
| Breakaway friction, unloaded | 0.03 N·m |
| Armature | 7.8 × 10⁻⁴ kg·m² |
| Winding heating at stall | About 1 °C/s at 0.5 N·m of motor torque, 4.5 °C/s at the clamp |

What follows for the bridge and the robot:

- Unitree's 1.5 N·m is the back-driven figure. The J288's peak driving torque (0.55 to 0.6 N·m) is about 40% above the XL330 as `microduck_rl` trains with it (0.425 N·m) and level with BAM's current XL330 model, on a heavier robot. In motion the difference grows: the J288 keeps full torque to about 20 rad/s, where the XL330 has lost most of its torque by 10 to 15 rad/s. Section 12 and `j288-testing.md` sections 12 and 15.7.
- Build joint velocities on the bridge from position differences, not from the servo's speed field.
- The damping from kd lags the motion by about 15 ms. At moderate stiffness (kp up to about 2 N·m/rad on a leg joint) it keeps most of its effect; for much stiffer joints the bridge can apply damping itself through tau_ff.
- The timeout latch can take up to ten frames with the bit clear to reset. The bridge must keep sending clearing frames until the reply shows it clear.
- Watch the winding temperature, reported in every reply. It rises far faster than the housing temperature.
- Supply voltage does not change stall torque or heating. It sets the speed up to which full torque is available.
- The output encoder jumps by tens of mrad while the output moves and is only trustworthy at rest.

Fifteen servos fit one bus exactly. The robot runs four segments from the bridge: segment A for the left leg's hip pitch, knee and ankle (IDs 2 to 4), segment B for the same on the right (12 to 14), segment C for the yaw and roll servos of both hips (0, 1, 10 and 11), and segment D for the neck, head and mouth up the neck harness (5 to 9). This is the robot as wired and confirmed 21/11/2026; the first plan was three segments of five, one per leg and one for the neck and head. The bridge serves the four segments side by side, one exchange on each per slot (since 21/10/2026, dukki 0f76706; before that it polled them one after another). IDs stay globally unique as `motor-setup.md` assigns them, so a mis-plugged limb cannot collide.

### 5.2 Why the compute module cannot be the bus master

Rockchip's UART controllers on the RK3566 and RK3576 are documented to about 4 Mbps. The J288 baud is fixed at 6 Mbps, so no overlay or clock setting puts the servos on a compute-module UART. A bridge microcontroller is required. Unitree's own examples drive the bus from an STM32F413 with its USART in single-wire half-duplex mode, or from a PC through their single-bus-to-USB module.

### 5.3 Bridge MCU: STM32G474CEU6 on the WeAct core board

The STM32G474 is a Cortex-M4F at up to 170 MHz with 512 KB flash and 128 KB RAM. The WeAct core board as delivered is the QFN48 variant (schematic v1.0 in `docs/datasheets/`, STM32G474CEU6). It carries the MCU with an 8 MHz HSE crystal, a 32.768 kHz LSE, a USB-C connector on the MCU's USB, BOOT0, reset and user keys, a blue LED on PC6, a four-pin SWD header, a W25Q64 8 MB QSPI flash, a VCC input from 3.3 to 20 V regulated to 3.3 V by an LDO of about 250 mA, and the port A and B pins plus PC4, PC6, PC10, PC11 and PC13 to PC15 on two 2 x 12 headers at 2.54 mm. An LQFP48 variant with the same outline exists; section 5.8 notes the differences.

Why it fits:

- Native single-wire half duplex. The USART's HDSEL mode drives and receives on one pin and releases the line when idle, which is how Unitree's STM32F413 example drives the J288. No PIO program and no direction GPIO to time.
- Exact baud rates. Run the core at 168 MHz from the 8 MHz crystal (PLL 8 / 1 x 42 / 2). With 16x oversampling the USART divider is an integer for every rate this design uses: 6 Mbps is 168 / 28, 4 Mbps is 168 / 42, 2 Mbps is 168 / 84. Radxa's UART7 on the other end gets its clock from the RK3576, which reaches 4 Mbps with the right input clock.
- Five usable UARTs on the QFN48 package: USART1, USART2, USART3, LPUART1, and UART4 on PC10 and PC11, which the LQFP48 does not bond out. UART5 needs port C and D pins neither 48-pin package has. The four servo segments and the compute link take all five (section 5.8). The console goes over the USB-C as a CDC device, or over SWD.
- Hardware FPU, 12-bit ADCs for the pack voltage divider, several SPI ports for the IMU, and a driver-enable output on the USARTs if a buffered bus is preferred (section 5.6).
- IO is 3.3 V; the five-volt-tolerant pins take the J288's 5 V bus directly when driven open-drain with the internal pull resistors off (section 5.6).
- Rust support through `embassy-stm32` or `stm32g4xx-hal`, so the bridge firmware can share language and tooling with `microduck`.

Pin allocation and wiring are in section 5.8.

Alternative, retained as a fallback: the RP2350 (Pico 2 or RP2350-Zero). Its fractional UART divider also hits 6 and 4 Mbps exactly, and a PIO state machine implements the single-wire bus with pin-direction flipping. It has only two hardware UARTs, no five-volt-tolerant pins, and the A2 silicon's E9 pull-down erratum. The Teensy 4.x and ESP32 family were excluded for the baud-rate reasons recorded in the previous revision.

Source: STM32G474 datasheet DS12288 and RM0440, `docs/datasheets/WeAct-STM32G474CoreBoard_V10_SchDoc.pdf`.

### 5.4 Protocol and firmware seam

The bridge speaks our own protocol to the compute module. No Dynamixel emulation.

Why:

- `duck-control` already has the right seam. The `RobotIo` trait (`duck-control/src/io.rs`) has `read()` returning joint positions, velocities, currents and IMU data, `write()` of joint targets, `set_torque`, `set_gain`, `slow_sensors()` for pack volts and per-joint temperatures, and `imu_stale` and `imu_ready`. `DynamixelIo` is one implementation and `FakeIo` another. Everything above the trait (observations, policy, safety, limp-fall, IPC, health, the update gate) never sees a bus packet. A `BridgeIo` implementation over a serial port is a few hundred lines of Rust.
- Emulating sixteen Dynamixel register maps on the MCU would force J288 semantics (multi-turn rotor position, hybrid control, torque feedback) through an XL330-shaped hole (single-turn ticks, a P gain, current), with Protocol 2.0 byte stuffing and strict reply ordering on top. Two protocol layers to debug instead of one.
- The J288's hybrid control (tau_ff, p_des, w_des, kp, kd) is available end to end for the RL side to use.

What is given up: `rustypot`'s scan and wizard tools, `robotd init`'s direct-bus path, and running Pollen's stock releases. The first two are small tools to rewrite; the third is gone the moment the servos change.

The protocol is specified in microduck's `docs/design/bridge-protocol.md` and implemented once, in the `duck-bridge-proto` crate in the microduck workspace, which the bridge firmware (`src/bridge`) and `duck-control` both build. In short, protocol 2 (since 21/10/2026, dukki ea6e7cc): the bridge polls the servos on its own schedule; once per control tick the compute module sends a sample request, which starts a round at once and is answered with a Sample (226 bytes) when a round begun after the request has finished, and then Targets (82 bytes: a position per servo). The full Command (367 bytes: per servo mode, position, speed, kp, kd and feed-forward torque) goes only when a mode, gain or action changes and about once a second, and the full State (628 bytes) about once a second. Protocol 1 answered every tick's state request at once from held state with the 628-byte State and sent the full Command every tick. Every frame is CRC-32 checked and carries sequence numbers and timestamps, so each side sees dropped frames and how old every servo and IMU sample is. The control rate is the compute module's alone; robotd runs at 50 Hz, which at 2 Mbps takes about 0.5 ms of each 20 ms tick towards the bridge and 1.1 ms back (bridge-protocol.md section 6). A bridge watchdog stops every servo after 100 ms without a command; whether it should hold the last command instead, as robotd's restart contract assumes, is an open item (section 13).

Firmware changes in `microduck` (a fork, `dukki` branch), all made:

- `duck-control/src/bridge.rs`: `BridgeIo` implementing `RobotIo`, plus `present_positions` and `interpolate_to` for `robotd init`. Done 05/10/2026, with `[bus] backend = "bridge"` in robotd and `duck-control/examples/bridge_probe.rs` for bench tests. Bus IDs 0 to 14.
- `duck-control/src/model.rs`: battery constants for 6S, 25.2 and 21.0 V, since 21/11/2026 (microduck 27cdade; section 10). Joint order, names and `DEFAULT_POSITION` stay; the RL contract depends on them.
- `duck-control/src/imu.rs`: decodes the same 12-byte block (the bridge's own 14-byte block since 08/12/2026, `SflpDecoder::decode_bridge`, section 6.1). The mount quaternion became a parameter, `SflpDecoder::DUKKI_MOUNT` or the measured `[bus.bridge_imu_mount]`, on 21/11/2026 (microduck 1ef4153; section 12).
- `robotd-params` and `deploy/robotd.toml`: `[bus]` gained `backend = "bridge"` and the bridge's port (05/10/2026).
- `set_gain` wrote an XL330 P gain of 200 that the standing and limp-fall modes scale. For the J288 it is `bus.bridge_kp_per_gain`, kp = gain × that factor, with kd fixed (`bus.bridge_kd`, 0.05 by default). The robot runs 0.005, so the policy gain of 200 is kp 1.0 N·m/rad (section 12), and kd 0.07, which stood it still where the trained 0.05 left it restless (`policy-testing.md` section 5.7).
- `currents_ma` in `Sensors` is filled from each servo's reported torque divided by the torque constant (`BridgeIo`), so what reads it as load is unchanged.

### 5.5 Link to the compute module

UART7 on the NANO-A header to USART1 on the bridge. Both sides 3.3 V, full duplex, no buffer, 2 Mbps to start.

| Bridge (WeAct) | | NANO-A header | Signal |
|---|---|---|---|
| PA9 (P1-11), USART1_TX | → | pin 18, UART7_RX_M0 (GPIO2_B7) | bridge to compute |
| PA10 (P1-12), USART1_RX | ← | pin 16, UART7_TX_M0 (GPIO2_B6) | compute to bridge |
| GND | — | pin 14 or 20 | ground |

`scripts/compute/setup-bridge-link.sh` installs the overlay that enables `uart7` on its M0 pins (`bridge-link/microduck-nano-a-uart7.dts`) and masks any login console on it; on the vendor kernel the port appears as `/dev/ttyS7` (its `--check` confirms) and `robotd.toml`'s `[bus] port` points at it. The debug console stays on UART0, `/dev/ttyS0`, at header pins 8 and 10, so nothing needs removing from it. On the bench with the NANO-A, which has no step-down, the CM4 and the bridge each run from their own USB; only the three link wires join them. Power both from the same USB host. With the CM4 on one hub and the bridge on another, the link's ground wire closed a loop through the two hubs, and the camera's MIPI link (about 200 mV differential) took thousands of CRC errors a minute until frames stopped; with both on the same Mac the count went to zero, with the link idle and running at 100 Hz (05/10/2026). On the robot both boards run from bucks fed by the same pack, head_ext through the bridge carrier's head bundle since 24/10/2026, with every ground returning to the bridge carrier, so there is no loop through outside equipment.

The bridge receives the link into a circular DMA buffer (`src/bridge/src/link.rs`). Its servo transactions mask interrupts for about 120 µs at a time, which an interrupt-driven receiver would lose bytes to. The bridge turns USART1's hardware FIFO off at startup: with it on (embassy's default), DMA transmits after boot left the FIFO but never reached PA9 until something wrote the data register directly, so the bridge received every request and answered none.

On the CM4, the vendor 8250 driver receives UART7 in interrupt mode. Naming the node's DMA channels to enable its DMA receive lost more frames, not fewer, so it stays off. The 16-byte receive FIFO interrupts at 8 bytes, leaving about 40 µs at 2 Mbps before an overrun; lowering the trigger to 1 byte made it far worse. By default the interrupt lands on CPU 0, which takes nearly every other interrupt on the board. `setup-bridge-link.sh` installs a boot service that moves it to CPU 3, a Cortex-A53 that takes no others, leaving the A72s to the policy. The service has to open the port first: the driver only requests the interrupt on the first open, and the affinity holds across later opens.

Measured 05/10/2026, bench wiring of loose jumper leads, 100 Hz, every servo commanded to stop, a minute (6,000 ticks) per run. Early runs missed up to 163 state replies a minute, counted on the CM4 as receive overruns; moving the interrupt to CPU 7 and disabling that core's 370 µs cpu-sleep state appeared to bring that down to one. Then the ground lead to the eye LED on the same header was found disconnected and refitted, and every configuration came out the same: untuned (CPU 0) 5 missed with 6 framing errors, CPU 3 with its cpu-sleep state off 3 missed, CPU 3 with it on 3 missed (3 overruns each). The floating LED ground, not the CPU, was behind the early losses; the boot service stays as insurance against a busier CPU 0 on the finished robot. State round trip median 3.7 ms, worst 6 ms; the bridge saw every command. robotd treats an unanswered read as a coasted tick.

Control-loop delay, measured 21/10/2026 with `duck-control/examples/bridge_latency` (microduck `dukki` branch) on the bench: all fifteen servos held at kp 1, kd 0.05, a 50 Hz loop as robotd runs it, and 0.3 rad target steps on one servo at a time at random ticks, ten per servo. Times are on the bridge's clock, from a servo's sample in the frame the tick read to that servo's first reply showing the new torque; inference is not included (the tool sends its command at once), and the servo's own reporting lag is. The polling after each step starts at a random delay, so every reply seen is a sample of the delay's distribution at 0.5 ms resolution.

| Firmware and protocol | Sample age when the frame is built | Command at the bridge | Torque response, median (5 to 95%) |
| --- | --- | --- | --- |
| Protocol 1, segments one after another, a command waits for the next round (start of the day) | 2.2 ms | 8.0 ms | about 12.75 ms |
| Every exchange takes the latest command (1d07835) | 2.4 ms | 8.3 ms | 10.75 ms |
| Segments side by side (0f76706) | 1.5 ms | 7.2 ms | 9.25 ms |
| Protocol 2: a sample after a fresh pass, then targets alone | 0.65 ms | 2.8 ms | 4.75 ms (3.75 to 5.25) |

The same test with every other servo moving at once (`move_rad` 0.3: each follows its own 0.3 rad sine at 1.5 Hz from a random phase while the timed servo holds and steps), 21/10/2026: torque response 4.25 ms at the median (3.75 to 5.25), sample age 0.66 ms, command at the bridge 2.76 ms, sample round trip 3.6 ms, no sample request unanswered; the same as with one servo moving. Over the run every servo answered all of about 60,000 exchanges, 900,000 in all, with no missed replies, bad frames or UART errors, the lines in parallel.

The servo visibly moving (0.03 rad) followed at about 20 ms with protocol 2, against 29 ms at the start; that is the rotor's inertia, not the link. For the RL simulation's command delay (5 ms physics steps), the torque response is about one step plus inference, which takes 0.15 ms on the CM4's Cortex-A72 (`compute-setup.md` section 5.9, 21/10/2026). `microduck_rl` (`dukki-j288`) now models it as 1 to 2 steps (`J288_DELAY_MIN_LAG`, `J288_DELAY_MAX_LAG` in `dukki_constants.py`), in place of the 1 to 4 step placeholder that predated the bridge.

Future idea, not built: two more wires would let the compute module reflash the bridge. The G474's ROM bootloader can load firmware over USART1 on these same pins (to be confirmed in ST's AN2606), so a CM4 that can hold the bridge in reset and set BOOT0 could flash it with `stm32flash` over the link, with nothing to reach inside the trunk. Since 1d07835 the bridge flashes over its USB-C with no buttons (section 5.8), but the USB-C still has to be reached. Header pin 24 (spare GPIO) to the bridge's NRST (P2-19) and pin 26 (spare GPIO) to PB8/BOOT0 (P1-23) are the candidates. Before wiring them, check how those RK3576 lines sit while the CM4 boots: a line that idles high, or is driven during boot, would reset the bridge or start it in its bootloader. NRST should be driven open drain.

The link runs about 30 cm down the neck harness beside servo power. Its ground is the wire that also returns the head buck's current (section 11.3); twist TX, RX, that ground and the head buck's +BATT together, start at 2 Mbps, and treat 4 Mbps as a bench gate with a scope on the far end. If 2 Mbps holds and 4 Mbps does not, 2 Mbps is the design rate; the tick has room for it.

Both directions are level-compatible with no translation: the RK3576 header pins and the G474 pins are 3.3 V.

### 5.6 Bus electrical

- Single-wire, 6 Mbps, a bit is 167 ns. Two ways to drive it from the G474.
  - HDSEL mode direct, active drive (the design, verified with five servos on every segment, below). The USART runs single-wire on its TX pin, and the bridge firmware switches that pin to push-pull for the length of each command frame and back to open drain as soon as the last stop bit is out, before the servo starts its reply. There is no pull-up at the bridge: the servos' own weak pull-ups hold the idle line high and lift the rising edges of their replies, and a replying servo only has to pull the line low against them. ST's reference manual describes HDSEL with the TX pin open drain and an external pull-up; that is how this design started, and it failed with several servos per segment (below). Unitree's STM32 example drives the pin push-pull, through their adapter.
  - Buffered. Keep the USART full duplex and use its driver-enable output to switch a 74LVC1G125 driver and 74LVC1G126 receiver pair, the parts the HAT used, with about 4 ns propagation. Do not reuse the HAT's PNP auto-direction network, whose RC time constants were chosen for 1 Mbps. Not needed: active drive does the same job with no parts. If it is ever built, the 126's input must take the 5 V bus (74LVC inputs are 5 V tolerant), and the line still needs no pull-up beyond the servos' own.
- Signal level, measured 04/10/2026 with a multimeter on an idle line. The J288 bus is 5 V. Unitree's USB adapter idles the line at 5.2 V; with the adapter unpowered the line drops to 0.6 V, a diode drop into its input protection; a servo alone, its SIGNAL wire connected to nothing, reads 4.5 to 5 V and wanders with the meter. Each J288 therefore has its own weak pull-up to about 5 V. The bridge drives 3.3 V highs, which the servos accept. Unitree's STM32 porting guide says the MCU pin cannot drive the servo directly and calls for their TTL-to-single-wire adapter; active drive works on the bench without one.
- No pull-up at the bridge. Found on the bench 04/10/2026 with the pin open drain throughout and 1 k from the line to VCC: one servo per segment answered every frame; with three on segment A one of them missed 9% of its replies, and with five on every segment no servo answered at all, while the bridge's own frames still read back clean. Every servo adds its pull-up in parallel with the bridge's, and a replying servo could no longer pull the line low enough to register (a multimeter cannot show the low level; the pattern, missing replies with no framing or noise errors, fits it). Removing the pull-up instead left the bridge's own open-drain edges too slow to read back. Active drive removes the conflict: all fifteen servos, five per segment and no pull-ups, then answered every frame.
- The G474's internal pull-up must be off on the data pins: an FT pin sustains more than 4 V only with its internal pull resistors disabled (DS12288, note 4 to the voltage characteristics table). The pin is open drain whenever the bridge is not transmitting, and push-pull only while it drives its own frame.
- A series protection resistor and a clamp as on the HAT (150 R), with a 5.6 V zener rather than 5.1 V, which would conduct on a 5 V line. The bench test ran without either.
- Power sequencing, open. With no pull-up to the bridge's VCC, a servo powered while the bridge is not puts about 4.5 V through its weak pull-up on an unpowered data pin, above the pin's 4 V limit with VDD at zero. The current is small, set by the servos' pull-ups, but the rating is exceeded. On the bench, plug USB in before the battery and unplug in reverse. On the robot the step-down and the servos come up together from the pack switch (section 10), so the window is short but not zero. A weak pull-up from each line to the bridge's VCC, around 10 k, would hold the line down while the bridge is off without loading the servos' replies the way 1 k did; whether it holds the line under 4 V depends on how strong the servos' pull-ups are, which a 10 k from one powered servo's SIGNAL to GND will show.
- Topology: segments A and B each star from the bridge in the trunk to the hip pitch, knee and ankle servos of one leg, and segment C to the four hip yaw and roll servos. Segment D's data line runs up the neck harness to the five neck and head servos. Power is not run through the servo pigtails (section 10).

### 5.7 Reference: the shipped Dynamixel bus

For context, since the HAT's Dynamixel section is what this design replaces.

- Port `/dev/ttyS2`, RK3566 UART2 M0 on header pins 8 and 10, `uart2-m0` overlay, kernel console removed from it and `serial-getty@ttyS2` masked. 1 Mbps, Dynamixel Protocol 2.0 via `rustypot` with `TIOCEXCL`.
- Sixteen devices: servos at IDs 10 to 14 (right leg), 20 to 24 (left leg), 30 to 34 (neck, head, mouth) and the `imu_to_dxl` board at ID 200. One `sync_read` of registers 124 to 135 across all sixteen and one `sync_write` of goal positions per tick, voltage and temperature (144 to 146) once a second. Startup pins `return_delay_time = 0`, `baud_rate = 3`, `pwm_slope = 255`, `shutdown = 52`.
- The HAT's half-duplex circuit follows the ROBOTIS Dynamixel Shield: direction derived from TX through a PNP (MMBT3906) and 10 k/20 k network, SN74LVC1G125 to the line, SN74LVC1G126 and a 74LVC1G08 back, 150 R series, 5.1 V zener, two JST EH 3-pin connectors with the battery rail through a 0 R link marked 3 A. An RS485 path (SIT3088E, two JST EH 4-pin) is present and unused.

Source: `microduck/duck-control/src/bus.rs`, `model.rs`, `deploy/robotd.toml`, `docs/design/robotd-design.md` §1.1, HAT schematic sheet 4/6.

### 5.8 Bridge hookup

Everything that plugs into the WeAct board, by G474 pin. Pin names are what the board's silkscreen shows, and the header column gives the schematic connector and pin (P1 is the VCC side, P2 the 3V3 side; odd pins are the outer row on P1 and the inner row on P2, as the silkscreen shows: one label line per row). The I/O type is from the G474 datasheet pin table: FT pins are 5 V tolerant, TT pins are 3.6 V tolerant. The allocation puts each servo data line on an FT pin so the direct single-wire drive of section 5.6 is possible on all four segments, keeps USB, SWD and the board's own LED and keys free, and leaves the six pins of the on-board flash chip unused.

```text
                         WeAct STM32G474 core board (QFN48, STM32G474CEU6, two 2 x 12 headers)
                         +--------------------------------------------------+
 5 V, GND (trunk buck) ->| VCC, GND        LDO -> 3.3V pins                 |---> 3.3 V to IMU, pull-ups, buffers
 NANO-A pin 18 UART7_RX <| PA9   USART1_TX                                  |
 NANO-A pin 16 UART7_TX >| PA10  USART1_RX                                  |
                         |                                                  |
 segment A data <------->| PB3   USART2_TX  single-wire  [PB4 RX, PA1 DE]   |  left hip pitch, knee, ankle, IDs 2..4
 segment B data <------->| PB9   USART3_TX  single-wire  [PB8 RX]           |  right hip pitch, knee, ankle, IDs 12..14
 segment C data <------->| PA2   LPUART1_TX single-wire  [PA3 RX, PB12 DE]  |  hip yaw and roll, both legs, IDs 0, 1, 10, 11
 segment D data <------->| PC10  UART4_TX   single-wire  [PC11 RX, PA15 DE] |  neck, head and mouth, IDs 5..9, up the neck
                         |                                                  |
 LSM6DSV16X SCL/SCLK <---| PB13  SPI2_SCK                                   |
 LSM6DSV16X AD0/MISO --->| PB14  SPI2_MISO                                  |
 LSM6DSV16X SDA/MOSI <---| PB15  SPI2_MOSI                                  |
 LSM6DSV16X CS       <---| PA4   GPIO                                       |
 LSM6DSV16X INT1     --->| PA8   GPIO, EXTI                                 |
 +BATT 100k/10k divider >| PA0   ADC1_IN1                                   |
 OLED SCL            <---| PA15  I2C1_SCL                                   |
 OLED SDA            <-->| PB7   I2C1_SDA                                   |
 shutdown button     --->| PB5   GPIO input, pull-up                        |
                         |                                                  |
                         | PA13, PA14  SWD header     PA11, PA12  USB-C     |
                         | PC6 blue LED   PC13 user key   PB8 BOOT0 key     |
                         | PB2 VBUS sense (solder bridge SB4)               |
                         | PA6 PA7 PB0 PB1 PB10 PB11  W25Q64 flash, unused  |
                         +--------------------------------------------------+
```

| G474 pin | Header | Type | Function | Connects to | Notes |
|---|---|---|---|---|---|
| PA9 | P1-11 | FT_fda | USART1_TX, AF7 | NANO-A header pin 18 (UART7_RX) | compute link, 2 Mbps to start (section 5.5) |
| PA10 | P1-12 | FT_fda | USART1_RX, AF7 | NANO-A header pin 16 (UART7_TX) | ground runs with the pair |
| PB3 | P1-18 | FT | USART2_TX, AF7 | segment A data, left hip pitch, knee, ankle | single-wire drive: this pin only |
| PB4 | P1-19 | FT_c | USART2_RX, AF7 | 74LVC1G126 output | buffered variant only. UCPD dead-battery pull-down at reset, disable it in firmware |
| PA1 | P2-17 | TT_a | USART2_DE, AF7 | 74LVC1G125 and 126 enable pins | buffered variant only |
| PB9 | P1-24 | FT_f | USART3_TX, AF7 | segment B data, right hip pitch, knee, ankle | single-wire drive: this pin only |
| PB8 | P1-23 | FT_f | USART3_RX, AF7 | 74LVC1G126 output | buffered variant only. Shared with the BOOT0 key and its 10 k pull-down; BOOT0 is sampled only at reset |
| PB14 | P1-7 | TT_a | SPI2_MISO, AF5 | IMU AD0/MISO | the chip's SDO. Also USART3's only DE pin, so a buffered segment B would switch its buffers from a GPIO |
| PA2 | P2-18 | FT_a | LPUART1_TX, AF12 | segment C data, hip yaw and roll | single-wire drive: this pin only |
| PA3 | P2-15 | TT_a | LPUART1_RX, AF12 | 74LVC1G126 output | buffered variant only |
| PB12 | P1-5 | TT_a | LPUART1_DE, AF8 | 74LVC1G125 and 126 enable pins | buffered variant only |
| PB13 | P1-6 | TT_a | SPI2_SCK, AF5 | IMU SCL/SCLK | |
| PB15 | P1-8 | TT_a | SPI2_MOSI, AF5 | IMU SDA/MOSI | the chip's SDI |
| PA4 | P2-16 | TT_a | GPIO output | IMU CS | driven high from boot; low selects SPI and the device |
| PC10 | P1-16 | FT | UART4_TX, AF5 | segment D data, neck and head | FT, so it takes the J288's 5 V bus |
| PC11 | P1-17 | FT_f | UART4_RX | free | only for a buffered segment D |
| PA8 | P1-10 | FT_a | GPIO input, EXTI | IMU INT1 | data ready, rising edge |
| PA0 | P2-20 | TT_a | ADC1_IN1 | pack voltage divider | 100 k from +BATT, 10 k to ground, 100 nF at the pin |
| PA15 | P1-15 | FT_f | I2C1_SCL, AF4 | status display SCL | was UART4_DE, which has no other pin: a buffered segment D would switch its buffers from a GPIO. JTDI with a pull-up at reset, harmless |
| PB7 | P1-22 | | I2C1_SDA, AF4 | status display SDA | |
| PB5 | P1-20 | | GPIO input, internal pull-up | shutdown button, other side to GND | normally open; debounced in firmware. On the bridge carrier PCB the button is on J8 (BTN_A, BTN_B) and Q3 pulls PB5 low while it is pressed, reading the same (bridge-pcb.md 6.5) |
| PA11, PA12 | P1-13, P1-14 | | USB DM, DP | board USB-C | DFU bootloader and CDC console |
| PA13, PA14 | SWD header P3 | | SWDIO, SWCLK | board SWD header P3 (3.3V, SWDIO, SWCLK, GND) | |
| PC6 | P1-9 | FT_f | GPIO output | board blue LED through 5.1 k | active high |
| PC13 | P2-24 | FT | GPIO input | board user key to 3.3 V through 330 R | high when pressed, needs a pull-down |
| PB8 | P1-23 | | BOOT0 | board BOOT key, 10 k pull-down | hold at reset for DFU |
| PB2 | P2-7 | TT_a | ADC2_IN12 | VBUS through 100 k/10 k and solder bridge SB4 | USB-present sense, if SB4 is closed |
| PA6, PA7, PB0, PB1, PB10, PB11 | P2-14, 11, 9, 10, 5, 6 | | QUADSPI1 | on-board W25Q64 flash | not used, see below |
| PA5, PB6, PC4 | | | spare (breadboard) | on the carrier PCB: PA5 to the J10 breakout, PC4 the power hold (bridge-pcb.md 6.5) | PB6 has no I2C function on the G474. I2C1's SCL can only be PA13 (SWD), PA15 or PB8 (BOOT0). Leave PB6 unused anyway: solder bridge SB6 can tie it towards the compute link |

Servo segments.

- Direct single-wire drive, active: wire the TX pin only, to the segment's data line, with no pull-up; optionally a 150 R series resistor and a 5.6 V zener at the data connector (section 5.6). The firmware sets the pin open drain with the internal pull-up off and switches it to push-pull only while transmitting. The RX and DE pins in brackets stay free. The four TX pins (PB3, PB9, PA2, PC10) are FT, so the J288's 5 V bus is within their rating while the bridge is powered.
- Buffered drive: TX to the 74LVC1G125 input, its output to the data line, the data line to the 74LVC1G126 input, its output to RX, and the USART's DE pin to both enable pins. The 125 enables on a low and the 126 on a high, so one line switches direction, and DE must be low while transmitting: set the polarity bit (DEP = 1) in CR3. The buffers run from the board's 3.3 V. The same TX pins serve both variants, so a segment can change drive without rewiring.
- Transactions (`src/bridge/src/segment.rs`). Each is one exchange with the receiver left on while transmitting: the 20-byte command, its echo and the 26-byte reply are collected in a single 46-byte read, so there is no turnaround gap for the reply to fall into, and an echo that does not match the command shows a fault on the bridge's side of the line. The bridge runs this as a polled register loop with interrupts off, about 120 µs per servo including building the frame, and switches the pin to push-pull for the command and back to open drain on transmission complete. Since 0f76706 (21/10/2026) one such loop runs an exchange on every segment side by side (`transact_all`); the console's `g` switches to staggered or serial. The same exchange through embassy's DMA read and write overran on about 98% of transactions on all three UARTs (open item in section 13); the DMA path stays selectable from the bench console.
- Discovery. Each segment scans IDs 0 to 14 with stop frames at startup, on request and every second while it has found none, and polls what answers. An ID that answers only with corrupt frames is reported as a possible duplicate. Servos whose ID was just changed, or that were plugged into a live harness, stayed silent until the battery was power-cycled.
- On the breadboard the bridge-end connector per segment carries data and ground only, and the pigtail's VCC goes to the distribution board (section 10), never to the WeAct board. The bridge carrier PCB absorbs the distribution board: its segment connectors carry 1 SIGNAL, 2 fused +BATT, 3 GND as laid out (bridge-pcb.md section 1). The J288 pigtail has pin 1 GND, so on rev B the segment headers are fitted turned 180 degrees.
- LPUART1 supports single-wire half duplex and driver enable like the USARTs. Clock it from PCLK1 or SYSCLK at 168 MHz; its divider is 256 x 168 / 6 = 7168 at 6 Mbps, an integer. Unitree's example uses a full USART, so bench segment C first. LPUART1 has run segment C at 6 Mbps on the bench without trouble, and on the robot since 21/11/2026. UART4, a full UART the QFN48 package brings out, drives segment D, the neck and head, in the firmware since 06/10/2026: TX on PC10 (FT), RX on PC11, divider 28 at 6 Mbps. Its only DE pin, PA15, is now the status display's SCL, so a buffered segment D would drive its buffers from a GPIO. The firmware's polled loop needs only its base address and the pin, since UART4's registers sit at the same offsets. While the segments were polled one after another (until 0f76706, 21/10/2026) a fourth segment did not shorten a full pass. Served side by side, a round takes as many exchange times as the longest segment has servos, five on segment D, rather than fifteen.
- Ground. On the bridge carrier the bridge's ground is the board's ground pour, the same node as the servo returns (`bridge-pcb.md`), so the data lines are referenced to the servo ground directly. On the breadboard it came from the trunk buck, whose input ground was the distribution board's; keep those leads short.

On-board flash. The QFN48 board carries a Winbond W25Q64 (8 MB, U3) on QUADSPI1: CS on PB11 with a 100 k pull-up to 3.3 V (R11), CLK on PB10, and IO0 to IO3 on PB1, PB0, PA7 and PA6. All six pins also reach header P2. It held WeAct's USB mass-storage demo as delivered. The allocation leaves all six pins unused so the chip stays deselected: firmware must never drive PB11 low, and with CS high the chip's data pins are high impedance or inputs. Desoldering U3 would free the six pins; nothing in this design needs them. The chip could later hold parameters or logs.

Trunk IMU breakout. The module on hand (`docs/datasheets/lsm6dsv16xtr.png`) has a seven-pin row, a three-pin row, a SOT-23-5 regulator, I2C pull-ups and the X and Y axes on the silkscreen.

| Breakout pin | Connects to | Notes |
|---|---|---|
| VCC | WeAct 3.3V | 3.3 V is safe whether the regulator is a 3.3 V LDO (its output sags to about 3.1 V, inside the chip's 1.71 to 3.6 V range) or a pass-through. Do not feed 5 V until the regulator is identified and its output measured |
| GND | GND | |
| SCL/SCLK | PB13 | SPI clock |
| SDA/MOSI | PB15 | SDI |
| AD0/MISO | PB14 | SDO. The I2C address pin doubles as the SPI output |
| CS | PA4 | low selects SPI; the chip is in I2C mode while CS is high |
| INT1 | PA8 | data ready |
| INT2, SCX, SDX | not connected | second interrupt, and the sensor-hub I2C for an external magnetometer |

Configure 4-wire SPI (SIM = 0) at 10 MHz or less, and set I2C_disable in IF_CFG after the first access so a glitch on CS cannot drop the chip back to I2C. The module's pull-ups sit on SCL and SDA; on SPI they hold SCK and SDI high when idle and cost nothing.

Status display. A 0.96 inch 128 x 64 OLED module with an SSD1315 controller, on I2C1 at 400 kHz, address 0x3C (a few modules are jumpered to 0x3D). The SSD1315 takes the SSD1306 command set. It shows the bridge's uptime, the head's state and CPU temperature (below), the servos found on each segment, the trunk IMU's roll and pitch, and the lowest supply voltage and hottest temperature across the servos. A low battery and the shutdown button each take the whole screen over (below).

| Module pin | Connects to | Notes |
|---|---|---|
| GND | GND (P2-3 or P2-4) | |
| VCC | WeAct 3.3V (P2-1 or P2-2) | 3.3 V, so the module's own pull-ups go to 3.3 V. A typical panel draws up to about 20 mA, well inside the board LDO's 250 mA; not measured |
| SCL | PA15 (P1-15) | |
| SDA | PB7 (P1-22) | |

- No pull-ups are added at the bridge: the module carries its own, and the internal ones stay off.
- I2C over SPI because it takes two signal pins. An SPI module needs SCK, MOSI, CS, DC and reset, which would use every spare pin the bridge has. Write-only SPI at 10 MHz would refresh a full screen in under 1 ms, against about 23 ms here; that matters only for full-screen animation.
- Firmware (`src/bridge/src/display.rs`) uses the `ssd1306` driver in async mode with `embedded-graphics` for text and shapes. The servo segments' polled exchanges kept the core busy for most of every 2 ms tick when this was written (09/10/2026, segments one after another; side by side since 21/10/2026 a round takes about a third as long), so the display task must not hold it for long. Every transfer goes by DMA, and the task yields between small steps: formatting a line, drawing three characters, sending one 128-byte page. Only lines whose text changed are redrawn, and only their pages sent. A small adapter sends each page as one I2C write, where `display-interface-i2c` splits it into 16-byte writes. The redraw period is 0.5 s.
- Embassy's I2C driver still busy-waits in two places: until the last byte has left the shift register after each DMA transfer (about 45 µs at 400 kHz), and before each start while the bus is busy, for up to the I2C timeout (1 s by default). The firmware sets a 20 ms timeout and waits for an idle bus itself, yielding, before every write, so a stuck bus costs the display task and not the servos. A missing or failing display is retried every 3 s.
- Measured 09/10/2026, bench, all fifteen servos and the trunk IMU running: the display task held the core for at most 280 µs at a time (one character takes about 77 µs; drawing a whole line in one go took 966 µs before the task was split into steps). Redrawing the changed lines took about 14 ms of wall time, nearly all of it waiting on DMA. Neither the link nor the servo loop changed measurably. `bridge_probe` at 100 Hz for 60 s answered 5,996 of 6,000 state requests (5,997 without the display), with all the misses receive overruns on the CM4. The round trip was 3.74 ms median and 5.46 ms worst, against 3.80 and 5.68. Servo passes ran at 462 a second over an idle minute, against an average of 453 a second without the display. The IMU had no FIFO overruns or INT1 timeouts.
- The bench console prints an `OLED` line once a second: up or down, frames sent, errors, the longest hold of the core, the slowest character, and the last frame's transfer time.

Low-battery warning (`src/bridge/src/battery.rs`). When the pack runs low the status screen gives way to a battery outline over "LOW BATTERY", flashing between light on dark and dark on light every 0.5 s.

- The pack voltage is the switched rail on PA0, through the carrier's divider (section 10), counted once it has been live for a second so the soft start's ramp does not start the average low. With the power off there is no reading and no warning. Until 23/10/2026 it was the highest supply reading any servo reported, in 0.5 V steps; a servo that lost power kept its last reply, taken as the rail fell, so the warning came on after every power-off.
- The decision is made on an exponential average with a 10 s time constant, so the sag from a burst of movement does not trigger it: a 2 V dip lasting 2 s moves the average by under 0.4 V, while a pack that sits low on average, dips included, still trips it. A timer that needed the voltage low without a break would keep restarting while walking on a nearly empty pack.
- It warns below 21.0 V (3.50 V per cell, empty under load, section 10) and clears only above 23.0 V, a charged or swapped pack: a resting LiPo recovers a few tenths of a volt, which would otherwise make the warning flicker.
- Low-voltage shutdown (since 06/12/2026, `power.rs`). The average the warning is decided on, kept by the power task every 10 ms, also turns the robot off:
  - Below 21.0 V it asks the head to shut down, with the same `SHUTDOWN_REQUESTED` flag as the button, and turns the power off after it like any other shutdown (below). robotd's own `battery_empty_shutdown` trips at the same 21.0 V, so whichever sees it first starts the shutdown and the other finds it under way.
  - Below 19.8 V (3.30 V per cell) for 5 s it releases the power hold at once, whether or not the head has finished. It is the backstop for a head that acknowledged and never went quiet; reaching it during an ordinary shutdown would need the pack to fall another 1.2 V on average after the servos go limp.
  - Both are armed only once the average has reached 18.0 V (3.0 V per cell) since the power came on, so a bench supply at 12 V is not taken for an empty pack. The warning is not armed: it still shows on a bench supply below 21.0 V.
  - A pack already under 21.0 V on average when the power comes on is turned off again about a second later: the head has not spoken yet, so there is nothing to wait for. On the bench, run the supply above 21.0 V, or below 18.0 V, to keep the robot on.
  - The console's `battery` line shows the average, `LOW` or `ok`, and whether the shutdown is armed or requested; the `power` line says what committed a shutdown (button, head, low battery or battery floor).
- The warning image is drawn once at startup into its own buffer and sent by DMA when the warning starts; the flashing is the controller's invert command, one two-byte write, so nothing is redrawn while it flashes.
- Tested 09/10/2026 on the bench supply: at 20 V the warning came up, and `bridge_probe` answered 2,997 of 3,000 state requests during it, round trip 3.80 ms median and 5.61 ms worst, as without it. The console prints the averaged voltage and `ok` or `LOW` once a second.

Shutdown button (`src/bridge/src/button.rs`). Holding a button on the bridge for 3 s asks the head to shut down cleanly, so the CM4 never has its power cut while running.

| Switch side | Connects to | Notes |
|---|---|---|
| one leg | PB5 (P1-20) | internal pull-up, no resistor needed |
| other leg | GND (P1-3 or P1-4) | |

- A normally open momentary switch. A 100 nF capacitor across it is optional for a long lead.
- PB5 is polled every 10 ms; a press or release counts once the pin has read the same for 30 ms, so contact bounce does nothing. A hold of 3 s makes the request, once per press; releasing earlier cancels it.
- The request rides on the link (microduck `docs/design/bridge-protocol.md`): the bridge sets `SHUTDOWN_REQUESTED` in every State reply until the head answers with a `HostStatus` saying it is shutting down. A request nobody acknowledges lapses after 10 s, so a press while robotd is not running cannot shut the head down when it next starts.
- robotd answers it with its existing shutdown: the robot sits, ramps to its rest pose, cuts torque and runs `systemctl poweroff` (microduck `dukki` 48dedf2). It latches the request like `robot.shutdown` and acknowledges it on the tick it sees it; a shutdown from any other cause (`robot.shutdown`, an empty pack) reports shutting down too. `bridge_probe` still stands in when robotd is not running.
- The bridge turns the power off after any shutdown the head reports, not only one the button started (since 06/12/2026). Until then only the button's 3 s hold committed the bridge to a shutdown: after `robot.shutdown` or robotd's empty-pack shutdown the CM4 halted, the screen showed "head: OFF, cut power", and the servos, bridge and bucks stayed on the pack until it was unplugged. A head that reports shutting down and then runs again (its power-off did not happen and robotd restarted) keeps the power on. A bare `systemctl poweroff` over ssh still leaves the power on: robotd stops on SIGTERM without reporting shutting down, which the bridge cannot tell from robotd being restarted, so use the pad's Share held 4 s (`robot.shutdown`) or the button. Tested on the robot 06/12/2026: Share held 4 s, the robot sat, the head halted and the bridge turned the power off after it.
- The head sends a `HostStatus` once a second, and at once when its state changes, with its state and its hottest thermal zone. The status screen's second line describes the head from it: running with its CPU temperature, shutting down, off, no link (no command since the bridge started), or watchdog (commands stopped without a shutdown).
- The bridge cannot see the CM4 halt. It counts the head off, and shows "OFF, cut power", once commands have stopped for 20 s after the head reported shutting down. On the carrier PCB it then releases the power hold, which turns the robot off (`bridge-pcb.md` 6.5). Measured 24/10/2026 (below), the CM4 reaches the end of its shutdown about 2 s after `systemctl poweroff`, so the 20 s leaves about 18 s of margin.
- While the button is held the screen counts down "HOLD TO SHUT DOWN", then shows "SHUTTING DOWN" until it is released; released before the head acknowledges, it shows "SHUTDOWN REQUESTED, waiting for the head". These take the screen over the low-battery warning.
- Tested 09/10/2026 with `bridge_probe` standing in for robotd: the probe saw the request within one tick of the 3 s hold, the screen showed the head shutting down at once and off about 20 s after the probe stopped. The console prints the head's state, the button and the request count.
- Tested end to end 24/10/2026 on the bridge and head_ext carriers, the head powered from the bridge's head bundle, the 15 servos idle on the bridge, the 6S bench supply at 24 V. `bridge_probe` at 50 Hz stood in for robotd, and a script ran a real `systemctl poweroff` when the probe stopped. Timeline, from the head's log, its previous boot's journal and the bridge console:

  | Time | Event |
  |---|---|
  | 0 | the 3 s hold completes; the probe sees `SHUTDOWN_REQUESTED` and reports shutting down within the second |
  | 3.0 s | the probe stops commanding (its stand-in for sitting down); `systemctl poweroff` starts |
  | 4.8 s | the journal's last entries: systemd stopping the early-boot services (sysctl, modules-load, binfmt), the final stage of shutdown, after which journald stops too |
  | 24 s | 20 s without commands: the bridge counts the head off and releases the power hold |
  | 26 s | the switched rail at 1.7 V on PA0, 0 V by 35 s |

  The next boot needed no filesystem recovery. Over the run the link answered 5294 of 5303 state requests (0.17% missed), round trip 3.80 ms median and 5.89 ms worst. On the robot more services stop (robotd, mediad, tofd and expressd for real), and robotd sits the robot before it stops commanding; the 20 s is counted from the last command, so it should still hold. Re-timed 24/10/2026 with robotd answering (robot not enabled, so no sit): its journal ended about 1.3 s after the request.

Power.

- 5 V and ground from the trunk buck (section 10) to VCC and GND (the first four pins of P1 are two VCC and two GND). The board's input is rated to 20 V, below a 6S pack even when empty, and its LDO could not shed the heat of dropping 25 V anyway, so the pack never goes to VCC directly. VCC feeds the board's 3.3 V LDO; the QFN48 schematic lists an ME6216A33 with an ME6239A33 (250 mA) as the alternative, so plan on 250 mA. The G474 at 168 MHz, the IMU and the buffers are under 100 mA, so the LDO runs cool at 5 V in.
- USB VBUS reaches VCC through a Schottky diode (D4, B5819W), so the USB-C and the trunk buck's 5 V can both be connected on the bench. Solder bridge SB10 shorts that diode; leave it open.
- On the carrier PCB the divider is on the switched rail, so it reads the pack only while the power is on (`bridge-pcb.md` 6.5), drawing 0.23 mA at 25.2 V. Full scale is 36 V, so a 25.2 V pack reads 2.29 V. On the breadboard it sat on the pack whenever the pack was connected, putting about 2.3 V on PA0 through 100 k while the bridge was unpowered, which the pin tolerates.

Programming and debug.

- USB-C for the ROM DFU bootloader and a CDC console at run time; `src/bridge/flash.sh` builds the bridge firmware and flashes it with `dfu-util`. SWD header P3 for a probe and RTT logging.
- Flashing without the buttons (since 21/10/2026, commit 1d07835). The console's `U` key restarts the bridge into the G474's ROM bootloader, and `flash.sh` uses it, so `src/bridge/flash.sh` alone builds, enters DFU and flashes, and the new firmware starts by itself. Only the USB-C cable to the computer running `flash.sh` is needed. How it works:
  - `U` writes a request word to RAM in the `.uninit` section, which the startup code does not clear, and resets the chip (`reset_to_bootloader` in `src/bridge/src/main.rs`). Upper case only, so a stray key on the console cannot do it.
  - The first thing `main` does is check that word (`bootloader_if_requested`). If it is set, it clears it, maps system memory at 0 (SYSCFG_MEMRMP.MEM_MODE = 001, after turning on SYSCFG's clock), points VTOR at 0x1FFF_0000 and jumps to the bootloader's reset vector. The chip is still in its reset state, as the bootloader expects.
  - `flash.sh` looks for a DFU device (0483:df11); if there is none it sends `U` to the first `/dev/cu.usbmodembridge*` port, waits up to 5 s for the DFU device, then flashes with `dfu-util ... -s 0x08000000:leave`. With two bridges plugged in it takes the first console, so plug in one at a time.
  - On `:leave` the bootloader jumps into the new firmware without a reset and with its own vector table still in VTOR, so the firmware's first interrupt would land in the bootloader and the board hung (the "needs a reset after a DFU flash" noted in section 13). `bootloader_if_requested` therefore writes VTOR = 0x0800_0000 on every normal start.
  - `dfu-util` reports "Error during download get_status" after the leave request. That is normal: the bootloader starts the firmware before it answers.
  - The servos stop by themselves while the bridge is in its bootloader: commands stop and they latch their frame timeout.
- A new board, or one running firmware from before 1d07835, has no `U`: put it in the bootloader by hand once (hold BOOT, tap reset, release BOOT) and run `flash.sh`. If the board then shows no console, tap reset once; that is the old firmware's missing VTOR fix, and every flash after that goes through the console. If a firmware change ever breaks the console or hangs the board early, the buttons are the way back.
- On the bridge PCB with the power latch (`bridge-pcb.md` section 6.5), keep USB connected or JP2 bridged while flashing: entering the bootloader releases PC4.
- The board's solder bridges SB3, SB5, SB6 and SB7 join PA9 and PA10 to PB6, PB4 and the USB-C CC pins for USB-PD work. They must stay open, or the compute link on PA9 and PA10 is tied to segment A's RX. Check them on the delivered board along with SB4 (VBUS sense) and SB10.
- PB4 and PB6 carry the G474's UCPD dead-battery pull-downs at reset. Clear them (UCPD1_DBDIS in PWR_CR3) early in firmware; PB4 is USART2's RX in the buffered variant.

The other variant. WeAct also make this board with the LQFP48 part (STM32G474CET6) on the same outline and header grid. On it the four header positions carrying PC4, PC6, PC10 and PC11 here are not connected, the blue LED is on PA8 and there is no flash chip. This section is written for the QFN48 board as delivered; on the LQFP48 board UART4 does not exist, so there is no fourth segment.

Source: `docs/datasheets/WeAct-STM32G474CoreBoard_V10_SchDoc.pdf` and `docs/datasheets/WeAct-STM32G474CoreBoard_V10 Board Shape 外形.pdf`; STM32G474 datasheet DS12288 pin definitions and alternate-function tables, cross-checked against the alternate-function tables embassy-stm32 0.6 generates for the STM32G474CE; RM0440 USART and LPUART chapters; `docs/datasheets/lsm6dsv16xtr.png`; LSM6DSV16X datasheet.

## 6. IMUs

Two, as on the shipped robot. The trunk IMU is what the control loop, fall detection and the policy observe. The head IMU is a separate sensor for mapping and vision work, served by `tofd` on request and off by default.

### 6.1 Trunk IMU: LSM6DSV16X on the bridge

One ST LSM6DSV16X, the same part the shipped robot uses, on a breakout in the trunk, read by the G474 over SPI and delivered to the compute module inside every state frame. The SFLP engine on the chip does the fusion. Since 08/12/2026 the bridge carries the chip's quaternion between samples on the gyro, to keep the precision the chip's half floats lose near a half turn (below); the compute runs no filter.

Breakout: the generic LSM6DSV16X module on hand (`docs/datasheets/lsm6dsv16xtr.png`), a small board with a seven-pin row (VCC, GND, AD0/MISO, SDA/MOSI, SCL/SCLK, CS, INT1), a three-pin row (SDX, SCX, INT2) for the sensor hub and a second interrupt, an on-board SOT-23-5 regulator and I2C pull-ups, with the chip's X and Y axes marked on the silkscreen. With CS low the chip runs 4-wire SPI at up to 10 MHz. Supply 3.3 V from the WeAct board; the pin map and the regulator caution are in section 5.8. The SparkFun 6DoF IMU Breakout (Qwiic) and ST's STEVAL-MKI227KA adapter are alternatives with the same signals; on the SparkFun board the address jumper must be fully opened for SPI.

Wiring to the G474: SPI2 on PB13 (SCK), PB15 (MOSI) and PB14 (MISO), CS on PA4 and INT1 on PA8 for data-ready, five signals plus 3.3 V and ground (section 5.8). In the CAD (`claude_test`) the breakout sits on the bridge, with the chip at (-0.0262, 0.0005, -0.0349) m in the trunk frame, chip x pointing left, y down and z to the rear. The RL model's `imu` site is at that position with the trunk's axes, which is the frame the host's mount rotation produces; the `imu_chip` site beside it carries the chip's own axes. On the robot the breakout is soldered to the bridge carrier PCB (`bridge-pcb.md`), and the mount in section 12 was measured with it there.

The data block, `duck_bridge_proto::IMU_BLOCK_LEN` bytes (bridge protocol 4, 08/12/2026):

| Bytes | Contents |
|---|---|
| 0 to 5 | gyro x, y, z as little-endian i16 raw counts at ±2000 dps (70 mdps/LSB; ±500 dps, 17.5 mdps/LSB, until 23/11/2026) |
| 6 to 13 | quaternion w, x, y, z (sensor to world) as little-endian i16 counts of 2⁻¹⁴ (`IMU_QUAT_LSB`) |

Until 08/12/2026 the block was the shipped firmware's 12 bytes, with bytes 6 to 11 the SFLP word copied as it came: x, y, z as IEEE half floats, w = sqrt(1 - x² - y² - z²), positive. Within a few degrees of a half turn from SFLP's start frame w is near zero and x, y, z near unit length, where a half float's step is 2⁻¹¹, so w rebuilt from them is good only to about ±0.03 and the rotation about the quaternion's axis to about ±2.8°. On Dukki the orientation flickered by 0.9 to 1.5° in roll and yaw over a narrow band of headings with nothing moving, which ratcheted the odometry's foot anchor about 1 mm per flip (`mapping-study.md` section 3). The bridge now keeps its own quaternion (`src/bridge/src/attitude.rs`): each gyro sample, less the chip's bias estimate, turns it, and each SFLP sample pulls it 20 % of the way to the chip's. About the measured quaternion's own axis the pull is cut by the square of how poorly the half floats fix the angle there (full where they fix it to 0.25°), so near the half turn the flicker is averaged out while the gyro carries the motion; everywhere else the two agree to hundredths of a degree. The gyro's sample period comes from the chip's INTERNAL_FREQ_FINE. In simulation standing at the worst heading the step-to-step jumps fell from 1.6 to 3.4° to about 0.01°, and turning through it at walking rates the error to the truth fell from 2.5° to 0.17°. The chip's word still goes to the compute module unchanged in the `State` frame (`sflp_raw`), and the bridge's USB console prints both.

Chip configuration, inferred from the host's assumptions: SFLP game rotation vector (no magnetometer), gyro full scale ±500 dps, SFLP output around 100 Hz (the host waits about 25 samples before trusting orientation), gyro bias estimation on. ST's FIFO emits the game rotation vector as exactly three fp16 values with w positive, which was a copy into the shipped block until 08/12/2026. Accelerometer full scale is unobservable from the host and free to choose.

Behaviour the host relies on, to reproduce on the bridge:

- All-zero quaternion bytes mean "SFLP has not started"; the host holds its last value. Send zeros until the first fused sample exists.
- The host flags the IMU as frozen after 25 identical blocks. Update the block from the sensor FIFO on the bridge at the sensor's rate and never block a reply on a sensor read.
- The host applies a fixed mount rotation (`SflpDecoder::DEFAULT_MOUNT`, +90° about Y for Pollen's placement). The bridge sends raw chip frame data. For the CAD placement the mount is (w, x, y, z) = (0.5, -0.5, -0.5, 0.5), trunk = [-raw_z, +raw_x, -raw_y], the `imu_chip` site's quaternion, which is `SflpDecoder::DUKKI_MOUNT`. A measured mount, 3.4° from it, was in `robotd.toml` `[bus.bridge_imu_mount]` from 21/11/2026 (microduck 1ef4153, section 12); since 28/11/2026 that setting holds the CAD mount itself, which a standing test showed to be the better of the two (section 12). This is the calibration that fails quietly: wrong, it produces a robot that walks badly rather than one that reports a fault.

Bridge implementation, verified on the bench 03/10/2026 (`src/bridge`). ST's `lsm6dsv16x-rs` driver (2.1.0, async, BSD-3) configures the chip over SPI2 (SPI3 until 06/10/2026) at 8 MHz with DMA: accel ±4 g and gyro ±500 dps (±2000 dps since 23/11/2026, below), both 120 Hz high-performance; SFLP game rotation at 120 Hz with its gyro bias started from zero; gyro, game rotation, gravity and gyro bias batched into the FIFO in stream mode; FIFO threshold of four entries (about 8 ms) on INT1; I2C disabled after the first access. Each INT1 drains the FIFO into the block above, copying the gyro bytes as they come and, since 08/12/2026, updating the bridge's quaternion from the gyro and game-rotation samples in FIFO order. Reading the IMU and replying never wait on each other. On the bench the gyro and game-rotation streams both arrived at 120 Hz with no FIFO overruns or INT1 timeouts, the SFLP gravity vector stayed at 1.00 g through rotation, and the fused roll rate matched the gyro. At rest for three minutes the SFLP gyro bias estimate held at (-337, -96, +687) mdps, within 5 mdps of the measured gyro offset (-340, -98, +691), and the fused attitude drifted 0.08°/min in yaw (about 5°/h) and under 0.07°/min in roll and pitch, with 0.2° or less of noise; gravity read 999.4 ± 0.3 mg.

Gyro range raised to ±2000 dps on 23/11/2026 (bridge `imu.rs`, protocol version 3, `IMU_GYRO_MDPS_PER_LSB` in microduck's `duck-bridge-proto`). At ±500 dps the gyro saturated at about 10 rad/s: sit-stand 7749 rose at about that rate and the fused gravity read the robot as upside down, and the get-up policy trained on whole-body ground contact rolls over from face up at 14 to 17 rad/s in simulation. A count is now 70 mdps (0.0012 rad/s), still about a hundred times finer than the gyro noise the policies train with. At rest after the change the gyro read a standard deviation of about 0.001 rad/s per axis.

The driver depends on `bisync`, which its author archived and yanked from crates.io on 24/08/2026. Until ST releases a fix (STMicroelectronics/lsm6dsv16x-rs issue 3), the bridge's `Cargo.toml` pins it to its last release commit on GitHub with a `[patch.crates-io]` entry; remove the patch when a fixed driver is published.

Source: `microduck/duck-control/src/imu.rs`, `bus.rs`, `microduck_rl/.../robot_groundcontact.xml`, `docs/datasheets/lsm6dsv16xtr.png`, LSM6DSV16X datasheet.

### 6.2 Head IMU: BMI088 on I2C8

A Bosch BMI088 module in the head, on the same I2C bus as the ToF sensor, read by `tofd` as the shipped firmware reads it. Kept to stay consistent with Pollen's build: the firmware since 0.11.0 serves it as `head_imu.stream`, the kinematics crate places its samples in the trunk frame from the RL model's `head_imu` site, and the mapping work upstream will assume it exists.

The module ordered (AliExpress item 1005013089348960, sold as "BMI088 6-Axis IMU Module, I²C/SPI, 3.3-5.4V" by Shenzhen Module Studio, in its I2C variant) is a generic 0.1 inch header board, about 20 x 15 mm with two mounting holes at diagonal corners. One edge carries VCC, GND, SCK, SDA, SDO, csA and csG; the other carries INT4, INT3, INT2 and INT1. A SOT-23-5 regulator makes the chip's 3.3 V from VCC. The back of the board labels the same pins for SPI as csG, csA, MO, MI, SCK, GND, VCC, so SDA is MOSI and SDO is MISO in SPI mode.

Three things about this board decide the wiring:

- The interface is set by a 0 Ω link beside the chip on the PS pin, under the "IIC" silkscreen. The board as delivered (03/10/2026) had the link in the SPI position despite the I2C variant being ordered. PS only selects the gyroscope's interface (the accelerometer always starts in I2C and switches to SPI on a rising edge of CSB1), so in that state the accelerometer answers at 0x18 and the gyroscope is absent at both 0x68 and 0x69. Moving the link to the IIC pads fixed it. Check it on any replacement board.
- One SDO pin serves both halves of the chip. For SPI both parts share the MISO line, so SDO1 and SDO2 are almost certainly joined to the one pin (confirm with a meter between the SDO pin and chip pads 10 and 15). In I2C mode that pin sets both address bits at once: SDO to ground gives accelerometer 0x18 and gyroscope 0x68, SDO to 3.3 V gives 0x19 and 0x69. The driver's 0x19 and 0x68 pair cannot be produced. Tie SDO to ground, the datasheet's default connection, and fix the driver (below). Do not leave SDO floating; the datasheet requires unused inputs at a defined level.
- csA and csG (CSB1 and CSB2) are unused in I2C mode. The datasheet allows CSB1 at VDDIO or floating and CSB2 floating. Leave both unconnected. INT1 to INT4 are not used by the driver and the datasheet says not to connect unused interrupt pins.

Driver change. `bmi088-rs` v0.1.2 uses two constants, 0x19 and 0x68, directly in every read and write. The `configurable-addresses` branch of a sibling checkout (`../bmi088-rs`, from tag v0.1.2) stores the addresses in the driver and adds `Bmi088::with_addresses` and `Bmi088::detect`. `detect` reads the chip-ID registers (accelerometer 0x1E, gyroscope 0x0F), trying 0x19 before 0x18 and 0x68 before 0x69, and only reads, so on a HAT the codec at 0x18 is never written to. `Bmi088::new` keeps its old behaviour. The same branch fixes `read_temperature`, which read the signed 11-bit register as unsigned, so anything below 23 °C came out near 280 °C (a bug on Pollen's robots too). `tofd`'s `open_imu` calls `detect` and then `with_addresses`, and logs the pair it found. No config key is needed, so `robotd.toml` is unchanged and a stock duck behaves exactly as before. The microduck workspace `Cargo.toml` (local `dukki` branch) has a `[patch]` entry pointing the pinned git dependency at `../bmi088-rs`; drop it once the change is merged and tagged upstream. Offer it to `pollen-robotics/bmi088-rs` and `microduck`, since any board other than the HAT's own layout hits the same problem. This is the only firmware change the head IMU needs.

The rest is unchanged from the shipped design:

- Interface. I2C at 400 kHz is fine for both the BMI088 and the ToF. The ToF's firmware upload at every start shares the bus, but the kernel serialises transactions and the IMU thread backs off and retries around it.
- Configuration. The driver's defaults are ±3 g at 100 Hz bandwidth for the accelerometer and ±500 dps at 100 Hz for the gyro, fused by a Madgwick filter with beta 0.1. Temperature is read every hundredth sample. Nothing to set on the board.
- Supply. Feed VCC with 3.3 V from header pin 1 or 17, as for the ToF, so nothing at 5 V comes near the RK3576's header. The onboard regulator will sit a little below 3.3 V with that input, which is inside the chip's 2.4 to 3.6 V VDD range, and its output is what sets the IO level. Check with a meter that the regulator output, not VCC, feeds the chip's VDDIO and any onboard pull-ups before connecting SDA and SCL.
- Pull-ups. Section 9. The board may carry its own SDA and SCL pull-ups (there is an unmarked resistor network beside the IIC pad); measure SDA to VCC unpowered. Add up what is on the bus and aim for an effective 2.2 k to 4.7 k at 400 kHz.

Wiring to the NANO-A header: VCC to pin 1 or 17, GND to ground, SCK to pin 5, SDA to pin 3, SDO to ground. Five wires. csA, csG and the four INT pins stay open.

On head_ext (since 24/10/2026) the module is soldered to the board, which wires it the same way: VCC to 3.3 V, SDO to ground, csA, csG and the INT pins open. The bus pull-ups are the module's own 3.3 kΩ and the ToF breakout's 10 kΩ; the board's own pull-ups are not fitted on that variant (`head-pcb.md` 9.6). The Supply and Pull-ups notes above apply to the NANO-A bench build.

Placement. The RL model puts the `head_imu` site on the head body at (0.0152, 0.0001, -0.0511) m with an identity quaternion, so its axes are the head body's axes. The camera site on the same body is rotated, which is why the firmware describes the IMU as tilted relative to the camera. Mount the breakout so its chip axes match the head body frame, or, if the head layout forces another orientation, change the site quaternion in the MJCF rather than the firmware: `tofd` publishes raw chip axes and every consumer rotates by the site pose the daemon serves in `robot.state.frames.head_imu`. The head body's mass and inertia have come from the Fusion model with the bought parts weighed since 08/11/2026 (section 11.1).

Firmware. No other code changes. Set `[head_imu] enabled = true` in `robotd.toml` through `robotctl configure`, which offers the `tofd` restart. `tofd --imu` reads the chip for one session without touching the file, `--no-imu` forces it off, and `--imu-hz` trades rate for CPU. Reading at 100 Hz costs 3.5 to 4.5 percent of one Cortex-A55 core on the RK3566, almost all of it the two I2C transactions a sample takes; expect less on the RK3576 but not zero. Off by default upstream because nothing on the robot subscribes yet, and the same default is right here. `sudo i2cdetect -y -r 8` should show 0x18, 0x29 and 0x68 once it is wired, and `journalctl -u tofd` should log `BMI088 answered` with `acc=0x18 gyro=0x68`.

Source: `microduck/tof/src/imu.rs`, `tof/src/main.rs`, `deploy/robotd.toml` `[head_imu]`, `docs/project/tof-on-demand.md`, `kinematics/src/head.rs`, `bmi088-rs` v0.1.2 `src/lib.rs`, HAT `sensors.kicad_sch`, `microduck_rl/.../robot_groundcontact.xml`, BMI088 datasheet tables 10 and 14 and section 9.2, the module's listing photos.

### 6.3 Reference: the shipped `imu_to_dxl` v2

Pollen's robot carries the same LSM6DSV16X on a small unpublished board with a microcontroller that emulates a Dynamixel Protocol 2.0 device at ID 200. It hangs off the servo bus on the same 3-pin connectors, powers from the bus, and answers the tick's sync read with the 12-byte block above (its full block is 20 bytes; the host reads 12). The MCU, firmware and PCB are not published, and the rework does not need them: the data contract is fully described by the host decoder, and the bridge carries the sensor instead.

Source: `microduck/docs/design/robotd-design.md` §1.1, `duck-control/src/imu.rs`.

### 6.4 Reference: the shipped head IMU

The firmware calls it the head module's BMI088 and reads it on the same I2C3 bus as the ToF, through the HAT's Qwiic port, at accelerometer 0x19 and gyroscope 0x68. The HAT's `sensors.kicad_sch` carries a BMI088 with VDD and VDDIO on 3.3 V, PS set for I2C, CSB1 and CSB2 high and all four interrupt pins unconnected. The head module itself is not published. Support arrived in firmware 0.11.0, off by default since 0.12.0 after measuring its CPU cost, and no daemon on the robot consumes the stream yet.

Source: `microduck/tof/src/imu.rs`, `docs/project/tof-on-demand.md`, HAT `sensors.kicad_sch`.

## 7. Sound

### 7.1 Design

Two I2S breakouts in the head on the RK3576's SAI2, with no codec chip and no codec driver.

- Playback: a MAX98357A class-D amplifier breakout (Adafruit 3006 or equivalent) driving a 3 W speaker. Inputs are bit clock, frame clock and data; it needs no MCLK and no control bus. Supply 2.5 to 5.5 V; use 5 V from the head buck for full output. The gain pin sets 3 to 15 dB in steps; the SD_MODE pin selects shutdown, left, right or (left + right) / 2 mono. Leave the breakout's default mono mix so stereo files in the voice bank play correctly.
- Capture: an INMP441 I2S MEMS microphone breakout. Inputs are bit clock and frame clock; it outputs 24-bit data in a 32-bit slot and needs no MCLK. Supply 3.3 V from the header. Tie the L/R pin for the left slot.

Wiring to the NANO-A header:

| Signal | Header pin | RK3576 | MAX98357A | INMP441 |
|---|---|---|---|---|
| bit clock | 12 | SAI2_SCLK | BCLK | SCK |
| frame clock | 35 | SAI2_LRCK | LRC | WS |
| data out | 40 | SAI2_SDO | DIN | |
| data in | 38 | SAI2_SDI | | SD |
| 5 V | 2 or 4 | | VIN | |
| 3.3 V | 1 or 17 | | | VDD |

Kernel: an overlay enabling `sai2` on its M0 pins and a sound card with the SAI as bit and frame master and Rockchip's dummy codec, which is built into the vendor kernel, as the codec. Run the card at a fixed 48 kHz with 32-bit slots, which suits both parts. `robotd` plays through `aplay` and the petting classifier captures 16 kHz mono through `arecord`, both via a `plughw` device, so ALSA converts rate and width. Volume is an ALSA `softvol` control in place of the codec's hardware mixer.

Firmware changes: `audio.device` in `robotd.toml` names the new card, the `aic3104-init` mixer script is replaced by the `softvol` definition and one or two `amixer` lines, and the `aic3x` DKMS package is dropped from `setup-board.sh`. Nothing in `robotd/src/sound.rs` or `pet-detect` changes.

Two things to expect:

- The microphone moves from the trunk to the head. The petting classifier was trained on recordings from the HAT's microphone in the trunk, listening for head scratches. Expect to retune its thresholds or retrain it on head-mounted recordings.
- The head is also where the speaker is. Place the microphone away from the speaker and the servo, and use the classifier's ambient-level gate as intended.

Source: MAX98357A and INMP441 datasheets, Radxa kernel defconfig (`CONFIG_SND_SOC_ROCKCHIP_SAI`, `CONFIG_SND_SOC_DUMMY_CODEC`, `CONFIG_SND_SIMPLE_CARD`), `microduck/robotd/src/sound.rs`, `pet-detect/src/lib.rs`, `deploy/robotd.toml` `[audio]`.

### 7.2 Alternatives considered

- ES8388 codec module plus a PAM8403 amplifier. Radxa's own CM4 IO board uses an ES8388 on SAI1 with the in-kernel `es8323` driver, so a worked device tree exists. More parts, an electret microphone with bias, and MCLK from pin 36, in exchange for a hardware mixer.
- USB sound dongle plus amplifier. No device tree work, but it takes the NANO-A's only USB-A port and adds bulk in the head. The fallback if the SAI2 overlay proves troublesome.
- Carrying the HAT's TLV320AIC3104 section across. Viable, the HAT's I2S wiring matches SAI2 on the Pi pins exactly, but it means a custom board and the DKMS module, both of which this revision removes.

### 7.3 Reference: the shipped HAT audio

Codec TI TLV320AIC3104 at I2C address 0x18 with a 12 MHz crystal for MCLK; Diodes PAM8406D stereo class-D amplifier on 5 V, one channel to a speaker labelled "5W LS" on a Wago connector; one MEMS microphone (LMA2718) on the codec's MIC2R input, exposed as `Mic3R`. Control on I2C3, data on the RK3566's I2S3 as bit and frame master through the `aic3104-i2c3` overlay, driver `snd-soc-tlv320aic3x` as a DKMS module, mixer levels set at boot by `aic3104-init.service`. `robotd` plays on `plughw:aic3104` and captures on `plughw:aic3104,0`.

Source: `microduck/deploy/audio/*.dts`, `aic3104-init.sh`, `aic3x-dkms/`, HAT schematic sheet 6/6.

## 8. Camera

Same sensor, shorter path.

- Sensor: Sony IMX219, the Raspberry Pi Camera Module v2 class. Pollen's store calls it a wide-angle camera and the ideas doc assumes about 62° horizontal FOV, so it may be a wide-lens IMX219 module rather than the stock Pi lens. Radxa's 8M 219 module or a Pi Camera Module v2 both fit. The RL model places `head_camera` in the head next to the ToF, which is now also where the compute module is.
- Physical: the NANO-A's 15-pin, 1.0 mm pitch CSI connector, wired as the Pi CAM0 port. On the Radxa CM4 that is the RK3576's CSI1 receiver with two lanes, enough for the IMX219 at 1080p30. A standard 15-pin camera cable of a few centimetres replaces the 22-pin to 15-pin adapter and the neck run the Zero 3W design needed. head_ext carries the same 15-pin connector on the same CSI1 lanes (J8, `head-pcb.md`).
- Device tree: an IMX219 node on CSI1 (`csi2_dphy1`, `mipi1_csi2`, `rkcif_mipi_lvds1`, `rkisp_vir1`) with its control I2C on the RK3576's I2C6 on M3 pins, and the camera enable on GPIO2_C5, the Pi CAM_GPIO position. The NANO-A schematic routes the connector's SCL and SDA to the CM4 ID_SC and ID_SD pins, so the bus is I2C6 and not I2C0 as earlier revisions said; I2C0 M1 is the SDA0/SCL0 pair that Pi carriers give to CAM1 and to the CM4 IO board's fan controller and RTC. Radxa's overlay for its CM4 on a Pi CM4 IO board with the camera on CAM0 therefore applies to the NANO-A unchanged, and is carried in `scripts/compute/camera/` and installed by `setup-camera.sh` as an Armbian user overlay (`camera-setup.md`). Without the overlay there is no `/dev/video*` and nothing in dmesg, which looks exactly like an unplugged camera.
- Capture: Rockchip rkisp on the vendor kernel, as today. The capture node is found by card name (node numbers change between boots). `mediad` pins the sensor mode with `media-ctl` at startup and the ISP scales to 720p. `mediad` was ported to the RK3576's media graph on 24/09/2026 (`camera-setup.md` section 8).
- Encode: `mpph264enc` through `/dev/mpp_service` (Rockchip MPP), not V4L2 M2M. `/dev/mpp_service` and `/dev/rga` need a udev rule for the `video` group, and `mediad.service` needs `SupplementaryGroups=video`. The RK3576's MPP is the same API.
- 3A: Rockchip's `rkaiq_3A_server` with an IMX219 tuning file. On the RK3576 it runs with a tuning file generated for the ISP39, installed by `scripts/compute/setup-camera-3a.sh` as `microduck-rkaiq.service` since 22/09/2026 (`camera-setup.md` section 6), in place of upstream's `setup-rkaiq.sh`. On the RK3566 its auto-exposure fired once, so `mediad` ran its own exposure loop; here the engine owns exposure and `mediad` runs with `--no-auto-exposure`.
- Field of view: on this kernel's vendor driver the 1920x1080 mode is a native-pixel centre crop with binning off, about 39° horizontal with the 62° lens, not the full-width readout the upstream `camera.rs` describes for the Zero 3W. Verified 22/09/2026. `mediad` therefore runs with `--full-frame` (the drop-in `push-daemons.sh` installs): the full sensor mode at 21 fps with an ISP 16:9 crop, which gives the full 62° field, so the upstream nominal intrinsics (62°, `fx` about 1062 at 1280 wide) hold (`camera-setup.md` section 5). In the 1080p mode they would be wrong. The other options, a binned 1640x1232 mode added to the driver (kernel rebuild, would restore 30 fps) or a wider lens, are in `camera-setup.md` section 4a.
- Mounting: the sensor is mounted rotated (the docs disagree on a quarter turn or upside down). Nothing rotates in the pipeline; the viewer rotates. `videoflip` was measured to throttle the RK3566 to 408 MHz; do not assume the RK3576 is different without measuring.
- Heat: the compute module now shares the head with the sensor. Keep the module's heatsink and airflow away from the camera; sensor noise rises with temperature.

Reference, shipped robot: the Zero 3W's 22-pin CSI with the `radxa-zero3-rpi-camera-v2` overlay, which Armbian ships without the `rk3568-` prefix so `setup-board.sh` copies and renames it.

Source: `microduck/docs/project/media-bringup.md`, `scripts/setup-board.sh` (`configure_camera`), `scripts/setup-rkaiq.sh`, `mediad/src/pipeline.rs`, `mediad/src/exposure.rs`, Radxa CM4 schematic (CSI1 on the Pi CAM0 pins), CM4-NANO-A schematic (connector nets), Radxa overlays `radxa-cm4-rpi-cm4-io-radxa-camera-8m-219-cam0.dts` and `-cam1.dts` in `radxa-pkg/radxa-overlays`.

## 9. Time-of-flight sensor

Same sensor, now a few centimetres from the compute module.

On head_ext the ToF plugs into its ToF header (J2) and the bus pull-ups are the BMI088 module's 3.3 kΩ with the ToF breakout's 10 kΩ, about 2.5 kΩ together (section 6.2, `head-pcb.md` 9.6). The NANO-A bench wiring follows.

Wiring: SDA to header pin 3, SCL to pin 5, 3.3 V from pin 1, and ground. Neither the carrier nor the Radxa CM4 pulls these pins up. The ToF breakout's TXS0104E level shifter does, through its internal 10 kΩ resistors, so no header resistors are fitted while it is on the bus. Without the ToF breakout the bus has no pull-ups unless the BMI088 breakout carries its own: add 4.7 kΩ from each line to 3.3 V in that case. If both breakouts carry pull-ups, measure the effective value and keep it in the 2.2 k to 4.7 k range at 400 kHz. The `microduck-nano-a-i2c8` overlay enables `i2c8` on its M1 pins at 400 kHz, and `setup-head-i2c.sh` installs it with the udev rule that points `/dev/i2c-pihat` at the RK3576 I2C8 controller, so `tofd` needs no change. On the board the bus came up as `/dev/i2c-8` (24/09/2026). With the codec gone the bus carries the ToF at 0x29 and the BMI088 at 0x18 and 0x68 (section 6.2). The sensor takes 3.3 V IO on the stock breakouts.

Reference and unchanged details:

- Sensor: ST VL53L8CX (the daemon also accepts a VL53L5CX and probes the device ID). 8 x 8 zones, 45° x 45° field of view, 15 Hz, which is the sensor's limit at that resolution. From 06/12/2026 Dukki's `tofd` also asks it for each range's sigma and signal strength (a build feature of the `dukki` branch, off upstream to spare a bus shared with the codec); the frame rate is unchanged and nothing uses them yet (`mapping-study.md` section 17). In the head next to the camera (`tof` site in the RL model). A stock breakout with a Qwiic or STEMMA QT connector. Not every duck has one; `tofd` tolerates its absence.
- Bus on the shipped robot: hardware I2C3, shared with the audio codec, through the HAT's Qwiic J5 (JST SH 1.0 mm, 3V3) and a cable to the head. The HAT provides the only pull-ups, one 10 k pair (R12/R13). The overlay comment warns that head-cable capacitance can stretch rise times and suggests 200 kHz if 400 kHz proves flaky. With the sensor now beside the compute module that concern goes away.
- Address: 0x29 default; 0x52 also tried because a prototype once moved it.
- Device path: `/dev/i2c-pihat`, a udev symlink following the controller, with a numbered fallback.
- Access: `tofd` runs unprivileged as user `tofd` in the `i2c` group and uses `I2C_RDWR` ioctls in 2 KiB chunks.
- Bring-up cost: about 90 KB of firmware uploaded at every sensor start, a few seconds at 400 kHz. This is why the ToF is its own daemon.

Source: `microduck/tof/src/main.rs`, `sensor.rs`, `vendor/platform.c`, `systemd/tofd.service`, `deploy/audio/i2c3-pihat.dts`, `kinematics/src/tof.rs`.

## 10. Power: 6S LiPo

Decision: a 6S LiPo replaces the NP-F550. A buck in the head makes 5 V for the compute module and audio, and a small buck in the trunk makes 5 V for the bridge.

Voltage fit.

| | Volts |
|---|---|
| 6S fully charged (4.20 V/cell) | 25.2 |
| 6S nominal (3.70 V/cell) | 22.2 |
| 6S empty under load (3.50 V/cell) | 21.0 |
| J288 range, recommended | 6.4 to 25.2, recommended 25.2 |

- The J288's recommended 25.2 V is exactly a full 6S, so the servos run at their design point and deliver the 35 rad/s rating rather than 16.5 rad/s at 12 V. No-load speed scales with supply, to roughly 29 rad/s at 21 V, so the RL actuator model needs pack voltage as a parameter. Standard 4.20 V/cell packs only: an HV LiPo (4.35 V/cell, 26.1 V) exceeds the servo's maximum. The S288 is ruled out at 12.6 V.
- No headroom above full charge. The J288 fault table has transient (0x02) and sustained (0x04) over-voltage codes, and fifteen servos braking together can pump the rail above pack voltage momentarily. A LiPo absorbs regeneration well, but a pack straight off the charger has nowhere to put it. The bridge reads the fault flags; the bridge carrier has an input TVS and bulk capacitance on the switched rail (`bridge-pcb.md` section 2); charging to 4.15 V/cell removes the issue at little cost if it appears.

The head buck.

- On head_ext since 24/10/2026 (`head-pcb.md`), fed from the bridge carrier's fused head feed. The notes below are the spec it was chosen to.
- Spec: input rated comfortably above 25.2 V (30 V or more, so a full pack plus regeneration transients is inside the rating), 5 V output at 3 A continuous, synchronous, low ripple. No enable pin is needed: the buck runs whenever the pack is switched in (see "Switching off" below). A module with an XT30 or screw input and a 5 V output header is fine for the prototype.
- Loads: the CM4 module and carrier (budget 2.5 A peak), the MAX98357A (up to 0.6 A at full output). 3 A continuous is comfortable.
- Feeds: NANO-A header pins 2 and 4 and the amplifier's VIN.
- Input: its own fused +BATT from the bridge carrier (J6, fuse F6; first planned from a distribution board), returning on the ground it shares with the bridge link (section 11.3), with bulk capacitance at the buck's input, since the run up the neck sits beside servo power and the 6S rail carries the servos' switching noise. Keep the buck's ground return to the carrier short.
- Why the head: the compute module is the largest 5 V load and it is in the head. Running +BATT up the neck at under half an amp needs a thinner conductor than 5 V at 2 to 3 A would, and the voltage drop across the neck harness no longer matters.

The trunk buck.

- On the bridge carrier since 24/10/2026: a TI LMR51606, rated to 65 V in (`bridge-pcb.md`). The notes below are the spec it was chosen to.
- Feeds the WeAct board's VCC, whose LDO makes the bridge's 3.3 V for the G474, the IMU and the bus pull-ups. The load is under 100 mA.
- Spec: input rated 36 V or more, 5 V output at 0.5 A or more, small. Hobby modules built on the MP1584 (28 V) or the Mini-360 (23 V) are too close to a full pack. A small step-down from Pololu's range is the kind of part; check the input rating of the exact one.
- Input: the switched rail after the main fuse. Keep it away from the LSM6DSV16X.
- Why not the pack straight to the board: WeAct rates the board's input at 3.3 to 20 V, below an empty 6S pack, and its SOT-23 class LDO dropping 25 V to 3.3 V at 50 to 100 mA would dissipate 1 to 2 W against a package good for well under half a watt. An 18 V zener ahead of it works but burns about 1 W next to the IMU.
- What it buys over 5 V from the head: two fewer neck conductors, the bridge referenced to the servo ground with no strap, and a trunk that keeps its bridge, IMU and leg servos when the head is detached.

Current and distribution.

- Unitree's no-load figure is 0.45 A at 25.2 V per servo, measured spinning unloaded, so it is not the idle draw. The maximum line current is 1.92 A per servo, which puts fifteen servos at their limit together near 29 A. That is a ceiling, not an expected load. Standing and walking draw need measuring on the robot before pack capacity and fuse are fixed.
- Servo power does not go through the WeAct board or head_ext. The bridge carrier PCB distributes it, in place of the distribution board first planned: XT30 in, a 10 A main fuse, and a 4 A time-lag fuse on each of the four segment feeds and 2 A on the head buck feed (`bridge-pcb.md` section 3.2). Segment D's branch runs up the neck harness.
- The servo pigtail is PH 2.0 (pin 1 GND, VCC, SIGNAL), about 2 A per contact. Each of the four bus segments starts at a 3-pin PH 2.0 connector on the bridge carrier carrying the segment's signal and its fused +BATT and GND (section 11.3), and the segment's three to five servos hang off it.
- The bridge measures pack voltage with its own divider into a G474 ADC channel. The J288 reports supply voltage in 0.5 V steps, only eight or nine steps across a 6S discharge, too coarse for a gauge or a shutdown decision. The bridge has read the divider since 23/10/2026 (dc22688), for the low-battery warning and the power switch (section 5.8). It does not yet send it to the compute module: the bridge leaves the State's `pack_mv` at 0, so `BridgeIo`, which prefers `pack_mv`, falls back to the average of the servos' readings. Since 06/12/2026 each State reply carries the latest PA0 reading in `pack_mv` (0 while the power is off or the rail is settling), so robotd's battery reading, percentage and empty-pack shutdown are on the same measurement as the bridge's.

Switching off.

- Off means the pack is disconnected from everything downstream of the switch. The servo rail has no switch of its own, and fifteen powered J288s draw current while idle: not yet measured, but housing warming in mode 0 (section 13) suggests 30 to 50 mA each, so 0.5 to 0.75 A for the robot, enough to flatten the pack overnight. Switching only the 5 V side, as the buck's enable pin did in earlier revisions, would leave that load on the pack, so it was dropped.
- The switch: since 24/10/2026 the bridge carrier's soft power switch (`bridge-pcb.md` 6.5), a P-FET after the main fuse that the power button turns on and the bridge holds on through PC4. It cuts servos, both bucks and the bridge together, and its soft start stops plugging the pack in from sparking. It replaces the RC-model anti-spark switch, or unplugging the pack lead, planned before.
- No mechanical switch in the +BATT line. At 25 V the inrush into the bucks' and servos' input capacitance sparks small switch contacts and can weld them.
- Over-discharge. Two layers since 06/12/2026 (section 5.8). Below a 10 s average of 21.0 V either robotd's `battery_empty_shutdown` or the bridge's own request from PA0 sits the robot down and halts the CM4, which reports shutting down, and the bridge then releases the power hold, so the pack is no longer loaded. A head that does not acknowledge the bridge's request within 10 s has the power cut anyway, and below 19.8 V for 5 s the bridge cuts it whatever the head is doing. A low-voltage alarm on the balance lead is still a cheap backstop, and the rule is still to disconnect the pack after use.
- Power-up order is set by the switch: servos, bucks and bridge come up together, which matters for the unpowered-pin window in section 5.6.

Firmware constants that changed.

- `BATTERY_FULL_V` and `BATTERY_EMPTY_V` in `duck-control/src/model.rs` were 8.2 and 6.6 for the 2S pack. They are 25.2 and 21.0 since 21/11/2026 (microduck `dukki` 27cdade). The `battery_empty_shutdown` sit-and-power-off behaviour keys off the same floor and matters more with a bare LiPo than with the protected NP-F550.
- `nominal_voltage` in `robotd.toml` (7.4, used by the optional `voltage_adapt` scaling) becomes 22.2 if that feature is used. The robot runs with `voltage_adapt` off.
- Volts are to come from the bridge's ADC in the state frame (`pack_mv`, which `BridgeIo` already prefers) instead of being averaged from servo registers. The bridge does not fill it yet (above).

Pack safety and mass.

- The NP-F550 carried its own protection circuit. A bare LiPo does not. The bridge carrier's fuses (10 A main, `bridge-pcb.md` 3.2) are to be checked against the measured peak, and the firmware low-voltage shutdown is the only cell protection in the loop. A balance connector must stay reachable for charging.
- The chosen 6S pack weighs 143 g in its heat shrink (dukki 009ef44; 132 g bare, measured 30/09/2026) against about 100 g for the NP-F550, so the battery adds about 43 g to the trunk, on top of the 315 g the fifteen J288s add over the XL330s (39 g against 18 g each). Both are in the RL project's robot model, as is the head (section 11.1). The assembled robot weighs 1,154 g with its battery, against 0.74 kg for the alpha, and the RL models match it (microduck_rl 09557a66, 21/11/2026). That is with no more peak joint torque, which makes mass the main lever on torque margin (section 12).

Reference, shipped robot: removable Sony NP-F550 type 2S Li-ion, firmware maps 8.2 V to full and 6.6 V under load to empty and shuts down at 6.6 V, about one hour of run time, servo rail straight from the battery through the HAT, no fuel gauge or ADC (voltage read from the servos' own supply register). The HAT's AP63205 buck and LM5050-1 ideal diode made 5 V from 5 to 28 V in.

Source: `microduck/duck-control/src/model.rs`, `deploy/robotd.toml`, HAT schematic sheet 3/6, Pollen store page, Unitree product page.

## 11. Physical layout and harness

Two boards of our own since 24/10/2026: head_ext in the head (`head-pcb.md`) and the bridge carrier in the trunk (`bridge-pcb.md`). Everything else is a purchasable module or breakout plugged into them on JST PH leads. Until then everything was a module or breakout wired point to point.

### 11.1 Head

Contents: head_ext with the CM4 module and its heatsink, the head buck, the MAX98357A, the fan MOSFET and the BMI088 module (at the `head_imu` site) on it; the IMX219 on a short cable, the VL53L8CX, the speaker, the INMP441, the eye LED, the head fan, the Wi-Fi antenna, and the head and mouth servos.

- Mass. The alpha's head body was 0.189 kg and the whole robot 0.737 kg with XL330s. The compute module, carrier, buck, heatsink, amplifier, speaker and microphone were estimated to add 80 to 120 g to the head, and the J288's peak driving torque is only modestly higher than the XL330's (section 5.1.1), so the MJCF needed the new masses before any policy was trained. Done: since 08/11/2026 every body's inertial in the Dukki models is the sum of its parts in the Fusion model, with the bought parts weighed (head compute 53 g with its fan, microduck_rl 91e786ce), and since 21/11/2026 the models match the weighed robot, 1,154 g (09557a66). The walk policy trained on them stood on the robot 21/11/2026.
- Heat. Budget 5 to 8 W of dissipation from the module under perception load, in a shell that also holds the camera. Fit a heatsink to the RK3576 from the start and give the shell a vent path. The head fan (`express-setup.md`) blows across it, switched by SoC temperature. A heatsink covering the whole module hides its maskrom button; head_ext brings the maskrom line and the USB download port out to test pads on its back (`head-pcb.md` section 1), and the NANO-A's BOOT switch serves on the bench.
- Antenna. Route the module's IPEX lead to an antenna against the shell top, away from the servo and the buck.
- Volume. head_ext is 80 x 55 mm and lies flat in the head, module side down (`head-pcb.md` section 1).

### 11.2 Trunk

Contents: the battery, the bridge carrier PCB (main and branch fuses, soft power switch, 5 V buck and pack-voltage divider, with the WeAct G474 bridge and the LSM6DSV16X breakout at the `imu` site soldered on; `bridge-pcb.md`), the OLED status display, the power and shutdown button, and the ten leg servos with their branch wiring.

- The IMU breakout sits on the bridge carrier at (-0.0262, 0.0005, -0.0349) m in the trunk frame, as in the CAD and the RL model's `imu` site. Its mount was measured on the robot 21/11/2026 (sections 6.1 and 12).
- Keep the bridge's SWD or USB-C reachable for firmware updates without disassembly, or bring them to a small service port.
- Mount the status display where it can be seen with the trunk closed. Keep its four leads short and away from the servo data lines: 400 kHz I2C has slow edges but weak pull-ups.
- Mount the shutdown button where it can be pressed with the trunk closed, recessed or shrouded so it is not held by accident; the 3 s hold guards against a brief knock.

### 11.3 Neck harness

Conductors, trunk to head:

| Connector | Conductors | Notes |
|---|---|---|
| Servo segment D, 3-pin JST PH 2.0 | SIGNAL, +BATT, GND | the same segment connector as segments A to C, pinned like the servos' own pigtails (pin 1 GND). The +BATT and GND are segment D's fused branch from the bridge carrier (J5), up to a few amps peak across five servos; size for the measured draw. Its ground stays separate from the other bundle: its transients would land on the link's reference. The signal is the 6 Mbps single-wire bus; keep it away from the other bundle's power pair where possible |
| Head bundle, 4-pin JST PH 2.0 | head buck +BATT, shared GND, TX, RX, in that pin order | the buck feed is under 0.5 A, well inside PH's rating. Ground sits between +BATT and the link pins so a slipped crimp or a skewed plug cannot put 25 V on a 3.3 V UART pin. The buck feed is separate from the servo branch so servo noise does not enter the buck unfiltered. The shared ground returns the buck's current and is the link's reference: size it like the buck's +BATT. It lands on the bridge carrier's J6, on the board's one ground node (`bridge-pcb.md` section 2). Link at 2 Mbps to start |

Seven conductors through four neck and head joints, on two PH 2.0 connectors at each end so the head detaches. The 3-pin and 4-pin housings cannot be swapped. Every ground is one node (the bucks are not isolated), so one wire serves the buck and the link: about 0.5 A at most over 30 cm offsets the link by around 20 mV against 0.8 V of margin. Twist the head bundle's four wires together as one group. Use flexible silicone-insulated wire and service loops at each joint. The neck servo pigtails join segment D inside the neck.

PH 2.0 is rated about 2 A per contact. The head segment averages a few hundred milliamps with brief peaks higher; the leg segments average roughly 0.3 to 0.6 A walking with brief peaks of 2 to 3 A, at or a little over the rating, which suits short peaks but leaves little margin (estimates, to be replaced by the measured draw in section 13). PH has a friction lock only, so secure each connector against vibration with a strap or a dab of glue: one backing out drops a whole limb.

### 11.4 A future board

The plan until 12/10/2026 was one trunk PCB merging the bridge, its buffers and pull-ups, the pack-voltage divider and the IMU, with PH 2.0 servo connectors per segment, and the head side left off the shelf on the NANO-A. Superseded 12/10/2026: both boards were made, the bridge carrier in `bridge-pcb.md` and a head carrier that takes the module directly, with the head buck, amplifier, fan MOSFET and BMI088 on it, in `head-pcb.md`. The bridge carrier rev B and head_ext were assembled by JLC and tested 24/10/2026.

A KiCad footprint and symbol for the WeAct board, generated from WeAct's outline drawing, are in `hardware/kicad/` (see its README), so a carrier or breakout for the bridge can start without redrawing the module.

## 12. Calibration and risks

- Head mass and inertia in the RL model. Done 08/11/2026, and the whole robot's mass matched to the scale 21/11/2026 (section 11.1). The walk policy trained on that model stood on the robot 21/11/2026.
- Trunk IMU mount. Done 21/11/2026. The bridge client reads the LSM6DSV16X with Dukki's mount (microduck `dukki`: `SflpDecoder::DUKKI_MOUNT`, the chip's `x` along the trunk's `+y`, `y` along `−z` and `z` along `−x`, from the MJCF's `imu_chip` site), or the robot's measured one from `/etc/robot/robotd.toml` `[bus.bridge_imu_mount]`; before this it read the IMU with the zero3's mount, and reported down along the trunk's `y`. Measured with `scripts/joint_scope/seatings.py`: the IMU's down from its SFLP quaternion in four seatings in the calibration jig (the trunk's `−x`; the seatings agreed to 1.4°) and with the jig held head up by hand (the trunk's `−z`). The two readings are 90.26° apart against 90, and the solved mount fits both to 0.13°; it is 3.4° from the CAD's, about 2° about each of the trunk's `x` and `y` and 1.6° about `z` (`hardware/calibration/bridge_imu_mount.toml`). Roll about the trunk's `x` rests on the hand-held vertical, so it is good to about 1 to 2°; a reading with both soles flat on a table (the script's `u`) would check it. The chip's SFLP gravity output and its quaternion's down disagree by up to 0.7°; robotd uses the quaternion. Sitting in the rest pose, the trunk reads upright to 1.5°.

  Replaced by the CAD mount, 28/11/2026. Standing, the jig's mount read the trunk 2.6 to 3.8° further right side down than the legs' forward kinematics did, and on 27/11 it was rotated +3.3° in roll to agree. On 28/11 the robot stood on the walk policy at four headings 90° apart on one spot (`scripts/policy/stand_grab.py` at each heading, `tilt_turns.py`), so the floor's slope turns with the heading and averages out; the four readings agreed with each other to about 0.5°. Against the legs, averaged over the headings: the jig's mount was out by −2.6° in roll and +2.2° in pitch, the roll-corrected one by +0.7° and +2.2°, the CAD's (0.5, −0.5, −0.5, 0.5) by −0.4° and +0.2°. The CAD mount agreeing with the legs in both axes is the evidence; the jig's error is most likely its hand-held vertical and how the trunk sat in the jig. On 27/11 a test of the CAD mount had brought back a 2.3 to 2.7 Hz fore and aft wobble when standing between drives; on 28/11 it did not return, standing 30 s on the hard floor (`sway.py`: pitch rate 1.8°/s RMS against 1.0 on the roll-corrected mount, no wobbling 2 s window in either) or walking on hard floor and carpet, so the CAD mount is in `scripts/policy/robotd.toml` and `hardware/calibration/bridge_imu_mount.toml`. Without a policy holding it (the home pose held stiffly), the same four-heading test gave front to back differences that changed by 5° from one placing to the next: the robot settles on its toes or heels and the joints' play takes up differently, so a tilt test needs the policy standing.

  Hip roll travel, rechecked 28/11/2026 with the servos off, each moved end to end by hand (`scripts/policy/limp_record.py`): left −20.3 to +28.2°, right −24.3 to +23.9°, the same as on 21/11. The two spans match (48.5 and 48.2°), but mirrored the left's range sits about 4° round from the right's. In simulation a left zero 4° out would tilt the standing trunk about 1.6° against the legs; with the CAD mount the IMU and legs agree to 0.4° in roll, and the left leg does not look rolled in the home pose. So the zero is taken as right and the left's stops as shifted about 4°; `JOINT_TRAVEL_DEG` already holds them as measured.

  Ankle and knee travel, rechecked the same way 28/11/2026 (`scratch/hip_roll/ankle_limp_2.json`, `knee_limp_1.json`, `knee_limp_2.json`), because both are stopped by the leg's structure and should mirror. Ankles: left −74.7 to +73.6°, right mirrored −74.7 to +73.7° (spans 148.3 and 148.4°, four visits to each stop within 0.2°), so they match each other; against the 21/11 table both ends have moved 1 to 3°, and the left's lower stop now sits 0.2° inside the 3° clamp margin. Knees, forward (mechanical) stop only, since going back the cables stop them first: left +83.7° and right mirrored +85.0°, and after a power cycle +84.0 to +84.1° and +84.6 to +84.9°. The power cycle changed nothing, so the multi-turn position is not drifting from the absolute encoder, and the two knees reach the same angle from home to within about 1°, as good as the zeros are. The table's left knee forward stop, +87.9°, is about 4° past where the stop is now; it was measured on 21/11, before the left leg was rebuilt on 24/11, which may have moved it. The clamp lets the left knee's targets reach +84.9°, about 0.8° past the stop: at kp 1 a gentle press, and the walk does not go near it. `JOINT_TRAVEL_DEG` (microduck `duck-control/src/model.rs`) and microduck_rl's copy are not yet updated to these.
- Head IMU orientation. The MJCF `head_imu` site is what places its samples; if the breakout is mounted differently, update the site quaternion or every consumer gets rotated data with no fault raised. Nothing in the control loop depends on it, so this only affects mapping and vision work.
- Joint zero offsets and directions. The J288 reports a multi-turn position, which it seeds from its 13-bit absolute output encoder at power-up (at rest the two agree to within the encoder's noise), and the encoder itself. Each joint needs a zero that maps it to the model's frame; every joint turns the same way as the model's (checked 21/11/2026, next item), so there is no sign. The zeros live in robotd's settings (`/var/lib/robot/robotd.toml` since the upstream 0.23.0 merge, `/etc/robot/robotd.toml` before) as a `[bus.bridge_zero]` table, one output encoder count per joint (microduck `dukki` branch: `robotd-params` `BridgeZero`). `duck-control`'s bridge client subtracts the zero and a whole number of turns from each servo's position, choosing the turn the first time it reads the servo so the angle lands in the one turn centred on the joint's measured travel (`model::JOINT_TRAVEL_DEG`), and adds them back to targets. Without the table robotd logs an error at startup and reads every servo in its own frame. Tested 21/11/2026 with the eyeballed zeros installed: robotd read every joint within 11° of zero with the robot laid out (one ankle had been moved), and the clamp that fires every tick on raw servo positions stayed silent. The test zeros were taken off again, since driving to the home pose on them would push the neck into its stop.

  The procedure, once the calibration jig (`scripts/calib_jig/make_jig.py`, `hardware/cad/calib_jig/`) is printed:
  1. On the robot, `sudo systemctl stop robotd`, then run `/usr/local/bin/joint_scope` (microduck `duck-control/examples/joint_scope.rs`). Every servo goes limp.
  2. On the Mac, run `scripts/joint_scope/joint_scope.py`. Lay the robot on its back in the jig, every joint seated, nothing touching it, and type `k`: every joint's encoder is read over a second, and the capture is refused if anything moves. Then hold the mouth closed against its stop and type `m`. The mouth is not set by the jig; its zero is put so the closed stop, where the beak meets, reads −8°, which is robotd's closed target since 23/11/2026.
  3. The script writes `scratch/joint_scope/bridge_zero.toml`. Merge its table into `scripts/policy/robotd.toml` and copy that to `/var/lib/robot/robotd.toml` on the robot (`/etc/robot/robotd.toml` on a build before the upstream 0.23.0 merge).
  4. It also writes `bridge_zero_travel.rs.txt`, the measured travel restated against the new zeros. Paste it into `duck-control` `model::JOINT_TRAVEL_DEG` (with `model::JOINT_TRAVEL_AT_JIG_ZEROS` true, the safety clamp holds targets 3° inside it), run the tests (one checks the home pose lies inside the stops), and push robotd (`scripts/compute/push-daemons.sh robotd`).
  5. Stop joint_scope and start robotd. Its log names each joint's chosen turn and angle (`joint turn chosen`); with the robot still in the jig every angle should read within a degree of zero.

  Done 21/11/2026, robot powered in the jig: every joint read within 0.7° of zero once robotd had the zeros (the mouth −8°, its closed stop, as intended). Against the eyeballed zeros the jig's moved hip pitch about 15° (mirrored left and right), the right knee 10°, head pitch 13° and neck pitch 35°; everything else under 6°. The zeros are in `hardware/calibration/bridge_zero.toml`, copied to the robot's `/etc/robot/robotd.toml`.

  Repeatability, 21/11/2026. Four seatings in the jig (lifted out, put back, pressed down each time), read from the output encoders, spread 0.8 to 5.1° per joint: under 2° for left hip roll, head roll and left knee, 2.3 to 3.8° for most, 4.4° head pitch and 5.1° left ankle. The jig supports from below only, so a foot or the head can sit a few degrees either way in its slot. The zeros in `hardware/calibration/bridge_zero.toml` are now the four-seating average (`scripts/joint_scope/seatings.py`), good to about 1°, 1.5° on the ankles and head; they moved up to 2.7° from the first single capture (head pitch, left hip yaw 2.3, left ankle and knee 2.0), and the travel tables (duck-control and microduck_rl `JOINT_TRAVEL_DEG`) and `REST_POSITION` were shifted with them. A jig that held the feet and head down, not only up, would repeat better.

  Conflicts the stops raise. The shutdown's `REST_POSITION` is Pollen's alpha robot's: its neck pitch (+55°), knees (+89°, −84°) and right hip roll (−32°) lie past Dukki's stops, so they were clamped short. Dukki's own rest pose was recorded 21/11/2026, sitting on folded legs (microduck `dukki` c8f6c47); its hip rolls, right knee and mouth still rest on or near their stops, so the clamp holds those targets up to 3.5° short during the ramp. `MOUTH_OPEN` was the alpha's +30°, past the mouth's travel; it is +21° since 21/11/2026 (microduck `dukki`), just inside the clamp at +21.9°. Driven from the pad, 23/11/2026, the alpha's closed mouth (−5°) left the beak 1° to 2° open, and at the legs' kp (1.0 N·m/rad) friction held the jaw near −4.9° even with −8° commanded. Since then (microduck `dukki` 1d8b1bb4) closed is −8°, the clamp keeps only 1° off the mouth's closed end (−8.4°, so the closed target and a mouth resting on its stop are not clamped), the mouth runs at its own kp (`bridge_mouth_kp = 4.0`) and its opening is eased (`mouth_alpha = 0.2`). The beak now closes fully.
- Joint travel, measured 21/11/2026 on the assembled robot with every servo limp, with microduck `duck-control/examples/joint_scope` on the robot and `scripts/joint_scope/joint_scope.py` showing the model on the Mac. Each joint was eased by hand to where it first touched something, each way. Measured against zeros judged by eye, then restated against the calibration jig's zeros the same day (previous item), averaged over four seatings, which is what the table gives. `hardware/calibration/joint_travel.json` holds the raw encoder counts of both ends; duck-control's `model::JOINT_TRAVEL_DEG` holds this table, and the safety clamp keeps targets 3° inside it.

  | Joint | Travel (°) | Span (°) | MJCF range (°) |
  |---|---|---|---|
  | hip yaw, left / right | −44.8 to +43.2 / −36.6 to +45.6 | 88 / 82 | −25 to +30 / −30 to +25 |
  | hip roll, left / right | −19.8 to +27.6 / −25.2 to +24.5 | 47 / 50 | ±22 |
  | hip pitch, left / right | −228.3 to +82.1 / −82.0 to +200.2 | 310 / 282 | ±90 |
  | knee, left / right | −117.4 to +87.9 / −85.0 to +118.7 | 205 / 204 | ±90 |
  | ankle, left / right | −77.9 to +71.8 / −73.2 to +76.7 | 150 / 150 | ±90 |
  | neck pitch | −150.8 to +39.6 (+34.4 until 28/11/2026) | 190 | −90 to +60 |
  | head pitch | −85.6 to +95.6 | 181 | ±90 |
  | head yaw | −177.2 to +168.3 | 346 | ±170 |
  | head roll | −20.4 to +20.9 | 41 | ±25, ±15 in training and the firmware clamp |
  | mouth | −9.4 to +24.9 | 34 | not in the MJCF; zero put so the closed stop reads −8° |

  Neck change, 28/11/2026. The neck was modified to tilt further back; its forward end and its zero are unchanged. With the neck held at its new back end, robotd read +39.55°, so the back end moved from +34.4° to +39.6° (5.2° further) and the clamp now lets targets reach +36.6° (was +31.4°). Updated in duck-control `model::JOINT_TRAVEL_DEG` (robotd rebuilt and installed the same day) and microduck_rl `dukki_constants.JOINT_TRAVEL_DEG`. On the robot, mpush2 12750 had asked for more than +31.4° in 0 to 7% of walking ticks (about 1 to 2% typically, more under pushes); it was trained against the old stop.

  Left and right hip pitch, knee and ankle mirror one another because the MJCF's axes for those joints are mirrored between the legs, and against the jig's zeros the two sides now agree to a few degrees. Where the MJCF range runs past a real stop, a policy trained on it can ask for a target the clamp will refuse:
  - Neck pitch: the real upper stop is +39.6°, the MJCF's +60°. The largest gap.
  - Ankle: the real stops are 10 to 20° inside ±90 on both sides of both ankles.
  - Hip pitch: 8 to 10° short of 90° on one side of each leg; head pitch 7° short of −90°.
  - Knee: 4° short of 90° on one side of each; left hip roll 1.4° short of −22°; head yaw 1.7° short of +170°.
  - Head roll's ±15° sits inside its ±20°, with 5° spare each side.
  The clamp reports every clamped tick (`joint targets clamped`). For training, microduck_rl (`dukki-j288`, 23ef8f3f) narrows every Dukki model's joint ranges to these stops when it loads them (`dukki_constants.JOINT_TRAVEL_DEG`), clips the policy's targets exactly as the firmware does, and caps the head pose command to match, so the neck is asked to look up at most 15° from home (11° before the neck change below). Every policy installed on the robot since has been trained on these stops: walk mpush2 12750 (25/11), stand-up gentle 10250 (25/11) and sit-stand gear play 9248 (22/11). Only the 09/11/2026 sit-stand and stand-up policies, since replaced, were trained on the MJCF's ranges. None was trained on the neck's new back end (28/11/2026, below).
- First powered move, 21/11/2026: `robot.init` with no policy, the robot held in the air, from the calibrated zeros. Every joint ramped to the home pose in 2 s and held it for 10 s, looking right by eye (legs straight and matched, head about level). `/etc/robot/robotd.toml` sets `bus.bridge_kp_per_gain = 0.005`, so the policy gain of 200 is kp 1.0 N·m/rad, what the Dukki policies trained at (robotd's default 0.01 gave 2.0; the limp gain of 50 is now 0.25). Held errors under 2.4° on every joint but neck pitch, which sagged 9° (up to 11.6°) under the head's weight at 286 mA, about 0.16 N·m, as kp 1.0 predicts; the simulation has the same kp and head. Servo housings stayed at 59 °C mean, 67 °C hottest (head roll). The loop ran at 50 Hz with no misses.
- First policy on the robot, 21 and 22/11/2026: the walk policy stood, recovered from pushes and walked 0.15 m/s, after matching robotd to training, choosing the policy on the robot, turning off robotd's IMU median and raising kd to 0.07. The experiments, measurements and open items are in `policy-testing.md`.
- Multi-turn position against the output encoder. At power-up the J288's multi-turn position already equals the output encoder angle to within the encoder's noise (±3 counts, about 0.2°). After a joint had been moved by hand and left limp, the two disagreed by up to 2° at rest (left hip roll 2.0°, right ankle 1.5°, left knee 1.7°; others under 1°), and the disagreement changes from one rest to the next. Gear play with the rotor free would show as this, but it is several times the 6 mrad measured inside the servo (`j288-testing.md` section 17). The control loop runs on the multi-turn position and the jig reads the encoder, so measure it before trusting either to better than 2°: hold a joint in FOC at a few positions and compare the two, and repeat with the joint limp. On the assembled robot, 22/11/2026: within ±0.75° on every joint straight after power-up, up to 3.1° after a session of stands, and moving by up to ±2.5° either way over one walk; which of the two is right is still open (`policy-testing.md` section 5.3).
- Stiffness. The XL330 P gain of 200 and its scaled variants are what the shipped policies were trained against through the BAM actuator model. J288 kp and kd are new parameters, and the shipped policies do not transfer. The J288 is torque controlled with a voltage-limited speed, so it needed a torque-controlled BAM actuator rather than new parameters for the XL330's voltage-controlled one; the RL project now trains with that model, M6, fitted on the bench (`unitree_j288` in the bam fork, section 5.1.1). Still open: the RL project's backlash variant assumes the XL330 arrangement, with the encoder on the output side of the play, and its hinges are still the XL330's ±17 mrad. On the J288 the loop closes on the rotor, so that assumption has to be reversed and the play set from an assembled joint.
- Torque margin. The J288 delivers about 0.55 to 0.6 N·m at the output, about 40% above the XL330 the policies were trained against, and the robot gets about 60% heavier. Running the shipped policies in simulation on a 1.2 kg model: standing, turning and normal walking stay well under the J288's limit, and top-speed walking (0.54 N·m at the knee) stays just under it; sitting and standing still peak at 0.85 N·m at the knee, beyond it. The XL330's torque falls away with speed and the J288's does not, so its margin in fast motion is larger than these static figures suggest. `j288-testing.md` sections 12 and 15.
- Servo heating. At stall the windings heat about 1 °C/s at 0.5 N·m of motor torque and 4.5 °C/s at the 1.0 N·m clamp. Where the temperature settles under a sustained standing load is not yet measured. `robotd` needs winding-temperature thresholds for the J288 (Unitree shuts down at 120 °C). Mounting the aluminium-cased servos to metal will help at steady state.
- Thermal throttling of the RK3576 in the head. Watch clock frequency under the full perception load with the shell closed.
- The bridge link through the neck at 4 Mbps. 2 Mbps is the design rate until a scope says otherwise.
- Reply edges on the robot's harness. Active drive makes the bridge's edges, but each servo's reply rises on the other servos' weak pull-ups. Five servos on bench leads answered every frame; scope a reply on the full leg and neck harness before trusting the margin.
- The bridge's bus transactions are a polled register loop with interrupts off, about 120 µs per servo, because embassy's DMA receive overran on almost every transaction (section 5.8). Until 21/10/2026 the segments were polled one after another, so a round of all fifteen servos took about 1.8 ms and nearly filled the bench firmware's 2 ms tick (456 Hz per servo measured). Since 0f76706 one loop serves every segment side by side, so a round takes as many exchange times as the longest segment has servos (five, segment D) rather than fifteen, and every servo was polled about 512 times a second on the bench. The control loop needs each servo once per 20 ms tick.
- The petting classifier's microphone has moved. Retune or retrain.
- Supply noise. The module, IMU and camera sit on bucks fed from the servo pack. Camera and IMU noise are the symptoms to watch; input bulk capacitance and grounding are the fixes.
- Over-voltage at full charge (section 10) and the J288's 6.4 V floor are the two power edges; only the first one is near.
- Over-discharge. The bridge now turns the power off after a shutdown the head starts (tried on the robot 06/12/2026, section 5.8). Its own low-voltage shutdown and floor from PA0, and `pack_mv` to robotd, are written but not yet tried on a draining pack: lower the bench supply through 21.0 V with robotd running and check the sit, the halt and the power going off about 20 s after the last command. Until then a balance-lead alarm, and disconnecting after use (section 10).

## 13. Open items to verify on hardware

- Done 04/10/2026: the J288 SIGNAL level. The bus is 5 V and each servo pulls the line up weakly towards 5 V (section 5.6); measured with a multimeter, a scope trace of the edges is still to do.
- Done 04/10/2026: one J288 on each segment (A, B, C), direct drive with 1 k to VCC, 6 Mbps. Every one of about 21,000 polled transactions answered, with no UART errors, round trip 98 to 100 µs, and hold, a ±0.3 rad wiggle at 0.5 Hz and stop ran on all three together.
- Done 04/10/2026: all fifteen J288, five per segment, active drive, no pull-ups. Every servo answered 100% of about 4,300 transactions in 10 s, no UART errors or echo mismatches, round trip 118 to 125 µs. The bench harness had IDs 10 to 14 on A, 5 to 9 on B and 0 to 4 on C, not the split in section 5.1; decide which before the robot harness is built. Decided 21/11/2026: the robot's wiring, now section 5.1.
- How strong the J288's internal pull-up is (a 10 k from a powered servo's SIGNAL to GND), to settle a weak pull-up to VCC for unpowered-pin protection (section 5.6).
- Intermittent missed replies since the segments run side by side (0f76706, 21/10/2026): in two sessions one servo (ID 5; then 10, 11 and a few on 12) missed about 4% of its replies for the whole session, always with only the echo back, so the servo did not answer at all. Every other servo stayed at 100%. It did not follow the console's line mode (parallel, staggered, serial) and did not return in later runs of several minutes in any mode, holding, commanded at 50 Hz or stepping. A beat between the bridge's exactly periodic 2 ms rounds and something periodic inside the servo would fit a rate that is steady for a session and different the next. Watch the console's per-servo counts; the old serial firmware showed none.
- Why embassy's DMA receive (embassy-stm32 0.6) overran on about 98% of transactions on all three UARTs, with the read armed before the write and readback on, when a polled loop on the same lines missed nothing. Until it is found the bridge polls.
- Servo housing temperature at idle. Three servos left powered in mode 0 on the bench rose from 24 °C to 41 to 43 °C over about half an hour, with the windings cooler at 33 to 37 °C, so the heat is in the electronics. Watch it in the closed robot. In the assembled robot, 21/11/2026, with nothing moving (servos limp or braked) and the shells closed: 33 to 46 °C on the housings soon after power-up, 51 to 67 °C about an hour after a restart (hottest the mouth, 67, and head roll, 65). Measure where it settles, and whether the head's servos run hotter for being enclosed with the compute module.
- J288 behaviour still open after the first bench tests (`j288-testing.md` section 14): winding temperature under a sustained standing load, the back-driven holding torque, the internal PD loop rate, the torque-speed envelope at 6S, and gear play measured at rest.
- Standing and walking current of fifteen J288 on 6S, to size pack, fuse, distribution and neck wiring, and whether over-voltage faults appear at full charge.
- Idle current of the robot with the CM4 halted and every servo in mode 0, which is what drains the pack if it is left connected (section 10).
- Done 19/09/2026: the CM4 carries 32 GB of eMMC (section 4.2).
- The NANO-A's 5 V path from header pins 2 and 4 to the module, and whether the header I2C pins have pull-ups. No longer needed for the robot: head_ext feeds the module and its I2C8 carries the BMI088 module's pull-ups (section 9). Still unchecked on the NANO-A, which runs from its USB-C on the bench.
- Done 03/10/2026: the BMI088 module on I2C8 shows 0x18 (chip ID 0x1E), 0x29 and 0x68 (chip ID 0x0F) after moving the PS link to IIC; `tofd --imu` detects it and streams at 100 Hz. The module carries a 3.3 kΩ resistor network (marked 332), most likely the SDA and SCL pull-ups.
- The BMI088's mounted orientation against the MJCF `head_imu` site, checked by tilting the head and reading `head_imu.stream`.
- That the vendor kernel clocks UART7 to 4 Mbps, and that 4 Mbps survives the neck harness. Otherwise 2 Mbps.
- Done 19/09/2026: boot into maskrom through the NANO-A BOOT switch and flash over its USB-C (section 4.5).
- Done: every overlay this design needs works on the chosen image. `i2c8` came up as `/dev/i2c-8` (24/09/2026) and carries the ToF and the BMI088 (03/10/2026); `uart7` runs the bridge link (05/10/2026); `sai2` with the dummy codec plays and records (05/10/2026). The IMX219 overlay (22/09/2026): sensor probed on I2C6 and 720p NV12 streamed from the ISP main path, see `camera-setup.md`. Rockchip's 3A engine with a generated RK3576 tuning file for the IMX219 runs as `microduck-rkaiq.service` and the ISP output is auto exposed and colour corrected (`camera-setup.md` section 6); it needs a scheduling shim because nothing under systemd on this image may create a real-time thread. robotd asks for no real-time priority and held 50 Hz with no misses on the robot (section 12), so the control loop has not needed one.
- Done 05/10/2026: head audio on SAI2 (section 7). The mic, recording while the speaker played a 1 kHz tone, picked the tone up about 80 dB above the background, and a voice recording played back clearly. The first 0.5 s of every capture is a start-up thump from the INMP441.
- The microphone's level and a low-frequency rumble. Speech at 50 cm, mic not facing the speaker, measured -57 to -67 dBFS in the 300 to 3400 Hz band against a room floor of -75 to -82 dBFS; with no preamp it plays back quietly. Every capture also carries rumble below 100 Hz (peak near 14 Hz) at about -49 dBFS, with no fan connected, so the cause is unknown: bench vibration, the mic or the clocking. Find it before choosing capture gain. A trial ALSA `softvol` at +24 dB raised speech about 20 dB but saturates at half scale (-6 dBFS) and raised the rumble to about -25 dBFS; the board has no LADSPA plugins for a high-pass filter in ALSA, so a high-pass filter and gain in the capture code is the likelier home. Measure levels per band, since the rumble dominates overall RMS.
- Rising-edge time on each servo segment with the chosen pull-up.
- Done 05/10/2026: the compute-to-bridge link at 2 Mbps (section 5.5). UART7 clocks exactly to 2 Mbps (32 MHz); `bridge_probe` answered about 99.95% of state requests at 100 Hz once a disconnected LED ground on the header was refitted.
- The link's remaining missed replies. Five minutes at 100 Hz with both boards on the same USB host and the servos powered: 16 of 30,000 state requests unanswered (about 1 in 1,900), every one a receive overrun on the CM4 and no framing errors; the camera ran at 21 fps with no CRC errors throughout. Several misses fall exactly 19.2 s (1,920 ticks) apart, which points at something on the CM4 that runs every 19.2 s and delays the UART interrupt, a daemon's periodic task, a thermal or power poll, or kernel housekeeping. Finding it may remove most of them. Before the shared host, framing errors on the bench leads also cost replies. Framing errors also came in a burst (63 in about 5 s, 16 missed replies) roughly 30 s after the CM4 booted, as the camera, ISP service, fan and eye LED start; once settled, 2 missed in 6,000 and no framing errors. Check whether the burst survives proper wiring, since robotd starts in that window. Then 4 Mbps with a scope on the neck harness, which halves the frame times but also halves the CM4's interrupt budget.
- The bridge watchdog's action when commands stop: stop every servo (as built) or hold the last command, which robotd's restart contract assumes. microduck `docs/design/bridge-protocol.md` §5.
- Segment D on UART4 at 6 Mbps single-wire up the neck harness, with a scope.
- The regulator on the LSM6DSV16X module is still unidentified. The module has run from 3.3 V since 03/10/2026, on the bridge carrier since 24/10/2026, so it matters only if the module is ever fed 5 V.
- WeAct solder bridges as delivered: SB3, SB5, SB6 and SB7 open, the state of SB4 (VBUS sense on PB2) and SB10.
- Done 03/10/2026: the WeAct board is the QFN48 variant (STM32G474CEU6); USB DFU flashing from `src/bridge/flash.sh` works and the blue LED on PC6 blinks. After a DFU flash the board needed a reset before its USB CDC port enumerated; fixed 21/10/2026, the firmware now sets VTOR itself, and flashing goes through the console's `U` (section 5.8, programming and debug).
- Done 09/10/2026: the status display on I2C1 (PA15, PB7) shows the bridge status with no measurable effect on the servo loop or the link (section 5.8).
- Done 09/10/2026: the low-battery warning on the status display, tested on the bench supply (section 5.8).
- Done 09/10/2026: the shutdown button on PB5 and the head's status on the display, with `bridge_probe` standing in for robotd (section 5.8).
- Done 24/10/2026: robotd's side of the shutdown button (microduck `dukki` 48dedf2). On the boards, robot not enabled: robotd saw the request, cut torque and called poweroff 2 ms later, systemd had stopped it within a second, the journal ended about 1.3 s after the request, and the bridge released the power hold 20 s after robotd's last command. Still to time: the sit-first path with a policy driving.
- Done 03/10/2026: the trunk IMU on SPI3 (moved to SPI2 06/10/2026) with INT1 on PA8 reads WHO_AM_I 0x70 and streams SFLP game rotation and gyro at 120 Hz through the FIFO (section 6.1).
- Done 03/10/2026: trunk IMU at rest for three minutes. The SFLP gyro bias estimate matches the measured gyro offset to within 5 mdps, yaw drifts 0.08°/min and roll and pitch under 0.07°/min (section 6.1).
- Done 21/11/2026: the trunk IMU mount, on the assembled robot (section 12).
- Done 21/11/2026: the fifteen joint zero offsets, in the calibration jig (section 12).
- Done 21/11/2026: servo IDs, directions and joint travel on the assembled robot (section 12). All fifteen answered in FOC with zero gains, 50 Hz, no servo errors, on the four segments of section 5.1.
- RK3576 temperature and clocks in the closed head under load.
- Which IMX219 module and lens is fitted.

## 14. References

- microduck firmware: https://github.com/pollen-robotics/microduck (local copy in `../microduck`)
- microduck RL: https://github.com/pollen-robotics/microduck_rl (local copy in `../microduck_rl`)
- RPI Robot HAT (KiCad, BOM, schematic PDF), reference only: https://github.com/pollen-robotics/elec_RPI_Robot_HAT
- rustypot (the shipped Dynamixel client, for reference): https://github.com/pollen-robotics/rustypot
- Radxa CM4 docs: https://docs.radxa.com/en/som/cm/cm4
- Radxa CM4 product brief: https://dl.radxa.com/cm4/docs/radxa_cm4_product_brief.pdf
- Radxa CM4 schematic v1.20 (connector pinout, pinmux table, boot mode config): https://dl.radxa.com/cm4/docs/hw/radxa_cm4_schematic_v1.20.pdf
- Radxa CM4 maskrom guide: https://docs.radxa.com/en/som/cm/cm4/low-dev/rkdevtool_maskrom
- Radxa kernel, Radxa CM4 device trees (`rk3576-radxa-cm4-io.dts`, `rk3576-radxa-cm4-rpi-cm4-io.dts`): https://github.com/radxa/kernel/tree/linux-6.1-stan-rkr5.1/arch/arm64/boot/dts/rockchip
- WeAct STM32G474 core board (QFN48) schematic v1.0 and outline: `docs/datasheets/WeAct-STM32G474CoreBoard_V10_SchDoc.pdf`, `docs/datasheets/WeAct-STM32G474CoreBoard_V10 Board Shape 外形.pdf`
- WeAct STM32G474 core board repository (schematics, outline drawings, STEP models, ME6239 and ST datasheets): https://github.com/WeActStudio/WeActStudio.STM32G474CoreBoard
- KiCad footprint and symbol for the WeAct board (generated): `hardware/kicad/`, `scripts/kicad/gen_weact_kicad.py`
- STM32G474 datasheet DS12288 (pin definitions and alternate functions): https://www.st.com/resource/en/datasheet/stm32g474ce.pdf
- STM32G474CE pin and alternate-function data (embassy stm32-data): https://github.com/embassy-rs/stm32-data-generated/blob/main/data/chips/STM32G474CE.json
- LSM6DSV16X module pinout photo: `docs/datasheets/lsm6dsv16xtr.png`
- Radxa kernel defconfig (SAI, dummy codec, simple card, USB audio): https://github.com/radxa/kernel/blob/linux-6.1-stan-rkr5.1/arch/arm64/configs/rockchip_linux_defconfig
- Armbian board config for the Radxa CM4 IO: https://github.com/armbian/build/blob/main/config/boards/radxa-cm4-io.conf
- Pi CM4 and Radxa compute module pinout sheets: https://github.com/mi4code/cm-compare
- Waveshare CM4-NANO-A: https://www.waveshare.com/wiki/CM4-NANO-A
- Waveshare CM4-NANO-B (the tested sibling): https://www.waveshare.com/wiki/CM4-NANO-B
- WeAct STM32G474 core board (schematic, board shape, STEP): https://github.com/WeActStudio/WeActStudio.STM32G474CoreBoard
- STM32G474 reference manual RM0440 (USART half-duplex mode, baud generation): https://www.st.com/resource/en/reference_manual/rm0440-stm32g4-series-advanced-armbased-32bit-mcus-stmicroelectronics.pdf
- SparkFun 6DoF IMU Breakout LSM6DSV16X hookup guide (SPI jumper): https://docs.sparkfun.com/SparkFun_6DoF_LSM6DSV16X/hardware_overview/
- ST LSM6DSV16X datasheet: https://www.st.com/resource/en/datasheet/lsm6dsv16x.pdf
- Bosch BMI088 datasheet: https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf
- bmi088-rs driver used by `tofd` (addresses, defaults, Madgwick fusion): https://github.com/pollen-robotics/bmi088-rs
- BMI088 module as ordered (I2C variant, 7-pin header, single SDO): https://www.aliexpress.com/item/1005013089348960.html
- Adafruit MAX98357A I2S amplifier breakout: https://www.adafruit.com/product/3006
- Pollen Microduck product page (1 GB + 32 GB, NP-F550): https://store.pollen-robotics.com/products/microduck
- Unitree digital servo specifications: https://www.unitree.com/DigitalServo/
- Unitree J288/S288 support pages (quick start, control modes, configuration, protocol, fault table): https://support.unitree.com/home/en/J288-S288%20Servo/development_guide. The site renders with JavaScript; a plain HTTP fetch returns an empty page
- Unitree J288/S288 manual and STM32/Python notes: `docs/datasheets/` in this repo
- J288 bench test results: `docs/j288-testing.md`; tools: `scripts/j288/`
- Unitree digital servo examples (Python and STM32 protocol reference): https://github.com/unitreerobotics/digital_servo
- Rockchip RK3568 datasheet (UART "up to 4Mbps", shared limit with the RK3576 family): https://dl.radxa.com/rock3/docs/hw/datasheet/Rockchip-RK3568-Datasheet-V1.0-20201210.pdf
- RP2350 datasheet (the fallback bridge): https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf
- ROBOTIS Dynamixel Shield reference circuit (the HAT's TTL buffer): https://emanual.robotis.com/docs/en/parts/interface/dynamixel_shield/

## 15. Changes from the 07/09/2026 revision

- Compute: Radxa Zero 3W in the trunk replaced by a Radxa CM4 on a Waveshare CM4-NANO-A in the head. Reason: perception headroom on the same Rockchip software family, with a purchasable carrier instead of a custom board.
- Bridge: RP2350 replaced by an STM32G474 on a WeAct core board. Reason: native single-wire half duplex, exact baud rates at 168 MHz, six UARTs.
- Link: UART2 at header pins 8 and 10 replaced by UART7 at pins 16 and 18. The console keeps UART0.
- HAT: dropped entirely, including the plan for a board derived from it. Audio, ToF port, buck and battery detection are all replaced by breakouts, a buck module and the bridge's ADC.
- Audio: MAX98357A and INMP441 on SAI2 with the dummy codec, in the head, in place of the HAT codec and its DKMS module.
- Camera: 15-pin CSI on the carrier, 2-lane, short cable, instead of the 22-pin connector and neck run.
- Power: one buck in the head instead of one in the trunk; +BATT runs up the neck, 5 V runs back down to the bridge.
- IMU: unchanged part, now explicitly a SparkFun breakout on SPI to the G474.

## 16. Changes from the 09/09/2026 revision

- Head IMU: a BMI088 is added in the head on I2C8 beside the ToF, at the RL model's `head_imu` site. Reason: firmware 0.11.0 and later reads it through `tofd` and serves `head_imu.stream`, and staying consistent with Pollen's build keeps the upstream mapping and vision work usable. Off by default. The one firmware change is configurable I2C addresses in `bmi088-rs`, because the generic module's single SDO pin cannot produce the HAT's 0x19 and 0x68 pair. Section 6.2.
- Section 6 restructured into trunk IMU, head IMU and the two shipped references. Section 9 and the header table note the shared bus and the pull-up budget.

## 17. Changes from the 15/09/2026 revision

- Bridge hookup: new section 5.8 with the G474 pin allocation, the per-segment bus wiring in both drive variants, the trunk IMU breakout pin map, power, and the board's programming and debug features, from the WeAct schematic and the G474 pin table.
- Bridge UART count corrected: the LQFP48 part has four usable UARTs (USART1, USART2, USART3, LPUART1), not six. Segment C goes on LPUART1 and the console moves to USB CDC or SWD.
- Bridge board: the part is the STM32G474CET6 (LQFP48) as marked on the WeAct schematic, and the LDO is an ME6239A33 rated 250 mA with 3.3 to 20 V in.
- Trunk IMU: the breakout is the generic LSM6DSV16X module on hand rather than the SparkFun board. Same signals; pin names and the regulator caution are in section 5.8.

## 18. Bridge board correction, 03/10/2026

- The WeAct board delivered is the QFN48 variant (STM32G474CEU6), not the LQFP48 one the 15/09/2026 revision was drawn from. Its schematic and outline replace the LQFP48 ones in `docs/datasheets/`, and the KiCad footprint and symbol in `hardware/kicad/` are regenerated for it.
- The QFN48 board brings out PC4, PC6, PC10 and PC11 on the four header positions that were not connected, moves the blue LED from PA8 to PC6, and adds a W25Q64 QSPI flash on PA6, PA7, PB0, PB1, PB10 and PB11.
- Pin allocation (section 5.8) changed to keep clear of the flash: the trunk IMU moves from SPI1 (PA5, PA6, PA7, CS PA4, INT1 PB5) to SPI3 (PC10, PC11, PB5, CS PA15, INT1 PA8); the pack voltage moves from PB0 to PA0; segment C's buffered-variant DE moves from PB1 to PB12. The three servo data pins and the compute link are unchanged.
- UART4 on PC10 and PC11 is available on this package and replaces USART3's PB10 and PB11 pins, now taken by the flash, as segment C's fallback.
- 06/10/2026: the trunk IMU moved again, from SPI3 (PC10, PC11, PB5, CS PA15) to SPI2 (PB13, PB14, PB15, CS PA4), INT1 still on PA8, to free UART4 on PC10 and PC11 for a fourth servo segment. Segment C on LPUART1 had proved itself, and active drive needs no DE pins, so PB14 was free.
- Solder bridge names follow the QFN48 schematic (SB3 and so on, formerly S3).

## 19. Power switching and the trunk buck, 05/10/2026

- The head buck's enable pin is no longer the power switch, and the buck no longer needs one. Switching only the 5 V side left fifteen idle servos on the pack, so off now means the pack disconnected, through a 6S electronic switch between the pack and the distribution board or by unplugging (section 10).
- Over-discharge after a low-voltage shutdown added to the risks (section 12) and the robot's idle current to the open items (section 13).
- The bridge gets its own 5 V buck in the trunk instead of 5 V down the neck from the head buck (section 10). The WeAct board's input is rated to 20 V, so the pack cannot feed it directly. The neck loses the bridge supply pair and the head buck's ground merges with the link's, taking the harness from ten conductors to seven (section 11.3). The bridge is referenced to the servo ground directly, so the ground strap and its risk are gone.
- Each servo segment starts at a 3-pin JST PH 2.0 connector (signal, +BATT, GND), the head's included; the rest of the neck harness is a 4-pin PH 2.0 bundle (section 11.3).

## 20. Trunk status display, 09/10/2026

- A 0.96 inch 128 x 64 SSD1315 OLED joins the bridge on I2C1, SCL on PA15 and SDA on PB7, powered from the WeAct board's 3.3 V (section 5.8). The trunk layout lists it (section 11.2).
- PA15 was UART4's DE pin, its only one, so a buffered segment D would now switch its buffers from a GPIO. Segment D is not wired on this robot.
- Corrected: the pin table's spare row said I2C1 was on PB6 and PB7. PB6 has no I2C function on the G474; I2C1's SCL is on PA13, PA15 or PB8 only.

## 21. Low-battery warning and shutdown button, 09/10/2026

- The status display shows a flashing low-battery warning below a 10 s average of 21.0 V, from the servos' voltage readings until the PA0 divider is read (section 5.8).
- A shutdown button joins the bridge on PB5 (P1-20), to ground on the internal pull-up. Held 3 s, it asks the head to shut down over the link (section 5.8). PB5 leaves the spare pins.
- The link gains a shutdown-request flag in the State reply and a `HostStatus` message from the head, its state and CPU temperature, shown on the display. No protocol version bump.
- The trunk layout lists the button (section 11.2), and the README's block diagram shows the display and the button.

## 22. Carrier boards and the assembled robot, 22/11/2026

- The bridge carrier rev B and head_ext were assembled by JLC and tested 24/10/2026 (`bridge-pcb.md`, `head-pcb.md`). On the robot they replace the distribution board, the RC anti-spark switch, the two buck modules and the NANO-A, which stays on the bench for flashing (sections 2, 10 and 11). The J288 pigtail's pin 1 is GND, so the carrier's segment headers are fitted turned 180 degrees (section 5.1).
- Bridge firmware, 21/10/2026: the segments are served side by side (dukki 0f76706), and protocol 2 sends a fresh sample and targets alone each tick (ea6e7cc), taking a servo's sample to its torque response from about 12.75 ms to 4.75 ms at the median (section 5.5). The low-battery warning reads PA0 since 23/10/2026 (dc22688).
- The robot assembled, 21/11/2026: servo IDs on four segments, joint travel and stops, joint zeros from the calibration jig, the trunk IMU mount, the 6S battery constants and Dukki's rest pose (sections 5.4 and 12). The robot weighs 1,154 g with its 143 g battery (section 10).
- The microduck firmware changes planned in section 5.4 are all made. The walk policy stood on the robot 21/11/2026 and walked 22/11/2026 (`policy-testing.md`). robotd publishes each tick's latencies and can run without the IMU median since microduck `dukki` 532a4e29.
