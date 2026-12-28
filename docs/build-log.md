# YKM-FC Build Log & Photo Gallery (v1 -> v2)

This build log documents the mechanical and electrical progression from the initial 40 g v1 prototype to the flight-verified 30 g AUW v2 airframe, plus the companion BL602 bench rig.

## v1 Prototype (40 g AUW)

The first build centered on a recycled plastic bottle-cap ring holding the ESP32-C3 SuperMini, GY-521 MPU-6050 breakout, and a hand-soldered 4-channel MOSFET strip on perfboard. Thin wooden cantilever arms extended directly from the ring to four brushed coreless motor pods with 35 mm tri-blade props.

Two problems showed up immediately on the bench and early hover tests:

1. **Unbraced cantilever flex:** Each motor arm acted like a cantilevered beam with no tip-to-tip coupling. Thrust transients excited low-frequency bending modes straight into the MPU-6050, forcing PID correction bursts that overheated and burned out a coreless motor.
2. **Crowded electronics stack:** Packing four low-side MOSFETs, gate resistors, and power jumpers onto a single strip directly beside the IMU ate up interior ring volume, complicated soldering and fault isolation, and pushed all-up weight to 40 g.

| Photo | Notes |
|---|---|
| <img src="images/v1-level-jig.jpg" alt="Central plastic ring checked with a bubble spirit level" width="320"> | **Motor-plane alignment:** Used a green bubble spirit level across the central ring while bonding the four arm tabs so motor thrust axes stayed coplanar before gluing the pods. |
| <img src="images/v1-c3-fit.jpg" alt="ESP32-C3 SuperMini test-fitted inside the central plastic ring" width="380"> | **ESP32-C3 fit check:** Confirmed clearance for the USB-C port, buttons, and antenna keep-out inside the central ring before cutting the IMU and driver mounts. |
| <img src="images/v1-frame-aa-scale.jpg" alt="v1 cantilever 4-motor frame next to an AA battery for scale" width="440"> | **v1 cantilever frame scale:** Shown next to a standard AA cell. The unbraced wooden stubs between the ring and motor pods flexed under load and coupled vibration into the central gyro mount. |
| <img src="images/v1-crowded-stack.jpg" alt="v1 crowded GY-521 MPU-6050 and single perfboard MOSFET strip inside ring" width="360"> | **v1 crowded stack:** Single-strip 4-channel MOSFET perfboard mounted immediately beside the blue GY-521 MPU-6050 module inside the ring. Shortening/separating high-current motor paths and shedding solder/perfboard mass drove the v2 redesign. |

## v2 Airframe (30 g AUW, Flight-Verified)

v2 kept the same ESP32-C3 SuperMini, MPU-6050 (`WHO_AM_I=0x68`), 250 Hz angle-mode loop, and brushed coreless drivetrain, while reworking the frame geometry and power layout:

- **Closed wooden perimeter truss:** Added four outer wooden cross-members connecting adjacent motor pods into a closed square frame around the ring. Stiffness jumped sharply with minimal mass penalty, cutting cantilever boom flex and eliminating the motor-burning oscillation seen on v1.
- **Distributed MOSFET micro-nodes:** Replaced the single crowded perfboard strip with four tiny point-to-point low-side MOSFET driver nodes placed close to the motors and power rails. That shortened high-current PWM loops, cleaned up heat dissipation, and freed room inside the ring for the 1S LiPo.
- **Serviceability & landings:** Added an external slide power switch, a dedicated 2-pin charging header accessible from the side wall, and lightweight curved wire landing skids under each motor pod to keep soldered leads off the ground.
- **Mass reduction:** Shed ~10 g (40 g -> 30 g AUW with battery).

| Photo | Notes |
|---|---|
| <img src="images/v2-mosfet-node-macro.jpg" alt="Macro photo of a miniature MOSFET driver node next to a small screw" width="280"> | **Distributed MOSFET node:** Macro view of one point-to-point brushed motor driver node next to a small machine screw for scale. Four of these replaced the bulky v1 perfboard strip. |
| <img src="images/v2-underside-truss.jpg" alt="v2 underside showing closed wooden perimeter truss and distributed MOSFET nodes" width="420"> | **v2 underside & truss:** Closed wooden perimeter members tie all four motor pods together around the central ring, with distributed MOSFET nodes, shortened power wiring, and white wire landing skids at each corner. |
| <img src="images/v2-side-profile.jpg" alt="v2 side profile showing slide power switch, 2-pin charging header, and wire skids" width="320"> | **v2 side profile:** Side-wall slide power switch (lower) and separate 2-pin charging header (upper), with formed wire landing skids protecting the motor end-caps and underside wiring. |
| <img src="images/v2-weight-30g.jpg" alt="v2 quadcopter on a digital scale reading 30g" width="360"> | **All-up weight:** Digital scale reading `30 g` complete with the 1S LiPo zip-tied across the central ring, motors, props, switch, and wiring. |
| <img src="images/v2-scale-sg90.jpg" alt="v2 quadcopter next to a Tower Pro SG90 9g micro servo" width="380"> | **Footprint scale:** Completed v2 airframe beside a Tower Pro SG90 (9 g) micro servo. |

## Companion BL602 Bench Rig (Bench/HIL-Verified)

To evaluate whether a low-cost RISC-V MCU with hardware single-precision FPU improves attitude/PID loop headroom, a separate bench rig pairs an Ai-Thinker Ai-WB2-M1-I (BL602, 160 MHz RV32IMAFC) with an `MPU-6500` compatible breakout (`WHO_AM_I=0x70`, `0x68` address) and an external 2.4 GHz IPEX PCB antenna.

<p align="center">
  <img src="images/bl602-bench-rig.jpg" alt="Left: Ai-WB2-M1-I wired to MPU-6500 and USB-UART adapter. Right: Ai-WB2-M1-I with external 2.4 GHz IPEX PCB antenna attached." width="760">
</p>

*Left: Ai-WB2-M1-I wired to the GY-521 MPU-6500 (`SDA=GPIO21`, `SCL=GPIO0`) and CH340 USB-UART adapter. Right: same module with the external 2.4 GHz IPEX PCB antenna attached for Channel 1 BL-NOW testing.*

See [bl602-benchmark.md](bl602-benchmark.md) for the full loop-timing comparison, `libhosal.a` I2C RX FIFO overrun diagnosis, polling-driver fix, and raw capture logs.
