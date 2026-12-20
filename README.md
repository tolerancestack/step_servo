# step_servo

A small board that mounts on the back of a NEMA17 stepper and makes it behave, on the
wire, like a Feetech STS3215 serial-bus servo. An absolute magnetic encoder reads a magnet
on the motor's rear shaft, an on-board TMC2209 drives the motor, and an RP2040 runs the
STS protocol and a 2 kHz closed-loop controller. Boards daisy-chain on one data wire and
are addressed by ID. LeRobot's own Feetech driver talks to them unmodified.

The demo is a 2-axis SCARA doing Push-T: teleoperate it with a game controller, record
demonstrations, train a policy, and let it run on its own.

![step_servo PCB](docs/pcb_tile.jpg)

- **Demo video:** https://youtu.be/jovF_RcQA0w
- **PCB design files (schematic, PCB, BOM, Gerbers):** https://oshwlab.com/jlcnak2a/project_ciwyipge
- **Printable parts:** https://www.printables.com/@ToleranceSta_3817554
- **Models and datasets:** https://huggingface.co/ToleranceStack

## What's in this repo

This repo holds the firmware, the host software for the SCARA, the training notebooks
and the printable parts.
The board design lives on OSHWLab (link above), which is the canonical source for the
schematic, layout, BOM and Gerbers.

```
firmware/              RP2040 firmware (C, Pico SDK) + host tests
  core/                portable: STS protocol, control table, servo + motion control,
                       MT6701 and TMC2209 drivers, flash-backed settings
  rp2040/              hardware glue: PIO step generation, bus UART, SPI encoder,
                       driver UART, USB (console + a second port that speaks STS)
  test/                host-side unit tests and a simulated stepper/encoder plant
  tools/               bench and setup tools (sts_cli.py, LeRobot smoke test, ...)
  bringup/             MicroPython scripts used for first hardware bring-up
  images/              prebuilt step_servo.uf2
scara/                 Push-T SCARA: kinematics, calibration, teleop/recording,
                       policy runner, tuning tools (see scara/README.md)
training/              Colab notebooks: ACT and Diffusion Policy on the Push-T dataset
cad/stl/               printed parts: arm links, shoulder base and mount, elbow, pusher pin,
                       camera boom and clamps, board enclosure, bus-adapter mount
hardware/
  gpio_allocation.md   RP2040 pin map (matches firmware/pins.h)
```

## Quick start

1. **Flash.** Hold BOOTSEL while plugging in USB-C (a new board enters the bootloader on its
   own), then copy `firmware/images/step_servo.uf2` to the `RPI-RP2` drive.
2. **Check it.** The board shows up as two USB serial ports. The second one speaks the STS
   protocol: `python firmware/tools/sts_cli.py <port> scan` should find ID 1.
3. **Set it up.** Give each board its own ID (`sts_cli.py <port> setid 1 2`), power the bus
   (6–12.6 V on V+), and daisy-chain the boards.
4. **Use it.** Any STS3215 host works. For LeRobot, `firmware/tools/lerobot_smoke.py` runs
   LeRobot's own Feetech driver against a board. For the SCARA, follow `scara/README.md`.

To build the firmware yourself, install the Pico SDK (2.1.1 was used) and run
`firmware/build_rp2040.sh`. `make test` in `firmware/` runs the host tests.

## Behaviour that differs from a stock STS3215

Details are in `firmware/README.md`. The main ones:
- Goal_Speed 0 and Acceleration 0 mean gentle defaults, not "maximum" and "instant":
  0.4 rev/s and 1 rev/s² on a direct-drive motor, 70°/s at the output on a geared joint.
  Write real values for faster moves.
- Reply error bytes are always 0, because LeRobot rejects any nonzero status.
- Vendor registers add a gear ratio (reg 37; Present/Goal in output-joint units),
  multi-turn position kept across power cycles, a stored motor direction, damping and
  tuning controls, and a jitter buffer for streamed goals (`firmware/STREAM_PLAYOUT.md`).

## Status

- **Rev A** boards were fabricated and every block was verified on hardware: RP2040 core,
  encoder, driver, bus transceiver and power path. They ran the SCARA, collected the
  dataset, and ran the trained policies.
- **Rev B** (the design published on OSHWLab) adds a 470 Ω series resistor and a BAT54S clamp
  on the bus DATA line. On Rev A, miswired cables that put motor voltage on DATA damaged
  several boards. **Rev B has not been fabricated or tested.**
- The Diffusion Policy seats the T without help in some runs, not reliably.
- If you build one: check the bus pin order (GND / V+ / DATA) with a meter before first
  power-up.

## Licensing

- **Hardware** (design files and hardware documentation): **CERN-OHL-S v2**, strongly
  reciprocal. See `LICENSE`.
- **Firmware and software**: **MIT**. See `LICENSE-MIT`.

Copyright 2026 tolerancestack.

This project describes Open Hardware licensed under CERN-OHL-S v2.
Source location: https://github.com/tolerancestack/step_servo
