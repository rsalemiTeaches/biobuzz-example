# BIOBUZZ Autonomous Example (`BumbleBot`)

> **Interactive Student Handbook:** Open [`docs/index.html`](docs/index.html) in any browser (or publish `/docs` with GitHub Pages) for visual field/architecture diagrams, HuskyLens `SEN0305` calibration steps, fillable robot spec sheets, and the **4-milestone guide to generating your own Auto with an AI agent — without copy-pasting**.

Example **FIRST Tech Challenge BIOBUZZ (TU13)** Java code for a **fictional robot (`BumbleBot`)**. It teaches two core ideas:

1. **The "Virtual Drive Team" Pattern:** Both TeleOp (`BumbleBotTeleop`) and Autonomous (`BumbleBotSimpleAuto`, `BumbleBotRedTwoTipAuto`) control the robot by sending virtual stick, trigger, and button commands through the exact same hardware-free, fixed-step (`50 Hz` / `Ts = 0.02 s`) `BumbleBotSimulinkTeleop.step(ExtU, ExtY)` controller.
2. **HuskyLens (`SEN0305`) Visual Aiming & Power Control:** Uses the FTC SDK's stock `com.qualcomm.hardware.dfrobot.HuskyLens` I2C driver in `TAG_RECOGNITION` mode to aim BumbleBot's fixed shooter at the active Red HIVE CELL AprilTag cluster and interpolate flywheel power from apparent tag width.

---

## BIOBUZZ in 3 Lines + Red-Side Field Map

In **BIOBUZZ**, alliances collect yellow **POLLEN** and launch them into bi-stable **HIVE CELLS** to tip the HIVE (`+20 pts` each), then park in their **LOADING ZONE** (`+5 pts`). During AUTO, Red stays in Columns **A–C** (`G402`) and may hold at most **4 scoring elements** at once (`G407`).

```text
IMU Heading Compass:   +90° = North (+Y)   |   0° = East (+X)   |   -90° = South (-Y)   |   ±180° = West (-X)

       North / Far Wall (Y = 144")
    +--------+--------+--------+--- ... (Blue Side Columns D, E, F)
  6 |   A6   |   B6  [FLOWER]  |  <- B6/C6 North FLOWER: 4 POLLEN retrievable from bottom (G418.B)
    +--------+--------+--------+
  5 | [LOAD] |   B5   |   C5   |  <- A5 Red LOADING ZONE (0..11" X): Phase 4 Strafe Park (+5)
    +--------+--------+--------+
  4 |   A4   |   B4   | [CELL] |  <- C4 Red Far CELL (Tags 30-33 -> Learned IDs 5..8, starts DOWN)
    +--------+--------+--------+
  3 |[FLOWER]|   B3   | [CELL] |  <- C3 Red Audience CELL (Tags 34-37 -> Learned IDs 1..4, starts UP w/ 3 NECTAR)
    +--------+--------+--------+
  2 | [BOT]  |   B2   |   C2   |  <- A2 South half: Start touching wall, clear of A2/A3 Flower (G304.D)
    +--------+--------+--------+
  1 |[GARDEN]|   B1   |   C1   |  <- A1 Red GARDEN (0..23" X, 0..2" Y): 4 staged POLLEN
    +--------+--------+--------+---
       Audience Wall (Y = 0")        Cols A (0-24"), B (24-48"), C (48-72")
```

---

## Architecture & Real MathWorks Simulink Connection

- **Strict Sense &rarr; Compute &rarr; Actuate Loop (`50 Hz`):** `BumbleBotHardware` (HAL, using `LynxModule.BulkCachingMode.MANUAL`) samples sensors once per tick into `ExtU`, `BumbleBotSimulinkTeleop` computes pure `ExtY` commands (mecanum mixing, discrete flywheel PI+FF velocity control, latched `0.22 s` feeder interlock), `BumbleBotHardware` applies outputs, and `FixedStepPacer` maintains `Ts = 0.02 s`.
- **Two Real Simulink-to-FTC Workflows:** MathWorks does not ship a dedicated FTC Control Hub target (the *Simulink Support Package for Android Devices* creates standalone Android apps). Teams either **(A)** export Embedded Coder C/C++ (`ert.tlc`, `Ts = 0.02 s`) &rarr; compile via Android NDK/CMake &rarr; call via JNI inside `step(ExtU, ExtY)`, or **(B)** tune offline in Simulink and port the discrete equations into this hardware-free Java contract.
- **Competition Rules (`R701.C`, `R704.D`, `G305`):**
  - **6 DC Motors** require **1 REV Control Hub + 1 REV Expansion Hub** (`R701.C`, `R503`).
  - **Never enable Simulink External Mode** over Wi-Fi during matches (`R704.D` prohibits external Wi-Fi streaming).
  - Always verify the **30-second AUTO timer** is enabled on the Driver Station (`G305`).

---

## Two-Gamepad Interface (`VirtualGamepad`)

| Controller | Input | Function |
| :--- | :--- | :--- |
| **GP1 (Driver)** | `left_stick_y` / `left_stick_x` | Forward (`-1.0`) / Reverse (`+1.0`) and Strafe Left (`-1.0`) / Right (`+1.0`) |
| **GP1 (Driver)** | `right_stick_x` / `left_bumper` | Rotate CCW (`-1.0`) / CW (`+1.0`); hold `left_bumper` for 50% precision drive |
| **GP2 (Operator)** | `right_bumper` / `left_bumper` | Ground intake Inward / Outward (clear jam or stay `<= 4` elements per `G407`) |
| **GP2 (Operator)** | `right_trigger` / `a` | Continuous shooter flywheel speed (`0.0–1.0`); press `a` to fire a latched `0.22 s` shot |

---

## Start-Here Reading Order

All source files live in [`TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/):

1. [`BumbleBotTeleop.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/BumbleBotTeleop.java) — ~65-line human TeleOp: see the `50 Hz` `ExtU`/`ExtY` loop in 60 seconds.
2. [`BumbleBotSimpleAuto.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/BumbleBotSimpleAuto.java) — ~47-line 1-Tip starter Auto (`+23 pts`) using the exact same controller.
3. [`VirtualGamepad.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/VirtualGamepad.java) — 7 fields representing 8 active GP1/GP2 channels & FTC sign helper.
4. [`BumbleBotSimulinkTeleop.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/BumbleBotSimulinkTeleop.java) — Pure, hardware-free Simulink `initialize()` / `step(u, y)` / `terminate()` controller.
5. [`FixedStepPacer.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/FixedStepPacer.java) & [`BumbleBotHardware.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/BumbleBotHardware.java) — `20 ms` pacer & REV Hub bulk-cached HAL.
6. [`HuskyLensHiveTracker.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/HuskyLensHiveTracker.java) — Throttled (`33 ms`) I2C AprilTag cluster tracker (`1..4` = `C3`, `5..8` = `C4`).
7. [`BumbleBotAutoDriver.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/BumbleBotAutoDriver.java) & [`BumbleBotRedTwoTipAuto.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/BumbleBotRedTwoTipAuto.java) — Reusable Auto driver + full 48-point Red 2-Tip + Strafe Park script.
