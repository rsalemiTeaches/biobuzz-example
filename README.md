# BIOBUZZ Autonomous Proof of Concept (`BumbleBot`)

Example **FIRST Tech Challenge BIOBUZZ (TU13)** Java code written for a **fictional robot ("BumbleBot")** to demonstrate two ideas:

1. **Driving Autonomous through a Simulink TeleOp Controller:** Instead of rewriting mecanum mixing, flywheel velocity PID, and feeder safety interlocks from scratch for Autonomous, the Autonomous OpMode acts as a **"Virtual Drive Team"** that writes stick, trigger, and button commands into two `VirtualGamepad` objects and feeds the exact same `simulink.step(driverPad, operatorPad)` function used during TeleOp.
2. **Positioning & Shooter-Power Control with a HuskyLens (`SEN0305`):** Uses the FTC SDK's built-in `com.qualcomm.hardware.dfrobot.HuskyLens` I2C driver in `TAG_RECOGNITION` mode to center BumbleBot's fixed shooter on the active Red HIVE CELL AprilTag cluster, adjust range, and set flywheel power from apparent tag size.

> **Important for Students:** `BumbleBot` is intentionally fictional (motor names, wheel diameter, gear ratios, servo positions, and shooter gains are made up). Study the **architecture and control pattern**, then adapt the ideas to your own robot and Simulink model.

---

## Fictional `BumbleBot` Specification

| Subsystem | Fictional Hardware | Role in Autonomous |
| :--- | :--- | :--- |
| **Drivetrain** | 4-motor Mecanum (`fl_drive`, `fr_drive`, `bl_drive`, `br_drive`) + Control Hub `imu` | Holonomic positioning + chassis rotation to aim the fixed shooter |
| **Intake** | Front ground roller (`pollen_intake`) | Sweeps 4 staged POLLEN from the Red GARDEN and pulls POLLEN from the bottom Retrieval Opening of a FLOWER |
| **Fixed Shooter** | Fixed-hood encoder flywheel (`hive_shooter`) + feeder servo (`pollen_feeder`) | Launches POLLEN into the upward-facing Red HIVE CELL; Simulink interlock blocks feeding until flywheel reaches target speed |
| **Vision** | **DFRobot Gravity: HUSKYLENS (`SEN0305`)** over I2C (`huskylens`) | `TAG_RECOGNITION` on `320×240` image: centers on the 4-tag CELL cluster and interpolates shooter power from apparent `3.25"` tag width |

---

## Two-Gamepad Simulink Interface

Both `BumbleBotTeleop` (human drivers) and `BumbleBotRedTwoTipAuto` (autonomous virtual drivers) control the robot exclusively through these two gamepads:

### Gamepad 1 — Driver (Mecanum Chassis)
| Input | Function |
| :--- | :--- |
| `left_stick_y` | Forward / Reverse (`-1.0` = full forward, `+1.0` = full reverse, standard FTC sign) |
| `left_stick_x` | Strafe Left (`-1.0`) / Strafe Right (`+1.0`) |
| `right_stick_x` | Rotate Counter-Clockwise (`-1.0`) / Rotate Clockwise (`+1.0`) |
| `left_bumper` | Precision 50% speed mode (used during HuskyLens visual alignment) |

### Gamepad 2 — Operator (Intake & Fixed Shooter)
| Input | Function |
| :--- | :--- |
| `right_bumper` | Run ground intake **inward** (collect POLLEN) |
| `left_bumper` | Run ground intake **outward** (clear jam / stay `<= 4` elements per Rule **G407**) |
| `right_trigger` | Continuous shooter flywheel speed setpoint (`0.0` = off to `1.0` = max RPM) |
| `a` | Push 1 POLLEN into the flywheel (Simulink interlock waits until `isShooterAtSpeed()`) |

---

## How HuskyLens Positions `BumbleBot` & Sets Shooter Power

Per the [BIOBUZZ Competition Manual](manuals/BIOBUZZ_Competition_Manual_TU13.pdf) (Section 9.9, Figures 9-15 to 9-17), each HIVE CELL has a **4-tag `36h11` AprilTag cluster** (`3.25 in.` squares) on its bottom face.

Unlike a USB webcam running `VisionPortal`, the **HuskyLens (`SEN0305`)** reports **Learned IDs (`1, 2, 3, ...`)** in the order tags are trained with its physical Learn button:

- **Learned IDs `1..4`** → Trained on **Red Audience CELL (`Tile C3`, official AprilTags `34, 35, 36, 37`)** — starts the match tilted **UPWARD** holding **3 staged Red NECTAR**.
- **Learned IDs `5..8`** → Trained on **Red Far CELL (`Tile C4`, official AprilTags `30, 31, 32, 33`)** — starts tilted **DOWNWARD**, then swings **UPWARD** after HIVE Tip #1.

On each `320×240` frame:
1. **Aiming (`right_stick_x`):** Averages `block.x` across visible tags in the target cluster and turns until `clusterCenterX ≈ 160 px`.
2. **Ranging (`left_stick_y`):** Compares average `block.width` (in pixels) against `30 px` (`~42 in.` sweet spot) and drives forward or backward to settle in range.
3. **Shooter Power (`right_trigger`):** Interpolates flywheel power (`0.62` close to `0.88` far) directly from apparent tag pixel width.

---

## Red 2-Tip + Park Autonomous Sequence (48 Points)

1. **LEAVE + HIVE Tip #1 (`+3` LEAVE, `+20` TIP):** Starts legally in `Tile A2` against the Red wall with **4 pre-loaded POLLEN** (**G304**). Drives to `B2`, locks HuskyLens onto **Red Audience CELL (`C3`, Tags `34–37`)**, launches 4 preloads onto the 3 staged Red NECTAR to tip the HIVE, and waits `0.70 s` for the damper to settle (Section `10.5.1`).
2. **Garden Sweep → First 4 POLLEN into `C4`:** Turns to `Tile A1` (**Red GARDEN**), sweeps the 4 staged POLLEN (`<= 4` controlled per **G407**), drives to `Tile B4` (staying on Red side `A–C` per **G402** and clear of falling elements under the HIVE per **G409**), locks HuskyLens onto the newly upward **Red Far CELL (`C4`, Tags `30–33`)**, and launches all 4 POLLEN.
3. **North Flower Retrieval → HIVE Tip #2 (`+20` TIP):** Pulls 3 more POLLEN from the bottom Retrieval Opening of the `B6/C6` **Red FLOWER** (legal in AUTO per Section `9.7`; **G410** only restricts placing NECTAR into the top of a FLOWER before `1:00`), backs up to `B5`, re-locks HuskyLens on `C4`, and fires to complete **HIVE Tip #2**.
4. **Loading Zone Park & Freeze (`+5` PARK, Rule `G403`):** Backs straight into `Tile A5` (**Red LOADING ZONE**) and calls `simulink.stopAll()` before `29.3 s` so the robot is completely motionless throughout the 8-second AUTO-to-TELEOP transition (**G403**).

---

## Recommended Reading Order

All source files live in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/`:

1. [`VirtualGamepad.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/VirtualGamepad.java) — The shared virtual controller data structure.
2. [`BumbleBotSimulinkTeleop.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/BumbleBotSimulinkTeleop.java) — Fictional wrapper for the Simulink-generated TeleOp step function (`step(driverPad, operatorPad)`).
3. [`BumbleBotTeleop.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/BumbleBotTeleop.java) — 50-line human TeleOp showing how physical `gamepad1`/`gamepad2` feed `simulink.step(...)`.
4. [`HuskyLensHiveTracker.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/HuskyLensHiveTracker.java) — HuskyLens `TAG_RECOGNITION` aiming, distance ranging, and shooter-power interpolation.
5. [`BumbleBotRedTwoTipAuto.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/biobuzz/BumbleBotRedTwoTipAuto.java) — Complete Red Alliance **2-Tip + Park** Autonomous OpMode.
