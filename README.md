# A.C.T.I.V.E. rover — ftc mecanum path following

**the robot controller app for a lightweight four-wheel mecanum rover that knows
where it is on the field and drives itself along bézier paths — built on the FTC
SDK 10.2 and Pedro Pathing 1.0.9, with a goBILDA Pinpoint odometry computer for
localization.**

this repository is a Pedro Pathing quickstart that has been **profiled for one
specific chassis**: the drivetrain wiring, the odometry pod geometry, the
measured velocities and braking accelerations, and the path-end tolerances in
[`FConstants.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/constants/FConstants.java)
and [`LConstants.java`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/constants/LConstants.java)
all describe **this rover**, not a generic template. every tuner and test opmode
has additionally been throttled to run at reduced power — see
[why everything runs slow](#why-everything-runs-slow).

> **status.** the drive base is the finished part. localization, path following,
> and both teleop modes are wired up and tuned against real measurements. the
> autonomous routines shipped here (`Example Auto Blue`, `Circle`, `Triangle`)
> are still the **stock Pedro examples** — coordinates and path chains for an
> actual match, and any manipulator or servo code, are not in this repository
> yet. nothing here is game-specific.

---

## what the robot does

the rover is a **holonomic mecanum drive**: four independently driven wheels with
angled rollers, so it can translate forward, strafe sideways, and rotate at the
same time without steering. on top of that, the code closes a position loop every
cycle:

1. **where am i?** a **goBILDA Pinpoint** odometry computer reads two unpowered
   4-bar tracking pods (one forward, one lateral) plus its own IMU and reports a
   fused pose — `x`, `y`, `heading` — over I²C. the drive motors' own encoders are
   not used for localization, so wheel slip does not corrupt the estimate.
2. **where should i be?** paths are **bézier curves** (and straight lines) defined
   in field coordinates; the follower projects the current pose onto the path to
   find the closest point and the distance remaining.
3. **how do i get there?** the Pedro `Follower` sums four corrections —
   translational PID (pull back onto the path), heading PID (hold the commanded
   angle), drive PIDF (regulate speed along the path so the robot coasts to a stop
   exactly at the end), and **centripetal force correction** (lean into curves so
   the robot doesn't drift wide) — and decomposes them into the four mecanum wheel
   powers.
4. **repeat**, every loop, until the path-end constraints are satisfied.

in teleop the same follower is driven by the gamepad instead of by a path.
**robot-centric** mode maps the sticks to the robot's own axes; **field-centric**
mode rotates the stick vector by the Pinpoint heading first, so "push forward"
always means "away from the driver" no matter which way the robot is facing.

## the hardware it expects

these names must match the robot configuration on the driver hub **exactly**, or
the opmode crashes on init:

| config name | device | notes |
|-------------|--------|-------|
| `front_left`  | drive motor | direction `FORWARD` |
| `rear_left`   | drive motor | direction `FORWARD` |
| `front_right` | drive motor | direction `REVERSE` |
| `rear_right`  | drive motor | direction `REVERSE` |
| `pinpoint`    | goBILDA Pinpoint odometry computer (I²C) | 4-bar pods, **both** encoder directions `REVERSED` |

pod offsets are measured from the robot's center of rotation and, unusually, are
declared in **centimeters** (`PinpointConstants.distanceUnit = CM`): the forward
pod sits `13 cm` along y, the strafe pod `11 cm` along x.

## what is tuned for this chassis

everything below was measured on the robot. the quickstart defaults are shown for
contrast, because they are what these fields look like when nobody has tuned them.

| constant | stock quickstart | this rover | what it means |
|----------|------------------|------------|---------------|
| `localizers` | `THREE_WHEEL` | **`PINPOINT`** | a dedicated odometry computer instead of three dead-wheel encoders |
| `mass` | 13 | **5.7** kg | a light robot — the follower uses mass for centripetal correction |
| `xMovement` | 57.8741 | **76.0544** | max forward velocity, from `Forward Velocity Tuner` |
| `yMovement` | 52.295 | **53.3934** | max strafe velocity, from `Strafe Velocity Tuner` |
| `forwardZeroPowerAcceleration` | −41.278 | **−27.9978** | how hard it coasts to a stop forward — it rolls further than stock |
| `lateralZeroPowerAcceleration` | −59.7819 | **−54.7819** | the same, sideways |
| `pathEndVelocityConstraint` | 0.1 | **0.05** | |
| `pathEndTranslationalConstraint` | 0.1 | **0.05** | tighter: the robot must settle closer before a path counts as done |
| `pathEndHeadingConstraint` | 0.007 | **0.005** rad | |

the PIDF coefficients are deliberately still at Pedro's defaults —
translational `(0.1, 0, 0.01)`, heading `(2, 0, 0.1)`, drive `(0.1, 0, 0, 0.6)` —
with both secondary PIDs disabled. tune those with the `PIDF Tuning` opmodes
before trusting long or fast paths.

## why everything runs slow

every tuner and test in
[`tuners_tests/`](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/tuners_tests)
is scaled down from the stock quickstart:

- the four automatic tuners drive at **0.5 power** instead of full power;
- `Straight Back And Forth` and `Curved Back And Forth` call
  **`follower.setMaxPower(0.4)`**;
- `Straight Back And Forth` runs **25 inches** instead of 40;
- `Localization Test` scales the teleop sticks to **0.3**.

this is intentional. the tuners are meant to be run in a small space with the
robot free to move, and a 5.7 kg mecanum base at full power covers 40 inches
faster than a person can reach the stop button. the velocity and acceleration
constants above were measured **at these reduced powers** — if you raise them,
re-run the tuners.

## opmodes on the driver hub

| group | opmode | what it is for |
|-------|--------|----------------|
| `Examples` | `Example Field-Centric Teleop` | driving, sticks relative to the field |
| `Examples` | `Example Robot-Centric Teleop` | driving, sticks relative to the robot |
| `Examples` | `Circle`, `Triangle`, `Example Auto Blue` | stock demo paths — **placeholders**, not a match auto |
| `Teleop Test` | `Motor Directions` | spins each wheel in turn; confirms wiring and the direction flags |
| `Teleop Test` | `Localization Test` | drive by hand and watch the pose; the robot is drawn live on FTC Dashboard |
| `.Localization` | `Forward` / `Lateral` / `Turn Localizer Tuner` | pod geometry and scaling |
| `Automatic Tuners` | `Forward` / `Strafe Velocity Tuner` | measures `xMovement` / `yMovement` |
| `Automatic Tuners` | `Forward` / `Lateral Zero Power Acceleration Tuner` | measures the braking constants |
| `PIDF Tuning` | `Straight Back And Forth` | translational + drive PID |
| `PIDF Testing` | `Curved Back And Forth` | heading PID + centripetal correction |

FTC Dashboard is reachable at **`192.168.43.1:8080/dash`** while connected to the
robot, and draws the robot's live position on a field overlay.

## repository layout

```
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedroPathing/
├── constants/
│   ├── FConstants.java          # the rover's profile: motors, mass, velocities, PIDs
│   └── LConstants.java          # Pinpoint odometry geometry (in centimeters)
├── examples/                    # stock demo paths + the two teleop opmodes
│   ├── ExampleFieldCentricTeleop.java   ExampleRobotCentricTeleop.java
│   └── Circle.java   Triangle.java   ExampleBucketAuto.java
└── tuners_tests/                # throttled tuning routines (see above)
    ├── localization/            #   pod geometry, wiring check, live pose
    ├── automatic/               #   velocity + zero-power acceleration
    └── pid/                     #   straight and curved PID verification

FtcRobotController/              # unmodified FTC SDK app + sample opmodes
build.dependencies.gradle        # FTC SDK 10.2.0, pedro 1.0.9, dashboard 0.4.16
```

## build and deploy

open the project in **Android Studio**, connect the robot controller phone or
control hub over USB, and run the `TeamCode` configuration — or from the command
line:

```bash
./gradlew :TeamCode:assembleDebug        # build
./gradlew installDebug                   # build + push to a connected device
```

## tuning from scratch

if this code is moved onto a different robot, redo the measurements in this
order — each step depends on the one before it:

1. `Motor Directions` — confirm every wheel spins the right way, fixing the
   direction flags in `FConstants` until it does.
2. `Forward` / `Lateral` / `Turn Localizer Tuner` — push the robot a known
   distance and correct the pod offsets in `LConstants`.
3. `Localization Test` — drive around; the pose on the dashboard should still
   match reality after a lap of the field.
4. `Forward` / `Strafe Velocity Tuner` → `xMovement`, `yMovement`.
5. `Forward` / `Lateral Zero Power Acceleration Tuner` → the braking constants.
6. `Straight Back And Forth`, then `Curved Back And Forth` → the PIDF
   coefficients and `centripetalScaling`.

the [Pedro Pathing docs](https://pedropathing.com/) describe each step in detail,
and the [path visualizer](https://pedro-path-generator.vercel.app/) generates
bézier coordinates without guessing.

## a note on numbers

**do not copy the constants in this repository onto another robot.** they are
physical measurements of one chassis — its weight, its wheel condition, its
battery, its pod placement — taken at reduced motor power. on a different robot
they are not a starting point, they are wrong. re-run the tuners.

## credits and license

built on the [FTC robot controller SDK](https://github.com/FIRST-Tech-Challenge/FtcRobotController)
and the [Pedro Pathing](https://pedropathing.com/) quickstart; the example and
tuner opmodes are the work of the Pedro Pathing authors (Anyi Lin, Aaron Yang and
Harrison Womack — 10158 Scott's Bots; Baron Henderson — 20077 The Indubitables).
BSD-3-Clause, per [`LICENSE`](LICENSE).
