# Wheel-Legged Biped

**A small, 3D-printed, Ascento-style robot that balances on two wheels and uses its legs to crouch, stand tall and lean into turns.**

ESP32-S3 · MPU6050 · 4x MG996R · 2x N20 · PLA + TPU · MuJoCo sim · phone control over Wi-Fi

<p align="center"><img src="docs/assembly_render.png" width="620" alt="Wheel-legged biped render"></p>

| | |
|---|---|
| **Height** | 19 cm crouched · **23 cm standing** · 26 cm fully stretched |
| **Width** | 16 cm across the tyres |
| **Mass** | ~680 g on 2S 18650 (~790 g on two 4xAA packs) |
| **Legs** | Five-bar linkage per leg, both MG996R servos inside the body, 608 ball bearings in the knee joints |
| **Wheels** | N20 6 V 300 rpm gear motors, TPU tyre on a PLA hub |
| **Brain** | ESP32-S3 DevKitC-1 + MPU6050, tuning page and joystick on your phone |
| **Status** | Designed, simulated, firmware compiles. Test prints fit. Not yet balanced on hardware |

<p align="center"><img src="docs/crouch_vs_stand.png" width="760" alt="Crouched and standing"></p>

---

## Contents

- [How the legs work](#how-the-legs-work)
- [Repository layout](#repository-layout)
- [1. Parts](#1-parts)
- [2. Power options](#2-power-options)
- [3. Printing](#3-printing)
- [4. Assembly](#4-assembly)
- [5. Wiring diagram](#5-wiring-diagram-reference)
- [6. Firmware, one stage at a time](#6-firmware-one-stage-at-a-time)
- [7. Simulation](#7-simulation-mujoco)
- [8. Notes and limits](#8-notes-and-limits)

---

## How the legs work

Each leg is a **five-bar linkage** (side view below, front is to the right). Both servos sit in the body and each turns a short crank. Link A and link B meet at a knee joint, and link B carries on down to the wheel motor. Turning both cranks together raises or lowers the wheel; turning them against each other moves it forward or back. No servo rides on the leg, so the legs stay light, which makes balancing easier.

<p align="center"><img src="docs/side_view.png" width="340" alt="Side view of the five-bar leg"></p>

The geometry (servo shafts 27 mm apart, crank 55 mm, link A 75 mm, link B 100 mm) comes from `sim/leg_kinematics.py`. Holding the robot up takes at most **0.19 N·m per servo** at any height, about a fifth of what an MG996R can deliver (the table assumes 4 N per wheel, i.e. a robot of up to ~800 g).

| Wheel depth below the shafts | Robot height | Front crank | Rear crank | Servo torque (static) |
|---|---|---|---|---|
| 72 mm (lowest) | 19 cm | 50° | -91° | 0.18 N·m |
| 110 mm (default) | 23 cm | 35° | -57° | 0.17 N·m |
| 145 mm (highest) | 26 cm | 11° | -22° | 0.08 N·m |

Crank angles are measured from straight down, + = toward the front.

**Development is staged.** In stages 4 and 5 the servos are simply held at the 110 mm pose, so the legs act as rigid struts and the robot behaves like a plain two-wheeled balancer. Stage 6 then moves the legs while it balances. One new thing at a time.

## Repository layout

| Path | What it is |
|---|---|
| `stl/` | Ready-to-print parts, already oriented |
| `cad/wheel_biped.scad` | Parametric OpenSCAD source. `part="assembly"` with `wheel_depth=70..145` shows the robot at any height |
| `firmware/` | PlatformIO project, one environment per stage (6 stages) |
| `sim/` | MuJoCo model with closed-loop legs, the same controller as the firmware, leg kinematics |
| `docs/` | Renders, wiring diagram (`wiring.png`, `wiring.svg`, generator in `docs/src/`), sim plots |

---

## 1. Parts

**Electronics and motion**
- ESP32-S3 DevKitC-1 (N16R8)
- MPU6050 breakout (GY-521)
- 4x MG996R servos (generic 180° metal-gear ones are fine)
- 2x N20 6 V 300 rpm gear motors (12 x 10 mm body, 3 mm D-shaft)
- 1x MX1508 dual motor driver
- MP1584EN buck converter (5 V for the ESP32)
- Resistors 22k + 10k (battery sensing), 1000 µF 10 V+ capacitor
- Optional: HC-SR04, which fits the visor

**Hardware**
- 6x 608 ball bearings (8 x 22 x 7 mm, skateboard bearings), 3 per leg
- M3 bolts: 4x M3x12 + 2x M3x20 for the leg joints (no nuts: they thread into the printed bushings), 2x M3x16 + nuts for the motor clamps, plus ~12x M3x8 for the frame
- ~12 M3 heat-set inserts (or set `use_inserts = false` and screw into the plastic)
- 2 small M2 screws (wheel hub onto the shaft flat), zip ties, a 20 mm velcro strap, double-sided foam tape
- ~16 female-female jumper wires, a small piece of protoboard + 4x 3-pin male headers (servo bus)

**Filament:** PLA in white, blue and grey, plus TPU 95A for the tyres.

## 2. Power options

| Option | What you need | Good for |
|---|---|---|
| **A. Two 4xAA packs** (nothing to buy) | Pack 1 → servos only. Pack 2 → MX1508 + MP1584 → ESP32. **Minus wires of both packs joined**, plus sides separate | Stages 1 to 5. Alkalines last roughly 20 to 40 min of balancing and get weaker as they drain |
| **B. 2S 18650 + UBEC** (recommended upgrade, ~€35 to 50) | 2x high-drain 18650 (Molicel P28A, Samsung 25R, Sony VTC5A) in a 2S holder, a 6 V ≥5 A UBEC for the servos, an 18650 charger | Everything, including stage 6 with the legs moving |

Notes:
- The MG996Rs take 4.8 to 7.2 V, so a 4xAA pack can drive them directly. Never connect them to 2S (8.4 V) without the UBEC.
- The MP1584 is too weak (~2 A) to drive four servos. Only use it for the ESP32.
- The N20s are 6 V motors. On 2S the firmware scales the PWM so they never get more than 6.5 V on average, using the battery voltage it reads on GPIO1.
- On AA packs, set `BATTERY_LOW_V` to 4.5 in `config.h`.

## 3. Printing

PLA, 0.20 mm layers, no supports. In Bambu Studio, import all the STLs, use right-click → *Set number of instances*, and press **A** to arrange. Set walls and infill per part under **Strength**.

| Plate | File | Qty | Colour | Walls | Infill |
|---|---|---|---|---|---|
| **1 · Body** | `chassis.stl` | 1 | ⬜ White | 3 | 25% grid |
| | `deck.stl` | 1 | ⬜ White | 3 | 25% grid |
| | `top.stl` | 1 | ⬜ White | 3 | 25% grid |
| **2 · Accents** | `crank.stl` | 4 | 🟦 Blue | **5** | **50% gyroid** |
| | `pillar.stl` | 4 | 🟦 Blue | 4 | 25%, standing up, 5 mm brim |
| | `wheel_hub.stl` | 2 | 🟦 Blue | 4 | 30% gyroid |
| | `visor.stl` | 1 | 🟦 Blue | 3 | 25%, face down |
| **3 · Links** | `link_a.stl` | 2 | ⬛ Grey | **5** | **50% gyroid** |
| | `link_b.stl` | 2 | ⬛ Grey | **5** | **50% gyroid**, flat side down |
| | `bushing.stl` | 4 | 🟦 Blue | 4 | 100%, collar down (print with plate 2) |
| | `bushing_long.stl` | 2 | 🟦 Blue | 4 | 100%, collar down (print with plate 2) |
| | `esp_riser.stl` | 2 | 🟦 Blue | 3 | 25%. **Only** for a deck with the old short ESP32 posts |
| **4 · Tyres** | `tire.stl` | 2 | TPU 95A | 3 | 20%, external spool (not the AMS), Generic TPU profile |

- One colour per plate, so no colour changes mid-print.
- Left and right legs use identical parts; the left ones are just flipped over.
- **Print a test set first** (1 crank, 1 link_a, 1 link_b, 1 bushing, 1 wheel_hub) to check the horn, bearing, motor and shaft fits.
- Bearing fits: the 608 should press into the link by hand or with a vice (`bear_fit`, now 0.15; tighter 0.05, looser 0.25), and the bushing should press into the bearing (`bush_d`, now 7.95; looser 7.85, tighter 8.05).
- The cranks fit the round disc horn that comes with generic MG996Rs (~21 mm, 25T spline). Eight radial slots line up with any hole circle. If your horn is a different size, change `horn_d`.
- The N20 pocket goes right through link B and a pinch bolt clamps it. Fit tweaks: `servo_clear` / `servo_clear_end` (servo openings in the chassis, now 0.7 mm per side and 1.1 mm per end, cut through the full servo depth, no cable notch), `motor_tol` (N20 pocket, now 0.2) and `shaft_fit` (wheel hub D-hole, now 0.25).

Re-exporting a part after changing a parameter:
```
openscad -D 'part="crank"' -o stl/crank.stl cad/wheel_biped.scad
```

## 4. Assembly

Front = the side with the front servos. Left and right are as seen from behind. Work through the steps in order: the wiring is done while the deck is still off and easy to reach.

### 4.1 Prepare

**Step 1. Inserts.** Iron at ~220 °C: the 4 posts at the top corners of the chassis and both ends of all 4 pillars.

**Step 2. MP1584 to 5.0 V.** Connect AA pack 2 to its `IN+` / `IN−`, put the multimeter on `OUT+` / `OUT−`, and turn the little screw until it reads **5.0 V**. Do this before it touches anything else.

**Step 3. Servo bus.** Cut a piece of protoboard about 30 x 20 mm and solder four 3-pin male headers next to each other. Connect all the **middle** pins together (servo red, +) and all the pins on **one side** together (servo brown, −). The pins on the other side are the four orange signal pins. Solder the 1000 µF capacitor across + and − (the stripe on the capacitor goes to −), and two wires for AA pack 1: red to +, black to −. Mark the brown side with a marker so the plugs never go on backwards.

**Step 4. Motor wires.** Solder about 30 cm of thin wire (two colours) to the two tabs of each N20.

### 4.2 Mechanics

**Step 5. Centre the servos.** Plug all four servos into the servo bus, AA pack 1 onto the bus, and the four signal wires from the bus onto the ESP32 (J1 `10` to `13`, see the pin map below), plus servo bus `−` to an ESP32 `G`. Power the ESP32 from USB, flash **stage3_legs**, type `pose90`. Unplug again. Do this *before* fitting any horns.

**Step 6. Servos into the chassis.** Two per side, all four the same way.
- Leave the rubber grommets and brass eyelets out. A rigid mount makes the legs stiffer, which helps the balancing.
- Hold the servo with its **shaft end up** (toward the deck) and the shaft pointing **outward**.
- Feed the connector through the opening first, then push the servo in from the outside, bottom first, until both tabs sit flat on the outside of the wall. It should slide in by hand. If it binds, look for a stringy edge or elephant's foot and trim it with a knife; don't force it.
- Fix it with the 4 screws from the servo bag, through the tab holes into the 1.8 mm pilot holes. They cut their own thread, so stop as soon as the tab is clamped. (Chassis printed before 2026-11-23 has 2.5 mm holes, too big for the bag screws: use M3x10 or M3x12 screws there instead.)
- Put a piece of tape on each servo cable near the plug and write its name on it: **RF** (right front), **RR** (right rear), **LF**, **LR**. Left and right as seen from behind.
- Leave the cables hanging inside the box for now.

<p align="center"><img src="docs/servo_mounting.png" width="620" alt="How the servos go into the chassis"></p>

**Step 7. Cranks.** Screw each crank to a disc horn (2 to 4 small screws through the horn's holes into the crank's slots). With the servos still at 90°, push the horns on so the **front cranks point ~30° forward of straight down** and the **rear cranks ~55° backward**. The spline only allows 14° steps; pick the closest and the trim fixes the rest. Add the horn's centre screw through the hole in the crank.

**Step 8. Bearings and links.** Each leg has three 608 bearings, one in every passive joint.
- Press the bearings in: one at each end of link A and one at the top of link B. Each seat has a thin lip on one side; push the bearing in from the open side until it sits on the lip.
- Each joint is: M3 bolt (head sunk into the counterbore) → the part without the bearing → bushing collar → bushing spigot pressed into the bearing. The bolt cuts its own thread in the bushing, so no nut and no washers are needed. Tighten until the bushing is locked to that part (the bearing does all the turning), and stop before the plastic strips.
- Front crank + link A: `bushing` + M3x12, head on the servo side of the crank.
- Rear crank + link B: `bushing_long` (it spans link A's layer) + M3x20, head on the servo side of the crank.
- Link A + link B (the hole 75 mm down link B): `bushing` + M3x12, head on the outside of link B (the counterbore keeps it clear of the wheel).

Link B goes on the outside, with its motor block pointing in toward the body.

<p align="center"><img src="docs/leg_bearings.png" width="520" alt="Leg with the three 608 bearings"></p>

**Step 9. Motors and wheels.** Push each N20 into link B's block from the inside until the gearbox face is flush with the outer side of the link. Tighten the pinch bolt (M3x16 + nut). Put the hub on the shaft with an M2 screw onto the flat, then stretch the TPU tyre over the hub.

### 4.3 Deck and cables

<p align="center"><img src="docs/cable_routing.png" width="760" alt="Cable routing on the deck"></p>

**Step 10. Parts onto the deck** (zip ties through the slots, except the ESP32):
- **MP1584** lengthwise between the two ESP32 posts, before the ESP32 goes on.
- **ESP32** on the two posts with **double-sided foam tape**, pins down, **USB end toward the robot's right side**. The posts only touch the board between the pin rows, so jumper wires can be pushed onto every pin from below. (A deck printed before 2026-11-23 has short, wide posts: tape one `esp_riser.stl` onto each.)
- **MPU6050** flat on the centre pad, pins toward the ESP32, **X arrow pointing left-right**.
- **MX1508** at the front left, **servo bus** at the front right.

**Step 11. Wire the deck.** This is easiest with the deck upside down next to the robot. Every ESP32 wire is a female jumper pushed onto a pin from below.

<p align="center"><img src="docs/esp32_pins.png" width="900" alt="ESP32 pin map"></p>

| Wire | From | To (ESP32) |
|---|---|---|
| Servo signals | servo bus orange pins RF, RR, LF, LR | J1 `10`, `11`, `12`, `13` |
| Motor control | MX1508 `IN1`, `IN2`, `IN3`, `IN4` | J1 `4`, `5`, `6`, `7` |
| IMU | MPU6050 `VCC`, `GND`, `SDA`, `SCL` | J1 `3V3`, `G`, `8`, `9` |
| 5 V (**power jumper**) | MP1584 `OUT+` | J1 `5V` |
| Ground | MP1584 `OUT−` | any `G` on J3 |
| Battery sense | pack 2 `+` → 22k → this pin, and 10k from this pin to `G` | J3 `1` (4th pin from the module end) |
| Ground link | servo bus `−` | MP1584 `IN−` (this joins the two packs' minus) |

Solder the 22k/10k divider on a scrap of protoboard near the MX1508, or straight onto the wires with heat-shrink.

**Step 12. Servo cables.** Put the deck on the chassis without bolting it. Feed the two **left** servo cables up through the **left front slot** and the two **right** ones through the **right front slot**, and plug them into the servo bus in the order RF, RR, LF, LR, brown wire on the marked side. Then bolt the deck to the chassis (4x M3x8 into the corner posts). Tuck any spare cable inside the box.

**Step 13. Motor wires.** Run each motor's wires up along the **inside** of link B (two small zip ties or tape). At the top of link B, leave a **slack loop of about 6 cm** between the leg and the body, then bring the wires up through the **rearmost hexagon hole** on that side of the deck. Left motor → MX1508 **motor A**, right motor → across the deck to **motor B**. Before tying anything down, power up, run `sweep` in stage 3 and watch the wires through the whole movement: nothing may pull tight or get caught in a crank. (If a wheel later spins the wrong way, flip `LEFT_INVERT` / `RIGHT_INVERT` in `config.h` instead of re-soldering.)

### 4.4 Top and batteries

**Step 14.** Screw the 4 pillars onto the deck (M3x8 from below), then the top plate onto the pillars, and the visor onto the two front grid holes.

**Step 15.** Stack the two AA packs on the top plate with the velcro strap. Their wires go down through the **centre hole of the top plate**:
- **Pack 1** (servos only) → servo bus `+` / `−`.
- **Pack 2** (motors + ESP32) → MX1508 `+` / `−` **and** MP1584 `IN+` / `IN−` **and** the 22k of the battery divider.

**Step 16.** Connect pack 2 first, then pack 1. To switch off, unplug both (or add a switch in each red wire).

> **Before the first power-up:** MP1584 reads 5.0 V, no servo red wire touches the ESP32, both minus wires are joined, and the 5 V jumper is **pulled whenever the USB cable is in**.

## 5. Wiring diagram (reference)

<p align="center"><img src="docs/wiring.png" alt="Wiring diagram"></p>

The step-by-step wiring is in section 4.3. The diagram shows option B (2S + UBEC); for option A replace the UBEC with AA pack 1 and the 2S pack with AA pack 2, and join both minus wires.

| From | To |
|---|---|
| Battery + (after the switch) | MX1508 `+`, MP1584 `IN+`, servo supply `IN+`, 22k resistor |
| Battery − | MX1508 `−`, MP1584 `IN−`, servo supply `IN−`, common ground |
| MP1584 `OUT+` (set to 5.0 V) | **power jumper** → ESP32 `5V` |
| MP1584 `OUT−` | ESP32 `GND` |
| Servo supply `+` / `−` | All 4 servo red / brown wires, 1000 µF across them |
| Servo signals (orange) | RF → `GPIO10`, RR → `GPIO11`, LF → `GPIO12`, LR → `GPIO13` |
| GY-521 VCC / GND / SDA / SCL | `3V3` / `GND` / `GPIO8` / `GPIO9` |
| MX1508 IN1 to IN4 | `GPIO4` to `GPIO7` (motor A = left wheel, motor B = right wheel) |
| Battery sense | Battery + → 22k → `GPIO1` → 10k → GND |

> **Three rules**
> 1. Set the MP1584 to **5.0 V** (and the UBEC to 6 V) with a multimeter before connecting anything.
> 2. Servo red wires go **only** to the servo supply. Only the orange signal wires go to the ESP32.
> 3. **Pull the power jumper whenever USB is plugged in.** All grounds are joined.

## 6. Firmware, one stage at a time

Open `firmware/` in VS Code with PlatformIO and pick the environment in the status bar (`env:...`). It's pinned to Arduino core 3.3.9 (pioarduino 55.03.39). Every pin and number lives in `firmware/include/config.h`.

| Stage | Power | What you do | Done when |
|---|---|---|---|
| `stage1_imu` | USB only | Watch the Serial Plotter. Lean forward, tip onto the right wheel, turn left | Pitch **+** leaning forward, roll **+** tipping right, yaw **+** turning left. Otherwise flip `PITCH_SIGN` / `ROLL_SIGN` / `YAW_SIGN` |
| `stage2_motors` | USB + battery, **jumper out**, robot on its back | Type `f`, `b`, `l`, `r`, `d` | `f` rolls toward the front. Fix with `LEFT_INVERT` / `RIGHT_INVERT`; put the `d` result in `MOTOR_DEADBAND` |
| `stage3_legs` | USB + battery, jumper out, robot held up | `pose90` (before the horns), `h 110`, `sweep`, `trim rf 3`, `save` | At `h 110` both wheels sit under the middle of the chassis at equal height. Wrong direction on `h 120`: flip `SERVO_DIR_..` |
| `stage4_balance` | Battery, jumper in, no USB | Switch on lying down, wait 2 s, join Wi-Fi **WheelBiped** (`biped1234`), open **http://192.168.4.1**, stand it up | Balances with the legs fixed. Tune, then **Save** |
| `stage5_drive` | Same | Joystick on the page | Drives and turns |
| `stage6_legs` | Same | Height, Lean and Levelling sliders | Crouches and stands while balancing, leans into turns |

**Controller.** A complementary filter estimates the tilt, PID on the tilt drives the wheels, and a slower speed loop picks the target tilt. On top of that:
- **Height** moves toward the slider at most 50 mm/s. The balance loop treats it as a small disturbance.
- **Leaning into turns.** Sideways acceleration = speed × turning rate (from the gyro). The body is tilted by `Lean × atan(accel / g)`: the outer leg gets longer and the inner one shorter.
- **Levelling.** If the robot rolls sideways, the low side's leg gets longer. Off by default; try 0.5 to 1.5.

**Tuning tips** (start from the defaults, which come from the sim, and change one thing at a time):
- Fast buzzing: lower Kd, then Kp. Slow rocking that grows: raise Kd a little.
- Topples slowly before catching itself: raise Ki. With brake-mode PWM the motors act like speed controls, so Ki does most of the work.
- Rolls away in one direction: adjust Trim, then raise Kv / Kvi.
- More wobble when crouched is expected: a shorter robot falls faster.

## 7. Simulation (MuJoCo)

```
pip install mujoco numpy matplotlib
cd sim
python leg_kinematics.py          # leg angles and servo torque at every height
python biped_sim.py               # legs fixed at 110 mm, two pushes
python biped_sim.py --test height # crouch to 75 mm and stand to 140 mm while balancing
python biped_sim.py --test turn   # drive a circle and lean into it
python biped_sim.py --depth 75    # balance at another fixed height
python biped_sim.py --test drive --view              # 3D viewer, real time; stays open at the end
python biped_sim.py --test drive --view --speed 0.3  # slow motion
python biped_sim.py --search      # grid-search robust gains (~5 min)
```

The model has the real closed-loop legs (an equality constraint joins link A and link B), MG996R position servos with a 1 N·m limit, and a deliberately weak DC-motor model of the N20. With the default gains it stays up with pushes, motors 40% weaker or stronger, the battery 4 mm off-centre, double the control delay, at 75 mm and 140 mm leg height, while crouching and standing, and while turning with the lean on. It also balances with the heavier two-pack AA setup.

| Push test (legs fixed) | Crouch + stand while balancing | Turning with lean |
|---|---|---|
| ![](docs/sim_push_test.png) | ![](docs/sim_height_test.png) | ![](docs/sim_turn_test.png) |

Caveats: in the sim the robot swings about 15° when it first arms, so on hardware hold it near upright and let go gently. The motor parameters are estimates, so treat the gains as a starting point.

### 7.1 Reinforcement learning (PPO)

`sim/rl/` trains a neural-network policy that balances the robot and follows the speed command, using PPO from stable-baselines3. The legs are held at a fixed height, as in firmware stages 4 and 5, and the policy drives the wheels.

- **What the policy sees** is only what the real robot can measure (it has no wheel encoders): the tilt estimate from the same complementary filter as the firmware, the gyro tilt rate, a low-pass of its own wheel commands (the firmware's speed estimate), the joystick speed command, the leg height, and the last 3 steps of tilt, tilt rate and action.
- **What it outputs:** one wheel command in [-1, 1], at 100 Hz.
- **Domain randomisation**, new every episode: leg height 75 to 140 mm, motor strength x0.6 to 1.4, battery ±6 mm off-centre, 1 to 3 ticks of delay, gyro bias, sensor noise, starting tilt ±6°, random pushes and random speed commands.
- **Reward:** stay upright, follow the speed command, keep commands smooth; falling ends the episode.

```
cd sim/rl
pip install -r requirements.txt
python train_ppo.py                          # one simulation per CPU core, 3 M steps
python evaluate.py runs/ppo/best.zip         # PPO vs the firmware PID on 8 fixed test scenarios
python play.py runs/ppo/best.zip --test push --speed 0.5     # watch it in the MuJoCo window
python play.py --pid --test push             # the PID on the same test
```

On a 4-core laptop the sim runs at about 1,500 steps per second, so 3 M steps take about 35 minutes. The policy already balances whole episodes after about 300 k steps.

**On ETH's Euler cluster:** `sim/rl/euler_train.sh` is a Slurm job (32 CPU cores, 5 M steps). The setup steps are at the top of the file. Submit it with `sbatch euler_train.sh`, then copy `runs/ppo/` back to your PC and run `play.py` there.

**First result** (`pretrained/ppo_balance_1.5M.zip`, 1.5 M steps, ~17 min on 4 cores). Both controllers ran the same 8 scenarios, combining driving, pushes, weak motors, both leg-height extremes, an off-centre battery and extra delay. The PID stayed up in 4 of 8 and PPO in all 8, with less tilt and about half the speed error:

<p align="center"><img src="docs/rl_ppo_vs_pid.png" width="760" alt="PPO vs PID"></p>

`python play.py pretrained/ppo_balance_1.5M.zip --test "weak motors"` shows it without training anything.

**Videos** (rendered with `python make_videos.py`, which needs no window; set `MUJOCO_GL=egl` on a Linux cluster):

<p align="center"><img src="docs/duel_pid_vs_ppo.gif" width="640" alt="PID vs PPO"></p>

| Clip | What it shows |
|---|---|
| [duel_pid_vs_ppo.mp4](docs/videos/duel_pid_vs_ppo.mp4) | PID and PPO side by side, motors 40% weaker, driving and a push: the PID falls, PPO doesn't |
| [push_recovery.mp4](docs/videos/push_recovery.mp4) | three pushes, slow-motion replay around each one |
| [one_policy_many_robots.mp4](docs/videos/one_policy_many_robots.mp4) | the same network on four different robots (heights, motors, battery position) |
| [learning_progress.mp4](docs/videos/learning_progress.mp4) | the same test after 50k, 100k, 150k and 1.5 M training steps |

<p align="center"><img src="docs/rl_training_curve.png" width="760" alt="Training curve"></p>

**Next steps:** export the small 64x64 network to C so it runs on the ESP32 in place of the PID, then let the policy also choose the lean itself instead of the formula below.

### 7.2 Parcours: driving, turning, leaning and crouching

The second policy (`python train_ppo.py --dynamic`) is trained while the firmware's stage 6 layer moves the robot around: random **turn** commands, random **height** changes between 75 and 140 mm, and **leaning into turns** with a random strength. It then also sees the turn command, its roll angle, the lean and the current height (17 inputs instead of 14).

`sim/rl/parcours.py` builds a course and drives it on its own: a slalom around 4 cones, a tight right-hand U-turn, and a limbo bar whose bottom edge is 212 mm above the floor. Standing at 110 mm the robot is 230 mm tall, so it has to crouch to 75 mm (196 mm tall) to get under it. The split of work is the same as on the real robot:

| Layer | Does |
|---|---|
| Course driver ("joystick") | pure pursuit on the planned path: speed, turn and height commands |
| Firmware layer | ramps the commands, turns with the wheels, ramps the legs, leans into turns |
| PPO policy | balancing: one wheel command, 100 times per second |

```
python train_ppo.py --dynamic --steps 2.5e6 --name parcours   # optional: train your own (~45 min on 4 cores)
python parcours.py pretrained/ppo_parcours.zip               # MuJoCo window (or runs/parcours/best.zip)
python parcours.py pretrained/ppo_parcours.zip --pid         # same course with the firmware PID
python parcours.py pretrained/ppo_parcours.zip --motor 0.6   # weaker motors
python parcours_video.py pretrained/ppo_parcours.zip         # renders the videos below (MUJOCO_GL=egl on Linux)
python plot_parcours.py pretrained/ppo_parcours.zip          # top view + lean/height plot
```

<p align="center"><img src="docs/parcours_ppo.gif" width="720" alt="PPO drives the parcours"></p>

**Results** (`pretrained/ppo_parcours.zip`, 2.5 M steps, about 45 min on 4 cores):

| Robot | PPO | Firmware PID |
|---|---|---|
| Normal | finished in 31.6 s | finished in 31.8 s |
| Hard: motors 40% weaker, battery 5 mm off-centre, 3 pushes | finished in 30.4 s | fell at the first push (6.4 s), in the slalom |

On the PPO runs the path error stays around 1.5 cm, the body leans up to 7° into the slalom turns and 4° in the U-turn (one leg up to 18 mm longer than the other), and the robot clears the bar by 20 mm at 75 mm leg height.

<p align="center"><img src="docs/parcours_top_view.png" width="860" alt="Parcours top view, lean and height"></p>

| Clip | What it shows |
|---|---|
| [parcours_ppo.mp4](docs/videos/parcours_ppo.mp4) | the full course with a chase camera, a map with the driven path, and live speed, height and lean |
| [parcours_pid_vs_ppo.mp4](docs/videos/parcours_pid_vs_ppo.mp4) | PID and PPO on the hard robot, side by side: the PID falls in the slalom, PPO finishes |
| [parcours_leaning.mp4](docs/videos/parcours_leaning.mp4) | slalom in slow motion from behind, leaning into turns vs not leaning |

<p align="center"><img src="docs/parcours_leaning.gif" width="640" alt="Leaning into turns"></p>

Training curve of the parcours policy: [docs/rl_training_curve_parcours.png](docs/rl_training_curve_parcours.png).

### 7.3 How it works: the maths

**Sensing (same code path as the firmware).** Tilt comes from a complementary filter on the MPU-6050, at 200 Hz ($\Delta t$ = 5 ms):

$$\hat\theta_t = 0.98\,\big(\hat\theta_{t-1} + \omega_x\,\Delta t\big) + 0.02\,\operatorname{atan2}(-a_y,\ a_z)$$

There are no wheel encoders, so speed is estimated from the robot's own wheel command $u$ with a 0.3 s low-pass, exactly as in the firmware:

$$\hat v_t = \hat v_{t-1} + \frac{\Delta t}{0.3\,\text{s}}\,\big(u_t - \hat v_{t-1}\big)$$

**Policy.** A small neural network (2 hidden layers of 64, tanh) maps the observation $o_t$ to a Gaussian over the wheel command:

$$a_t \sim \pi_\theta(a \mid o_t) = \mathcal N\big(\mu_\theta(o_t),\ \sigma^2\big),\qquad u_t = \operatorname{clip}(a_t, -1, 1)$$

$\sigma$ is learned too (it starts at $e^{-1}\approx 0.37$ and shrinks as the policy gets sure of itself). For the videos and on the robot the mean $\mu_\theta(o_t)$ is used.

**Reward** per policy step (100 Hz), with true pitch $\theta$ in degrees, forward speed $v$ and commanded speed $v^\ast$ in m/s:

$$r_t = \underbrace{0.5}_{\text{alive}} + \underbrace{0.5\,e^{-(\theta_t/10)^2}}_{\text{upright}} + \underbrace{e^{-\left((v_t - v^\ast_t)/0.15\right)^2}}_{\text{follow the speed command}} - \underbrace{0.1\,\min\!\big(25\,(a_t - a_{t-1})^2,\ 1\big)}_{\text{smooth commands}}$$

and $-10$ once on a fall ($|\theta| > 40°$, $|\text{roll}| > 45°$ or the body touching the floor), which also ends the episode. Episodes last 10 s (1,000 steps).

The goal is the discounted return, with $\gamma = 0.99$ (it looks about 100 steps = 1 s ahead):

$$G_t = \sum_{k=0}^{\infty} \gamma^k\, r_{t+k}$$

**Advantage (GAE).** A second network $V_\phi(o)$ (same size) learns to predict $G_t$. How much better an action was than expected is estimated with Generalised Advantage Estimation, $\lambda = 0.95$:

$$\delta_t = r_t + \gamma\,V_\phi(o_{t+1}) - V_\phi(o_t),\qquad \hat A_t = \sum_{l=0}^{\infty} (\gamma\lambda)^l\,\delta_{t+l}$$

**PPO update.** With the probability ratio between the new and the old policy

$$\rho_t(\theta) = \frac{\pi_\theta(a_t \mid o_t)}{\pi_{\theta_\text{old}}(a_t \mid o_t)}$$

PPO maximises the clipped objective ($\epsilon = 0.2$), which stops one update from changing the policy too much:

$$L^\text{CLIP}(\theta) = \mathbb E_t\Big[\min\big(\rho_t(\theta)\,\hat A_t,\ \operatorname{clip}(\rho_t(\theta),\,1-\epsilon,\,1+\epsilon)\,\hat A_t\big)\Big]$$

together with the value loss $L^V = \mathbb E_t\big[(V_\phi(o_t) - \hat G_t)^2\big]$, where $\hat G_t = \hat A_t + V_{\phi_\text{old}}(o_t)$ is the return target. Total loss, minimised with Adam (learning rate $3\cdot10^{-4}$):

$$L = -L^\text{CLIP} + 0.5\,L^V$$

One iteration: the parallel simulations collect 4,096 steps together, then 10 passes over them in mini-batches of 1,024. 1.5 M steps are about 370 iterations.

**Firmware layer (stage 6) used by the parcours.** Turning drives the wheels differently, $u_R = u - \tau$, $u_L = u + \tau$. Leaning into a turn uses the centripetal acceleration $v\,\omega_z$ (speed estimate times gyro yaw rate):

$$\varphi = k_\text{lean}\,\arctan\frac{\hat v\,\omega_z}{g},\qquad \Delta h = \tan\varphi \cdot x_\text{wheel},\qquad h_R = h - \Delta h,\quad h_L = h + \Delta h$$

with $x_\text{wheel}$ = 76.7 mm (half the track), $\varphi$ smoothed over 0.25 s and $\Delta h$ limited to ±30 mm.

**Course driver (pure pursuit).** Steer towards the path point $L$ = 22 cm ahead; with $\alpha$ the angle between the robot's heading and that point:

$$\kappa = \frac{2\sin\alpha}{L},\qquad \tau = -\frac{\hat v\,\kappa}{9.7\ \text{rad/s}}$$

(9.7 rad/s of yaw rate per unit of turn command, measured in the sim), and the speed command drops by up to 30 % when $|\alpha|$ is large.

### 7.4 How these results were made

1. **Model.** MuJoCo model of the real parts: closed five-bar legs (equality constraints), MG996R servos as position actuators, the N20 motors as a torque/speed line with a dead band, masses from the CAD, the IMU at its real position.
2. **Baseline.** The firmware PID (tilt PID plus speed loop) was tuned in the sim with a grid search over the gains (`biped_sim.py --search`), scoring it on 8 hard cases.
3. **Environment.** The policy only gets signals the real robot has, at the real loop rates, with sensor noise, gyro bias and 1 to 3 ticks of delay.
4. **Reward, first try failed.** Quadratic penalties ($-\theta^2 - (v - v^\ast)^2$) made every step negative, so ending the episode early by falling *was* the best strategy, and the policy learned to fall. Making every term positive and bounded (above) fixed it: then each extra second upright is worth more, and it balanced whole episodes after about 300 k steps.
5. **Domain randomisation** (height, motors, battery position, delay, start tilt, pushes, commands) so the policy can't rely on one exact robot: the real one will differ from the model.
6. **Training.** PPO, 1.5 M steps (about 4 hours of simulated driving), 17 min on 4 CPU cores. The parcours policy: 2.5 M steps with turns, heights and leaning, about 45 min.
7. **Evaluation** on fixed scenarios that neither controller trained on, with the same random seed for both, then the parcours.

## 8. Notes and limits

- All 8 ESP32-S3 LEDC PWM channels are in use (4 wheels, 4 servos). More PWM outputs need a PCA9685.
- Without wheel encoders the robot drifts slowly. Encoder N20s of the same size drop straight into link B, and GPIO15 to 18 are kept free for them.
- The firmware won't go below 72 mm: lower than that, the rear crank would hit the deck.
- The top plate has a 20 mm M3 grid for an arm or other accessories. Add the extra mass to `top` in `biped_sim.py` and re-run the sim.
