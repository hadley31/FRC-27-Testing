# Tuning mechanisms with TorqueCurrentFOC

With TorqueCurrentFOC you command motor torque in amps, so your gains control **acceleration** rather
than speed. That makes most gains calculable from a mechanism's mass, size and gearing. This guide
covers how to calculate starting gains and current limits, then fine-tune them on the robot.

It applies to the Phoenix 6 requests ending in `TorqueCurrentFOC`, which need a Phoenix Pro license.
`VelocityVoltage` and `PositionVoltage` with `EnableFOC` on still tune like ordinary voltage control.

**The order to work in:**

1. [Calculate starting gains](#calculate-starting-gains).
2. [Calculate current limits](#calculate-current-limits), and start with a low one.
3. [Tune on the robot](#tune-on-the-robot).

## How it differs from voltage control

| | Voltage control | TorqueCurrentFOC |
| --- | --- | --- |
| Output of 0 | Motor brakes | [Motor coasts][coast] |
| kV | Needed to cancel back-EMF | [Usually 0][kv-zero]; only covers viscous friction |
| kD for position control | Can sometimes be skipped | [Always required][kd-required] |
| Size of the gains | Volts | Amps, often [more than 10 times larger][gain-size] |
| SysId | Works | [Not recommended][no-sysid] |

Velocity control is the easiest win, often needing only kS and kP. TorqueCurrentFOC also suits arms
and elevators that follow a motion profile. For position control without a profile,
[voltage may be easier to tune][kd-required], because you can sometimes skip kD.

## What each gain does

| Gain | Plain meaning | Units (position / velocity) |
| --- | --- | --- |
| kG | Amps to hold against gravity | A |
| kS | Amps to overcome friction | A |
| kV | Extra amps to hold a speed | A per rps |
| kA | Amps per unit of acceleration | A per rot/s² |
| kP | How hard to push per unit of error | A per rot / A per rps |
| kD | How hard to brake as it moves | A per rps / not used |

"Rotations" means rotations of the **mechanism**, not the motor, as long as `SensorToMechanismRatio`
is set to the gear ratio.

## Calculate starting gains

You need two facts about the mechanism.

**1. How strong is it?**

```text
torque per amp = 0.0197 × gear ratio × number of motors      (Nm per amp, Kraken X60)
```

**2. How hard is it to spin?** This is the moment of inertia, J, in kg·m². CAD can give it to you, or
estimate it:

| Mechanism | J |
| --- | --- |
| Arm (uniform bar, pivot at one end) | ⅓ × mass × length² |
| Flywheel (solid disc) | ½ × mass × radius² |
| Elevator | mass × drum radius² |

Then:

```text
kG (arm)       = mass × 9.81 × distance from pivot to center of mass / torque per amp
kG (elevator)  = mass × 9.81 × drum radius / torque per amp
kA             = 2π × J / torque per amp
kV             = 0
kS             = measure it on the robot
```

kP and kD follow from kA once you choose how quickly the mechanism should respond:

```text
Position:  kP = kA × ω²       kD = 2 × kA × ω       (ω = "snappiness"; start at 10, usually 10–25)
Velocity:  kP = kA / τ        kD = 0                (τ = response time in seconds; try 0.05)
```

That kD is just enough braking to avoid overshoot in theory. CTRE's hand-tuned profiled example
(kA 65, kP 16000, kD 2000) fits these formulas almost exactly, with ω ≈ 16.

### Worked example: arm

One Kraken X60, 50:1 gearing, 4 kg, 0.8 m long, center of mass 0.4 m from the pivot.

1. Torque per amp = 0.0197 × 50 = **0.98 Nm/A**
2. J = ⅓ × 4 × 0.8² = **0.853 kg·m²**
3. kG = 4 × 9.81 × 0.4 / 0.98 = **16.0 A**
4. kA = 2π × 0.853 / 0.98 = **5.45 A per rot/s²**
5. With ω = 15: kP = 5.45 × 15² ≈ **1227 A/rot**, and kD = 2 × 5.45 × 15 ≈ **164 A/rps**

A simulation of this arm moving 36°, with an 80 A limit, 2 A of friction and 5 ms of sensor delay:

| ω | Overshoot | Time to get within 1.8° |
| --- | --- | --- |
| 10 | none | 0.63 s |
| 15 | none | 0.35 s |
| 25 | none | 0.23 s |
| 60 | 4° | 0.21 s |
| 150 | 17° | 0.63 s |

Past a certain point more gain only adds overshoot, because the current limit and sensor delay hold
the mechanism back.

### Worked example: flywheel

Two Kraken X60s at 1:1, with J = 0.005 kg·m².

1. Torque per amp = 0.0197 × 1 × 2 = **0.039 Nm/A**
2. kA = 2π × 0.005 / 0.039 = **0.80 A per rot/s²**
3. With τ = 0.05 s: kP = 0.80 / 0.05 = **16 A/rps**

Gains and limits are per motor. A follower matches its leader's output, so two motors at 80 A make
twice the torque of one.

## Calculate current limits

There are two kinds of limit:

- **Stator current** flows through the motor, so it sets **torque and heat**. The gains above are in
  these amps.
- **Supply current** comes from the battery, so it affects **breakers and brownouts**.

[CTRE recommends][current-limits] choosing the stator limit first, then a supply limit if needed.

### Stator limit

Work out the current you need, check the mechanism can survive it, and set the limit between the two.
For the arm above, assuming kS = 2 A:

1. **Pick a move:** 90° (0.25 rot) in 0.5 s.
2. **Find the acceleration:** `4 × distance / time²` = 4 × 0.25 / 0.5² = **4 rot/s²**. This assumes it
   speeds up for half the move and slows down for the other half.
3. **Find the current:** `kG + kS + kA × acceleration` = 16 + 2 + 5.45 × 4 ≈ **40 A**.
4. **Add about 50% margin:** **60 A**.
5. **Check it is safe:** 60 A × 0.98 = **59 Nm**, or about 74 N (17 lbf) at the tip. Compare that with
   the ratings of the gearbox, chain and hard stop, and lower the limit if it is too much.

A current limit caps how hard the motor pushes, but a fast arm still carries momentum into a hard
stop. Use soft limits as well.

If you use Motion Magic, the limit also caps the acceleration you can ask for:
`(limit − kG − kS) / kA` = (60 − 16 − 2) / 5.45 ≈ 7.7 rot/s². Ask for less, about 5, so there is
current left over for corrections.

Other mechanisms use the same idea:

| Mechanism | Current needed | Example |
| --- | --- | --- |
| Elevator | Same as the arm | |
| Flywheel | `kA × speed drop / recovery time + kS` | 0.80 × 5 rps / 0.05 s + 2 ≈ 82 A per motor, so set about 100 A |
| Swerve drive | Where the wheels slip: `grip × robot weight in N / 4 × wheel radius / torque per amp` | 60 kg, 2 in wheels, 6.75:1: 62–85 A for a grip of 1.1–1.5 |

- **Swerve drive:** grip is hard to guess, so measure it. Put the robot against a wall on carpet and
  [slowly raise the voltage][current-limits] until the wheels start to turn and the stator current
  drops. Set the limit just below the current where that happened.
- **Flywheel:** speed limits current too. On a full 12 V, a Kraken X60 can make about 181 A at 60 motor
  rps but only 83 A at 80. If recovery is slow near top speed, change the gearing, not the limit.

### Supply limit

Supply current is roughly the stator current times the fraction of full voltage in use. More exactly,
for a Kraken X60:

```text
supply amps = (stator × 0.0197 × motor speed in rad/s + stator² × 0.025) / 12
```

- **Arm:** 40 A of stator current at its top speed (50 motor rps) draws about **24 A**, so a 40 A
  supply limit is plenty.
- **Flywheel:** 82 A of stator current at 60 rps draws about **65 A per motor**, so a 40 A supply limit
  would slow its recovery.

Then add up everything that runs at the same time. If the robot browns out, check the battery and
wiring first, then lower the least important mechanisms.

If you leave these settings alone, Phoenix uses 120 A stator and 70 A supply, dropping to 40 A supply
after 1 second of limiting.

## Tune on the robot

Calculated gains are a starting point. Friction, flex and sensor delay decide the final values.

**Before you start:** set a current limit just above kG + kS (about 25–30 A for the example arm), keep
clear of the mechanism, and have someone ready to disable. Raise the limit once the motion looks right.

### In this repo

- Each mechanism's setpoint and gains are tunables under `/Tunables/<Mechanism>/`, such as
  `/Tunables/Turret/kP`. Run `/Tunables/Commands/<Mechanism>/Tune` to drive to the setpoint and apply gain edits
  live.
- **Setpoints are in radians or rad/s, but gains are per rotation.** A setpoint of 0.1 rotations is
  0.628.
- Tuned gains persist across reboots. Copy the final values into the mechanism's `Slot0` in
  [`MechanismConstants`](../src/main/java/first/robot/mechanism/MechanismConstants.java) so the code
  matches the robot.
- Current limits live in the same file. Its `config(...)` helper sets the stator limit and the peak
  torque current from one number; the lower of the two always wins.
- An angle or position mechanism follows a motion profile if its configuration sets a Motion Magic cruise
  velocity and acceleration, as `turretConfig()` and `intakePivotConfig()` do. The gains depend on it, so
  tune them again if you add or remove a profile.
- **kA has no effect** without a profile, and neither does kV on the mechanisms that go to an angle. kA is
  still useful for calculating kP and kD.
- The swerve modules currently use voltage control. The drive gains are per **wheel** rotation, unlike
  CTRE's generated swerve project, where they are [per motor rotation][gain-size].

### Flywheel (velocity)

1. Set kP very low and the setpoint to about 10% of top speed. Adjust kS until it reaches the setpoint.
2. Set the setpoint to about 80% of top speed. If it falls short, add kV.
3. Repeat steps 1 and 2 until the gains stop changing.
4. Raise kP until the speed oscillates, then back off to just below that.

kP is what [drives recovery after a shot][recovery]. Always give it some: with feedforward alone, the
wheel can [run away to free speed][runaway].

### Swerve drive (velocity)

Set kS to the current just before the wheels move, leave kV at 0, then [raise kP][kv-zero] as for a
flywheel.

### Turret or swerve steer (position)

1. Find kS: raise the current until the mechanism just moves, then back off slightly.
2. Set a small move, about 0.1 rotations. Raise kP until it clearly overshoots.
3. Raise kD until the overshoot stops.
4. Repeat steps 2 and 3 until more kD makes it shake. Then lower kD until the shaking stops, and lower
   kP until any overshoot is gone.
5. Check larger moves too.

> **kS needs a setting here.** Without a motion profile, Phoenix ignores kS in position control unless
> `StaticFeedforwardSign` is `UseClosedLoopSign`, as in `hoodConfig()`. Keep kS a little below the
> measured value when you use it, or the motor can chatter around the setpoint.

### Arm or elevator (position)

1. Find the current just before the mechanism moves **up**, and just before it moves **down**. Hold an
   arm horizontal for this.
2. [kG is the average of the two, and kS is half the difference][kg-ks]. For example, 24.5 A and 17.5 A
   give kG = 21 A and kS = 3.5 A.
3. If kG is far from the calculated value, check the mass, gear ratio and units before going on.
4. Tune kP and kD as for a turret.

Arms need `GravityType` set to `Arm_Cosine`, with 0 at horizontal. If the mechanism's zero is somewhere
else, use `GravityArmPositionOffset`.

### Motion Magic or another profile

Find kA before kP and kD. Apply a constant current, measure the acceleration, then:

```text
kA = (current − kS − gravity current) / acceleration
```

The measured value includes things a calculation misses. The motor's own rotor, for example, adds
roughly 15–25% to the inertia of the example arm.

## Example gains

For a sense of scale only. Gains depend on gearing, inertia and units, so don't copy them.

| Mechanism | kG (A) | kS (A) | kV (A/rps) | kP | kD (A/rps) | Source |
| --- | --- | --- | --- | --- | --- | --- |
| Swerve drive | | 8 | 0 | 60 A/rps | | [CTRE post][example-gains] |
| Swerve steer | | | 0 | up to 3000+ A/rot | required | [CTRE post][example-gains] |
| Flywheel, 1:1 | | 2.6 | 0.15 | 16 A/rps | | [CTRE guide][ctre-guide], simulated |
| Turret, 20:1 | | 1.25 | | 1650 A/rot | 60 | [CTRE guide][ctre-guide], simulated |
| Arm, 35:1 | 21 | 3.5 | | 3700 A/rot | 300 | [CTRE guide][ctre-guide], simulated |

## Troubleshooting

| Symptom | Likely cause |
| --- | --- |
| Barely moves, or very slow | Gains carried over from voltage control, or a current limit that is too low |
| Speeds past the target and keeps accelerating | kP is 0 or far too low |
| Overshoots a position | kD too low, or kP too high for the current limit |
| Shakes or buzzes | kP or kD too high, or kS above the real friction |
| Stops just short of the target | kS or kG too low, or kS being ignored (see the note under turrets) |
| Flywheel recovers slowly after a shot | kP too low, stator or supply limit too low, or running too close to free speed |
| Gains are off by a factor of the gear ratio | Motor rotations mixed with mechanism rotations |

One team's shooter ran [worse than with voltage control][starved] until they raised its 40 A limits.

## Sources

The tuning steps come from CTRE's guide and from Chief Delphi posts, many of them by CTRE's Benjamin
Hall. The formulas for gains and limits are standard physics, and the worked examples were calculated
for this guide rather than measured on a robot. CTRE's guide has no elevator section, so the elevator
steps combine Hall's kG and kS method with the turret steps.

- [CTRE: Manually Tuning PID with TorqueCurrentFOC][ctre-guide]
- [CTRE: Improving Performance with Current Limits][current-limits]
- [Chief Delphi: Tuning Feedforwards with TorqueCurrentFOC and SysId][kv-zero]
- [Chief Delphi: How do you do Motion Control][kd-required]
- [Chief Delphi: Tuning TorqueFOC drive on CTRE Swerve][runaway]
- [Chief Delphi: 694 Shooter tuning trouble][recovery]

Kraken X60 constants are from WPILib's `DCMotor.getKrakenX60Foc` (9.362 Nm and 476.1 A at stall,
5785 rpm free speed).

[coast]: https://www.chiefdelphi.com/t/advantagekit-2026-replay-refined/509227/24
[kv-zero]: https://www.chiefdelphi.com/t/tuning-feedforwards-with-ctre-foc-torquecurrentfoc-and-sysid/509435/2
[no-sysid]: https://www.chiefdelphi.com/t/tuning-feedforwards-with-ctre-foc-torquecurrentfoc-and-sysid/509435/4
[kd-required]: https://www.chiefdelphi.com/t/how-do-you-do-motion-control/501447/30
[gain-size]: https://www.chiefdelphi.com/t/help-pid-tuning-for-too-long/513692/11
[recovery]: https://www.chiefdelphi.com/t/694-shooter-tuning-trouble/517020/6
[starved]: https://www.chiefdelphi.com/t/694-shooter-tuning-trouble/517020/4
[runaway]: https://www.chiefdelphi.com/t/tuning-torquefoc-drive-on-ctre-swerve-using-velocity-gains/507900/7
[kg-ks]: https://www.chiefdelphi.com/t/is-this-really-how-we-tune-pids/496054/13
[example-gains]: https://www.chiefdelphi.com/t/torquecurrentfoc-vs-voltage-causing-drivebase-rotation/521553/2
[ctre-guide]: https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/manual-pid-tuning.html
[current-limits]: https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/talonfx/improving-performance-with-current-limits.html
