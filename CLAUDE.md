# Rules for Claude in this repo

- Never add tests (unit tests, test dependencies): this is FTC robot code. The sample and testing opmodes in
  `utilities/testingOpModes/` are not tests in this sense; keep them, they are useful for debugging.
- Never commit, push, or create branches. Leave all changes in the working tree; the user commits.
- Keep guides, checklists, test-day plans and similar notes LOCAL: write them under `tools/` (as `.md`) or `local/`,
  both gitignored. Never `git add` them, never add them to a tracked file, and never put them anywhere tracked.
  If one shows up in `git status` as untracked outside those folders, tell the user instead of staging it.

## Field coordinates: real inches vs. 144-in system

`TeamCode/.../utilities/FieldConstants.java` is in **real inches** (user's choice, 2026-12-08), measured in the official
field CAD from the audience-side RED tile corner. The tiled field is 140.2 in (6 tiles x 23.367 in), not 144.
Pedro x = CAD X (along audience wall, + toward blue), Pedro y = CAD Z (+ away from audience), height = CAD Y.

If the user asks to switch to the 144-based system: multiply every field x/y position (including `ZERO_SEAM_Y_IN`) in
FieldConstants by 144 / 140.2 = 1.027104. Do NOT scale heights (CELL_TARGET_HEIGHT_IN, HIVE_PIVOT_HEIGHT_IN) or
robot dimensions (ROBOT_*_TO_CENTER_IN, ShooterTuning shaft offsets). To switch back, divide instead.
Warn the user: odometry measures real inches, so the 144 system puts the hive about 2 in off from where the robot
measures it.

Raw CAD measurements (real inches, from that tile corner), for redoing this from scratch:
- Pivot axle center: height 43.95, y 70.10 (center distance to the axle face).
- Red up cell (audience side, match-start tilt), bottom-left corner fillet of the opening:
  center distance deltas X 48.3594, Y(height) 62.9799, Z 36.3615 (= foot of perpendicular onto the fillet axis);
  minimum distance deltas X 47.7961, Y 53.6024, Z 50.9095 (nearest point on the fillet face).
- Opening fillet centers: bottom corners 18.000 apart along X; bottom -> shoulder 6.25 in-plane
  (Y 5.4127, Z 3.125); bottom -> apex X 9, Y 10.392, Z 6.0. Opening plane is 60 deg from horizontal, its normal
  points 30 deg above horizontal away from the pivot; fillet radius about 1.0 in.
- Derived up-cell opening centroid: red x 57.36, y 53.69, height 58.42. Blue assumed = red rotated 180 deg about
  field center: x 82.84, y 86.51 (not measured).

- The team's field walls are NOT standard (differ from CAD and the manual). Never reference walls for positions;
  the robot is always aligned by its bumpers to tile edges (the straight edge, ignoring the interlocking tabs).

## Robot geometry

- Frame footprint is exactly 404 x 404 mm (15.906 in square), not counting the intake that sticks out the front.
  The Pedro robot center is taken as the center of that square (202 mm = 7.953 in to each face).
- **Directions on the robot:** the intake is the FRONT. Left/right always mean as seen facing the intake direction
  (standing behind the robot looking forward). Robot +x = front, +y = left in code.
- The shooter fires out the back. Flywheel shaft is 166.56 mm (6.56 in) behind center,
  292 mm above the floor. Pinpoint offsets in Constants.java: xoffset +6.83 (spin-test value; CAD said 7.70),
  yoffset -5.70.
- Flywheel shaft assembly weighs 0.786 kg (CAD, 2026-12-24) with the new flywheel weight, which is more balanced along
  the shaft; it was 0.504 kg with the old one. Inertia not measured (the CAD parts are unconstrained, so its inertia and
  center of gravity are meaningless); the old assembly's rough estimate was 1.5e-4 to 3.3e-4 kg m^2, the new one is
  probably higher. Shooter gains and ShooterTuning.K were tuned with the old weight.
- Shooter velocity loop (SolversLib MotorEx): power = (PID(error in ticks/s) + ks + kv * target ticks/s) /
  achievable max ticks/s (about 2800 for a 6000 RPM goBILDA). Motor.setBuffer defaults to 0.9, which makes the
  loop target 90% of the setpoint; Shooter sets it to 1.0.
  SolversLib's ki is useless here (integral sum clamped to +-1 tick*s), so Shooter passes ki = 0 to the library and
  runs its own integral as a setpoint bias (Shooter.ki, I_ZONE_RPM, I_MAX_RPM) to hold speed during rapid fire.
- Flywheels (robot CAD 2026-12-08): each 32 mm wide; outer faces 100 mm either side of center (measured 102 mm in
  from a 404 mm side face, outer faces 200 mm apart) -> wheel centers at +/-84 mm, 168 mm apart. The nectar lane is on
  the robot's LEFT, pollen on the RIGHT (ShooterTuning.NECTAR_LANE_LEFT_IN / POLLEN_LANE_LEFT_IN).

## Known open issue: slow shots (parked 2026-12-09, user's call; reopen only if the user brings it up)

Floor-shot tests (20 deg hood, landings measured from the flywheel shaft) show two groups of shots. Most are "fast"
(k about 0.45; the shared ShooterTuning.K is fit to these). At 3500 RPM and above, about 30-50% come out about 15% slower
(k about 0.385-0.406) and land about 20 in short. At 2500 RPM every shot was fast.
Data (inches): pollen 3500: 88 71 62 62 88 87 82 62 82 81; nectar 3500: 60 80 86 78 62 78 67 67 67 78;
pollen 2500: 46 46 45 44 44 45 46 40 43 (a later session at 2500 spread 31-53 at feed power 1.0 / 0.6 / 0.4);
nectar 2500: 46 48 46 49 51 51 46 46 59; pollen 4000: 77.5 or 99.75 (bimodal).
Ruled out: flywheel slipping on its shaft (user checked); feed power (SpoolShoot.FEED_POWER 1.0/0.6/0.4, no change);
ceiling hits (short shots also happen at 3500, below the ceiling).
User's suspicion: bad batteries. Weak recovery after a shot means back-to-back balls arrive at a sagged RPM.
Not yet tested: on a good full battery, one ball per trigger pull, waiting for full RPM each time, with the K Fit feed
line's start RPM and battery voltage recorded. If slow shots vanish: battery or recovery (raise the feed threshold by
lowering SpoolShoot.RPM_TOLERANCE_LOW). If not: mechanical (ball-to-wheel contact, wheel grip, ball wear).

## Autos: alliance handling and converting Pedro visualizer code

Every auto is written ONCE in RED coordinates, exactly as the Pedro visualizer gives them (degrees); the user makes
all autos for the red side (decided 2026-12-09). Auto numbers are on the visualizer's 144-in field and work as-is
on the robot: NEVER rescale them to 140.2 or otherwise alter them. Each auto runs on either alliance: blue = red
rotated 180 deg about the 144-in field center: x -> 144 - x, y -> 144 - y, heading + 180
(`utilities/AlliancePoses.forAlliance(x, y, h, red)`, which flips on `AlliancePoses.PEDRO_FIELD_WIDTH_IN` = 144).
The 5-argument overload takes a field width; only `FieldConstants.startPose` (teleop default pose) uses it, with the
real 140.2-in `FieldConstants.FIELD_WIDTH_IN`. The field is rotationally symmetric, NOT mirrored;
never use x -> W - x alone.
Teleop field-centric: forward = `driver1.getLeftY()` (SolversLib GamepadEx ALREADY returns -left_stick_y, so up = +;
never negate it again), strafe = `-driver1.getLeftX()` (Pedro strafe + = robot left), turn = `-driver1.getRightX()`.
Heading offset: red 0, blue PI. Both alliances start with the intake pointing away from their own drivers, so blue
drivers face field -x (start heading 180). Fixed 2026-12-10: before that, forward and strafe were BOTH negated,
which is a 180 deg rotation, so offset 0 on blue looked right and PI looked reversed (the 2026-12-09 test).
If the user ever hands over a BLUE-side export, flip its numbers to red once (x -> 144 - x, y -> 144 - y,
heading - 180) before pasting them in; nothing else about the numbers changes.

Each auto is three files in `TeamCode/.../autonomous/`:
- `<Name>Auto.java`: `public abstract class <Name>Auto extends LinearOpMode`, no `@Autonomous`, constructor
  `protected <Name>Auto(boolean red)`, plus `private Pose p(x, y, h) { return AlliancePoses.forAlliance(x, y, h, red); }`.
  Keep autos as separate files (user's choice); no shared auto base class.
- `Red<Name>Auto.java` / `Blue<Name>Auto.java`: `@Autonomous(name = "Red <Name>" / "Blue <Name>", group = "Autonomous")`,
  body is only a constructor calling `super(true)` / `super(false)`.
See `FourBallAuto` / `RedFourBallAuto` / `BlueFourBallAuto` as the reference.

Converting the visualizer's "copy full code" export into that:
1. Package `org.firstinspires.ftc.teamcode.autonomous`; class name `<Name>Auto`, made abstract; drop `@Autonomous`.
2. Imports: add `org.firstinspires.ftc.teamcode.pedroPathing.Constants`, `...utilities.AlliancePoses`,
   `...utilities.PoseStorage`; drop `PoseFactory` and the `Autonomous` import. Keep any static `Paths.*` /
   `Commands.*` imports the paths or routine use.
3. Poses: replace `private final Pose a = poseFactory.of(x, y, h);` with a `private final Pose a;` field and
   `a = p(x, y, h);` inside the constructor, AFTER `this.red = red;`. Copy the numbers verbatim (they are red).
   Do not use field initializers for poses: they run before the constructor body sets `red`.
4. `Constants.create(hardwareMap)` -> `Constants.createFollower(hardwareMap)`.
5. In the `opModeIsActive()` loop, right after `Scheduler.execute();`, add
   `PoseStorage.save(AlliancePoses.autoToField(follower.pose(), red), red);` (real field inches; pass the same converted
   pose to `ShotSolver.solve`)
   (teleop takes it only if it is the same alliance, then clears it), and `telemetry.addData("Alliance", red ? "RED" : "BLUE");`.
6. Path methods (`Paths.line/curve(...)...`) and `autoRoutine()` stay unchanged.
7. Add the Red/Blue subclasses. After a new visualizer export of an existing auto, only the numbers in the
   constructor change.
