package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.FunctionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.StartEndCommand;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.commands.DrivetrainController;
import org.firstinspires.ftc.teamcode.commands.IntakeTransfer;
import org.firstinspires.ftc.teamcode.commands.SpoolShoot;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Depollinator;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Indicator;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.utilities.BothLaneAim;
import org.firstinspires.ftc.teamcode.utilities.FieldConstants;
import org.firstinspires.ftc.teamcode.utilities.HeadingLock;
import org.firstinspires.ftc.teamcode.utilities.ShooterTuning;
import org.firstinspires.ftc.teamcode.utilities.ShotSolver;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class TeleOpBindings {
    private final GamepadEx driver1;
    private final boolean red;
    private final Drivetrain drivetrain;
    private final Intake intake;
    private final Depollinator depollinator;
    private final Transfer transfer;
    private final Shooter shooter;
    private final Blocker blocker;
    private final Indicator shootLight;

    // DRIVER 1
    // Intake
    private final GamepadButton intakeIn;
    private final GamepadButton intakeOut;

    // Transfer
    private final GamepadButton transferSideIn;
    private final GamepadButton transferSideOut;
    private final GamepadButton transferForward;
    private final GamepadButton transferToggle;

    // Combined
    private final Trigger combinedIn;
    private final Trigger combinedOut;

    // depollinate
    private final GamepadButton depollinateToggle;

    // shooter
    private final Trigger shooterForward;
    private final GamepadButton cycleBlockers;
    private final GamepadButton D1headingLockToggle; // right stick button: same toggle as driver 2 B

    // DRIVER 2
    private final GamepadButton headingLockToggle; // B: turn the shooter onto the hive (driver 1 right stick overrides)
    private final GamepadButton zeroLeft;          // DPAD_LEFT: re-zero odometry on the zeroing tile on the drivers' LEFT
    private final GamepadButton zeroRight;         // DPAD_RIGHT: re-zero odometry on the zeroing tile on the drivers' RIGHT
    private final GamepadButton spoolModeToggle;   // DPAD_UP: driver 1 RT = SpoolShoot (auto-feed) / spin up the flywheel only
    private final GamepadButton preSpinToggle;     // DPAD_DOWN: idle the flywheel at PRESPIN_FRACTION of the shot RPM while not shooting
    private final Trigger autoRpmToggle;           // LT: auto RPM from distance to the hive / fixed ShooterTuning.FIXED_RPM

    // Intake: right stick forward = in, back = out
    private final Trigger D2intakeIn;
    private final Trigger D2intakeOut;

    // Transfer
    private final Trigger D2transferSideIn;          // RT
    private final GamepadButton D2transferSideOut;   // RB
    private final GamepadButton D2transferForward;   // Y
    private final GamepadButton D2transferToggle;    // X

    // Shooter
    private final GamepadButton D2cycleBlockers;     // LB

    // MISC
    private static final double STICK_DEADBAND = 0.3;
    private static final double SIDE_SWITCH_BUFFER_IN = 3.0;   // stops the target flickering while on the pivot line
    private final ShotSolver solver = new ShotSolver();
    private boolean autoRpm = true;
    private boolean preSpin = false;  // off at START; gp2 dpad down turns it on (idles at a fraction of the shot RPM)
    private boolean preSpinRunning = false;
    private boolean scoringCellUp;
    private ShotSolver.Solution lastSolution;
    private boolean spoolMode = true;
    private SpoolShoot spool;
    private String lastZero = "none";
    private final HeadingLock headingLock = new HeadingLock();
    private boolean lockOn = false;   // starts off every init

    public TeleOpBindings(boolean red, GamepadEx driver1, GamepadEx driver2, Drivetrain drivetrain, Intake intake, Depollinator depollinator, Transfer transfer, Shooter shooter, Blocker blocker, Indicator shootLight) {
        this.driver1 = driver1;
        this.red = red;
        solver.ensureTables();   // build the model tables during init, not mid-match
        this.drivetrain = drivetrain;
        scoringCellUp = drivetrain.getFollower().pose().y() > FieldConstants.HIVE_PIVOT_Y_IN;
        this.intake = intake;
        this.depollinator = depollinator;
        this.transfer = transfer;
        this.shooter = shooter;
        this.blocker = blocker;
        this.shootLight = shootLight;
        shootLight.set(Indicator.LightState.OFF);

        // DRIVER 1
        // intake
        intakeIn = new GamepadButton(driver1, GamepadKeys.Button.X);
        intakeOut = new GamepadButton(driver1, GamepadKeys.Button.Y);

        // transfer
        transferSideIn = new GamepadButton(driver1, GamepadKeys.Button.DPAD_UP);
        transferSideOut = new GamepadButton(driver1, GamepadKeys.Button.DPAD_DOWN);
        transferForward = new GamepadButton(driver1, GamepadKeys.Button.RIGHT_BUMPER);
        transferToggle = new GamepadButton(driver1, GamepadKeys.Button.A);

        // Combined
        // Disabled during a SpoolShoot: they need the transfer and would cancel the shot
        combinedIn = new Trigger(() -> driver1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.1
                && !spoolShootingNow());
        combinedOut = new Trigger(() -> driver1.getButton(GamepadKeys.Button.LEFT_BUMPER)
                && !spoolShootingNow());

        // depollinate
        depollinateToggle = new GamepadButton(driver1, GamepadKeys.Button.B);

        // shooter
        shooterForward = new Trigger(() -> driver1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.1);
        cycleBlockers = new GamepadButton(driver1, GamepadKeys.Button.DPAD_LEFT);
        D1headingLockToggle = new GamepadButton(driver1, GamepadKeys.Button.RIGHT_STICK_BUTTON);

        // DRIVER 2
        headingLockToggle = new GamepadButton(driver2, GamepadKeys.Button.B);
        zeroLeft = new GamepadButton(driver2, GamepadKeys.Button.DPAD_LEFT);
        zeroRight = new GamepadButton(driver2, GamepadKeys.Button.DPAD_RIGHT);
        spoolModeToggle = new GamepadButton(driver2, GamepadKeys.Button.DPAD_UP);
        preSpinToggle = new GamepadButton(driver2, GamepadKeys.Button.DPAD_DOWN);
        autoRpmToggle = new Trigger(() -> driver2.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.5);

        // intake: GamepadEx.getRightY() is already -right_stick_y, so stick forward = +
        D2intakeIn = new Trigger(() -> driver2.getRightY() > STICK_DEADBAND);
        D2intakeOut = new Trigger(() -> driver2.getRightY() < -STICK_DEADBAND);

        // transfer
        D2transferSideIn = new Trigger(() -> driver2.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.1);
        D2transferSideOut = new GamepadButton(driver2, GamepadKeys.Button.RIGHT_BUMPER);
        D2transferForward = new GamepadButton(driver2, GamepadKeys.Button.Y);
        D2transferToggle = new GamepadButton(driver2, GamepadKeys.Button.X);

        // shooter
        D2cycleBlockers = new GamepadButton(driver2, GamepadKeys.Button.LEFT_BUMPER);
    }

    /** True while driver 1 holds RT in SpoolShoot mode. */
    private boolean spoolShootingNow() {
        return spoolMode && driver1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.1;
    }

    /**
     * RPM to shoot at right now: from the pose (auto) or the fixed value. Both lanes fire together and the solver
     * gives both balls the same RPM, with the aim calculated so both fit through the opening (BothLaneAim).
     */
    public double targetRpm() {
        lastSolution = solveFromHere();
        return autoRpm ? lastSolution.rpm : ShooterTuning.FIXED_RPM;
    }

    /**
     * Solves for the cell on the robot's side of the pivot: an up cell opens away from the pivot, so it is the only
     * one that can be scored from here. Assumes the hive is tipped that way; the drivers have to check.
     */
    private ShotSolver.Solution solveFromHere() {
        Pose pose = drivetrain.getFollower().pose();
        // Robot center, not the shaft: the shaft moves as the robot turns, so heading lock could flip its own target
        double pastPivot = pose.y() - FieldConstants.HIVE_PIVOT_Y_IN;
        if (Math.abs(pastPivot) > SIDE_SWITCH_BUFFER_IN) {
            scoringCellUp = pastPivot > 0;
        }
        return solver.solveBothLanes(pose, red, scoringCellUp);
    }

    /** Calculated aim for the current pose and cell (cached by the solver); its clearance is NaN when no aim fits. */
    private BothLaneAim.Aim currentAim() {
        return solver.bothLaneAim(drivetrain.getFollower().pose(), red, scoringCellUp);
    }

    /** Pre-spin idle: ShooterTuning.PRESPIN_FRACTION of the live shot RPM (follows the robot's distance). */
    private double preSpinRpm() {
        return ShooterTuning.PRESPIN_FRACTION * targetRpm();
    }

    /** Run the selected lane's side transfer motor (-1 = in, 1 = out) while held. */
    private StartEndCommand transferSide(double power) {
        return new StartEndCommand(
                () -> {
                    if (transfer.isNectar()) {
                        transfer.setNectarMotor(power);
                    } else {
                        transfer.setPollenMotor(power);
                    }
                },
                () -> transfer.setTransferMotors(0));
    }

    public void controlMap() {
        // DRIVER 1
        // intake
        intakeIn.whileActiveContinuous(new StartEndCommand(
                () -> intake.intake(1),
                () -> intake.intake(0)
        ));
        intakeOut.whileActiveContinuous(new StartEndCommand(
                () -> intake.intake(-1),
                () -> intake.intake(0)
        ));

        // Transfer
        transferSideIn.whileActiveContinuous(transferSide(-1));
        transferSideOut.whileActiveContinuous(transferSide(1));
        transferForward.whileActiveContinuous(new StartEndCommand(
                () -> transfer.setTransferMotors(-1),
                () -> transfer.setTransferMotors(0)
        ));
        transferToggle.whileActiveOnce(new InstantCommand(transfer::toggleTransferServo));

        // combined
        combinedIn.whileActiveContinuous(new IntakeTransfer(intake, transfer, -1));
        combinedOut.whileActiveContinuous(new IntakeTransfer(intake, transfer, 1));

        // depollinate
        depollinateToggle.whileActiveOnce(new InstantCommand(depollinator::toggleDepollinate));

        // shooter: driver 2 dpad up picks what RT does. Spool mode opens both blockers and feeds BOTH lanes at once
        // once the RPM is in tolerance (one pull empties the robot); spin-only mode just holds the RPM and driver 1
        // feeds by hand (RB / blockers). Switching mode while RT is held swaps commands right away.
        // With pre-spin on, releasing RT leaves the flywheel running (keeps the integral) and drops to the idle.
        spool = new SpoolShoot(shooter, blocker, transfer, this::targetRpm, () -> true, () -> preSpin);
        Trigger spoolShooting = new Trigger(this::spoolShootingNow);
        spoolShooting.whileActiveContinuous(spool);
        // Run the intake forward during a SpoolShoot (driver 1 can't use LT/LB then: they'd take the transfer
        // from SpoolShoot). Its own command, so spool stays scheduled and its locked lane stays readable.
        // Sets the power every loop, so releasing driver 1 X/Y mid-shot (which sets the intake to 0) can't stop it.
        spoolShooting.whileActiveContinuous(new FunctionalCommand(
                () -> intake.intake(1),
                () -> intake.intake(1),
                interrupted -> intake.intake(0),
                () -> false,
                intake
        ));
        new Trigger(() -> shooterForward.get() && !spoolMode).whileActiveContinuous(new FunctionalCommand(
                () -> {},
                () -> shooter.setVelocity(targetRpm()),
                interrupted -> {
                    if (!preSpin) {
                        shooter.set(0);   // with pre-spin on, the default command takes over next loop
                    }
                },
                () -> false,
                shooter
        ));
        cycleBlockers.whileActiveOnce(new InstantCommand(blocker::toggleBlockers));

        // DRIVER 2
        // Same actions as driver 1's buttons, so either driver can run the intake / transfer / blockers
        D2intakeIn.whileActiveContinuous(new StartEndCommand(
                () -> intake.intake(1),
                () -> intake.intake(0)
        ));
        D2intakeOut.whileActiveContinuous(new StartEndCommand(
                () -> intake.intake(-1),
                () -> intake.intake(0)
        ));
        D2transferSideIn.whileActiveContinuous(transferSide(-1));
        D2transferSideOut.whileActiveContinuous(transferSide(1));
        D2transferForward.whileActiveContinuous(new StartEndCommand(
                () -> transfer.setTransferMotors(-1),
                () -> transfer.setTransferMotors(0)
        ));
        D2transferToggle.whileActiveOnce(new InstantCommand(transfer::toggleTransferServo));
        D2cycleBlockers.whileActiveOnce(new InstantCommand(blocker::toggleBlockers));

        autoRpmToggle.whenActive(new InstantCommand(() -> autoRpm = !autoRpm));
        preSpinToggle.whenPressed(new InstantCommand(() -> preSpin = !preSpin));
        spoolModeToggle.whenPressed(new InstantCommand(() -> spoolMode = !spoolMode));
        headingLockToggle.whenPressed(new InstantCommand(this::toggleHeadingLock));
        D1headingLockToggle.whenPressed(new InstantCommand(this::toggleHeadingLock));
        // Re-zero: robot on the 2nd tile from the end wall, back bumper on the alliance-wall tile edge, side bumper
        // on the seam toward that end wall; intake facing the same way as the drivers, shooter at the drivers.
        zeroLeft.whenPressed(new InstantCommand(() -> {
            drivetrain.getFollower().setPose(FieldConstants.leftZeroPose(red));
            lastZero = "left";
        }));
        zeroRight.whenPressed(new InstantCommand(() -> {
            drivetrain.getFollower().setPose(FieldConstants.rightZeroPose(red));
            lastZero = "right";
        }));

        // Pre-spin runs whenever no shooting command holds the shooter: it idles at PRESPIN_FRACTION of the live shot
        // RPM. The integral bias is HELD at idle (not learned: a correction learned at half speed would be wrong at
        // shot speed) and never reset, so each dump starts with the bias the last dump ended on. Driver 1 RT takes
        // over; on release the flywheel drops back to the idle. Commands only run after START.
        shooter.setDefaultCommand(new RunCommand(() -> {
            if (preSpin) {
                shooter.setVelocityHoldIntegral(preSpinRpm());
                preSpinRunning = true;
            } else if (preSpinRunning) {
                shooter.set(0);
                preSpinRunning = false;
            }
        }, shooter));
    }

    /**
     * shootLight: red = not in position (not facing the hive, or no shot from here: too close, too far, wrong side, or
     * an angle where the calculated aim expects a ball to clip the opening's edge by more than 1 in),
     * yellow = in position but the flywheel isn't at the shot RPM, green = in position and at speed.
     * It can't tell whether the hive is really tipped toward the robot.
     */
    public void updateShootLight() {
        double rpm = targetRpm();   // also refreshes lastSolution
        boolean facingHive = Math.abs(lastSolution.bearingErrorDeg) <= ShooterTuning.SHOOT_LIGHT_AIM_DEG;
        boolean canReach = lastSolution.status != ShotSolver.Status.TOO_CLOSE
                && lastSolution.status != ShotSolver.Status.TOO_FAR
                && lastSolution.status != ShotSolver.Status.WRONG_SIDE
                && !(ShooterTuning.CALCULATED_AIM && Double.isNaN(currentAim().clearanceIn));
        if (!facingHive || !canReach) {
            shootLight.set(Indicator.LightState.RED);
        } else if (SpoolShoot.atSpeed(shooter.getRPM(), rpm)) {
            shootLight.set(Indicator.LightState.GREEN);
        } else {
            shootLight.set(Indicator.LightState.YELLOW);
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        double rpm = targetRpm();
        telemetry.addData("Shot RPM (gp2 LT)", "%.0f (%s)", rpm, autoRpm ? "auto" : "fixed");
        telemetry.addData("Pre-spin (gp2 dpad down)", preSpin ? "ON" : "off");
        telemetry.addData("Heading lock (gp1 RS / gp2 B)", lockOn ? "ON" : "off");
        telemetry.addData("RT mode (gp2 dpad up)", spoolMode ? "SpoolShoot (auto-feed)" : "spin up only");
        telemetry.addData("Last re-zero (gp2 dpad L/R)", lastZero);
        telemetry.addData("Target cell (robot side)", scoringCellUp ? "scoring" : "audience");
        telemetry.addData("Hive", "%.1f in, %s, aim err %.1f deg",
                lastSolution.distanceIn, lastSolution.status, lastSolution.bearingErrorDeg);
        if (ShooterTuning.CALCULATED_AIM) {
            BothLaneAim.Aim aim = currentAim();
            if (Double.isNaN(aim.clearanceIn)) {
                telemetry.addData("Calculated aim", "NO SHOT from here (a ball would clip the edge)");
            } else {
                telemetry.addData("Calculated aim", "turn %+.1f deg, distance %+.1f in, clearance %.1f in",
                        aim.offsetDeg, aim.trimIn, aim.clearanceIn);
            }
        }
    }

    private void toggleHeadingLock() {
        lockOn = !lockOn;
        headingLock.reset();
    }

    /** Rotation for the drivetrain: heading lock when on, unless driver 1 is using the right stick. */
    private double turnCommand() {
        double stick = -driver1.getRightX();
        if (!lockOn || Math.abs(stick) > HeadingLock.STICK_OVERRIDE) {
            headingLock.reset();
            return stick;
        }
        // Fresh pose (this loop's odometry update already ran); aim is calculated for both lanes firing
        double bearing = solveFromHere().bearingErrorDeg;
        return headingLock.turn(bearing, drivetrain.getFollower().velocity().omega);
    }

    public void configureDefaultCommands(double headingOffset) {
        drivetrain.setDefaultCommand(new DrivetrainController(
                drivetrain,
                () -> driver1.getLeftY(),    // GamepadEx already returns -left_stick_y (up = +), do not negate again
                () -> -driver1.getLeftX(),   // Pedro strafe + = robot LEFT; stick right is +x, so negate
                this::turnCommand,
                headingOffset
        ));
    }
}
