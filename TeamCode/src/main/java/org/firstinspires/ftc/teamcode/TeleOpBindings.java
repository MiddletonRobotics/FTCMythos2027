package org.firstinspires.ftc.teamcode;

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
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.utilities.FieldConstants;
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

    // DRIVER 2
    private final GamepadButton autoRpmToggle;   // A: auto RPM from distance to the hive / fixed ShooterTuning.FIXED_RPM
    private final GamepadButton upCellToggle;    // X: which cell is up (starts in the match-start state)
    private final GamepadButton preSpinToggle;   // Y: idle the flywheel at ShooterTuning.PRESPIN_RPM while not shooting
    private final GamepadButton spoolModeToggle; // B: driver 1 RT = SpoolShoot (auto-feed) / spin up the flywheel only
    private final GamepadButton zeroLeft;        // DPAD_LEFT: re-zero odometry on the zeroing tile on the drivers' LEFT
    private final GamepadButton zeroRight;       // DPAD_RIGHT: re-zero odometry on the zeroing tile on the drivers' RIGHT

    // Intake
    private final GamepadButton D2intakeIn;
    private final GamepadButton  D2intakeOut;

    // Transfer
    private final GamepadButton D2transferSideIn;
    private final GamepadButton D2transferSideOut;
    private final GamepadButton D2transferForward;
    private final GamepadButton D2transferToggle;

    // Shooter
    private final Trigger D2shooterForward;
    private final GamepadButton D2cycleBlockers;

    // MISC
    private final ShotSolver solver = new ShotSolver();
    private boolean autoRpm = true;
    private boolean preSpin = false;
    private boolean preSpinRunning = false;
    private boolean scoringCellUp;
    private ShotSolver.Solution lastSolution;
    private boolean spoolMode = true;
    private SpoolShoot spool;
    private String lastZero = "none";

    public TeleOpBindings(boolean red, GamepadEx driver1, GamepadEx driver2, Drivetrain drivetrain, Intake intake, Depollinator depollinator, Transfer transfer, Shooter shooter, Blocker blocker) {
        this.driver1 = driver1;
        this.red = red;
        this.scoringCellUp = FieldConstants.startScoringCellUp(red);
        solver.ensureTables();   // build the model tables during init, not mid-match
        this.drivetrain = drivetrain;
        this.intake = intake;
        this.depollinator = depollinator;
        this.transfer = transfer;
        this.shooter = shooter;
        this.blocker = blocker;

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

        // DRIVER 2
        autoRpmToggle = new GamepadButton(driver2, GamepadKeys.Button.A);
        upCellToggle = new GamepadButton(driver2, GamepadKeys.Button.X);
        preSpinToggle = new GamepadButton(driver2, GamepadKeys.Button.Y);
        spoolModeToggle = new GamepadButton(driver2, GamepadKeys.Button.B);
        zeroLeft = new GamepadButton(driver2, GamepadKeys.Button.DPAD_LEFT);
        zeroRight = new GamepadButton(driver2, GamepadKeys.Button.DPAD_RIGHT);
        shooterForward = new Trigger(driver2, GamepadKeys.Trigger.RIGHT_TRIGGER);
        intakeIn = new GamepadButton(driver2, GamepadKeys.Button.DPAD_UP);

    }

    /** True while driver 1 holds RT in SpoolShoot mode. */
    private boolean spoolShootingNow() {
        return spoolMode && driver1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.1;
    }

    /** RPM to shoot at right now: from the pose (auto) or the fixed value. Lane follows the transfer selection. */
    public double targetRpm() {
        // During a SpoolShoot, use the lane it locked (the color sensor may switch mid-feed)
        boolean nectar = spool != null && spool.isScheduled() ? spool.isLockedNectar() : transfer.isNectar();
        lastSolution = solver.solve(drivetrain.getFollower().pose(), red, scoringCellUp, nectar);
        return autoRpm ? lastSolution.rpm : ShooterTuning.FIXED_RPM;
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
        transferSideIn.whileActiveContinuous(new StartEndCommand(
                () -> {
                    if (transfer.isNectar()) {
                        transfer.setNectarMotor(-1);
                    } else {
                        transfer.setPollenMotor(-1);
                    }
                },
                () -> transfer.setTransferMotors(0)));
        transferSideOut.whileActiveContinuous(new StartEndCommand(
                () -> {
                    if (transfer.isNectar()) {
                        transfer.setNectarMotor(1);
                    } else {
                        transfer.setPollenMotor(1);
                    }
                },
                () -> transfer.setTransferMotors(0)
        ));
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

        // shooter: driver 2 B picks what RT does. Spool mode feeds the selected lane on its own once the RPM is
        // in tolerance; spin-only mode just holds the RPM and driver 1 feeds by hand (RB / blockers).
        // Switching mode while RT is held swaps commands right away.
        spool = new SpoolShoot(shooter, blocker, transfer, this::targetRpm);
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
                interrupted -> shooter.set(0),
                () -> false,
                shooter
        ));
        cycleBlockers.whileActiveOnce(new InstantCommand(blocker::toggleBlockers));

        // DRIVER 2
        autoRpmToggle.whenPressed(new InstantCommand(() -> autoRpm = !autoRpm));
        upCellToggle.whenPressed(new InstantCommand(() -> scoringCellUp = !scoringCellUp));
        preSpinToggle.whenPressed(new InstantCommand(() -> preSpin = !preSpin));
        spoolModeToggle.whenPressed(new InstantCommand(() -> spoolMode = !spoolMode));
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

        // Pre-spin runs whenever no shooting command holds the shooter (driver 1 RT still takes over, and
        // on release the flywheel drops back to ShooterTuning.PRESPIN_RPM). Commands only run after START,
        // and preSpin starts false, so the flywheel never spins during init.
        shooter.setDefaultCommand(new RunCommand(() -> {
            if (preSpin) {
                shooter.setVelocity(ShooterTuning.PRESPIN_RPM);
                preSpinRunning = true;
            } else if (preSpinRunning) {
                shooter.set(0);
                preSpinRunning = false;
            }
        }, shooter));
    }

    public void addTelemetry(Telemetry telemetry) {
        double rpm = targetRpm();
        telemetry.addData("Shot RPM", "%.0f (%s)", rpm, autoRpm ? "auto" : "fixed");
        telemetry.addData("Pre-spin", preSpin ? "ON" : "off");
        telemetry.addData("RT mode (gp2 B)", spoolMode ? "SpoolShoot (auto-feed)" : "spin up only");
        telemetry.addData("Last re-zero (gp2 dpad L/R)", lastZero);
        telemetry.addData("Up cell", scoringCellUp ? "scoring" : "audience");
        telemetry.addData("Hive", "%.1f in, %s, aim err %.1f deg",
                lastSolution.distanceIn, lastSolution.status, lastSolution.bearingErrorDeg);
    }

    public void configureDefaultCommands(double headingOffset) {
        drivetrain.setDefaultCommand(new DrivetrainController(
                drivetrain,
                () -> driver1.getLeftY(),    // GamepadEx already returns -left_stick_y (up = +), do not negate again
                () -> -driver1.getLeftX(),   // Pedro strafe + = robot LEFT; stick right is +x, so negate
                () -> -driver1.getRightX(),
                headingOffset
        ));
    }
}
