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
import org.firstinspires.ftc.teamcode.subsystems.Depollinator;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.utilities.FieldConstants;
import org.firstinspires.ftc.teamcode.utilities.ShotSolver;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class TeleOpBindings {
    // constants
    private static final int SHOOTER_DESIRED_RPM = 3100;   // used when auto-RPM is off

    private final GamepadEx driver1;
    private final boolean red;
    private final Drivetrain drivetrain;
    private final Intake intake;
    private final Depollinator depollinator;
    private final Transfer transfer;
    private final Shooter shooter;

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
    private final GamepadButton combinedOut;

    // depollinate
    private final GamepadButton depollinateToggle;

    // shooter
    private final Trigger shooterForward;
    private final GamepadButton cycleBlockers;

    // DRIVER 2
    private final GamepadButton autoRpmToggle;   // A: auto RPM from distance to the hive / fixed SHOOTER_DESIRED_RPM
    private final GamepadButton upCellToggle;    // X: which cell is up (starts in the match-start state)
    private final GamepadButton preSpinToggle;   // Y: keep the flywheel at the target RPM while not shooting

    private final ShotSolver solver = new ShotSolver();
    private boolean autoRpm = true;
    // Pre-spin starts OFF every time TeleOp is initialized; only driver 2 turns it on after START.
    private boolean preSpin = false;
    private boolean preSpinRunning = false;
    private boolean scoringCellUp;
    private ShotSolver.Solution lastSolution;

    public TeleOpBindings(boolean red, GamepadEx driver1, GamepadEx driver2, Drivetrain drivetrain, Intake intake, Depollinator depollinator, Transfer transfer, Shooter shooter) {
        this.driver1 = driver1;
        this.red = red;
        this.scoringCellUp = FieldConstants.startScoringCellUp(red);
        solver.ensureTables();   // build the model tables during init, not mid-match
        this.drivetrain = drivetrain;
        this.intake = intake;
        this.depollinator = depollinator;
        this.transfer = transfer;
        this.shooter = shooter;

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
        combinedIn = new Trigger(() -> driver1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.1);
        combinedOut = new GamepadButton(driver1, GamepadKeys.Button.LEFT_BUMPER);

        // depollinate
        depollinateToggle = new GamepadButton(driver1, GamepadKeys.Button.B);

        // shooter
        shooterForward = new Trigger(() -> driver1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.1);
        cycleBlockers = new GamepadButton(driver1, GamepadKeys.Button.DPAD_LEFT);

        // DRIVER 2
        autoRpmToggle = new GamepadButton(driver2, GamepadKeys.Button.A);
        upCellToggle = new GamepadButton(driver2, GamepadKeys.Button.X);
        preSpinToggle = new GamepadButton(driver2, GamepadKeys.Button.Y);
    }

    /** RPM to shoot at right now: from the pose (auto) or the fixed value. Lane follows the transfer selection. */
    public double targetRpm() {
        lastSolution = solver.solve(drivetrain.getFollower().pose(), red, scoringCellUp, transfer.isNectar());
        return autoRpm ? lastSolution.rpm : SHOOTER_DESIRED_RPM;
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

        // shooter
        shooterForward.whileActiveContinuous(new FunctionalCommand(
                () -> {},
                () -> shooter.setVelocity(targetRpm()),
                interrupted -> shooter.set(0),
                () -> false,
                shooter
        ));
        cycleBlockers.whileActiveOnce(new InstantCommand(shooter::toggleBlockers));

        // DRIVER 2
        autoRpmToggle.whenPressed(new InstantCommand(() -> autoRpm = !autoRpm));
        upCellToggle.whenPressed(new InstantCommand(() -> scoringCellUp = !scoringCellUp));
        preSpinToggle.whenPressed(new InstantCommand(() -> preSpin = !preSpin));

        // Pre-spin runs whenever no shooting command holds the shooter (driver 1 RT still takes over, and
        // on release the flywheel goes straight back to pre-spin speed). Commands only run after START,
        // and preSpin starts false, so the flywheel never spins during init.
        shooter.setDefaultCommand(new RunCommand(() -> {
            if (preSpin) {
                shooter.setVelocity(targetRpm());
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
