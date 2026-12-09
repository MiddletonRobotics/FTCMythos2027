package org.firstinspires.ftc.teamcode.utilities.testingOpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commands.DrivetrainController;
import org.firstinspires.ftc.teamcode.commands.IntakeTransfer;
import org.firstinspires.ftc.teamcode.commands.SpoolShoot;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Indicator;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.utilities.FieldConstants;
import org.firstinspires.ftc.teamcode.utilities.PoseStorage;
import org.firstinspires.ftc.teamcode.utilities.ShotModel;
import org.firstinspires.ftc.teamcode.utilities.ShotSolver;
import org.firstinspires.ftc.teamcode.utilities.ShooterTuning;

import java.util.ArrayDeque;
import java.util.Deque;

/**
 * Drive around the hive and shoot with RPM computed from the robot pose.
 * Gamepad 2 bindings are the ones planned for TeleOp.
 *
 * Gamepad 1: sticks drive | LT intake+transfer in, LB out | A toggle nectar/pollen lane
 *            X  fire mode: both lanes (default) / selected lane only
 *            RT spool + shoot (auto or fixed RPM)
 * Gamepad 2: A  auto-RPM on/off (off = ShooterTuning.FIXED_RPM)
 *            X  toggle which cell is up (starts in the match-start state)
 *            BACK reset pose to FieldConstants.resetX/resetY (robot on the zeroing tile)
 *            dpad left = target RED hive, dpad right = target BLUE hive
 *            dpad up/down  trim the CURRENT lane +/- 25 RPM
 *            B  clear shot log
 */
@Config
@Configurable
@TeleOp(name = "Shooter Auto RPM Test", group = "Shooter Tuning")
public class ShooterAutoRpmTest extends CommandOpMode {
    public static boolean START_RED = true;

    private Telemetry telem;
    private Shooter shooter;
    private Transfer transfer;
    private Drivetrain drivetrain;
    private GamepadEx driver1;
    private SpoolShoot spool;
    private final ShotSolver solver = new ShotSolver();

    private boolean red;
    private boolean scoringCellUp;
    private boolean autoRpm = true;
    private ShotSolver.Solution sol;          // lane in use (display)
    private ShotSolver.Solution solNectar;
    private ShotSolver.Solution solPollen;
    private boolean fireBoth = true;          // match style: both lanes at once

    private boolean feeding = false;
    private final Deque<String> shotLog = new ArrayDeque<>();

    @Override
    public void initialize() {
        telem = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry(),
                PanelsTelemetry.INSTANCE.getFtcTelemetry()
        );
        red = START_RED;
        scoringCellUp = FieldConstants.startScoringCellUp(red);

        drivetrain = new Drivetrain(hardwareMap);
        Intake intake = new Intake(hardwareMap, telem);
        shooter = new Shooter(hardwareMap, telem);
        Indicator indicator = new Indicator(hardwareMap);
        transfer = new Transfer(hardwareMap, intake, indicator, telem, red);

        if (PoseStorage.currentPose != null) {
            drivetrain.getFollower().setPose(PoseStorage.currentPose);
        } else {
            resetPose();
        }

        driver1 = new GamepadEx(gamepad1);
        GamepadEx driver2 = new GamepadEx(gamepad2);

        // Same field-centric offsets as RedTeleOp (0) / BlueTeleOp (PI)
        drivetrain.setDefaultCommand(new DrivetrainController(
                drivetrain,
                () -> -driver1.getLeftY(),
                () -> driver1.getLeftX(),
                () -> -driver1.getRightX(),
                () -> red ? 0.0 : Math.PI
        ));

        // Driver 1
        new Trigger(() -> driver1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.1)
                .whileActiveContinuous(new IntakeTransfer(intake, transfer, -1));
        new GamepadButton(driver1, GamepadKeys.Button.LEFT_BUMPER)
                .whileActiveContinuous(new IntakeTransfer(intake, transfer, 1));
        new GamepadButton(driver1, GamepadKeys.Button.X)
                .whenPressed(new InstantCommand(() -> fireBoth = !fireBoth));
        new GamepadButton(driver1, GamepadKeys.Button.A)
                .whenPressed(new InstantCommand(transfer::toggleTransferServo));
        spool = new SpoolShoot(shooter, transfer, this::commandRpm, () -> fireBoth);
        new Trigger(() -> driver1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.1)
                .whileActiveContinuous(spool);

        // Driver 2
        new GamepadButton(driver2, GamepadKeys.Button.A)
                .whenPressed(new InstantCommand(() -> autoRpm = !autoRpm));
        new GamepadButton(driver2, GamepadKeys.Button.X)
                .whenPressed(new InstantCommand(() -> scoringCellUp = !scoringCellUp));
        new GamepadButton(driver2, GamepadKeys.Button.BACK)
                .whenPressed(new InstantCommand(this::resetPose));
        new GamepadButton(driver2, GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(new InstantCommand(() -> setAlliance(true)));
        new GamepadButton(driver2, GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(new InstantCommand(() -> setAlliance(false)));
        new GamepadButton(driver2, GamepadKeys.Button.DPAD_UP)
                .whenPressed(new InstantCommand(() -> trim(25)));
        new GamepadButton(driver2, GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(new InstantCommand(() -> trim(-25)));
        new GamepadButton(driver2, GamepadKeys.Button.B)
                .whenPressed(new InstantCommand(shotLog::clear));

        solver.ensureTables();   // build model tables during init, not mid-drive
    }

    private void setAlliance(boolean isRed) {
        if (red != isRed) {
            red = isRed;
            scoringCellUp = FieldConstants.startScoringCellUp(red);
        }
    }

    private void resetPose() {
        drivetrain.getFollower().setPose(new Pose(
                FieldConstants.resetX(),
                FieldConstants.resetY(),
                Math.toRadians(FieldConstants.RESET_HEADING_DEG)));
    }

    private void trim(double d) {
        if (transfer.isNectar()) ShooterTuning.TRIM_NECTAR_RPM += d;
        else ShooterTuning.TRIM_POLLEN_RPM += d;
    }

    private double commandRpm() {
        if (!autoRpm || sol == null) return ShooterTuning.FIXED_RPM;
        boolean both = spool.isScheduled() ? spool.isLockedBoth() : fireBoth;
        // Both lanes share one flywheel: split the difference between the two lanes' RPMs
        return both ? 0.5 * (solNectar.rpm + solPollen.rpm) : sol.rpm;
    }

    @Override
    public void run() {
        Pose pose = drivetrain.getFollower().pose();
        // During a shot, use the lane SpoolShoot locked (the color sensor may switch mid-feed)
        boolean nectar = spool.isScheduled() ? spool.isLockedNectar() : transfer.isNectar();
        solNectar = solver.solve(pose, red, scoringCellUp, true);
        solPollen = solver.solve(pose, red, scoringCellUp, false);
        sol = nectar ? solNectar : solPollen;

        super.run();

        boolean nowFeeding = driver1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.1
                && !shooter.getBlockersDown();
        if (nowFeeding && !feeding) {
            shotLog.addFirst(String.format("%s %.1f in | cmd %.0f | act %.0f | brg %.1f deg | %s",
                    spool.isLockedBoth() ? "BOTH" : (nectar ? "NEC" : "POL"), sol.distanceIn, commandRpm(), shooter.getRPM(),
                    sol.bearingErrorDeg, autoRpm ? sol.status : "FIXED"));
            while (shotLog.size() > 6) shotLog.removeLast();
        }
        feeding = nowFeeding;

        double[] shaft = ShotSolver.shaftXY(pose);
        ShotModel.Table t = solver.table(nectar);
        telem.addData("Auto RPM", autoRpm ? "ON" : "OFF (fixed)");
        telem.addData("Fire mode (gp1 X)", fireBoth ? "BOTH lanes" : "selected lane only");
        telem.addData("Lane RPMs", "nectar %.0f / pollen %.0f", solNectar.rpm, solPollen.rpm);
        telem.addData("Target", "%s hive, %s cell up (%.1f, %.1f) @ %.1f in high",
                red ? "RED" : "BLUE", scoringCellUp ? "SCORING" : "AUDIENCE",
                FieldConstants.hiveX(red), FieldConstants.upCellY(scoringCellUp),
                FieldConstants.CELL_TARGET_HEIGHT_IN);
        telem.addData("Pose", "x %.1f  y %.1f  h %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telem.addData("Shaft", "x %.1f  y %.1f", shaft[0], shaft[1]);
        telem.addData("Distance (shaft->cell)", "%.1f in", sol.distanceIn);
        // Both lanes: aim between the two wheels' paths
        double bearing = fireBoth ? 0.5 * (solNectar.bearingErrorDeg + solPollen.bearingErrorDeg) : sol.bearingErrorDeg;
        telem.addData("Bearing error (rear->cell)", "%.1f deg", bearing);
        telem.addData("Status", sol.status);
        telem.addData("Lane / k / trim", "%s / %.3f / %+.0f", nectar ? "NECTAR" : "POLLEN",
                nectar ? ShooterTuning.K_NECTAR : ShooterTuning.K_POLLEN,
                nectar ? ShooterTuning.TRIM_NECTAR_RPM : ShooterTuning.TRIM_POLLEN_RPM);
        telem.addData("Needed exit speed", "%.2f m/s", sol.v0);
        telem.addData("Command RPM", "%.0f", commandRpm());
        telem.addData("Actual RPM", "%.0f", shooter.getRPM());
        telem.addData("Model range", "%.0f - %.0f in (built in %.0f ms)",
                t.minDistM() / 0.0254, t.maxDistM() / 0.0254, solver.getLastBuildMs());
        telem.addLine("--- shots (newest first) ---");
        for (String s : shotLog) telem.addLine(s);
        telem.update();
    }
}
