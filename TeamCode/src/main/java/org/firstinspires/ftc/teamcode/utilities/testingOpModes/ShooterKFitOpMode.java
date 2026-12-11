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
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Indicator;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.utilities.ShotModel;
import org.firstinspires.ftc.teamcode.utilities.ShooterTuning;

import java.util.ArrayDeque;
import java.util.Deque;

/**
 * Fixed-RPM shots for fitting the slip factor k (then run tools/fit_k.py on a PC).
 *
 * Gamepad 1:
 *   sticks        drive (field-centric)
 *   left trigger  intake + transfer in      left bumper  out
 *   A             toggle nectar / pollen lane     X  toggle fire mode (one lane / both)
 *   right trigger spool to TEST_RPM and feed when at speed
 *   dpad up/down  TEST_RPM +/- 100           B  clear shot log
 */
@Config
@Configurable
@TeleOp(name = "Shooter K Fit", group = "Shooter Tuning")
public class ShooterKFitOpMode extends CommandOpMode {
    public static double TEST_RPM = 5000;
    // false = only the selected lane fires (use this for k-fit floor shots); true = both lanes at once
    public static boolean FIRE_BOTH = false;

    private Telemetry telem;
    private Shooter shooter;
    private Blocker blocker;
    private Transfer transfer;
    private Drivetrain drivetrain;
    private GamepadEx driver1;
    private SpoolShoot spool;

    private boolean feeding = false;
    private boolean feedNectar = false;
    private boolean feedBoth = false;
    private double feedStartRpm = 0;
    private double feedMinRpm = 0;
    private final Deque<String> shotLog = new ArrayDeque<>();

    @Override
    public void initialize() {
        telem = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry(),
                PanelsTelemetry.INSTANCE.getFtcTelemetry()
        );

        drivetrain = new Drivetrain(hardwareMap);
        Intake intake = new Intake(hardwareMap, telem);
        shooter = new Shooter(hardwareMap, telem);
        blocker = new Blocker(hardwareMap, telem);
        Indicator indicator = new Indicator(hardwareMap);
        transfer = new Transfer(hardwareMap, intake, indicator, telem, true);
        drivetrain.getFollower().setPose(new Pose(0, 0, 0));

        driver1 = new GamepadEx(gamepad1);

        drivetrain.setDefaultCommand(new DrivetrainController(
                drivetrain,
                () -> driver1.getLeftY(),    // GamepadEx already returns -left_stick_y (up = +), do not negate again
                () -> -driver1.getLeftX(),   // Pedro strafe + = robot LEFT; stick right is +x, so negate
                () -> -driver1.getRightX(),
                0.0
        ));

        new Trigger(() -> driver1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.1)
                .whileActiveContinuous(new IntakeTransfer(intake, transfer, -1));
        new GamepadButton(driver1, GamepadKeys.Button.LEFT_BUMPER)
                .whileActiveContinuous(new IntakeTransfer(intake, transfer, 1));
        new GamepadButton(driver1, GamepadKeys.Button.X)
                .whenPressed(new InstantCommand(() -> FIRE_BOTH = !FIRE_BOTH));
        new GamepadButton(driver1, GamepadKeys.Button.A)
                .whenPressed(new InstantCommand(transfer::toggleTransferServo));

        spool = new SpoolShoot(shooter, blocker, transfer, () -> TEST_RPM, () -> FIRE_BOTH);
        new Trigger(() -> driver1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.1)
                .whileActiveContinuous(spool);

        new GamepadButton(driver1, GamepadKeys.Button.DPAD_UP)
                .whenPressed(new InstantCommand(() -> TEST_RPM = Math.min(6000, TEST_RPM + 100)));
        new GamepadButton(driver1, GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(new InstantCommand(() -> TEST_RPM = Math.max(0, TEST_RPM - 100)));
        new GamepadButton(driver1, GamepadKeys.Button.B)
                .whenPressed(new InstantCommand(shotLog::clear));
    }

    @Override
    public void run() {
        super.run();

        double rpm = shooter.getRPM();
        boolean nowFeeding = driver1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.1
                && !blocker.getBlockersDown();
        if (nowFeeding && !feeding) {
            feedNectar = spool.isLockedNectar();
            feedBoth = spool.isLockedBoth();
            feedStartRpm = rpm;
            feedMinRpm = rpm;
        } else if (nowFeeding) {
            feedMinRpm = Math.min(feedMinRpm, rpm);
        } else if (feeding) {
            shotLog.addFirst(String.format("%s set %.0f | start %.0f | min %.0f (dip %.1f%%)",
                    feedBoth ? "BOTH" : (feedNectar ? "NECTAR" : "POLLEN"), TEST_RPM, feedStartRpm, feedMinRpm,
                    100.0 * (feedStartRpm - feedMinRpm) / Math.max(1, feedStartRpm)));
            while (shotLog.size() > 6) shotLog.removeLast();
        }
        feeding = nowFeeding;

        boolean nectar = transfer.isNectar();
        double k = nectar ? ShooterTuning.K_NECTAR : ShooterTuning.K_POLLEN;
        telem.addData("TEST_RPM (setpoint)", "%.0f", TEST_RPM);
        telem.addData("Actual RPM", "%.0f", rpm);
        telem.addData("Error RPM", "%.0f", rpm - TEST_RPM);
        telem.addData("Battery V", "%.2f", shooter.getVoltage());
        telem.addData("Lane", nectar ? "NECTAR" : "POLLEN");
        telem.addData("Fire mode (gp1 X)", FIRE_BOTH ? "BOTH lanes" : "selected lane only");
        telem.addData("Model exit speed @ current k", "%.2f m/s (k=%.2f)",
                ShotModel.v0FromRpm(TEST_RPM, k), k);
        telem.addData("Feeding", feeding);
        telem.addLine("--- feeds (newest first): enter SETPOINT in fit_k.py ---");
        for (String s : shotLog) telem.addLine(s);
        telem.update();
    }
}
