package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Depollinator;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Indicator;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.utilities.FieldConstants;
import org.firstinspires.ftc.teamcode.utilities.PoseStorage;

@TeleOp(name = "RedTeleOp", group = "TeleOp")
public class RedTeleOp extends CommandOpMode {
    private Drivetrain drivetrain;
    private String poseSource;
    private Pose initPose;
    private boolean poseSetAtStart = false;
    private TeleOpBindings bindings;

    @Override
    public void initialize() {
        // One bulk read per hub per loop (the scheduler clears the cache), instead of one request per getRPM()
        CommandScheduler.getInstance().setBulkReading(hardwareMap, LynxModule.BulkCachingMode.MANUAL);

        Drivetrain drivetrain = new Drivetrain(hardwareMap);
        Intake intake = new Intake(hardwareMap, telemetry);
        Depollinator depollinator = new Depollinator(hardwareMap, telemetry);
        Shooter shooter = new Shooter(hardwareMap, telemetry);
        Blocker blocker = new Blocker(hardwareMap, telemetry);
        Indicator switchLight = new Indicator(hardwareMap, "switchLight");
        Indicator shootLight = new Indicator(hardwareMap, "shootLight");
        Transfer transfer = new Transfer(hardwareMap, intake, switchLight, telemetry, true);

        // Only a pose from a RED auto counts; anything else (no auto, or a leftover blue one) uses the start pose
        Pose autoPose = PoseStorage.take(true);
        if (autoPose != null) {
            initPose = autoPose;
            poseSource = "red auto";
        } else {
            // Assume the robot sits on the red zeroing tile (same pose as ShooterAutoRpmTest's reset)
            initPose = FieldConstants.startPose(true);
            poseSource = "red start tile";
        }
        drivetrain.getFollower().setPose(initPose);
        this.drivetrain = drivetrain;

        GamepadEx driver1 = new GamepadEx(gamepad1);
        GamepadEx driver2 = new GamepadEx(gamepad2);

        bindings = new TeleOpBindings(true, driver1, driver2, drivetrain, intake, depollinator, transfer, shooter, blocker, shootLight);

        bindings.controlMap();
        bindings.configureDefaultCommands(0.0);
    }

    @Override
    public void run() {
        // Set the pose again on the first loop after START, in case the Pinpoint reset during init overwrote it
        if (!poseSetAtStart) {
            drivetrain.getFollower().setPose(initPose);
            poseSetAtStart = true;
        }
        super.run();
        Pose pose = drivetrain.getFollower().pose();
        telemetry.addData("Pose source", poseSource);
        telemetry.addData("Pose", "x %.1f, y %.1f, heading %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        bindings.updateShootLight();
        bindings.addTelemetry(telemetry);
        telemetry.update();
    }
}
