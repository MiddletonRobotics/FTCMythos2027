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

@TeleOp(name = "BlueTeleOp", group = "TeleOp")
public class BlueTeleOp extends CommandOpMode {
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
        Transfer transfer = new Transfer(hardwareMap, intake, switchLight, telemetry, false);

        // Only a pose from a BLUE auto counts; anything else (no auto, or a leftover red one) uses the start pose
        Pose autoPose = PoseStorage.take(false);
        if (autoPose != null) {
            initPose = autoPose;
            poseSource = "blue auto";
        } else {
            // Red zeroing pose rotated 180 deg to the blue side
            initPose = FieldConstants.startPose(false);
            poseSource = "blue start tile";
        }
        drivetrain.getFollower().setPose(initPose);
        this.drivetrain = drivetrain;

        GamepadEx driver1 = new GamepadEx(gamepad1);
        GamepadEx driver2 = new GamepadEx(gamepad2);

        bindings = new TeleOpBindings(false, driver1, driver2, drivetrain, intake, depollinator, transfer, shooter, blocker, shootLight);

        bindings.controlMap();
        // Blue drivers face field -x (robot starts at 180 deg with its intake pointing away from them), so
        // stick-forward must be field -x: offset PI. (Red: 0.)
        bindings.configureDefaultCommands(Math.PI);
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
