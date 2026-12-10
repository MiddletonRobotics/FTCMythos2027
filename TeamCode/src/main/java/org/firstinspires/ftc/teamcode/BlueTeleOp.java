package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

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

    @Override
    public void initialize() {
        Drivetrain drivetrain = new Drivetrain(hardwareMap);
        Intake intake = new Intake(hardwareMap, telemetry);
        Depollinator depollinator = new Depollinator(hardwareMap, telemetry);
        Shooter shooter = new Shooter(hardwareMap, telemetry);
        Indicator indicator = new Indicator(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap, intake, indicator, telemetry, false);

        // Only a pose from a BLUE auto counts; anything else (no auto, or a leftover red one) uses the start pose
        Pose autoPose = PoseStorage.take(false);
        if (autoPose != null) {
            drivetrain.getFollower().setPose(autoPose);
            poseSource = "blue auto";
        } else {
            // Red zeroing pose rotated 180 deg to the blue side
            drivetrain.getFollower().setPose(FieldConstants.startPose(false));
            poseSource = "blue start tile";
        }
        this.drivetrain = drivetrain;

        GamepadEx driver1 = new GamepadEx(gamepad1);
        GamepadEx driver2 = new GamepadEx(gamepad2);

        TeleOpBindings bindings = new TeleOpBindings(driver1, driver2, drivetrain, intake, depollinator, transfer, shooter);

        bindings.controlMap();
        // Same field-centric offset as red: blue drivers face the same field direction (+x) as red drivers.
        // The pose already carries blue's 180 deg start heading; adding PI here reversed both stick axes.
        bindings.configureDefaultCommands(0.0);
    }

    @Override
    public void run() {
        super.run();
        Pose pose = drivetrain.getFollower().pose();
        telemetry.addData("Pose source", poseSource);
        telemetry.addData("Pose", "x %.1f, y %.1f, heading %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }
}
