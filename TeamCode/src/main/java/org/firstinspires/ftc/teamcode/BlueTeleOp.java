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
    @Override
    public void initialize() {
        Drivetrain drivetrain = new Drivetrain(hardwareMap);
        Intake intake = new Intake(hardwareMap, telemetry);
        Depollinator depollinator = new Depollinator(hardwareMap, telemetry);
        Shooter shooter = new Shooter(hardwareMap, telemetry);
        Indicator indicator = new Indicator(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap, intake, indicator, telemetry, false);

        if (PoseStorage.currentPose != null) {
            drivetrain.getFollower().setPose(PoseStorage.currentPose);
        } else {
            // No auto ran: red zeroing pose rotated 180 deg to the blue side
            drivetrain.getFollower().setPose(FieldConstants.startPose(false));
        }
        // Use the auto's pose once; a later teleop without an auto falls back to the start pose
        PoseStorage.currentPose = null;

        GamepadEx driver1 = new GamepadEx(gamepad1);
        GamepadEx driver2 = new GamepadEx(gamepad2);

        TeleOpBindings bindings = new TeleOpBindings(driver1, driver2, drivetrain, intake, depollinator, transfer, shooter);

        bindings.controlMap();
        bindings.configureDefaultCommands(Math.PI);
    }

    @Override
    public void run() {
        super.run();
        telemetry.update();
    }
}
