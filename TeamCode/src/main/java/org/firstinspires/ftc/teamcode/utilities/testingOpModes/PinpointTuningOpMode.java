package org.firstinspires.ftc.teamcode.utilities.testingOpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Interactive OpMode to verify and tune GoBilda Pinpoint Localizer directions and offsets.
 * Does not modify Constants.java.
 */
@Config
@TeleOp(name = "Pinpoint Localizer Tuner", group = "Pedro Tuning")
public class PinpointTuningOpMode extends LinearOpMode {

    public static double xoffset = -6.75;
    public static double yoffset = 6.75;

    private enum Mode {
        MONITOR,
        OFFSET_CALIBRATION
    }

    private Mode currentMode = Mode.MONITOR;
    private boolean lastDpadLeft = false;
    private boolean lastDpadRight = false;
    private boolean lastA = false;
    private boolean lastX = false;
    private boolean lastY = false;

    private PinpointLocalizer localizer;

    private PinpointConfig buildConfig() {
        return new PinpointConfig(c -> {
            c.name.set("pinpoint");
            c.xPodOffset.set(xoffset);
            c.yPodOffset.set(yoffset);
            c.offsetUnits.set(DistanceUnit.INCH);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        });
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Telemetry telem = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry(),
                PanelsTelemetry.INSTANCE.getFtcTelemetry()
        );

        telem.addData("Status", "Initializing Pinpoint Localizer...");
        telem.update();

        localizer = new PinpointLocalizer(hardwareMap, buildConfig());
        localizer.setPose(Pose.zero());

        telem.addData("Status", "Ready. Press START to begin Pinpoint Tuning.");
        telem.update();

        waitForStart();

        localizer.setPose(Pose.zero());

        while (opModeIsActive()) {
            localizer.update();
            Pose pose = localizer.state().pose();
            double headingDeg = Math.toDegrees(pose.heading());

            if (gamepad1.dpad_right && !lastDpadRight) {
                currentMode = Mode.OFFSET_CALIBRATION;
            } else if (gamepad1.dpad_left && !lastDpadLeft) {
                currentMode = Mode.MONITOR;
            }

            if (gamepad1.x && !lastX) {
                localizer.setPose(Pose.zero());
            }

            if (gamepad1.y && !lastY) {
                localizer.reset();
                localizer.setPose(Pose.zero());
            }

            lastDpadLeft = gamepad1.dpad_left;
            lastDpadRight = gamepad1.dpad_right;
            lastX = gamepad1.x;
            lastY = gamepad1.y;

            telem.addData("=== PINPOINT TUNING MODE ===", currentMode);
            telem.addData("Controls", "D-Pad L/R: Switch Mode | X: Zero Pose | Y: Reset IMU");
            telem.addData("----------------------------------", "");
            telem.addData("Pose X (inches)", "%.3f", pose.x());
            telem.addData("Pose Y (inches)", "%.3f", pose.y());
            telem.addData("Heading (degrees)", "%.2f°", headingDeg);
            telem.addData("Heading (radians)", "%.4f rad", pose.heading());
            telem.addData("Vel X (in/s)", "%.2f", localizer.state().velocity().vx);
            telem.addData("Vel Y (in/s)", "%.2f", localizer.state().velocity().vy);
            telem.addData("Vel Heading (rad/s)", "%.2f", localizer.state().velocity().omega);

            telem.addData("----------------------------------", "");
            telem.addData("Current xoffset", "%.4f in", xoffset);
            telem.addData("Current yoffset", "%.4f in", yoffset);

            if (currentMode == Mode.MONITOR) {
                telem.addData("--- DIRECTION VERIFICATION ---", "");
                telem.addData("1. Push Forward", "X should increase. If decreasing -> set xPodDirection REVERSED");
                telem.addData("2. Push Left", "Y should increase. If decreasing -> set yPodDirection REVERSED");
            } else if (currentMode == Mode.OFFSET_CALIBRATION) {
                double calcXOffset = -pose.y() / 2.0;
                double calcYOffset = -pose.x() / 2.0;

                telem.addData("--- 180° ROTATION CALIBRATION ---", "");
                telem.addData("Step 1", "Place robot at (0,0), press X to zero pose.");
                telem.addData("Step 2", "Spin robot 180° counter-clockwise slowly.");
                telem.addData("Calculated xoffset", "%.4f in", calcXOffset);
                telem.addData("Calculated yoffset", "%.4f in", calcYOffset);
                telem.addData("Java Snippet to Copy", "public static double xoffset = %.4f;\npublic static double yoffset = %.4f;", calcXOffset, calcYOffset);
                telem.addData("Action", "Press Cross/A to save & live-apply");

                if (gamepad1.a && !lastA) {
                    xoffset = calcXOffset;
                    yoffset = calcYOffset;
                    localizer = new PinpointLocalizer(hardwareMap, buildConfig());
                    localizer.setPose(Pose.zero());
                    telem.addData("SUCCESS", "Updated local offsets & Re-initialized Localizer!");
                }
            }

            lastA = gamepad1.a;
            telem.update();
        }
    }
}
