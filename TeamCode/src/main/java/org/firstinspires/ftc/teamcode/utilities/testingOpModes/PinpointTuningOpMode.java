package org.firstinspires.ftc.teamcode.utilities.testingOpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Interactive OpMode to verify and tune GoBilda Pinpoint Localizer directions and offsets.
 */
@Config
@TeleOp(name = "Pinpoint Localizer Tuner", group = "Pedro Tuning")
public class PinpointTuningOpMode extends LinearOpMode {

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

    @Override
    public void runOpMode() throws InterruptedException {
        Telemetry telem = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry(),
                PanelsTelemetry.INSTANCE.getFtcTelemetry()
        );

        telem.addData("Status", "Initializing Pinpoint Localizer...");
        telem.update();

        localizer = new PinpointLocalizer(hardwareMap, Constants.buildPinpointConfig());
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
            telem.addData("Current Constants.xoffset", "%.4f in", Constants.xoffset);
            telem.addData("Current Constants.yoffset", "%.4f in", Constants.yoffset);

            if (currentMode == Mode.MONITOR) {
                telem.addData("--- DIRECTION VERIFICATION ---", "");
                telem.addData("1. Push Forward", "X should increase. If decreasing -> set xPodDirection REVERSED");
                telem.addData("2. Push Left", "Y should increase. If decreasing -> set yPodDirection REVERSED");
            } else if (currentMode == Mode.OFFSET_CALIBRATION) {
                // The drift after a 180° spin measures the ERROR in the current offsets,
                // so the correction is added to them (only equals the offset when they start at 0).
                double calcXOffset = Constants.xoffset - pose.y() / 2.0;
                double calcYOffset = Constants.yoffset - pose.x() / 2.0;

                telem.addData("--- 180° ROTATION CALIBRATION ---", "");
                telem.addData("Step 1", "Place robot at (0,0), press X to zero pose.");
                telem.addData("Step 2", "Spin robot 180° counter-clockwise slowly.");
                telem.addData("Calculated xoffset", "%.4f in", calcXOffset);
                telem.addData("Calculated yoffset", "%.4f in", calcYOffset);
                telem.addData("Action", "Press Cross/A to save & live-apply to Constants");

                if (gamepad1.a && !lastA) {
                    Constants.xoffset = calcXOffset;
                    Constants.yoffset = calcYOffset;
                    localizer = new PinpointLocalizer(hardwareMap, Constants.buildPinpointConfig());
                    localizer.setPose(Pose.zero());
                    telem.addData("SUCCESS", "Updated Constants & Re-initialized Localizer!");
                }
            }

            lastA = gamepad1.a;
            telem.update();
        }
    }
}
