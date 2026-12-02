package org.firstinspires.ftc.teamcode.utilities.testingOpModes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Interactive Live Tuning OpMode for Pedro Pathing's Foresight Algorithm.
 *
 * Use this OpMode alongside FTC Dashboard (http://192.168.43.1:8080/dash) or Panels
 * to test and fine-tune Foresight constants in real-time.
 *
 * Controls:
 * - D-Pad UP / DOWN: Cycle through test modes (TeleOp, Forward Line, Strafe Line, Heading Turn, Curve Path, Hold).
 * - Cross / A: Execute the currently selected test routine.
 * - Circle / B: Cancel active path / Stop follower.
 * - Square / X: Reset robot pose to (0, 0, 0).
 * - Triangle / Y: RELOAD FOLLOWER (re-applies all updated constants from Constants.java live without restarting OpMode!).
 */
@Config
@TeleOp(name = "Foresight Pathing Tuner", group = "Pedro Tuning")
public class ForesightTuningOpMode extends LinearOpMode {

    public static double DISTANCE = 48.0;          // Target distance in inches for line/curve tests
    public static double HEADING_DEG = 90.0;       // Target angle in degrees for heading turn test
    public static double HOLD_X = 0.0;             // Target X position for hold test
    public static double HOLD_Y = 0.0;             // Target Y position for hold test
    public static double HOLD_HEADING_DEG = 0.0;   // Target heading in degrees for hold test

    public enum TestMode {
        TELEOP_DRIVE("0. TeleOp Manual Drive"),
        FORWARD_LINE_TEST("1. Forward Line Test (Forward & Back)"),
        STRAFE_LINE_TEST("2. Strafe Line Test (Left & Right)"),
        HEADING_TURN_TEST("3. Heading Turn Test (Rotate & Return)"),
        CURVE_PATH_TEST("4. Curved Bezier Path Test"),
        POSITION_HOLD_TEST("5. Position Hold & Disturbance Test");

        public final String label;
        TestMode(String label) { this.label = label; }
    }

    private enum TestState {
        IDLE,
        OUTWARD_PATH,
        HOLDING,
        RETURN_PATH
    }

    private Follower follower;
    private TestMode selectedMode = TestMode.TELEOP_DRIVE;
    private TestState testState = TestState.IDLE;
    private ElapsedTime stateTimer = new ElapsedTime();

    private Path outwardPath;
    private Path returnPath;
    private Pose targetPose = Pose.zero();
    private Pose activeStartPose = Pose.zero();
    private double targetHeadingRad = 0.0;
    private double startHeadingRad = 0.0;

    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastA = false;
    private boolean lastB = false;
    private boolean lastX = false;
    private boolean lastY = false;

    @Override
    public void runOpMode() throws InterruptedException {
        Telemetry telem = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry(),
                PanelsTelemetry.INSTANCE.getFtcTelemetry()
        );

        telem.addData("Status", "Initializing Follower with Constants...");
        telem.update();

        follower = Constants.createFollower(hardwareMap);
        follower.setPose(Pose.zero());

        telem.addData("Status", "Ready! Press START to begin Foresight Tuning.");
        telem.update();

        waitForStart();

        follower.setPose(Pose.zero());

        while (opModeIsActive()) {
            follower.update();
            Pose currentPose = follower.pose();

            // Handle Input - Select Test Mode
            if (gamepad1.dpad_up && !lastDpadUp) {
                int nextIndex = (selectedMode.ordinal() - 1 + TestMode.values().length) % TestMode.values().length;
                selectedMode = TestMode.values()[nextIndex];
                cancelActiveTest();
            } else if (gamepad1.dpad_down && !lastDpadDown) {
                int nextIndex = (selectedMode.ordinal() + 1) % TestMode.values().length;
                selectedMode = TestMode.values()[nextIndex];
                cancelActiveTest();
            }

            // Handle Input - Action Buttons
            if (gamepad1.x && !lastX) {
                follower.setPose(Pose.zero());
            }

            if (gamepad1.b && !lastB) {
                cancelActiveTest();
            }

            if (gamepad1.y && !lastY) {
                // Live reload Follower with updated Constants fields
                telem.addData("Action", "Reloading Follower from Constants...");
                telem.update();
                follower.stop();
                follower = Constants.createFollower(hardwareMap);
                follower.setPose(currentPose);
            }

            if (gamepad1.a && !lastA) {
                startSelectedTest();
            }

            // Save last button states
            lastDpadUp = gamepad1.dpad_up;
            lastDpadDown = gamepad1.dpad_down;
            lastA = gamepad1.a;
            lastB = gamepad1.b;
            lastX = gamepad1.x;
            lastY = gamepad1.y;

            // Execute active test state machine
            updateTestLogic(currentPose);

            // Manual TeleOp Drive when selected and idle
            if (selectedMode == TestMode.TELEOP_DRIVE && testState == TestState.IDLE) {
                double drive = -gamepad1.left_stick_y;
                double strafe = -gamepad1.left_stick_x;
                double turn = -gamepad1.right_stick_x;

                if (Math.abs(drive) > 0.05 || Math.abs(strafe) > 0.05 || Math.abs(turn) > 0.05) {
                    follower.manual(drive, strafe, turn);
                } else {
                    follower.stop();
                }
            }

            // Calculate errors relative to target pose
            double errorX = targetPose.x() - currentPose.x();
            double errorY = targetPose.y() - currentPose.y();
            double errorHeadingRad = targetPose.heading() - currentPose.heading();
            double errorHeadingDeg = Math.toDegrees(errorHeadingRad);

            // Telemetry Output
            telem.addData("=== FORESIGHT PATHING TUNER ===", "");
            telem.addData("Selected Test Mode", selectedMode.label);
            telem.addData("Test State", testState);
            telem.addData("Follower Mode", follower.mode());
            telem.addData("Controls", "D-Pad U/D: Select Mode | A: Start Test | B: Stop | X: Zero Pose | Y: Reload Config");
            telem.addData("----------------------------------", "");

            telem.addData("Target Pose", "(%.2f, %.2f, %.1f°)", targetPose.x(), targetPose.y(), Math.toDegrees(targetPose.heading()));
            telem.addData("Actual Pose", "(%.2f, %.2f, %.1f°)", currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading()));
            telem.addData("Position Error", "dX: %.2f in, dY: %.2f in, dHeading: %.2f°", errorX, errorY, errorHeadingDeg);
            telem.addData("Velocities", "vx: %.2f in/s, vy: %.2f in/s, omega: %.2f rad/s",
                    follower.localizer.state().velocity().vx,
                    follower.localizer.state().velocity().vy,
                    follower.localizer.state().velocity().omega);

            telem.addData("----------------------------------", "");
            displayTuningGuide(telem);

            telem.update();
        }
    }

    private void startSelectedTest() {
        follower.stop();
        stateTimer.reset();
        activeStartPose = follower.pose();

        switch (selectedMode) {
            case FORWARD_LINE_TEST:
                targetPose = new Pose(activeStartPose.x() + DISTANCE, activeStartPose.y(), activeStartPose.heading());
                outwardPath = line(activeStartPose, targetPose).constant(activeStartPose.heading());
                returnPath = line(targetPose, activeStartPose).constant(activeStartPose.heading());
                follower.follow(outwardPath);
                testState = TestState.OUTWARD_PATH;
                break;

            case STRAFE_LINE_TEST:
                targetPose = new Pose(activeStartPose.x(), activeStartPose.y() + DISTANCE, activeStartPose.heading());
                outwardPath = line(activeStartPose, targetPose).constant(activeStartPose.heading());
                returnPath = line(targetPose, activeStartPose).constant(activeStartPose.heading());
                follower.follow(outwardPath);
                testState = TestState.OUTWARD_PATH;
                break;

            case HEADING_TURN_TEST:
                startHeadingRad = activeStartPose.heading();
                targetHeadingRad = startHeadingRad + Math.toRadians(HEADING_DEG);
                targetPose = new Pose(activeStartPose.x(), activeStartPose.y(), targetHeadingRad);
                testState = TestState.OUTWARD_PATH;
                break;

            case CURVE_PATH_TEST:
                targetPose = new Pose(activeStartPose.x() + DISTANCE, activeStartPose.y() + DISTANCE, activeStartPose.heading() + Math.toRadians(HEADING_DEG));
                outwardPath = curve(activeStartPose, new Pose(activeStartPose.x() + DISTANCE, activeStartPose.y(), activeStartPose.heading()), targetPose).tangent();
                returnPath = curve(targetPose, new Pose(activeStartPose.x(), activeStartPose.y() + DISTANCE, activeStartPose.heading()), activeStartPose).tangent();
                follower.follow(outwardPath);
                testState = TestState.OUTWARD_PATH;
                break;

            case POSITION_HOLD_TEST:
                targetPose = new Pose(HOLD_X, HOLD_Y, Math.toRadians(HOLD_HEADING_DEG));
                follower.hold(targetPose);
                testState = TestState.HOLDING;
                break;

            case TELEOP_DRIVE:
                targetPose = Pose.zero();
                testState = TestState.IDLE;
                break;
        }
    }

    private void updateTestLogic(Pose currentPose) {
        if (testState == TestState.IDLE) return;

        switch (selectedMode) {
            case FORWARD_LINE_TEST:
            case STRAFE_LINE_TEST:
            case CURVE_PATH_TEST:
                if (testState == TestState.OUTWARD_PATH) {
                    if (follower.atParametricEnd() || !follower.isBusy()) {
                        testState = TestState.HOLDING;
                        stateTimer.reset();
                    }
                } else if (testState == TestState.HOLDING) {
                    follower.hold(targetPose);
                    if (stateTimer.seconds() >= 2.0) {
                        follower.follow(returnPath);
                        targetPose = activeStartPose;
                        testState = TestState.RETURN_PATH;
                    }
                } else if (testState == TestState.RETURN_PATH) {
                    if (follower.atParametricEnd() || !follower.isBusy()) {
                        follower.hold(activeStartPose);
                        testState = TestState.IDLE;
                    }
                }
                break;

            case HEADING_TURN_TEST:
                double currentOmega = follower.localizer.state().velocity().omega;
                if (testState == TestState.OUTWARD_PATH) {
                    double headingError = Angle.normalizeSigned(targetHeadingRad - currentPose.heading());
                    double turnPower = (Constants.HEADING_KP * headingError * Constants.MANUAL_HEADING_SCALE) - (Constants.HEADING_BRAKE_LINEAR * currentOmega);
                    turnPower = Math.max(-0.6, Math.min(0.6, turnPower));
                    follower.manual(0, 0, turnPower);

                    if (Math.abs(headingError) < Math.toRadians(2.0)) {
                        if (stateTimer.seconds() >= 3.0) {
                            targetHeadingRad = startHeadingRad;
                            stateTimer.reset();
                            testState = TestState.RETURN_PATH;
                        }
                    } else {
                        stateTimer.reset();
                    }
                } else if (testState == TestState.RETURN_PATH) {
                    double headingError = Angle.normalizeSigned(targetHeadingRad - currentPose.heading());
                    double turnPower = (Constants.HEADING_KP * headingError * Constants.MANUAL_HEADING_SCALE) - (Constants.HEADING_BRAKE_LINEAR * currentOmega);
                    turnPower = Math.max(-0.6, Math.min(0.6, turnPower));
                    follower.manual(0, 0, turnPower);

                    if (Math.abs(headingError) < Math.toRadians(2.0)) {
                        if (stateTimer.seconds() >= 3.0) {
                            follower.stop();
                            testState = TestState.IDLE;
                        }
                    } else {
                        stateTimer.reset();
                    }
                }
                break;

            case POSITION_HOLD_TEST:
                follower.hold(targetPose);
                break;
        }
    }

    private void cancelActiveTest() {
        testState = TestState.IDLE;
        targetPose = Pose.zero();
        follower.stop();
    }

    private void displayTuningGuide(Telemetry telem) {
        telem.addData("--- TUNING ADVICE ---", "");
        switch (selectedMode) {
            case FORWARD_LINE_TEST:
                telem.addData("Forward Tune", "Overshoots? Lower FWD_KP_PRIMARY or increase FWD_BRAKE_LINEAR.");
                telem.addData("Forward Tune", "Sluggish/Slow? Increase FWD_KP_PRIMARY or COAST_KV / BRAKE_KV.");
                break;
            case STRAFE_LINE_TEST:
                telem.addData("Strafe Tune", "Overshoots? Lower STRAFE_KP_PRIMARY or increase STRAFE_BRAKE_LINEAR.");
                telem.addData("Strafe Tune", "Sluggish? Increase STRAFE_KP_PRIMARY or STRAFE_KP_SECONDARY.");
                break;
            case HEADING_TURN_TEST:
                telem.addData("Heading Tune", "Oscillates at target angle? Lower HEADING_KP or increase HEADING_BRAKE_LINEAR.");
                telem.addData("Heading Tune", "Under-rotates? Increase HEADING_KP.");
                break;
            case CURVE_PATH_TEST:
                telem.addData("Curve Tune", "Adjust TRANSLATIONAL_SWITCH_INCHES (default 2.5) for piecewise kP blending.");
                break;
            case POSITION_HOLD_TEST:
                telem.addData("Hold Stiffness", "Push robot physically to test recovery stiffness and holding power.");
                break;
            case TELEOP_DRIVE:
                telem.addData("TeleOp Mode", "Use gamepad sticks to test manual driving & monitor pose accuracy.");
                break;
        }
    }
}
