package org.firstinspires.ftc.teamcode.utilities.testingOpModes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Interactive Live Tuning OpMode for Pedro Pathing's Foresight Algorithm.
 * Does not modify Constants.java.
 */
@Config
@TeleOp(name = "Foresight Pathing Tuner", group = "Pedro Tuning")
public class ForesightTuningOpMode extends LinearOpMode {

    public static double DISTANCE = 48.0;          
    public static double HEADING_DEG = 90.0;       
    public static double HOLD_X = 0.0;             
    public static double HOLD_Y = 0.0;             
    public static double HOLD_HEADING_DEG = 0.0;   

    // Local FTC Dashboard editable tuning fields
    public static double TRANSLATIONAL_SWITCH_INCHES = 2.5;
    public static double FWD_KP_PRIMARY = 0.3;
    public static double FWD_KP_SECONDARY = 0.1;
    public static double STRAFE_KP_PRIMARY = 0.3;
    public static double STRAFE_KP_SECONDARY = 0.1;
    public static double COAST_KV = 0.010978350889324107;
    public static double BRAKE_KV = 0.008731598255925491;
    public static double HEADING_KP = 5.258721785960744;
    public static double HEADING_BRAKE_LINEAR = 0.05642143125655298;
    public static double HEADING_BRAKE_QUADRATIC = 0.0063829525363003695;
    public static double FWD_BRAKE_LINEAR = 0.10605894992901523;
    public static double STRAFE_BRAKE_LINEAR = 0.08719146175596092;
    public static double FWD_BRAKE_QUADRATIC = 0.0014663966976606565;
    public static double STRAFE_BRAKE_QUADRATIC = 0.0013837064502458813;
    public static double MAX_FWD_VELOCITY = 72.72923108818539;
    public static double MAX_STRAFE_VELOCITY = 52.34323936525474;
    public static double NATURAL_FWD_DECEL = 85.01144677379789;
    public static double NATURAL_STRAFE_DECEL = 104.49787535782846;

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

    private ForesightConfig buildForesightConfig() {
        return new ForesightConfig(c -> {
            Controller primaryForward = Controller.proportional(FWD_KP_PRIMARY);
            Controller secondaryForward = Controller.proportional(FWD_KP_SECONDARY);
            Controller primaryLateral = Controller.proportional(STRAFE_KP_PRIMARY);
            Controller secondaryLateral = Controller.proportional(STRAFE_KP_SECONDARY);

            c.forwardTranslational.set(Controller.piecewise(secondaryForward).put(TRANSLATIONAL_SWITCH_INCHES, primaryForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryLateral).put(TRANSLATIONAL_SWITCH_INCHES, primaryLateral));

            c.coast.set(Controller.proportionalFeedforward(COAST_KV));
            c.brake.set(Controller.proportionalFeedforward(BRAKE_KV));

            c.headingFeedback.set(Controller.proportional(HEADING_KP));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(HEADING_BRAKE_LINEAR, HEADING_BRAKE_QUADRATIC));

            c.linearBrakeCoefficients.set(Matrix.diag(FWD_BRAKE_LINEAR, STRAFE_BRAKE_LINEAR));
            c.quadraticBrakeCoefficients.set(Matrix.diag(FWD_BRAKE_QUADRATIC, STRAFE_BRAKE_QUADRATIC));

            c.maxAchievableForwardVelocity.set(MAX_FWD_VELOCITY);
            c.maxAchievableStrafeVelocity.set(MAX_STRAFE_VELOCITY);
            c.naturalForwardDeceleration.set(NATURAL_FWD_DECEL);
            c.naturalStrafeDeceleration.set(NATURAL_STRAFE_DECEL);
        });
    }

    private Follower createFollowerLocal(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, Constants.localizerConfig),
                new Mecanum(h, Constants.drivetrainConfig),
                new Foresight(buildForesightConfig())
        );
    }

    @Override
    public void runOpMode() throws InterruptedException {
        Telemetry telem = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry(),
                PanelsTelemetry.INSTANCE.getFtcTelemetry()
        );

        telem.addData("Status", "Initializing Follower with Local Tuner Config...");
        telem.update();

        follower = createFollowerLocal(hardwareMap);
        follower.setPose(Pose.zero());

        telem.addData("Status", "Ready! Press START to begin Foresight Tuning.");
        telem.update();

        waitForStart();

        follower.setPose(Pose.zero());

        while (opModeIsActive()) {
            follower.update();
            Pose currentPose = follower.pose();

            if (gamepad1.dpad_up && !lastDpadUp) {
                int nextIndex = (selectedMode.ordinal() - 1 + TestMode.values().length) % TestMode.values().length;
                selectedMode = TestMode.values()[nextIndex];
                cancelActiveTest();
            } else if (gamepad1.dpad_down && !lastDpadDown) {
                int nextIndex = (selectedMode.ordinal() + 1) % TestMode.values().length;
                selectedMode = TestMode.values()[nextIndex];
                cancelActiveTest();
            }

            if (gamepad1.x && !lastX) {
                follower.setPose(Pose.zero());
            }

            if (gamepad1.b && !lastB) {
                cancelActiveTest();
            }

            if (gamepad1.y && !lastY) {
                telem.addData("Action", "Reloading Follower from Local Config...");
                telem.update();
                follower.stop();
                follower = createFollowerLocal(hardwareMap);
                follower.setPose(currentPose);
                testState = TestState.IDLE;
            }

            if (gamepad1.a && !lastA) {
                startSelectedTest();
            }

            lastDpadUp = gamepad1.dpad_up;
            lastDpadDown = gamepad1.dpad_down;
            lastA = gamepad1.a;
            lastB = gamepad1.b;
            lastX = gamepad1.x;
            lastY = gamepad1.y;

            updateTestLogic(currentPose);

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

            double errorX = targetPose.x() - currentPose.x();
            double errorY = targetPose.y() - currentPose.y();
            double errorHeadingRad = targetPose.heading() - currentPose.heading();
            double errorHeadingDeg = Math.toDegrees(errorHeadingRad);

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
                follower.hold(targetPose);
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
                follower.hold(targetPose);
                double headingError = Angle.normalizeSigned(targetHeadingRad - currentPose.heading());
                if (Math.abs(headingError) < Math.toRadians(2.0)) {
                    if (stateTimer.seconds() >= 3.0) {
                        if (testState == TestState.OUTWARD_PATH) {
                            targetHeadingRad = startHeadingRad;
                            targetPose = new Pose(activeStartPose.x(), activeStartPose.y(), targetHeadingRad);
                            follower.hold(targetPose);
                            stateTimer.reset();
                            testState = TestState.RETURN_PATH;
                        } else if (testState == TestState.RETURN_PATH) {
                            follower.stop();
                            testState = TestState.IDLE;
                        }
                    }
                } else {
                    stateTimer.reset();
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
