package org.firstinspires.ftc.teamcode.pedroPathing;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Config
@Configurable
public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(
            c -> {
                c.frontLeftName.set("frontLeft");
                c.backLeftName.set("backLeft");
                c.frontRightName.set("frontRight");
                c.backRightName.set("backRight");

                // Set 2026-12-11 from a wheels-up stick test (front left was right, the other three were flipped)
                c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
                c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
                c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

                c.powerThreshold.set(0.01);

                // Set to true for manual brake mode
                c.manualBrakeMode.set(false);
            });

    public static double xoffset = 6.83;
    public static double yoffset = -5.70275590551181;

    public static PinpointConfig buildPinpointConfig() {
        return new PinpointConfig(c -> {
            c.name.set("pinpoint");
            c.xPodOffset.set(xoffset);
            c.yPodOffset.set(yoffset);
            c.offsetUnits.set(DistanceUnit.INCH);
            c.globalDistanceUnit.set(DistanceUnit.INCH);
            c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
            c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
            c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        });
    }

    public static PinpointConfig localizerConfig = buildPinpointConfig();

    public static double TRANSLATIONAL_SWITCH_INCHES = 2.5;
    public static double FWD_KP_PRIMARY = 0.3;
    public static double FWD_KP_SECONDARY = 0.1;
    public static double STRAFE_KP_PRIMARY = 0.3;
    public static double STRAFE_KP_SECONDARY = 0.1;

    public static double COAST_KV = 0.011;
    public static double BRAKE_KV = 0.0087;

    public static double HEADING_KP = 5.26;
    public static double HEADING_BRAKE_LINEAR = 0.056;
    public static double HEADING_BRAKE_QUADRATIC = 0.0064;

    public static double FWD_BRAKE_LINEAR = 0.106;
    public static double STRAFE_BRAKE_LINEAR = 0.087;
    public static double FWD_BRAKE_QUADRATIC = 0.00146;
    public static double STRAFE_BRAKE_QUADRATIC = 0.00138;

    public static double MAX_FWD_VELOCITY = 72.7;
    public static double MAX_STRAFE_VELOCITY = 52.34;
    public static double NATURAL_FWD_DECEL = 85.0;
    public static double NATURAL_STRAFE_DECEL = 104.5;

    public static ForesightConfig buildForesightConfig() {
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

    public static ForesightConfig foresightConfig = buildForesightConfig();

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, buildPinpointConfig()),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(buildForesightConfig())
        );
    }
}
