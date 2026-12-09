package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.Paths;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.utilities.FieldConstants;
import org.firstinspires.ftc.teamcode.utilities.PoseStorage;

/**
 * Left leave auto, written once in RED coordinates (degrees, from the Pedro visualizer). The blue version is the same path
 * rotated 180 deg about the field center. Run it through RedLeftLeaveAuto / BlueLeftLeaveAuto.
 */
public abstract class LeftLeaveAuto extends LinearOpMode {

    private final boolean red;
    private final Pose start;
    private final Pose leftLeaveAuto;

    private Follower follower;

    protected LeftLeaveAuto(boolean red) {
        this.red = red;
        start = p(10.5, 81, 0);
        leftLeaveAuto = p(10.5, 92, 0);
    }

    /** Red-coordinate pose (degrees, as the Pedro visualizer gives it) -> this auto's alliance. */
    private Pose p(double x, double y, double headingDeg) {
        return FieldConstants.forAlliance(x, y, headingDeg, red, FieldConstants.PEDRO_FIELD_WIDTH_IN);
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, leftLeaveAuto())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            PoseStorage.currentPose = follower.pose();

            telemetry.addData("Alliance", red ? "RED" : "BLUE");
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path leftLeaveAuto() {
        return Paths.line(start, leftLeaveAuto).linear(start, leftLeaveAuto);
    }
}
