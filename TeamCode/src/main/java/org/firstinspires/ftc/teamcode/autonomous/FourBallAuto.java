package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.utilities.PoseStorage;

@Autonomous(name = "FourBallAuto", group = "Autonomous")
public class FourBallAuto extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(133.5, 110, 180);
    private final Pose point14BallStandard = poseFactory.of(84, 127.5, 270);
    private final Pose point14BallStandardControl1 = poseFactory.of(106, 136, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1FourBallStandard())
        );
    }

    @Override
    public void runOpMode() {
        // send telemetry to both the Driver Station and FTC Dashboard (graphable live)
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(50);

        Scheduler.reset();
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(start);
        follower.update();

        // show the live pose while the robot sits in init, so any drift
        // from moving it after INIT is visible before START
        while (opModeInInit()) {
            follower.update();
            telemetry.addLine("INIT - expected start: x 133.5, y 110, heading 180");
            addPoseTelemetry();
            telemetry.update();
        }

        schedule(autoRoutine());
        ElapsedTime loopTimer = new ElapsedTime();
        ElapsedTime autoTimer = new ElapsedTime();

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            Pose pose = follower.pose();
            PoseStorage.currentPose = pose;

            telemetry.addData("Auto time (s)", "%.1f", autoTimer.seconds());
            telemetry.addData("Loop time (ms)", "%.1f", loopTimer.milliseconds());
            loopTimer.reset();
            telemetry.addData("Follower mode", follower.mode());

            addPoseTelemetry();

            // live distance from the final target, so drift shows up during the run
            Pose target = point14BallStandard;
            telemetry.addData("Target", "x %.1f, y %.1f, h %.0f",
                    target.x(), target.y(), Math.toDegrees(target.heading()));
            telemetry.addData("Error to target (in)", "dx %.2f, dy %.2f, dist %.2f",
                    target.x() - pose.x(), target.y() - pose.y(),
                    Math.hypot(target.x() - pose.x(), target.y() - pose.y()));

            if (follower.currentPath() != null) {
                telemetry.addData("Path number", follower.pathIndex());
                telemetry.addData("Path distance remaining (in)", "%.2f", follower.distanceToEndpoint());
                telemetry.addData("Path completion", "%.0f%%", follower.completion() * 100);
            }

            telemetry.update();
        }
    }

    private void addPoseTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("x (in)", "%.2f", pose.x());
        telemetry.addData("y (in)", "%.2f", pose.y());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
    }

    public Path path1FourBallStandard() {
        return Paths.curve(start, point14BallStandardControl1, point14BallStandard).linear(start, point14BallStandard);
    }
}
