package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.api.Paths;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.commands.SpoolShoot;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Indicator;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.utilities.AlliancePoses;
import org.firstinspires.ftc.teamcode.utilities.PoseStorage;
import org.firstinspires.ftc.teamcode.utilities.FieldConstants;
import org.firstinspires.ftc.teamcode.utilities.ShotSolver;

/**
 * Delay auto, written once in RED coordinates (degrees, from the Pedro visualizer). The blue version is the same path
 * rotated 180 deg about the field center. Run it through RedDelayAuto / BlueDelayAuto.
 * Waits START_DELAY_SECONDS (so the alliance partner's auto runs first), drives to the shooting position, shoots like
 * teleop (RPM from ShotSolver for the robot's pose) from the POLLEN lane only for SHOOT_SECONDS, then parks.
 * Only pollen can be preloaded, so the auto never has nectar.
 */
@Config
public abstract class DelayAuto extends LinearOpMode {
    // Wait after START before moving, so the alliance partner's auto is out of the way (tunable from the dashboard)
    public static double START_DELAY_SECONDS = 15.0;
    // Shooting after the first path (tunable from the dashboard)
    public static double SHOOT_SECONDS = 5.0;     // total shooter run time, spin-up included
    // Auto-only distance trim (in, negative = aim shorter); teleop is unaffected. It does nothing once the shot is
    // already at the model's minimum RPM (closer than about 38 in): move the shooting spot instead.
    public static double AUTO_DISTANCE_TRIM_IN = 0.0;

    private final boolean red;
    private final Pose start;
    private final Pose path1;
    private final Pose point2Start;
    private final Pose point2;

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private Blocker blocker;
    private Transfer transfer;
    private final ShotSolver solver = new ShotSolver();

    protected DelayAuto(boolean red) {
        this.red = red;
        start = p(62.5, 133, 270);
        path1 = p(54, 128, 90);        // shooting position (120 was too close to the flipped cell); x 54 lines the pollen lane up with the opening
        point2Start = p(54, 128, 90);
        point2 = p(15, 120, 180);        // park
    }

    /** Red-coordinate pose (degrees, as the Pedro visualizer gives it) -> this auto's alliance. */
    private Pose p(double x, double y, double headingDeg) {
        return AlliancePoses.forAlliance(x, y, headingDeg, red);
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                waitSeconds(START_DELAY_SECONDS),
                follow(follower, path1()),
                shootPollen(SHOOT_SECONDS),
                follow(follower, path2())
        );
    }

    /** Does nothing for the given time (the robot holds still at its start pose). */
    private Command waitSeconds(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(timer::reset)
                .setDone(() -> timer.seconds() >= seconds);
    }

    /** Teleop's auto-RPM for the pollen lane at the current pose (partner has flipped the hive by now, so the OTHER cell is up). */
    private double pollenRpm() {
        solver.extraDistanceTrimIn = AUTO_DISTANCE_TRIM_IN;   // read each call so Dashboard edits apply live
        return solver.solve(AlliancePoses.autoToField(follower.pose(), red), red, !FieldConstants.startScoringCellUp(red), false).rpm;
    }

    /**
     * Spools the shooter and feeds the pollen lane (SpoolShoot: feeds only while the RPM is in tolerance) for the
     * given time, then stops the flywheel and closes the blockers. The lane is fixed to pollen so a stray color
     * sensor reading can't switch it to the empty nectar lane. The intake runs forward the whole time (like teleop's
     * SpoolShoot) so balls keep moving into the transfer, and stops at the end.
     */
    private Command shootPollen(double seconds) {
        SpoolShoot spool = new SpoolShoot(shooter, blocker, transfer, this::pollenRpm, false);
        ElapsedTime timer = new ElapsedTime();
        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    spool.initialize();
                    intake.intake(1);
                })
                .setExecute(() -> {
                    spool.execute();
                    intake.intake(1);
                })
                .setDone(() -> timer.seconds() >= seconds)
                .setEnd(endCondition -> {
                    spool.end(false);
                    intake.intake(0);
                });
    }

    @Override
    public void runOpMode() {
        // send telemetry to both the Driver Station and FTC Dashboard (graphable live)
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(50);

        Scheduler.reset();
        // Subsystems are SolversLib ones: they register with its CommandScheduler, which only runs their periodic().
        // Reset it so nothing from a previous opmode lingers.
        CommandScheduler.getInstance().reset();
        // One bulk read per hub per loop, same as teleop, instead of one request per getRPM()
        CommandScheduler.getInstance().setBulkReading(hardwareMap, LynxModule.BulkCachingMode.MANUAL);
        intake = new Intake(hardwareMap, telemetry);
        Indicator switchLight = new Indicator(hardwareMap, "switchLight");
        transfer = new Transfer(hardwareMap, intake, switchLight, telemetry, red);
        transfer.setPollenOnly(true);   // autos only have pollen: keep the lane gate on pollen
        shooter = new Shooter(hardwareMap, telemetry);
        blocker = new Blocker(hardwareMap, telemetry);

        follower = Constants.createFollower(hardwareMap);
        follower.setPose(start);
        follower.update();
        solver.ensureTables();   // build the model tables during init, not mid-auto

        // show the live pose while the robot sits in init, so any drift
        // from moving it after INIT is visible before START
        while (opModeInInit()) {
            follower.update();
            telemetry.addLine(String.format("INIT %s - expected start: x %.1f, y %.1f, heading %.0f",
                    red ? "RED" : "BLUE", start.x(), start.y(), Math.toDegrees(start.heading())));
            telemetry.addData("Start delay (s)", "%.1f", START_DELAY_SECONDS);
            addPoseTelemetry();
            telemetry.update();
        }

        schedule(autoRoutine());
        ElapsedTime loopTimer = new ElapsedTime();
        ElapsedTime autoTimer = new ElapsedTime();

        while (opModeIsActive()) {
            follower.update();
            CommandScheduler.getInstance().run();   // subsystem periodic() (shooter integral, lane color sensor)
            Scheduler.execute();
            Pose pose = follower.pose();
            PoseStorage.save(AlliancePoses.autoToField(pose, red), red);

            telemetry.addData("Alliance", red ? "RED" : "BLUE");
            telemetry.addData("Auto time (s)", "%.1f", autoTimer.seconds());
            if (autoTimer.seconds() < START_DELAY_SECONDS) {
                telemetry.addData("Waiting to start (s)", "%.1f", START_DELAY_SECONDS - autoTimer.seconds());
            }
            telemetry.addData("Loop time (ms)", "%.1f", loopTimer.milliseconds());
            loopTimer.reset();
            telemetry.addData("Follower mode", follower.mode());

            addPoseTelemetry();

            // live distance from the shooting position, so drift shows up during the run
            Pose target = path1;
            telemetry.addData("Target", "x %.1f, y %.1f, h %.0f",
                    target.x(), target.y(), Math.toDegrees(target.heading()));
            telemetry.addData("Error to target (in)", "dx %.2f, dy %.2f, dist %.2f",
                    target.x() - pose.x(), target.y() - pose.y(),
                    Math.hypot(target.x() - pose.x(), target.y() - pose.y()));

            solver.extraDistanceTrimIn = AUTO_DISTANCE_TRIM_IN;
            ShotSolver.Solution shot = solver.solve(AlliancePoses.autoToField(pose, red), red, !FieldConstants.startScoringCellUp(red), false);
            telemetry.addData("Pollen shot", "rpm %.0f, dist %.1f in, %s (trim %.1f in)",
                    shot.rpm, shot.distanceIn, shot.status, AUTO_DISTANCE_TRIM_IN);

            if (follower.currentPath() != null) {
                telemetry.addData("Path number", follower.pathIndex());
                telemetry.addData("Path distance remaining (in)", "%.2f", follower.distanceToEndpoint());
                telemetry.addData("Path completion", "%.0f%%", follower.completion() * 100);
            }

            telemetry.update();
        }

        // Don't leave this auto's subsystems registered for the teleop that follows
        CommandScheduler.getInstance().reset();
    }

    private void addPoseTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("x (in)", "%.2f", pose.x());
        telemetry.addData("y (in)", "%.2f", pose.y());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }
}
