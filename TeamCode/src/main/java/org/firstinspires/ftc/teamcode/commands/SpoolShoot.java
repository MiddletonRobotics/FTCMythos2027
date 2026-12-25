package org.firstinspires.ftc.teamcode.commands;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

@Config
@Configurable
public class SpoolShoot extends CommandBase {
    // Feed once RPM >= target - RPM_TOLERANCE_LOW and <= target + RPM_TOLERANCE_HIGH
    public static double RPM_TOLERANCE_LOW = 150;
    public static double RPM_TOLERANCE_HIGH = 100;   // 2026-12-10: don't feed during an overshoot (balls flew long)
    // Transfer motor power while feeding (0-1). Lower = ball enters the flywheel slower.
    public static double FEED_POWER = 1.0;

    private final Shooter shooter;
    private final Blocker blocker;
    private final Transfer transfer;
    private final DoubleSupplier desiredRPM;
    private final BooleanSupplier bothLanes;
    // true at the end = leave the flywheel running (no shooter.set(0)), so the integral bias survives and the
    // shooter's default command (teleop pre-spin) takes over next loop
    private final BooleanSupplier keepSpinningOnEnd;
    // null = feed the lane the transfer has selected at start; otherwise always this lane (true = nectar)
    private final Boolean fixedNectar;
    // Lane / mode are locked when the trigger is pressed, so the color sensor can't switch them mid-feed
    private boolean lockedNectar;
    private boolean lockedBoth;

    public SpoolShoot(Shooter shooter, Blocker blocker, Transfer transfer, double desiredRPM) {
        this(shooter, blocker, transfer, () -> desiredRPM, () -> false);
    }

    public SpoolShoot(Shooter shooter, Blocker blocker, Transfer transfer, DoubleSupplier desiredRPM) {
        this(shooter, blocker, transfer, desiredRPM, () -> false);
    }

    /** RPM is re-read every loop, so it can follow the robot's distance to the target. */
    /** bothLanes true = open both blockers and feed both lanes at once (match style). */
    public SpoolShoot(Shooter shooter, Blocker blocker, Transfer transfer, DoubleSupplier desiredRPM, BooleanSupplier bothLanes) {
        this(shooter, blocker, transfer, desiredRPM, bothLanes, null, () -> false);
    }

    /** keepSpinningOnEnd true = don't stop the flywheel when the command ends (teleop pre-spin). */
    public SpoolShoot(Shooter shooter, Blocker blocker, Transfer transfer, DoubleSupplier desiredRPM,
                      BooleanSupplier bothLanes, BooleanSupplier keepSpinningOnEnd) {
        this(shooter, blocker, transfer, desiredRPM, bothLanes, null, keepSpinningOnEnd);
    }

    /** Always feeds one given lane (nectar = true), whatever the transfer has selected. Used by autos. */
    public SpoolShoot(Shooter shooter, Blocker blocker, Transfer transfer, DoubleSupplier desiredRPM, boolean nectarLane) {
        this(shooter, blocker, transfer, desiredRPM, () -> false, nectarLane, () -> false);
    }

    private SpoolShoot(Shooter shooter, Blocker blocker, Transfer transfer, DoubleSupplier desiredRPM,
                       BooleanSupplier bothLanes, Boolean fixedNectar, BooleanSupplier keepSpinningOnEnd) {
        this.shooter = shooter;
        this.blocker = blocker;
        this.transfer = transfer;
        this.desiredRPM = desiredRPM;
        this.bothLanes = bothLanes;
        this.fixedNectar = fixedNectar;
        this.keepSpinningOnEnd = keepSpinningOnEnd;

        addRequirements(shooter, blocker, transfer);
    }

    /** True when the flywheel is close enough to the target RPM to feed. */
    public static boolean atSpeed(double currentRPM, double targetRPM) {
        return currentRPM >= targetRPM - RPM_TOLERANCE_LOW && currentRPM <= targetRPM + RPM_TOLERANCE_HIGH;
    }

    /** Lane this shot feeds (valid while the command is scheduled). */
    public boolean isLockedNectar() {
        return lockedNectar;
    }

    /** True if this shot feeds both lanes (valid while the command is scheduled). */
    public boolean isLockedBoth() {
        return lockedBoth;
    }

    @Override
    public void initialize() {
        lockedNectar = fixedNectar != null ? fixedNectar : transfer.isNectar();
        lockedBoth = bothLanes.getAsBoolean();
        if (!blocker.getBlockersDown()) {
            blocker.blockersDown();
        }
        shooter.setVelocity(desiredRPM.getAsDouble());
        transfer.setTransferMotors(0);
    }

    @Override
    public void execute() {
        double target = desiredRPM.getAsDouble();
        shooter.setVelocity(target);

        if (atSpeed(shooter.getRPM(), target)) {
            // Both blockers always open (single-lane opening only opened the wrong side on the robot);
            // only the locked lane's transfer motor feeds
            blocker.blockersUp();
            if (lockedBoth) {
                transfer.setTransferMotors(-FEED_POWER);
            } else if (lockedNectar) {
                transfer.setNectarMotor(-FEED_POWER);
                transfer.setPollenMotor(0);
            } else {
                transfer.setPollenMotor(-FEED_POWER);
                transfer.setNectarMotor(0);
            }
        } else {
            transfer.setTransferMotors(0);
        }
    }

    @Override
    public void end(boolean interrupted) {
        if (!keepSpinningOnEnd.getAsBoolean()) {
            shooter.set(0);
        }
        transfer.setTransferMotors(0);
        blocker.blockersDown();
    }
}
