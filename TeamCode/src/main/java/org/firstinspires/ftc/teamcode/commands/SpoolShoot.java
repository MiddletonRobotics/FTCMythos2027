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
        this(shooter, blocker, transfer, desiredRPM, bothLanes, null);
    }

    /** Always feeds one given lane (nectar = true), whatever the transfer has selected. Used by autos. */
    public SpoolShoot(Shooter shooter, Blocker blocker, Transfer transfer, DoubleSupplier desiredRPM, boolean nectarLane) {
        this(shooter, blocker, transfer, desiredRPM, () -> false, nectarLane);
    }

    private SpoolShoot(Shooter shooter, Blocker blocker, Transfer transfer, DoubleSupplier desiredRPM,
                       BooleanSupplier bothLanes, Boolean fixedNectar) {
        this.shooter = shooter;
        this.blocker = blocker;
        this.transfer = transfer;
        this.desiredRPM = desiredRPM;
        this.bothLanes = bothLanes;
        this.fixedNectar = fixedNectar;

        addRequirements(shooter, blocker, transfer);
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

        double currentRPM = shooter.getRPM();
        if (currentRPM >= target - RPM_TOLERANCE_LOW && currentRPM <= target + RPM_TOLERANCE_HIGH) {
            if (lockedBoth) {
                blocker.blockersUp();
                transfer.setTransferMotors(-FEED_POWER);
            } else if (lockedNectar) {
                // Only the locked lane: its blocker opens and its transfer motor feeds
                blocker.laneBlockerUp(true);
                transfer.setNectarMotor(-FEED_POWER);
                transfer.setPollenMotor(0);
            } else {
                blocker.laneBlockerUp(false);
                transfer.setPollenMotor(-FEED_POWER);
                transfer.setNectarMotor(0);
            }
        } else {
            transfer.setTransferMotors(0);
        }
    }

    @Override
    public void end(boolean interrupted) {
        shooter.set(0);
        transfer.setTransferMotors(0);
        blocker.blockersDown();
    }
}
