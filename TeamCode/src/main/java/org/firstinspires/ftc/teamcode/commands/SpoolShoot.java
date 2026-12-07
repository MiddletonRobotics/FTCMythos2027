package org.firstinspires.ftc.teamcode.commands;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import java.util.function.DoubleSupplier;

@Config
@Configurable
public class SpoolShoot extends CommandBase {
    // Feed once RPM >= target - RPM_TOLERANCE_LOW and <= target + RPM_TOLERANCE_HIGH
    public static double RPM_TOLERANCE_LOW = 150;
    public static double RPM_TOLERANCE_HIGH = 1e9;   // effectively no upper limit (original behavior)

    private final Shooter shooter;
    private final Transfer transfer;
    private final DoubleSupplier desiredRPM;

    public SpoolShoot(Shooter shooter, Transfer transfer, double desiredRPM) {
        this(shooter, transfer, () -> desiredRPM);
    }

    /** RPM is re-read every loop, so it can follow the robot's distance to the target. */
    public SpoolShoot(Shooter shooter, Transfer transfer, DoubleSupplier desiredRPM) {
        this.shooter = shooter;
        this.transfer = transfer;
        this.desiredRPM = desiredRPM;

        addRequirements(shooter, transfer);
    }

    @Override
    public void initialize() {
        if (!shooter.getBlockersDown()) {
            shooter.blockersDown();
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
            shooter.blockersUp();
            transfer.setTransferMotors(-1);
        } else {
            transfer.setTransferMotors(0);
        }
    }

    @Override
    public void end(boolean interrupted) {
        shooter.set(0);
        transfer.setTransferMotors(0);
        shooter.blockersDown();
    }
}
