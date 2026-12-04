package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

public class SpoolShoot extends CommandBase {
    private final Shooter shooter;
    private final Transfer transfer;
    private final double desiredRPM;
    private final double tolerance = 150;

    public SpoolShoot(Shooter shooter, Transfer transfer, double desiredRPM) {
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
        shooter.setVelocity(desiredRPM);
        transfer.setTransferMotors(0);
    }

    @Override
    public void execute() {
        shooter.setVelocity(desiredRPM);

        double currentRPM = shooter.getRPM();
        if (currentRPM >= (desiredRPM - tolerance)) {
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
