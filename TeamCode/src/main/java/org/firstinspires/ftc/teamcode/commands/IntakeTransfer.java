package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

public class IntakeTransfer extends CommandBase {
    public enum TransferMotor {
        POLLEN,
        NECTAR,
        BOTH,
        NONE
    }

    private final Intake intake;
    private final Transfer transfer;

    private final double intakeSpeed;
    private final double transferSpeed;
    // null = use the lane the transfer has selected when the command starts
    private final TransferMotor requestedMotor;
    private TransferMotor transferMotor;

    /** Runs the lane the transfer has selected when the command starts (nectar or pollen). */
    public IntakeTransfer(Intake intake, Transfer transfer, double speed) {
        this(intake, transfer, speed, speed, null);
    }

    public IntakeTransfer(Intake intake, Transfer transfer, double speed, TransferMotor transferMotor) {
        this(intake, transfer, speed, speed, transferMotor);
    }

    public IntakeTransfer(Intake intake, Transfer transfer, double intakeSpeed, double transferSpeed, TransferMotor transferMotor) {
        this.intake = intake;
        this.transfer = transfer;
        this.intakeSpeed = intakeSpeed;
        this.transferSpeed = transferSpeed;
        this.requestedMotor = transferMotor;

        addRequirements(intake, transfer);
    }

    @Override
    public void initialize() {
        if (requestedMotor != null) {
            transferMotor = requestedMotor;
        } else if (transfer.isNectar()) {
            transferMotor = TransferMotor.NECTAR;
        } else {
            transferMotor = TransferMotor.POLLEN;
        }
        runMotors();
    }

    @Override
    public void execute() {
        runMotors();
    }

    @Override
    public void end(boolean interrupted) {
        intake.intake(0);
        transfer.setPollenMotor(0);
        transfer.setNectarMotor(0);
    }

    private void runMotors() {
        intake.intake(-intakeSpeed);
        switch (transferMotor) {
            case POLLEN:
                transfer.setPollenMotor(transferSpeed);
                transfer.setNectarMotor(0);
                break;
            case NECTAR:
                transfer.setNectarMotor(transferSpeed);
                transfer.setPollenMotor(0);
                break;
            case BOTH:
                transfer.setTransferMotors(transferSpeed);
                break;
            case NONE:
                transfer.setPollenMotor(0);
                transfer.setNectarMotor(0);
                break;
        }
    }
}
