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
    // null = follow the lane the transfer has selected, even if it is toggled mid-hold
    private final TransferMotor requestedMotor;

    /** Runs the lane the transfer has selected (nectar or pollen), following it if toggled mid-hold. */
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
        TransferMotor transferMotor = requestedMotor != null ? requestedMotor
                : transfer.isNectar() ? TransferMotor.NECTAR : TransferMotor.POLLEN;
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
