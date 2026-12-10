package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Depollinator extends SubsystemBase {
    private static final double DEFLOWER_ANGLE = 0.0;
    private static final double BACK_ANGLE = 150.0;

    private final ServoEx leftDeflower;
    private final ServoEx rightDeflower;

    private final Telemetry telemetry;

    private boolean isDeployed = false;

    public Depollinator(HardwareMap hMap, Telemetry telemetry) {
        leftDeflower = new ServoEx(hMap, "leftDeflower", 0, 300);
        rightDeflower = new ServoEx(hMap, "rightDeflower", 0, 300);
        this.telemetry = telemetry;

        depollinateBack();
    }

    @Override
    public void periodic() {
        telemetry.addData("Deflower State", isDeployed ? "Deployed" : "Retracted");
    }

    public void depollinate() {
        leftDeflower.set(DEFLOWER_ANGLE);
        rightDeflower.set(BACK_ANGLE);
        isDeployed = true;
    }

    public void depollinateBack() {
        leftDeflower.set(BACK_ANGLE);
        rightDeflower.set(DEFLOWER_ANGLE);
        isDeployed = false;
    }

    public void toggleDepollinate() {
        if (isDeployed) {
            depollinateBack();
        } else {
            depollinate();
        }
    }
}
