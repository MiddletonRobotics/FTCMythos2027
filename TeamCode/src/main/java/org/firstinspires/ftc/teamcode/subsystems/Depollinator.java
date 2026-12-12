package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
@Configurable
public class Depollinator extends SubsystemBase {
    // Servo angles in degrees, one pair per side. The two servos are mirror-image, so they move opposite ways.
    // Each side is tuned on its own: spline teeth stop the horns from lining up exactly, so the same swing
    // can leave one side lower. A side pressed into the floor or a hard stop when deployed stalls and draws
    // heavy current: back its DEPLOY angle off until it sits level and the servo goes quiet.
    // Lowering right = larger RIGHT_DEPLOY_ANGLE; lowering left = smaller LEFT_DEPLOY_ANGLE.
    public static double LEFT_DEPLOY_ANGLE = 20.0;
    public static double LEFT_BACK_ANGLE = 150.0;
    public static double RIGHT_DEPLOY_ANGLE = 104.0;
    public static double RIGHT_BACK_ANGLE = 0.0;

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
        leftDeflower.set(LEFT_DEPLOY_ANGLE);
        rightDeflower.set(RIGHT_DEPLOY_ANGLE);
        isDeployed = true;
    }

    public void depollinateBack() {
        leftDeflower.set(LEFT_BACK_ANGLE);
        rightDeflower.set(RIGHT_BACK_ANGLE);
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
