package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** The two lane blocker servos in front of the flywheel (nectar lane on the left, pollen on the right). */
@Config
@Configurable
public class Blocker extends SubsystemBase {
    // Blocker servo angles in degrees (UP = open/feeding, DOWN = closed; swapped 2026-12-10, they were reversed).
    // Each servo has its own pair: the two are on opposite lanes and may be mounted mirror-image, so the same
    // angle can swing them opposite ways. Tune pollen live from Dashboard/Panels. Keep angles a little off 0 / 355:
    // at the very end of the range a servo can push into a hard stop (or, on an encoder servo, wrap) and jitter.
    public static double NECTAR_UP_ANGLE = 0.0;
    public static double NECTAR_DOWN_ANGLE = 90.0;
    public static double POLLEN_UP_ANGLE = 0.0;
    public static double POLLEN_DOWN_ANGLE = 90.0;

    private final ServoEx pollenBlocker;
    private final ServoEx nectarBlocker;
    private final Telemetry telemetry;

    // Tracked per servo: in single-lane fire only one blocker opens
    private boolean nectarBlockerDown = true;
    private boolean pollenBlockerDown = true;

    public Blocker(final HardwareMap hMap, Telemetry telemetry) {
        pollenBlocker = new ServoEx(hMap, "pollenBlocker", 0, 355);
        nectarBlocker = new ServoEx(hMap, "nectarBlocker", 0, 355);
        this.telemetry = telemetry;

        blockersDown();   // init at DOWN_ANGLE (90): the user confirmed this is the right init position (2026-12-12)
    }

    @Override
    public void periodic() {
        telemetry.addData("Blockers State", "nectar %s / pollen %s",
                nectarBlockerDown ? "Down" : "Up", pollenBlockerDown ? "Down" : "Up");
    }

    public void pollenBlockerUp() {
        pollenBlocker.set(POLLEN_UP_ANGLE);
        pollenBlockerDown = false;
    }

    public void pollenBlockerDown() {
        pollenBlocker.set(POLLEN_DOWN_ANGLE);
        pollenBlockerDown = true;
    }

    public void nectarBlockerUp() {
        nectarBlocker.set(NECTAR_UP_ANGLE);
        nectarBlockerDown = false;
    }

    public void nectarBlockerDown() {
        nectarBlocker.set(NECTAR_DOWN_ANGLE);
        nectarBlockerDown = true;
    }

    public void blockersDown() {
        pollenBlockerDown();
        nectarBlockerDown();
    }

    public void blockersUp() {
        pollenBlockerUp();
        nectarBlockerUp();
    }

    /** Opens only one lane's blocker (the other stays as it is). */
    public void laneBlockerUp(boolean nectar) {
        if (nectar) {
            nectarBlockerUp();
        } else {
            pollenBlockerUp();
        }
    }

    public void toggleBlockers() {
        if (getBlockersDown()) {
            blockersUp();
        } else {
            blockersDown();
        }
    }

    /** True only if BOTH blockers are down (closed); false if either lane is open. */
    public boolean getBlockersDown() {
        return nectarBlockerDown && pollenBlockerDown;
    }

    public boolean isNectarBlockerDown() {
        return nectarBlockerDown;
    }

    public boolean isPollenBlockerDown() {
        return pollenBlockerDown;
    }
}
