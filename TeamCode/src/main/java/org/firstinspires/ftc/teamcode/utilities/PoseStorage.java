package org.firstinspires.ftc.teamcode.utilities;

import com.pedropathing.math.Pose;

/**
 * Hands the auto's last pose to teleop. Static fields live as long as the Robot Controller app, so a pose
 * from an earlier auto (possibly the other alliance) can still be here; teleop only takes one saved by the
 * same alliance.
 */
public class PoseStorage {
    private static Pose currentPose = null;
    private static boolean currentPoseRed = true;

    /** Autos call this every loop. */
    public static void save(Pose pose, boolean red) {
        currentPose = pose;
        currentPoseRed = red;
    }

    /** Teleop calls this once: the stored pose if it came from this alliance's auto, else null. Always clears. */
    public static Pose take(boolean red) {
        Pose pose = (currentPose != null && currentPoseRed == red) ? currentPose : null;
        currentPose = null;
        return pose;
    }
}
