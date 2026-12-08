package org.firstinspires.ftc.teamcode.pedro;


import com.pedropathing.math.Pose;


/** Values carried between OpModes: Pedro field inches and heading in radians. */
public final class PoseStorage {
    private PoseStorage() { }


    // Autonomous updates the pose every loop. TeleOp clears it after loading it at START.
    public static Pose redPose;
    public static Pose bluePose;

    // Turret encoder ticks at the end of the last TeleOp loop, diagnostics only (null if none since app start).
    public static Integer lastTurretTicks;

    // True once any OpMode has zeroed the turret encoder at turretStartDeg. The hub keeps the
    // count between OpModes, so later OpModes must not zero it again wherever the turret is.
    public static boolean turretZeroed;
}

