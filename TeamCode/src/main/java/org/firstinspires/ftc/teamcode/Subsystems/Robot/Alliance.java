package org.firstinspires.ftc.teamcode.Subsystems.Robot;


import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ShootingConfig;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ShotTargeting;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;


/**
 * Everything that differs between red and blue. Pedro field: origin at the audience/red corner,
 * +X toward the blue wall, +Y away from the audience. The BIOBUZZ field is 180-degree
 * rotationally symmetric (manual Figure 9-2), so blue = red rotated about the center (72, 72).
 */
public enum Alliance {
    RED, BLUE;


    /** Converts a pose written in red coordinates to this alliance. */
    public Pose fromRed(Pose red) {
        if (this == RED) return red;
        return new Pose(144 - red.x(), 144 - red.y(), ShotTargeting.wrap(red.heading() + Math.PI));
    }


    /** Bumper square to the alliance wall, six inches toward the loading zone from midfield. */
    public Pose startPose() {
        double offset = ShootingConfig.teleOpWallOffsetIn;
        if (!Double.isFinite(offset) || offset <= 0 || offset >= 72) offset = 9;
        return fromRed(new Pose(offset, 8.3461, ((3*Math.PI)/2)));
    }


    /** Field-centric offset so stick-forward points away from this alliance's driver station. */
    public double driveOffsetRadians() { return this == RED ? 0 : Math.PI; }


    // LEFT/RIGHT are from this alliance's station looking onto the field.
    public ShotTargeting.Goal leftGoal() {
        return this == RED
                ? new ShotTargeting.Goal(ShootingConfig.redLeftXIn, ShootingConfig.redLeftYIn)
                : new ShotTargeting.Goal(ShootingConfig.blueLeftXIn, ShootingConfig.blueLeftYIn);
    }


    public ShotTargeting.Goal rightGoal() {
        return this == RED
                ? new ShotTargeting.Goal(ShootingConfig.redRightXIn, ShootingConfig.redRightYIn)
                : new ShotTargeting.Goal(ShootingConfig.blueRightXIn, ShootingConfig.blueRightYIn);
    }


    /** Pending autonomous pose for the next TeleOp start, or null for a standalone start. */
    public Pose savedPose() { return this == RED ? PoseStorage.redPose : PoseStorage.bluePose; }


    public void savePose(Pose pose) {
        if (pose != null && (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading()))) return;
        if (this == RED) PoseStorage.redPose = pose;
        else PoseStorage.bluePose = pose;
    }
}

