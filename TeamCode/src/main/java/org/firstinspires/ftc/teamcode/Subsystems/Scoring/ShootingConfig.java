package org.firstinspires.ftc.teamcode.Subsystems.Scoring;


import com.bylazar.configurables.annotations.Configurable;


/** Shooting settings editable in Panels. Distances are inches; angles here are degrees. */
@Configurable
public final class ShootingConfig {
    private ShootingConfig() {}


    // Distance from the inside wall to Pedro's robot reference point with the front bumper flush.
    public static volatile double teleOpWallOffsetIn = 9;


    // Turret pivot relative to Pedro's robot reference point. Zero offsets are placeholders.
    public static volatile double shooterForwardIn = 0.987;
    public static volatile double shooterLeftIn = 0;
    // Aim corrections in degrees, subtracted from the robot-relative bearing.
    // Set independently for the driver's right and left goals.
    public static volatile double shooterYawOffsetDeg = -13;
    public static volatile double shooterYawOffsetLeftDeg = 17;


    // Turret motor ("TurretMotor"). PLACEHOLDERS: measure on the robot.
    // turretStartDeg: where the turret physically sits at INIT (0 = forward, 90 = left, CCW+).
    // turretTicksPerDeg: measure with TURRET TUNER, or motor ticks/rev x gear ratio / 360.
    // Flip turretReversed if positive power turns the turret clockwise.
    // Limits may span up to 720 deg; wider than 360 lets the turret wrap around.
    public static volatile double turretStartDeg = 180;
    public static volatile double turretTicksPerDeg = 5.9444;
    public static volatile boolean turretReversed = false;
    public static volatile double turretMinDeg = 90;
    public static volatile double turretMaxDeg = 270;
    // PID on angle error in degrees -> motor power.
    public static volatile double turretKp = 0.1;
    public static volatile double turretKi = 0.01;
    public static volatile double turretKd = 0.001;
    public static volatile double turretMaxPower = 0.6;
    public static volatile double turretToleranceDeg = 2;


    // Auto shots (start, after path4, after path7), in milliseconds.
    // Spin-up: before the first shot, for the flywheel and turret to reach target.
    // Settle: before the later shots, after the robot stops. Feed: how long the feeder runs.
    public static volatile double autoSpinUpMs = 1500;
    public static volatile double autoSettleMs = 500;
    public static volatile double autoFeedMs = 1500;


    // Nominal upward opening bounding-box centers, derived in SHOOTING.md.
    // These are calibration starting points, not surveyed practice-field coordinates.
    // LEFT/RIGHT are from each alliance's driver/operator station looking onto the field.
    public static volatile double redLeftXIn = 59.25;
    public static volatile double redLeftYIn = 91.27;
    public static volatile double redRightXIn = 59.25;
    public static volatile double redRightYIn = 52.73;
    public static volatile double blueLeftXIn = 84.75;
    public static volatile double blueLeftYIn = 52.73;
    public static volatile double blueRightXIn = 84.75;
    public static volatile double blueRightYIn = 91.27;


    // Auto goal pick: switch to the other alliance goal only once it is this many inches closer
    // (to the turret pivot) than the current one. 0 = always the closest; bigger = less flipping.
    public static volatile double goalSwitchMarginIn = 6;


    // Shooter speed by distance to the goal. Lillian also uses the POLLEN table.
    // "distance:speed" pairs in inches:ticks/second, distances increasing, at least 2 pairs,
    // e.g. "40:1000,60:1150,80:1300". Speed is linear between pairs and held past the ends.
    // Leave "" (or invalid) to use the fixed NECTAR/POLLEN speed, which the operator d-pad tunes.
    // The fixed speeds (ScoringSubsystem NECTAR 3200 / POLLEN 1090) are tuned at the auto start
    // position, about 46 in from the goal: put that in each table, e.g. "46:3200,...".
    public static volatile String nectarShots = "";
    public static volatile String pollenShots = "35.6:1080,46.2:1090,69.2:1190";
}
