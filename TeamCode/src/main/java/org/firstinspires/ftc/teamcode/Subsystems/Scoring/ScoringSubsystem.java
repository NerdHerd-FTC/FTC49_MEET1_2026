package org.firstinspires.ftc.teamcode.Subsystems.Scoring;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
@Configurable
public class ScoringSubsystem extends SubsystemBase {
    private static final double DEFAULT_NECTAR = 3200;
    private static final double DEFAULT_POLLEN = 1090;
    private static final double DEFAULT_KP = 340;

    public DcMotorEx ShooterLeft;
    public double INIT = 0;

    public static double NECTAR = DEFAULT_NECTAR; //710, 740, 760
    public static double POLLEN = DEFAULT_POLLEN;
    public static double AUTOFORWARD = 755;
    public static double BACKWARD = -970;
    public static double SERVO_NECTAR = 0.65;
    public static double SERVO_POLLEN = 0.25;
    public static double kp = DEFAULT_KP;// 170
    public static double ki = 0;
    public static double kd = 0.001;
    public static double kf = 0;// 0

    private final ShotTargeting nectarTable = new ShotTargeting();
    private final ShotTargeting pollenTable = new ShotTargeting();
    private ShooterState state = ShooterState.INIT;
    private double distanceIn = Double.NaN;
    private double targetVelocity = 0;
    private boolean fromTable = false;

    public enum ShooterState{
        INIT,
        FORWARD,
        AUTOFORWARD,
        BACKWARD,
        TEST
    }

    public ScoringSubsystem (HardwareMap hardwareMap){
        this.ShooterLeft = hardwareMap.get(DcMotorEx.class, "ShooterMotor");
        this.ShooterLeft.setVelocityPIDFCoefficients(kp,ki,kd,kf);
        this.ShooterLeft.setDirection(DcMotorSimple.Direction.FORWARD);

//        this.ShooterServo2 = hardwareMap.get(CRServo.class, "ShooterServo2");
//        this.ShooterServo2.setDirection(CRServo.Direction.REVERSE);
    }
    public void changePollen (double change) {
        POLLEN += change;
    }

    public void changeNectar (double change) {
        NECTAR += change;
    }
    public void changeKp (double change) {
        kp += change;
        this.ShooterLeft.setVelocityPIDFCoefficients(kp,ki,kd,kf);
    }
    public double getVelocity (){
        return ShooterLeft.getVelocity();
    }
    public double getPollenPower() {return POLLEN;}
    public double getNectarPower() {return NECTAR;}
    public double getKp() {return kp;}
    public double getTargetVelocity() {return targetVelocity;}
    public boolean isFromTable() {return fromTable;}
    public ShooterState getShooterState() {return state;}

    /** Refreshes the active shot speed from the current distance to the goal. */
    public void setDistance(double distanceIn) {
        this.distanceIn = distanceIn;
        if (state == ShooterState.FORWARD || state == ShooterState.TEST || state == ShooterState.AUTOFORWARD) {
            setShooterState(state);
        }
    }

    /** Table speed at the current distance, or the fixed speed if the table is empty/invalid. */
    private double speed(ShotTargeting table, String shots, double fixed) {
        double v = table.speedFor(shots, distanceIn);
        fromTable = Double.isFinite(v);
        return fromTable ? v : fixed;
    }

    public static boolean isTuningChanged() {
        return NECTAR != DEFAULT_NECTAR || POLLEN != DEFAULT_POLLEN || kp != DEFAULT_KP;
    }

    public void setShooterState (ShooterState state) { //Look into follow of shooter motors
        this.state = state;
        fromTable = false;
        double vel = 0;
        double pos = 0;
        switch (state) {
            case INIT:
                vel = INIT;
                pos = INIT;
                break;
            case FORWARD:
                vel = speed(nectarTable, ShootingConfig.nectarShots, NECTAR);
                pos = SERVO_NECTAR;
                break;
            case BACKWARD:
                vel = BACKWARD;
                pos = -SERVO_POLLEN;
                break;
            case AUTOFORWARD:
                vel = speed(pollenTable, ShootingConfig.pollenShots, AUTOFORWARD);
                pos = SERVO_POLLEN;
                break;
            case TEST:
                vel = speed(pollenTable, ShootingConfig.pollenShots, POLLEN);
                pos = SERVO_POLLEN;
                break;
        }
        targetVelocity = vel;
        ShooterLeft.setVelocity(vel);
    }

}
