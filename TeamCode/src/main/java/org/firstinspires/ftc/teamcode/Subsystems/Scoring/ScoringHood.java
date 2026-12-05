package org.firstinspires.ftc.teamcode.Subsystems.Scoring;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Configurable
public class ScoringHood extends SubsystemBase {
    public Servo ShooterServo1;
    public double INIT = 0;

    public static double NECTAR = 3000; //710, 740, 760
    public static double POLLEN = 2000;
    public static double AUTOFORWARD = 755;
    public static double BACKWARD = -970;
    public static double SERVO_NECTAR = 0.65;
    public static double SERVO_POLLEN = 0.25;
    public static double kp = 340;// 170
    public static double ki = 0;
    public static double kd = 0.001;
    public static double kf = 0;// 0

    public enum HoodState{
        INIT,
        FORWARD,
        AUTOFORWARD,
        BACKWARD,
        TEST
    }

    public ScoringHood(HardwareMap hardwareMap){
        this.ShooterServo1 = hardwareMap.get(Servo.class, "ShooterServo");
        this.ShooterServo1.setDirection(Servo.Direction.FORWARD);
    }
    public void setServoPosition (double position){
        ShooterServo1.setPosition(position);
    }
    public void changePollen (double change) {
        POLLEN += change;
    }

    public void changeNectar (double change) {
        NECTAR += change;
    }


    public void setHoodState (HoodState state) { //Look into follow of shooter motors
        double vel = 0;
        double pos = 0;
        switch (state) {
            case INIT:
                pos = INIT;
                break;
            case FORWARD:
                pos = SERVO_NECTAR;
                break;
            case BACKWARD:
                pos = -SERVO_POLLEN;
                break;
            case AUTOFORWARD:
                pos = SERVO_POLLEN;
                break;
            case TEST:
                pos = SERVO_POLLEN;
                break;
        }
        ShooterServo1.setPosition(pos);
    }

}
