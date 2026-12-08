package org.firstinspires.ftc.teamcode.Subsystems.Scoring;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Subsystems.Robot.MyRobot;

@Configurable
public class ScoringGate extends SubsystemBase {
    private MyRobot robot;
    private static Servo GateServo;
    public static double CLOSE = 0.50;
    public static double OPEN = 0.20;

    public enum ScoringGState {
        CLOSE,
        OPEN
    }

    public ScoringGate(HardwareMap hardwareMap){
        GateServo = hardwareMap.get(Servo.class, "Gate");
    }

    public void setPosition(double position){
        GateServo.setPosition(position);
    }

    public double getPosition(){return GateServo.getPosition();}

    public static void setState(ScoringGState state){
        double pos = 0;
        switch (state){
            case CLOSE:
                pos = CLOSE;
                break;
            case OPEN:
                pos = OPEN;
                break;
        };
        GateServo.setPosition(pos);
    }
}