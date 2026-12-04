package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Subsystems.Robot.Alliance;
import org.firstinspires.ftc.teamcode.Subsystems.Robot.MyRobot;

@TeleOp(name = "RED ROBOT", group = "AA_Drive_Code")
public class RobotTeleop extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        waitForStart();
        if (isStopRequested()) return;
        MyRobot robot = new MyRobot(this, MyRobot.TeleopMode.ROBOT, Alliance.RED);
        try {
            while (opModeIsActive()) robot.update();
        } finally {
            robot.reset();
        }
    }
}
