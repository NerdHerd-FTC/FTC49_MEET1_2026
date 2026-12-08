package org.firstinspires.ftc.teamcode;


import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Subsystems.Robot.Alliance;
import org.firstinspires.ftc.teamcode.Subsystems.Robot.MyRobot;


public abstract class TestTeleOp extends LinearOpMode {
    protected abstract Alliance alliance();


    @Override public void runOpMode() throws InterruptedException {
        try {
            Alliance alliance = alliance();
            Pose autoPose = alliance.savedPose();
            boolean useAutoPose = autoPose != null;
            while (opModeInInit()) {
                if (gamepad1.dpad_left) useAutoPose = false;
                else if (gamepad1.dpad_right && autoPose != null) useAutoPose = true;

                Pose startPose = useAutoPose ? autoPose : alliance.startPose();
                telemetry.addData("Driver D-pad", autoPose == null
                        ? "Left: Wall start | No Lillian pose"
                        : "Left: Wall start | Right: Lillian");
                telemetry.addData("Start pose source", useAutoPose ? "Lillian" : "Wall start");
                telemetry.addData("Start pose", "x %.1f  y %.1f  h %.1f deg",
                        startPose.x(), startPose.y(), Math.toDegrees(startPose.heading()));
                telemetry.update();
                idle();
            }
            waitForStart();
            if (isStopRequested()) return;

            Pose startPose = useAutoPose ? autoPose : alliance.startPose();
            MyRobot robot = new MyRobot(this, alliance, startPose, useAutoPose);
            alliance.savePose(null);
            while (opModeIsActive()) {
                robot.update();
            }
        } catch (Exception e) {
            throw new RuntimeException(e);
        }
    }
}
