package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Subsystems.Intake.FlowerIntake;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Robot.Alliance;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.GoalTracker;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringIntakeSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ShotTargeting;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.TurretSubsystem;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

@Autonomous(name = "Lillian", group = "Autonomous")
public class Lillian extends LinearOpMode {

    private Follower follower;
    private TurretSubsystem turret;
    private ScoringSubsystem shooter;
    private FlowerIntake flower;
    private Intake intake;
    private ScoringIntakeSubsystem scoringIntake;
    private final GoalTracker goals = new GoalTracker();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(35.0366, 8.3461, 180);
    private final Pose path1 = poseFactory.of(10, 8, 180);
    private final Pose point2Start = poseFactory.of(10, 8, 180);
    private final Pose point2 = poseFactory.of(49.7388, 120.336, 0);
    private final Pose point2Control1 = poseFactory.of(21.0274, 87.5357, 0);
    private final Pose point3Start = poseFactory.of(46.7388, 120.336, 90);
    private final Pose point3 = poseFactory.of(47, 125, 90);
    private final Pose point4Start = poseFactory.of(47, 132, 90);
    private final Pose point4 = poseFactory.of(6, 46, 180);
    private final Pose point4Control1 = poseFactory.of(12.4352, 33.7549, 0);
    private final Pose point5Start = poseFactory.of(6, 46, 180);
    private final Pose point5 = poseFactory.of(7.9981, 102, 0);
    private final Pose point5Control1 = poseFactory.of(34, 102, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                flowerInit(),
                shootStart(),
                intakeBalls(),
                waitMs(1000),
                shootBalls(),
                waitMs(3000),
                stopShoot(),
                follow(follower, path1()),
                follow(follower, path2()),
                flowerStart(),
                shootStart(),
                intakeBalls(),
                waitMs(3000),
                shootBalls(),
                waitMs(3000),
                stopShoot(),
                waitMs(1500),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5())
        );
    }

    private Command shootStart() {
        return instant(() -> shooter.setShooterState(ScoringSubsystem.ShooterState.AUTOFORWARD))
                .requiring(shooter);
    }
    private Command flowerInit() {
        return instant(() -> flower.setState(FlowerIntake.FlowerState.RETRACT))
                .requiring(flower);
    }
    private Command flowerStart() {
        return instant(() -> flower.setState(FlowerIntake.FlowerState.INTAKE))
                .requiring(flower);
    }
    private Command intakeBalls() {
        /*return Command.build()
                .setExecute(() -> {
                    intake.setState(Intake.IntakeState.BACKWARD);
                })
                .setDone(() -> {
                    return true;
                })
                .requiring(intake);*/
        return instant(() -> intake.setState(Intake.IntakeState.FORWARD))
                .requiring(intake);

    }

    private Command shootBalls(){
        /*return Command.build()
                .setExecute(() -> {
                    scoringIntake.setScoringIntakeState(ScoringIntakeSubsystem.ScoringIntakeState.SHOOT);
                })
                .setDone(() -> {
                    return true;
                })
                .requiring(scoringIntake);*/
        return instant(() -> scoringIntake.setScoringIntakeState(ScoringIntakeSubsystem.ScoringIntakeState.AUTO))
                .requiring(scoringIntake);

    }

    private Command stopShoot(){
        /*return Command.build()
                .setExecute(() -> {
                    scoringIntake.setScoringIntakeState(ScoringIntakeSubsystem.ScoringIntakeState.INIT);
                })
                .setDone(() -> {
                    return true;
                })
                .requiring(scoringIntake);*/
        return instant(() -> scoringIntake.setScoringIntakeState(ScoringIntakeSubsystem.ScoringIntakeState.INIT))
                .requiring(scoringIntake);

    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        intake = new Intake(hardwareMap);
        scoringIntake = new ScoringIntakeSubsystem(hardwareMap);
        shooter = new ScoringSubsystem(hardwareMap);
        flower = new FlowerIntake(hardwareMap);
        // Auto always zeroes the turret: place it at turretStartDeg before INIT.
        turret = new TurretSubsystem(hardwareMap, true);
        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            PoseStorage.redPose = follower.pose();

            // Turret aims at the nearer red goal from the path pose every loop, same as TeleOp.
            ShotTargeting.Solution shot = goals.update(follower.pose(), Alliance.RED.leftGoal(), Alliance.RED.rightGoal());
            if (shot != null && Double.isFinite(shot.turretRadians)) turret.setAngle(shot.turretRadians);
            else turret.stop();
            PoseStorage.lastTurretTicks = turret.getTicks();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            telemetry.addData("Goal", goals.isLeft() ? "LEFT" : "RIGHT");
            telemetry.addData("Distance to goal (in)", shot == null ? "none" : Math.round(shot.distanceIn * 10) / 10.0);
            telemetry.addData("Turret angle now (deg)", Math.toDegrees(turret.getAngle()));
            telemetry.addData("Turret target (deg)", Math.toDegrees(turret.getCommandedAngle()));

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        turret.stop();
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }
}
