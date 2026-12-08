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
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Subsystems.Intake.FlowerIntake;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Robot.Alliance;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.GoalTracker;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringGate;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringIntakeSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ShotTargeting;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.TurretSubsystem;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

@Autonomous(name = "Lillian", group = "Autonomous")
public class Lillian extends LinearOpMode {
    private static final long GATE_OPEN_MS = 250;

    private Follower follower;
    private TurretSubsystem turret;
    private ScoringSubsystem shooter;
    private ScoringGate scoringGate;
    private FlowerIntake flower;
    private Intake intake;
    private ScoringIntakeSubsystem scoringIntake;
    private final GoalTracker goals = new GoalTracker();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(35.0366, 8.3461, 180);
    private final Pose path1 = poseFactory.of(10, 8, 180);
    private final Pose point2Start = poseFactory.of(10, 8, 180);
    private final Pose point2 = poseFactory.of(49.7388, 120.336, 90);
    private final Pose point2Control1 = poseFactory.of(36.2956, 133.0084, 0);
    private final Pose point3 = poseFactory.of(47, 124, 90);
    private final Pose point4 = poseFactory.of(16, 48, 180);
    private final Pose point4Control1 = poseFactory.of(12.4352, 33.7549, 0);
    private final Pose point5Start = poseFactory.of(16, 48, 180);
    private final Pose point5 = poseFactory.of(7.9981, 102, 0);
    private final Pose point5Control1 = poseFactory.of(34, 102, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                flowerInit(),
                setGate(ScoringGate.ScoringGState.CLOSE),
                startIntake(),
                setScoringIntake(ScoringIntakeSubsystem.ScoringIntakeState.AUTO_INTAKE),
                setShooter(ScoringSubsystem.ShooterState.AUTOFORWARD),
                waitMs(3000),
                setGate(ScoringGate.ScoringGState.OPEN),
                waitMs(1500),
                setScoringIntake(ScoringIntakeSubsystem.ScoringIntakeState.AUTO),
                waitMs(2000),
                setScoringIntake(ScoringIntakeSubsystem.ScoringIntakeState.AUTO_INTAKE),
                setGate(ScoringGate.ScoringGState.CLOSE),
                follow(follower, path1()),
                waitMs(1500),
                parallel(
                        sequential(
                                waitUntil(() -> !follower.isBusy() || follower.completion() >= 0.5),
                                flowerStart()
                        ),
                        waitMs(2000),
                        follow(follower, path2())
                ),

                // Shoot the pieces collected on path 1 before approaching the flower.
                setGate(ScoringGate.ScoringGState.OPEN),
                waitMs(GATE_OPEN_MS),
                setScoringIntake(ScoringIntakeSubsystem.ScoringIntakeState.AUTO),
                waitMs(2000),
                setScoringIntake(ScoringIntakeSubsystem.ScoringIntakeState.AUTO_INTAKE),
                setGate(ScoringGate.ScoringGState.CLOSE),

                setGate(ScoringGate.ScoringGState.CLOSE),
                startIntake(),
                setScoringIntake(ScoringIntakeSubsystem.ScoringIntakeState.AUTO_INTAKE),
                follow(follower, path3()),
                setGate(ScoringGate.ScoringGState.OPEN),
                waitMs(GATE_OPEN_MS),
                setScoringIntake(ScoringIntakeSubsystem.ScoringIntakeState.AUTO),
                waitMs(5000),
                setScoringIntake(ScoringIntakeSubsystem.ScoringIntakeState.AUTO_INTAKE),
                setGate(ScoringGate.ScoringGState.CLOSE),
                setShooter(ScoringSubsystem.ShooterState.INIT),

                // Back away with the flower intake deployed, then retract.
                follow(follower, Paths.line(point3, point2).linear(point3, point2)),
                flowerInit(),
                parallel(
                        sequential(
                                waitUntil(() -> !follower.isBusy() || follower.completion() >= 0.5),
                                flowerStart()
                        ),
                        follow(follower, path4())
                ),
                waitMs(2000),
                parallel(follow(follower, path5()), flowerInit())
        );
    }

    private Command setShooter(ScoringSubsystem.ShooterState state) {
        return instant(() -> shooter.setShooterState(state)).requiring(shooter);
    }

    private Command setGate(ScoringGate.ScoringGState state) {
        return instant(() -> ScoringGate.setState(state)).requiring(scoringGate);
    }

    private Command startIntake() {
        return instant(() -> intake.setState(Intake.IntakeState.FORWARD)).requiring(intake);
    }

    private Command setScoringIntake(ScoringIntakeSubsystem.ScoringIntakeState state) {
        return instant(() -> scoringIntake.setScoringIntakeState(state)).requiring(scoringIntake);
    }

    private Command flowerInit() {
        return instant(() -> flower.setState(FlowerIntake.FlowerState.RETRACT))
                .requiring(flower);
    }

    private Command flowerStart() {
        return instant(() -> flower.setState(FlowerIntake.FlowerState.INTAKE))
                .requiring(flower);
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
        scoringGate = new ScoringGate(hardwareMap);
        flower = new FlowerIntake(hardwareMap);
        // Auto always zeroes the turret: place it at turretStartDeg before INIT.
        turret = new TurretSubsystem(hardwareMap, true);
        waitForStart();
        if (isStopRequested()) return;

        follower.update();
        Alliance.RED.savePose(follower.pose());
        shooter.setDistance(updateShot().distanceIn);
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Alliance.RED.savePose(follower.pose());

            // Turret aims at the nearer red goal from the path pose every loop, same as TeleOp.
            ShotTargeting.Solution shot = updateShot();
            if (Double.isFinite(shot.turretRadians)) turret.setAngle(shot.turretRadians);
            else turret.stop();
            shooter.setDistance(shot.distanceIn);
            Scheduler.execute();
            PoseStorage.lastTurretTicks = turret.getTicks();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            telemetry.addData("Goal", goals.isLeft() ? "LEFT" : "RIGHT");
            telemetry.addData("Distance to goal (in)", Double.isFinite(shot.distanceIn)
                    ? Math.round(shot.distanceIn * 10) / 10.0 : "unavailable");
            telemetry.addData("Shooter target speed", Math.round(shooter.getTargetVelocity())
                    + (shooter.isFromTable() ? " (from table)" : " (fixed)"));
            telemetry.addData("Shooter measured speed", Math.round(shooter.getVelocity()));
            telemetry.addData("Gate command", scoringGate.getPosition());
            telemetry.addData("Turret angle now (deg)", Math.toDegrees(turret.getAngle()));
            telemetry.addData("Turret target (deg)", Math.toDegrees(turret.getCommandedAngle()));

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        turret.stop();
        scoringIntake.setScoringIntakeState(ScoringIntakeSubsystem.ScoringIntakeState.INIT);
        ScoringGate.setState(ScoringGate.ScoringGState.CLOSE);
    }

    private ShotTargeting.Solution updateShot() {
        return goals.update(follower.pose(), Alliance.RED.leftGoal(), Alliance.RED.rightGoal());
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).linear(point2, point3);
    }

    public Path path4() {
        return Paths.curve(point2, point4Control1, point4).linear(point2, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }
}
