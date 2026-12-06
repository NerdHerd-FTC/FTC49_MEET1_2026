package org.firstinspires.ftc.teamcode.Subsystems.Robot;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.Robot;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.arcrobotics.ftclib.command.button.Button;
import com.arcrobotics.ftclib.command.button.GamepadButton;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.DriveCommand.DefaultDriveCommand;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.DriveCommand.SlowModeCommand;
import org.firstinspires.ftc.teamcode.Subsystems.Drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.FlowerIntake;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.Intake.IntakeState;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeCommands.ActuateFlowerCommand;
import org.firstinspires.ftc.teamcode.Subsystems.Intake.IntakeCommands.ActuateIntakeCommand;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.GoalTracker;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringCommands.ActuateGateCommand;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringCommands.ActuateHoodCommand;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringCommands.AimTurretCommand;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringCommands.SpinScoringIntakeCommand;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringCommands.SpinShooterCommand;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringGate;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringHood;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringIntakeSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ShotTargeting;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.TurretSubsystem;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

import java.util.function.BooleanSupplier;

public class MyRobot extends Robot {
    DriveSubsystem drive;
    Intake intake;
    ScoringSubsystem shooter;
    ScoringIntakeSubsystem scoringIntake;
    FlowerIntake flowerIntake;
    TurretSubsystem turretSubsystem;
    private AimTurretCommand aimTurretCommand;
    ScoringHood scoringHood;
    DefaultDriveCommand defaultDriveCommand;
    SlowModeCommand slowModeCommand;
    ScoringGate scoringGate;
    Pose saved;

    public LinearOpMode opMode;

    public HardwareMap hardwareMap;
    public Telemetry telemetry;

    public GamepadEx driver;
    public GamepadEx operator;
    private final GoalTracker goals = new GoalTracker();
    private final boolean fromSavedPose;
    private final Pose requestedStartPose;
    private final Integer prevTurretTicks;
    private Integer startTurretTicks;
    private Pose firstReadPose;
    private ShotTargeting.Solution shot;
    private String mode = "Manual drive";
    private final Alliance alliance;


    public enum TeleopMode {
        FIELD,
        ROBOT,
        TEST
    }
    public MyRobot (LinearOpMode opMode, TeleopMode mode, Alliance alliance) {
        this.opMode = opMode;
        this.hardwareMap = opMode.hardwareMap;
        this.telemetry = opMode.telemetry;
        this.driver = new GamepadEx(opMode.gamepad1);
        this.operator = new GamepadEx(opMode.gamepad2);
        this.alliance = alliance;
        this.saved = alliance.savedPose();
        fromSavedPose = saved != null;
        requestedStartPose = fromSavedPose ? saved : alliance.startPose();
        prevTurretTicks = PoseStorage.lastTurretTicks;
        initTele(mode);
    }

    public void initTele (TeleopMode mode){
        if (mode == TeleopMode.FIELD){
            reset();
            enable();
            drive = new DriveSubsystem(this.hardwareMap, requestedStartPose,
                    alliance.driveOffsetRadians());

            intake = new Intake(this.hardwareMap);
            shooter = new ScoringSubsystem(this.hardwareMap);
            scoringIntake = new ScoringIntakeSubsystem(this.hardwareMap);
            flowerIntake = new FlowerIntake(this.hardwareMap);
            turretSubsystem = new TurretSubsystem(this.hardwareMap, !PoseStorage.turretZeroed);
            startTurretTicks = turretSubsystem.getTicks();
            drive.setFieldOriented(true);
            defaultDriveCommand = new DefaultDriveCommand(drive,
                    driver::getLeftX,
                    driver::getLeftY,
                    driver::getRightX
            );

            slowModeCommand = new SlowModeCommand(drive,
                    driver::getLeftX,
                    driver::getLeftY,
                    driver::getRightX
            );
            flowerIntake.setState(FlowerIntake.FlowerState.RETRACT);
            CommandScheduler.getInstance().setDefaultCommand(drive, defaultDriveCommand);
            shooter.setShooterState(ScoringSubsystem.ShooterState.FORWARD);
            intake.setState(IntakeState.FORWARD);
            aimTurretCommand = new AimTurretCommand(turretSubsystem, () -> shot, operator::getRightX);
            turretSubsystem.setDefaultCommand(aimTurretCommand);
            Button driverSlowMode = new GamepadButton(driver, GamepadKeys.Button.LEFT_BUMPER);
            Button shooterStart = new GamepadButton(operator, GamepadKeys.Button.RIGHT_BUMPER);
            Button intakeReverse = new GamepadButton(driver, GamepadKeys.Button.X);
            Button flowerStart = new GamepadButton(driver, GamepadKeys.Button.Y);
            Button testStart = new GamepadButton(operator, GamepadKeys.Button.LEFT_BUMPER);
            Button driverCalibrate = new GamepadButton(driver, GamepadKeys.Button.B);

            driverSlowMode
                    .whenPressed(slowModeCommand)
                    .whenReleased(defaultDriveCommand);
            
            /*autoDrive
                    .whenPressed(new AutoDriveCommand(drive))
                            .whenReleased(defaultDriveCommand);*/
            shooterStart
                    .whenPressed(
                            new ParallelCommandGroup
                                    (
                                            new SpinShooterCommand(shooter, ScoringSubsystem.ShooterState.FORWARD),
                                            new ActuateIntakeCommand(intake, IntakeState.NECTAR),
                                            new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.NECTAR)
                                    ))
                            .whenReleased(new ParallelCommandGroup(
                                    new SpinShooterCommand(shooter, ScoringSubsystem.ShooterState.FORWARD),
                                    new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.INIT),
                                    new ActuateIntakeCommand(intake, IntakeState.FORWARD)
                            ));

            intakeReverse
                    .whenPressed(
                            new ParallelCommandGroup
                                    (
                                            new ActuateIntakeCommand(intake, IntakeState.BACKWARD),
                                            new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.REVERSE)
                                    ))
                    .whenReleased(
                            new ParallelCommandGroup
                                    (
                                            new ActuateIntakeCommand(intake, IntakeState.FORWARD),
                                            new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.INIT)
                                    ));

            flowerStart
                    .whenPressed(new ActuateFlowerCommand(flowerIntake, FlowerIntake.FlowerState.INTAKE))
                    .whenReleased(new ActuateFlowerCommand(flowerIntake, FlowerIntake.FlowerState.RETRACT));


            testStart
                    .whenPressed(
                            new SequentialCommandGroup
                                    (
                                            new SpinShooterCommand(shooter, ScoringSubsystem.ShooterState.TEST),
                                            new WaitCommand(500),
                                            new ActuateIntakeCommand(intake, IntakeState.POLLEN),
                                            new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.POLLEN)
                                    ))
                    .whenReleased(
                            new ParallelCommandGroup(
                                    new SpinShooterCommand(shooter, ScoringSubsystem.ShooterState.FORWARD),
                                    new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.INIT),
                                    new ActuateIntakeCommand(intake, IntakeState.FORWARD)
                            )
                    );
            driverCalibrate.whenPressed(new InstantCommand(() -> resetPose()));
            /*shooterStop
                    .whenPressed(new ParallelCommandGroup
                            (
                                    new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.INIT)
                            ));*/

        }if (mode == TeleopMode.ROBOT){
            reset();
            enable();
            drive = new DriveSubsystem(opMode.hardwareMap, requestedStartPose,
                    alliance.driveOffsetRadians());
            intake = new Intake(this.hardwareMap);
            shooter = new ScoringSubsystem(this.hardwareMap);
            scoringIntake = new ScoringIntakeSubsystem(this.hardwareMap);
            flowerIntake = new FlowerIntake(this.hardwareMap);
            drive.setFieldOriented(false);
            defaultDriveCommand = new DefaultDriveCommand(drive,
                    driver::getLeftX,
                    driver::getLeftY,
                    driver::getRightX
            );

            slowModeCommand = new SlowModeCommand(drive,
                    driver::getLeftX,
                    driver::getLeftY,
                    driver::getRightX
            );
            flowerIntake.setState(FlowerIntake.FlowerState.RETRACT);
            CommandScheduler.getInstance().setDefaultCommand(drive, defaultDriveCommand);
            shooter.setShooterState(ScoringSubsystem.ShooterState.FORWARD);
            intake.setState(IntakeState.FORWARD);
            Button driverSlowMode = new GamepadButton(driver, GamepadKeys.Button.LEFT_BUMPER);
            Button shooterStart = new GamepadButton(operator, GamepadKeys.Button.RIGHT_BUMPER);
            Button testStart = new GamepadButton(operator, GamepadKeys.Button.LEFT_BUMPER);
            Button intakeReverse = new GamepadButton(driver, GamepadKeys.Button.X);
            Button flowerStart = new GamepadButton(driver, GamepadKeys.Button.Y);

            driverSlowMode
                    .whenPressed(slowModeCommand)
                    .whenReleased(defaultDriveCommand);

            /*autoDrive
                    .whenPressed(new AutoDriveCommand(drive))
                            .whenReleased(defaultDriveCommand);*/
            shooterStart
                    .whenPressed(
                            new ParallelCommandGroup
                                    (
                                            new SpinShooterCommand(shooter, ScoringSubsystem.ShooterState.FORWARD),
                                            new ActuateIntakeCommand(intake, IntakeState.NECTAR),
                                            new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.NECTAR)
                                    ))
                    .whenReleased(
                            new ParallelCommandGroup(
                                    new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.INIT),
                                    new ActuateIntakeCommand(intake, IntakeState.FORWARD)
                            )
                    );

            intakeReverse
                    .whenPressed(
                            new ParallelCommandGroup
                                    (
                                            new ActuateIntakeCommand(intake, IntakeState.BACKWARD),
                                            new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.REVERSE)
                                    ))
                    .whenReleased(
                            new ParallelCommandGroup
                                    (
                                            new ActuateIntakeCommand(intake, IntakeState.FORWARD),
                                            new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.INIT)
                                    ));

            flowerStart
                    .whenPressed(new ActuateFlowerCommand(flowerIntake, FlowerIntake.FlowerState.INTAKE))
                    .whenReleased(new ActuateFlowerCommand(flowerIntake, FlowerIntake.FlowerState.RETRACT));

            testStart
                    .whenPressed(
                            new SequentialCommandGroup
                                    (
                                            new SpinShooterCommand(shooter, ScoringSubsystem.ShooterState.TEST),
                                            new WaitCommand(500),
                                            new ActuateIntakeCommand(intake, IntakeState.POLLEN),
                                            new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.POLLEN)
                                    ))
                    .whenReleased(
                            new ParallelCommandGroup(
                                    new SpinShooterCommand(shooter, ScoringSubsystem.ShooterState.FORWARD),
                                    new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.INIT),
                                    new ActuateIntakeCommand(intake, IntakeState.FORWARD)
                            )
                    );


        } else if (mode == TeleopMode.TEST){
            reset();
            enable();
            drive = new DriveSubsystem(this.hardwareMap, requestedStartPose,
                    alliance.driveOffsetRadians());
            scoringHood = new ScoringHood(this.hardwareMap);
            scoringGate = new ScoringGate(this.hardwareMap);
            intake = new Intake(this.hardwareMap);
            shooter = new ScoringSubsystem(this.hardwareMap);
            scoringIntake = new ScoringIntakeSubsystem(this.hardwareMap);
            flowerIntake = new FlowerIntake(this.hardwareMap);
            turretSubsystem = new TurretSubsystem(this.hardwareMap, !PoseStorage.turretZeroed);
            startTurretTicks = turretSubsystem.getTicks();
            drive.setFieldOriented(true);
            defaultDriveCommand = new DefaultDriveCommand(drive,
                    driver::getLeftX,
                    driver::getLeftY,
                    driver::getRightX
            );

            slowModeCommand = new SlowModeCommand(drive,
                    driver::getLeftX,
                    driver::getLeftY,
                    driver::getRightX
            );
            flowerIntake.setState(FlowerIntake.FlowerState.RETRACT);
            CommandScheduler.getInstance().setDefaultCommand(drive, defaultDriveCommand);
            shooter.setShooterState(ScoringSubsystem.ShooterState.TEST);
            intake.setState(IntakeState.FORWARD);
            aimTurretCommand = new AimTurretCommand(turretSubsystem, () -> shot, operator::getRightX);
            turretSubsystem.setDefaultCommand(aimTurretCommand);

            Button driverSlowMode = new GamepadButton(driver, GamepadKeys.Button.RIGHT_BUMPER);
            Button shooterStart = new GamepadButton(operator, GamepadKeys.Button.RIGHT_BUMPER);
            Button intakeReverse = new GamepadButton(driver, GamepadKeys.Button.X);
            Button flowerStart = new GamepadButton(driver, GamepadKeys.Button.Y);
            Button testStart = new GamepadButton(operator, GamepadKeys.Button.LEFT_BUMPER);
            Button driverCalibrate = new GamepadButton(driver, GamepadKeys.Button.B);
            Button pollenIncrease = new GamepadButton(operator, GamepadKeys.Button.DPAD_UP);
            Button pollenDecrease = new GamepadButton(operator, GamepadKeys.Button.DPAD_DOWN);
            Button nectarIncrease = new GamepadButton(operator, GamepadKeys.Button.DPAD_LEFT);
            Button nectarDecrease = new GamepadButton(operator, GamepadKeys.Button.DPAD_RIGHT);
            Button kpIncrease = new GamepadButton(operator, GamepadKeys.Button.Y);
            Button kpDecrease = new GamepadButton(operator, GamepadKeys.Button.X);
            Button slowNectar = new GamepadButton(operator, GamepadKeys.Button.A);
            Button intakeBalls = new GamepadButton(driver, GamepadKeys.Button.LEFT_BUMPER);
            Button nectarIntakeIncrease = new GamepadButton(driver, GamepadKeys.Button.DPAD_UP);
            Button nectarIntakeDecrease = new GamepadButton(driver, GamepadKeys.Button.DPAD_DOWN);
            // Shift the robot's X position by 1 in to nudge the turret aim (teammate tuning aid).
            Button turretRight = new GamepadButton(driver, GamepadKeys.Button.DPAD_RIGHT);
            Button turretLeft = new GamepadButton(driver, GamepadKeys.Button.DPAD_LEFT);

            driverSlowMode
                    .whenPressed(slowModeCommand)
                    .whenReleased(defaultDriveCommand);

            /*autoDrive
                    .whenPressed(new AutoDriveCommand(drive))
                            .whenReleased(defaultDhttps://github.com/Niconut/Decode-49-Regionals.gitriveCommand);*/
            shooterStart
                    .whenPressed(
                            new ParallelCommandGroup(
                                new SpinShooterCommand(shooter, ScoringSubsystem.ShooterState.FORWARD),
                                new ActuateHoodCommand(scoringHood, ScoringHood.HoodState.FORWARD)
                            )
                    )
                    .whenReleased(
                        new SequentialCommandGroup(
                            new ActuateGateCommand(scoringGate, ScoringGate.ScoringGState.OPEN),
                            new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.NECTAR),
                            new ActuateIntakeCommand(intake, IntakeState.NECTAR),
                            new WaitCommand(2000),
                            new ActuateGateCommand(scoringGate, ScoringGate.ScoringGState.CLOSE),
                            new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.INIT),
                            new ActuateIntakeCommand(intake, IntakeState.INIT)
                    ));

            intakeReverse
                    .whenPressed(
                            new ParallelCommandGroup
                                    (
                                            new ActuateIntakeCommand(intake, IntakeState.BACKWARD),
                                            new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.REVERSE)
                                    ))
                    .whenReleased(
                            new ParallelCommandGroup
                                    (
                                            new ActuateIntakeCommand(intake, IntakeState.FORWARD),
                                            new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.INIT)
                                    ));

            flowerStart
                    .whenPressed(new ActuateFlowerCommand(flowerIntake, FlowerIntake.FlowerState.INTAKE))
                    .whenReleased(new ActuateFlowerCommand(flowerIntake, FlowerIntake.FlowerState.RETRACT));


            testStart
                    .whenPressed(
                            new ParallelCommandGroup(
                                    new ActuateHoodCommand(scoringHood, ScoringHood.HoodState.TEST),
                                    new SpinShooterCommand(shooter, ScoringSubsystem.ShooterState.TEST)
                            )
                    )
                    .whenReleased(
                            new SequentialCommandGroup(
                                    new ActuateGateCommand(scoringGate, ScoringGate.ScoringGState.OPEN),
                                    new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.POLLEN),
                                    new ActuateIntakeCommand(intake, IntakeState.POLLEN),
                                    new WaitCommand(2000),
                                    new ActuateGateCommand(scoringGate, ScoringGate.ScoringGState.CLOSE),
                                    new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.INIT),
                                    new ActuateIntakeCommand(intake, IntakeState.INIT)
                    ));

            intakeBalls.whenPressed(
                    new ActuateIntakeCommand(intake, IntakeState.FORWARD)
            );

            slowNectar
                    .whenPressed(
                            new SequentialCommandGroup
                                    (
                                            new SpinShooterCommand(shooter, ScoringSubsystem.ShooterState.TEST),
                                            new ActuateIntakeCommand(intake, IntakeState.POLLEN),
                                            new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.SLOWTAR)
                                    ))
                    .whenReleased(
                            new ParallelCommandGroup(
                                    new SpinShooterCommand(shooter, ScoringSubsystem.ShooterState.FORWARD),
                                    new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.INIT),
                                    new ActuateIntakeCommand(intake, IntakeState.FORWARD)
                            )
                    );

            driverCalibrate.whenPressed(new InstantCommand(() -> resetPose()));
            pollenIncrease.whenPressed(
                    new InstantCommand(()-> shooter.changePollen(10))
            );
            pollenDecrease.whenPressed(
                    new InstantCommand(()-> shooter.changePollen(-10))
            );
            nectarIncrease.whenPressed(
                    new InstantCommand(()-> shooter.changeNectar(20))
            );
            nectarDecrease.whenPressed(
                    new InstantCommand(()-> shooter.changeNectar(-20))
            );
            kpIncrease.whenPressed(
                    new InstantCommand(()-> shooter.changeKp(5))
            );
            kpDecrease.whenPressed(
                    new InstantCommand(()-> shooter.changeKp(-5))
            );
            nectarIntakeIncrease.whenPressed(
                    new InstantCommand(()-> intake.changeNectar(0.05))
            );
            nectarIntakeDecrease.whenPressed(
                    new InstantCommand(()-> intake.changeNectar(-0.05))
            );
            turretRight.whenPressed(
                    new InstantCommand(()-> drive.setPose(drive.getPose().x() - 1, drive.getPose().y(), drive.getPose().heading()))
            );
            turretLeft.whenPressed(
                    new InstantCommand(()-> drive.setPose(drive.getPose().x() + 1, drive.getPose().y(), drive.getPose().heading()))
            );


            /*shooterStop
                    .whenPressed(new ParallelCommandGroup
                            (
                                    new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.INIT)
                            ));*/
        }
    }
    public void update() {
        drive.update();
        if (firstReadPose == null) firstReadPose = drive.getPose();
        Pose pose = drive.getPose();
        // Saved every loop so the next TeleOp run resumes from here, not from an old auto pose.
        alliance.savePose(pose);
        // Goals are rebuilt every loop so Panels edits apply live.
        shot = goals.update(pose, alliance.leftGoal(), alliance.rightGoal());
        shooter.setDistance(shot == null ? Double.NaN : shot.distanceIn);
        if (turretSubsystem != null) PoseStorage.lastTurretTicks = turretSubsystem.getTicks();
        // run() polls buttons and runs the FTCLib scheduler.
        opMode.telemetry.addData("Start pose from", fromSavedPose ? "saved last run" : "auto start (no saved pose)");
        opMode.telemetry.addData("Start pose asked", fmt(requestedStartPose));
        opMode.telemetry.addData("Pose 1st read", fmt(firstReadPose));
        opMode.telemetry.addData("Pose now", fmt(pose));
        opMode.telemetry.addData("Goal", goals.isLeft() ? "LEFT" : "RIGHT");
        opMode.telemetry.addData("Distance to goal (in)", shot == null ? "none" : Math.round(shot.distanceIn * 10) / 10.0);
        opMode.telemetry.addData("Turret ticks end of last run", prevTurretTicks == null ? "none" : prevTurretTicks);
        opMode.telemetry.addData("Turret ticks at start", startTurretTicks == null ? "none" : startTurretTicks);
        if (turretSubsystem != null) {
            opMode.telemetry.addData("Turret ticks now", turretSubsystem.getTicks());
            opMode.telemetry.addData("Turret angle now (deg)", Math.toDegrees(turretSubsystem.getAngle()));
            opMode.telemetry.addData("Turret target (deg)", Math.toDegrees(turretSubsystem.getCommandedAngle()));
            if (aimTurretCommand != null) {
                opMode.telemetry.addData("Turret trim (deg)", Math.toDegrees(aimTurretCommand.getTrimRadians()));
            }
            if (shot != null) opMode.telemetry.addData("Shot target angle (deg)", Math.toDegrees(shot.turretRadians));
        }
        opMode.telemetry.addData("ShooterPower", shooter.getVelocity());
        opMode.telemetry.addData("Shooter target speed", Math.round(shooter.getTargetVelocity())
                + (shooter.isFromTable() ? " (from table)" : " (fixed)"));
        opMode.telemetry.addData("PollenPower", shooter.getPollenPower());
        opMode.telemetry.addData("NectarPower", shooter.getNectarPower());
        opMode.telemetry.addData("Kp ", shooter.getKp());
        opMode.telemetry.addData("NectarIntake ", intake.getNectar());
        opMode.telemetry.addData("NectarIndexer ", scoringIntake.getNectarIndexer());
        opMode.telemetry.addData("NectarFeeder ", scoringIntake.getNectarFeeder());
        if (ScoringSubsystem.isTuningChanged()) {
            opMode.telemetry.addData("Shooter warning", "SHOOTER TUNING CHANGED: restart app to reset");
        }
        opMode.telemetry.update();
        run();
    }

    private static String fmt(Pose pose) {
        return pose == null ? "none" : String.format("x %.1f  y %.1f  h %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }

    /** Driver B: snap to the measured corner pose. Returns false while it is still unset. */
    public boolean resetPose() {
        Pose pose = alliance.resetPose();
        if (pose == null) return false;
        drive.setPose(pose);
        return true;
    }


}
