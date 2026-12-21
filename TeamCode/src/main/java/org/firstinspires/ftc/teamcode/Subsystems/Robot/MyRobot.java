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
    public boolean hoodMode = false;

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
    private boolean intakeEnabled = true;


    public MyRobot(LinearOpMode opMode, Alliance alliance, Pose startPose, boolean useSavedPose) {
        this.opMode = opMode;
        this.hardwareMap = opMode.hardwareMap;
        this.telemetry = opMode.telemetry;
        this.driver = new GamepadEx(opMode.gamepad1);
        this.operator = new GamepadEx(opMode.gamepad2);
        this.alliance = alliance;
        fromSavedPose = useSavedPose;
        requestedStartPose = startPose;
        prevTurretTicks = PoseStorage.lastTurretTicks;
        initTele();
    }

    private void initTele() {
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
        scoringGate.setState(ScoringGate.ScoringGState.CLOSE);
        intake.setState(IntakeState.FORWARD);
        scoringIntake.setScoringIntakeState(ScoringIntakeSubsystem.ScoringIntakeState.AUTO_INTAKE);
        aimTurretCommand = new AimTurretCommand(turretSubsystem, () -> shot, operator::getRightX,
                goals::isLeft);
        turretSubsystem.setDefaultCommand(aimTurretCommand);

        Button driverSlowMode = new GamepadButton(driver, GamepadKeys.Button.RIGHT_BUMPER);
        Button shooterStart = new GamepadButton(operator, GamepadKeys.Button.RIGHT_BUMPER);
        Button intakeReverse = new GamepadButton(driver, GamepadKeys.Button.X);
        Button flowerStart = new GamepadButton(driver, GamepadKeys.Button.Y);
        Button testStart = new GamepadButton(operator, GamepadKeys.Button.LEFT_BUMPER);
        Button pollenIncrease = new GamepadButton(operator, GamepadKeys.Button.DPAD_UP);
        Button pollenDecrease = new GamepadButton(operator, GamepadKeys.Button.DPAD_DOWN);
        Button nectarIncrease = new GamepadButton(operator, GamepadKeys.Button.DPAD_LEFT);
        Button nectarDecrease = new GamepadButton(operator, GamepadKeys.Button.DPAD_RIGHT);
        Button kpIncrease = new GamepadButton(operator, GamepadKeys.Button.Y);
        Button kpDecrease = new GamepadButton(operator, GamepadKeys.Button.X);
        Button slowNectar = new GamepadButton(operator, GamepadKeys.Button.A);
        Button intakeBalls = new GamepadButton(driver, GamepadKeys.Button.LEFT_BUMPER);

        driverSlowMode
                .whenPressed(slowModeCommand)
                .whenReleased(defaultDriveCommand);

        /*autoDrive
                .whenPressed(new AutoDriveCommand(drive))
                        .whenReleased(defaultDhttps://github.com/Niconut/Decode-49-Regionals.gitriveCommand);*/
        testStart.whenPressed(
                new ConditionalCommand(
                        new ParallelCommandGroup(
                                new SpinShooterCommand(shooter, ScoringSubsystem.ShooterState.TEST),
                                new ActuateHoodCommand(scoringHood, ScoringHood.HoodState.TEST),
                                new InstantCommand(()-> hoodMode = false)
                        ),
                        new ParallelCommandGroup(
                                new SpinShooterCommand(shooter, ScoringSubsystem.ShooterState.FORWARD),
                                new ActuateHoodCommand(scoringHood, ScoringHood.HoodState.FORWARD),
                                new InstantCommand(()-> hoodMode = true)
                        ),
                        ()-> {return (hoodMode);}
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
                                        new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.AUTO_INTAKE)
                                ));

        flowerStart
                .whenPressed(new ActuateFlowerCommand(flowerIntake, FlowerIntake.FlowerState.INTAKE))
                .whenReleased(new ActuateFlowerCommand(flowerIntake, FlowerIntake.FlowerState.RETRACT));


        shooterStart
                .whenPressed(
                        new SequentialCommandGroup(
                                new ActuateGateCommand(scoringGate, ScoringGate.ScoringGState.OPEN),
                                new ParallelCommandGroup(
                                        new ActuateIntakeCommand(intake, IntakeState.FORWARD),
                                        new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.AUTO)
                                )
                        )
                ).whenReleased(
                        new SequentialCommandGroup(
                                new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.AUTO_INTAKE),
                                new ActuateGateCommand(scoringGate, ScoringGate.ScoringGState.CLOSE)
                        )
                );

        intakeBalls.whenPressed(
                new ParallelCommandGroup(
                        new InstantCommand(() -> intakeEnabled = !intakeEnabled),
                        new SpinScoringIntakeCommand(scoringIntake,
                                ScoringIntakeSubsystem.ScoringIntakeState.AUTO_INTAKE)
                )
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
                                new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.AUTO_INTAKE),
                                new ActuateIntakeCommand(intake, IntakeState.FORWARD)
                        )
                );

        new GamepadButton(driver, GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(new InstantCommand(() -> drive.setPose(alliance.startPose())));
        new GamepadButton(driver, GamepadKeys.Button.RIGHT_STICK_BUTTON)
                .whenPressed(new InstantCommand(drive::setFieldForwardFromHeading));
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

        /*shooterStop
                .whenPressed(new ParallelCommandGroup
                        (
                                new SpinScoringIntakeCommand(scoringIntake, ScoringIntakeSubsystem.ScoringIntakeState.INIT)
                        ));*/
    }
    public void update() {
        drive.update();
        if (firstReadPose == null) firstReadPose = drive.getPose();
        Pose pose = drive.getPose();
        // Goals are rebuilt every loop so Panels edits apply live.
        shot = goals.update(pose, alliance.leftGoal(), alliance.rightGoal());
        shooter.setDistance(shot == null ? Double.NaN : shot.distanceIn);
        if (turretSubsystem != null) PoseStorage.lastTurretTicks = turretSubsystem.getTicks();
        // run() polls buttons and runs the FTCLib scheduler.
        opMode.telemetry.addData("Start pose from", fromSavedPose ? "Lillian" : "Wall start");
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
        opMode.telemetry.addData("Shooter measured speed", Math.round(shooter.getVelocity()));
        opMode.telemetry.addData("Shooter state", shooter.getShooterState());
        opMode.telemetry.addData("Shot mode (operator LB)", hoodMode ? "NECTAR" : "POLLEN");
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
        intake.setState(requestedIntakeState());
    }

    private IntakeState requestedIntakeState() {
        if (operator.getButton(GamepadKeys.Button.RIGHT_BUMPER)) return IntakeState.FORWARD;
        if (!intakeEnabled) return IntakeState.INIT;
        if (driver.getButton(GamepadKeys.Button.X)) return IntakeState.BACKWARD;
        if (operator.getButton(GamepadKeys.Button.A)) return IntakeState.POLLEN;
        return IntakeState.FORWARD;
    }

    private static String fmt(Pose pose) {
        return pose == null ? "none" : String.format("x %.1f  y %.1f  h %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }
}
