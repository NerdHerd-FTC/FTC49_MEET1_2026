package org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringCommands;


import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ShotTargeting;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.TurretSubsystem;
import org.firstinspires.ftc.teamcode.Subsystems.Robot.MyRobot;


/** Default turret command: continuously point at the selected target while the driver drives. */
public class AimTurretCommand extends CommandBase {
    private final TurretSubsystem turret;
    private final Supplier<ShotTargeting.Solution> solution;
    private final DoubleSupplier turretSupplier;
    private MyRobot robot;
    private double trimRadians;
    private boolean wasManual;
    private double offset;


    public AimTurretCommand(TurretSubsystem turret, Supplier<ShotTargeting.Solution> solution, DoubleSupplier turretSupplier, MyRobot robot) {
        this.robot = robot;
        this.turret = turret;
        this.solution = solution;
        this.turretSupplier = turretSupplier;
        addRequirements(turret);
    }


    @Override public void execute() {
        double stick = turretSupplier.getAsDouble();
        ShotTargeting.Solution shot = solution.get();
        double measuredAngle = turret.getAngle();
        if (!Double.isFinite(stick) || shot == null || !Double.isFinite(shot.turretRadians)
                || !Double.isFinite(measuredAngle)) {
            turret.stop();
            return;
        }
        if (Math.abs(stick) > 0.1) {
            wasManual = true;
            turret.setPower(-stick);
            return;
        }
        if (wasManual) {
            trimRadians = ShotTargeting.wrap(measuredAngle - shot.turretRadians);
            wasManual = false;
            turret.stop();
        }
        if (robot.driver.getButton(GamepadKeys.Button.DPAD_RIGHT))
            offset += 0.01745329;
        if (robot.driver.getButton(GamepadKeys.Button.DPAD_LEFT))
            offset -= 0.01745329;
        turret.setAngle(shot.turretRadians + trimRadians + offset);
    }

    @Override public void end(boolean interrupted) {
        turret.stop();
        wasManual = false;
    }

    public double getTrimRadians() { return trimRadians; }
}
