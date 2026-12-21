package org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringCommands;


import com.arcrobotics.ftclib.command.CommandBase;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ShotTargeting;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.TurretSubsystem;


/** Default turret command: continuously point at the selected target while the driver drives. */
public class AimTurretCommand extends CommandBase {
    private final TurretSubsystem turret;
    private final Supplier<ShotTargeting.Solution> solution;
    private final DoubleSupplier turretSupplier;
    private final BooleanSupplier isLeftGoal;
    private double leftTrimRadians;
    private double rightTrimRadians;
    private boolean wasManual;


    public AimTurretCommand(TurretSubsystem turret, Supplier<ShotTargeting.Solution> solution,
                            DoubleSupplier turretSupplier, BooleanSupplier isLeftGoal) {
        this.turret = turret;
        this.solution = solution;
        this.turretSupplier = turretSupplier;
        this.isLeftGoal = isLeftGoal;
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
            double trim = ShotTargeting.wrap(measuredAngle - shot.turretRadians);
            if (isLeftGoal.getAsBoolean()) leftTrimRadians = trim;
            else rightTrimRadians = trim;
            wasManual = false;
            turret.stop();
        }
        double trim = isLeftGoal.getAsBoolean() ? leftTrimRadians : rightTrimRadians;
        turret.setAngle(shot.turretRadians + trim);
    }

    @Override public void end(boolean interrupted) {
        turret.stop();
        wasManual = false;
    }

    public double getTrimRadians() {
        return isLeftGoal.getAsBoolean() ? leftTrimRadians : rightTrimRadians;
    }
}
