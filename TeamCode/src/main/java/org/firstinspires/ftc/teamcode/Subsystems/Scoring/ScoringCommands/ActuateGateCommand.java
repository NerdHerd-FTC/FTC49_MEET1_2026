package org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringCommands;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringGate;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringHood;

public class ActuateGateCommand extends CommandBase {
    private final ScoringGate scoringGate;
    private final ScoringGate.ScoringGState targetState;

    public ActuateGateCommand(ScoringGate subsystem, ScoringGate.ScoringGState inputState){
        this.scoringGate = subsystem;
        this.targetState = inputState;
        addRequirements(scoringGate);
    }

    @Override
    public void initialize(){
        scoringGate.setState(targetState);
    }

    public void execute(){
        //nothing to do in the loop
    }

    @Override
    public boolean isFinished(){
        return  true;
    }

    @Override
    public void end(boolean interrupted){

    }
}
