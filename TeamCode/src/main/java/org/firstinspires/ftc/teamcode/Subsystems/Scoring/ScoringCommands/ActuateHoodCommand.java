package org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringCommands;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringHood;
import org.firstinspires.ftc.teamcode.Subsystems.Scoring.ScoringSubsystem;

public class ActuateHoodCommand extends CommandBase {
    private final ScoringHood scoringHood;
    private final ScoringHood.HoodState targetState;

    public ActuateHoodCommand(ScoringHood subsystem, ScoringHood.HoodState inputState){
        this.scoringHood = subsystem;
        this.targetState = inputState;
        addRequirements(scoringHood);
    }

    @Override
    public void initialize(){
        scoringHood.setHoodState(targetState);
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
