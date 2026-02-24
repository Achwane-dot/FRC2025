package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.ArmSubsystem;

public class LowerArmCommand extends Command {

    private ArmSubsystem _armSubsystem;
    
    LowerArmCommand(ArmSubsystem armSubsystem) {
        _armSubsystem = armSubsystem;
    }

    @Override
    public void initialize() {
        
    }

    @Override
    public void execute() {
        _armSubsystem.moveAuto(Constants.ArmConstants.kAutoSpeed * -1);
    }
    
    @Override
    public boolean isFinished() {
        return _armSubsystem.isAtMiddle();
    }
}
