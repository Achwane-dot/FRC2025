package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ArmSubsystem;

public class ArmCommand extends Command {
    private ArmSubsystem m_armSubsystem;

    private double m_position;
    
    public ArmCommand(ArmSubsystem armSubsystem, double position) {    
        m_armSubsystem = armSubsystem;
        m_position = position;
    }

    @Override
    public void initialize() {
        System.out.println("ARM INIT ----"  + m_position);
        m_armSubsystem.isFinished = false;
    }

    @Override
    public void execute() {
        if (m_armSubsystem.currentState < m_position) {
            m_armSubsystem.isRaising = true;
        } else {
            m_armSubsystem.isRaising = false;
        }

        if (m_position == 0) {
            m_armSubsystem.goToStart();
        }
        if (m_position == 1) {
            m_armSubsystem.gotoIntake();
        }
        if (m_position == 2) {
            m_armSubsystem.gotoReef();
        }
    }
    
    @Override
    public boolean isFinished() {
        return m_armSubsystem.isFinished;
    }
}
