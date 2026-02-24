package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ElevatorSubsystem;

public class ElevatorCommand extends Command {

    private ElevatorSubsystem m_elevatorSubsystem;

    private double m_position;
    
    public ElevatorCommand(ElevatorSubsystem elevatorSubsystem, double position) {    
        m_elevatorSubsystem = elevatorSubsystem;
        m_position = position;
    }

    @Override
    public void initialize() {
        System.out.println("INIT -----" + m_position);
        m_elevatorSubsystem.isFinished = false;
    }

    @Override
    public void execute() {
        if (m_elevatorSubsystem.currentState < m_position) {
            m_elevatorSubsystem.isRaising = true;
        } else {
            m_elevatorSubsystem.isRaising = false;
        }
        if (m_position == 0) {
            m_elevatorSubsystem.goToBottom();
        }
        // if (m_position == 0.5) {
        //     m_elevatorSubsystem.gotoProcessor();
        // }
        // if (m_position == 1) {
        //     m_elevatorSubsystem.goToLevelOne();
        // }
        // if (m_position == 2) {
        //     m_elevatorSubsystem.goToLevelTwo();
        // }
        // if (m_position == 3) {
        //     m_elevatorSubsystem.goToLevelThree();
        // }
    }
    
    @Override
    public boolean isFinished() {
        return m_elevatorSubsystem.isFinished;
    }
}
