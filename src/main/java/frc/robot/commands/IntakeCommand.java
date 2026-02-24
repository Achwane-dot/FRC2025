package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.LEDSubsystem;

public class IntakeCommand extends Command {

    private IntakeSubsystem m_elevatorSubsystem;
    private LEDSubsystem ledSubsystem;
    private double m_position;
    
    public IntakeCommand(IntakeSubsystem subsystem, double position) {    
        m_elevatorSubsystem = subsystem;
        m_position = position;
    }

    @Override
    public void initialize() {
        ledSubsystem.setMode(LEDSubsystem.LEDMode.INTAKING);
        System.out.println("INIT -----" + m_position);
        m_elevatorSubsystem.isFinished = false;
    }

    @Override
    public void execute() {
        m_elevatorSubsystem.startIntake();
        // if (m_position == 0) {
        //     m_elevatorSubsystem.gotoLowerLimit();
        // }
        // if (m_position == 1) {
        //     m_elevatorSubsystem.levelOne();
        // }
        // if (m_position == 2) {
        //     m_elevatorSubsystem.levelTwo();
        // }
        // if (m_position == 3) {
        //     m_elevatorSubsystem.levelThree();
        // }
    }
    
    @Override
    public boolean isFinished() {
        return m_elevatorSubsystem.isFinished;
    }
}
