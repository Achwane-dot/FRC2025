package frc.robot;

import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.Constants.OIConstants;
import frc.robot.commands.AutoCommands;
import frc.robot.commands.SwerveJoystickCmd;
import frc.robot.subsystems.ArmSubsystem;
import frc.robot.subsystems.ClimberSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.subsystems.VisionSubsystem;
import frc.robot.subsystems.LEDSubsystem;


public class RobotContainer {

    private final LEDSubsystem ledSubsystem = new LEDSubsystem(0, (49+26+29+19+29+26+49));
    private final ElevatorSubsystem elevatorSubsystem = new ElevatorSubsystem();
    private final SwerveSubsystem swerveSubsystem = new SwerveSubsystem();
    private final ShooterSubsystem shooterSubsystem = new ShooterSubsystem();
    private final IntakeSubsystem intakeSubsystem = new IntakeSubsystem(ledSubsystem);
    private final VisionSubsystem visionSubsystem = new VisionSubsystem();
     // Replace 0 with the correct PWM port
    private final ArmSubsystem armSubsystem = new ArmSubsystem(elevatorSubsystem);
    private final ClimberSubsystem climberSubsystem = new ClimberSubsystem(ledSubsystem);
    // private final DriveConstants driveConstants = new DriveConstants();
    
    private final AutoCommands autoCommands = new AutoCommands(swerveSubsystem, shooterSubsystem, intakeSubsystem, armSubsystem);
    
    private final XboxController driverJoystick = new XboxController(OIConstants.kDriverControllerPort);
    private final XboxController operatorJoystick = new XboxController(OIConstants.kOperatorControllerPort);
    private final Joystick testJoystick = new Joystick(4);

    private final SendableChooser<String> _autoChooser = new SendableChooser<>();
    private static final String kdefaultAuto = "Nothing Auto";
    private static final String kMobility = "Mobility";
    private static final String kMobilityBackward = "Mobility Backward";
    private static final String kCoralDrop = "Coral Drop";

    public RobotContainer() {
        ledSubsystem.setBrightness(1);
        visionSubsystem.turnOffLight();

        SmartDashboard.putData("Auto Chooser", _autoChooser);
        _autoChooser.setDefaultOption("Nothing Auto", kdefaultAuto);
        _autoChooser.addOption("Mobility", kMobility);
        // _autoChooser.addOption("Mobility Backward", kMobilityBackward);

        // UsbCamera camera = CameraServer.startAutomaticCapture(0);
        // camera.setResolution(480, 480);

        // intakeSubsystem.setDefaultCommand(new IntakeCommand(intakeSubsystem));
        swerveSubsystem.setDefaultCommand(new SwerveJoystickCmd(
                swerveSubsystem,
                () -> -driverJoystick.getRawAxis(OIConstants.kDriverYAxis),
                () -> driverJoystick.getRawAxis(OIConstants.kDriverXAxis),
                () -> driverJoystick.getRawAxis(OIConstants.kDriverRotAxis),
                () -> !driverJoystick.getRawButton(OIConstants.kDriverFieldOrientedButtonIdx),
                () -> !driverJoystick.getRawButton(8)
                )); //  the ! says "be field relative as long as the button is not pressed."

        configureButtonBindings();
        configureTriggers();
// Set default commands for elevator and arm control using joystick axes

        // intakeSubsystem.startIntake();
    }

    private void configureButtonBindings() {         
        // new JoystickButton(driverJoystick, 7).whileTrue(alignCommand);
        armSubsystem.setDefaultCommand(
            new RunCommand(() -> {
                double armPower = -operatorJoystick.getRawAxis(5); // Joystick up/down controls elevator
                armPower = Math.abs(armPower) > OIConstants.kDeadband ? armPower : 0.0;
                armSubsystem.move(armPower);
                if(armPower != 0){
                    if(armSubsystem.isAtLimit()){
                        operatorJoystick.setRumble(GenericHID.RumbleType.kRightRumble, 0.5);
                    } else if (armSubsystem._encoder.getPosition() < 0){
                        operatorJoystick.setRumble(GenericHID.RumbleType.kRightRumble, 1.0);
                    }
                }else{
                    operatorJoystick.setRumble(GenericHID.RumbleType.kRightRumble, 0);
                }
            }, armSubsystem)
        );

        elevatorSubsystem.setDefaultCommand(
            new RunCommand(() -> {
                double elevatorPower = -operatorJoystick.getRawAxis(1); // Joystick up/down controls elevator
                double cruiseTrigger = operatorJoystick.getRawAxis(2); // this is the left trigger to bypasss stops aka cruise mode
                elevatorPower = Math.abs(elevatorPower) > OIConstants.kDeadband ? elevatorPower : 0.0;

                if (cruiseTrigger > 0.5) {
                    elevatorSubsystem.cruise = true;
                } else {
                    elevatorSubsystem.cruise = false;
                }

                elevatorSubsystem.move(elevatorPower);

                if(elevatorPower != 0){
                    if(elevatorSubsystem.isAtLimit()){
                        operatorJoystick.setRumble(GenericHID.RumbleType.kLeftRumble, 0.5);
                    }
                }else{
                    operatorJoystick.setRumble(GenericHID.RumbleType.kLeftRumble, 0);
                }
                // while(operatorJoystick(Trigger) >= 0.5){ //This is the trigger function change the axes in the future -H
                //     raise();
                // }
            }, elevatorSubsystem)
        );

        new JoystickButton(driverJoystick, 4)
            .onTrue(new SequentialCommandGroup(
                new InstantCommand(() -> intakeSubsystem.stopIntake()),
                new InstantCommand(() -> elevatorSubsystem.stop()),
                new InstantCommand(() -> armSubsystem.stop())
            ));
        new JoystickButton(driverJoystick, 2)
            .whileTrue(new InstantCommand(() -> intakeSubsystem.slow()))
            .onFalse(new InstantCommand(() -> intakeSubsystem.stopIntake()));

        new JoystickButton(driverJoystick, 1)
            .onTrue(new InstantCommand(() -> swerveSubsystem.zeroHeading()));

        new JoystickButton(driverJoystick, 5)
            .onTrue(new InstantCommand(() -> climberSubsystem.raise()))
            .onFalse(new InstantCommand(() -> climberSubsystem.stop()));

        new JoystickButton(driverJoystick, 6)
            .onTrue(new InstantCommand(() -> climberSubsystem.lower()))
            .onFalse(new InstantCommand(() -> climberSubsystem.stop()));
        // new JoystickButton(operatorJoystick, 3)
        //     .onTrue(new ArmCommand(armSubsystem, 0));
        // // PROCESSOR
        // new JoystickButton(operatorJoystick, 7)
        //     .onTrue(new ElevatorCommand(elevatorSubsystem, 0.5));

        // // REEF
        // new JoystickButton(operatorJoystick, 8)
        //     .onTrue(new ArmCommand(armSubsystem, 2));

        // OVERRIDE CONTROL
        new JoystickButton(testJoystick,5)
            .whileTrue(new InstantCommand(() -> intakeSubsystem.startIntake()))
            .onFalse(new InstantCommand(() -> intakeSubsystem.stopIntake()));
        new JoystickButton(testJoystick,6)
            .whileTrue(new InstantCommand(() -> intakeSubsystem.shoot()))
            .onFalse(new InstantCommand(() -> intakeSubsystem.stopIntake()));
        new JoystickButton(testJoystick,2)
            .whileTrue(new InstantCommand(() -> elevatorSubsystem.raise()))
            .onFalse(new InstantCommand(() -> elevatorSubsystem.stop()));
        new JoystickButton(testJoystick,1)
            .whileTrue(new InstantCommand(() -> elevatorSubsystem.lower()))
            .onFalse(new InstantCommand(() -> elevatorSubsystem.stop()));
        new JoystickButton(testJoystick,4)
            .whileTrue(new InstantCommand(() -> armSubsystem.raise()))
            .onFalse(new InstantCommand(() -> armSubsystem.stop()));
        new JoystickButton(testJoystick,3)
            .whileTrue(new InstantCommand(() -> armSubsystem.lower()))
            .onFalse(new InstantCommand(() -> armSubsystem.stop()));
        // new JoystickButton(testJoystick, 7)
        //     .onTrue(new InstantCommand(() -> armSubsystem.resetEncoder()));


        new JoystickButton(operatorJoystick, OIConstants.kIntakeButton)
            .whileTrue(new InstantCommand(() -> intakeSubsystem.startIntake()))
            .onFalse(new InstantCommand(() -> intakeSubsystem.stopIntake()));

        //RED Target for level 1 
        // new JoystickButton(operatorJoystick, OIConstants.kLevelOneButton)
        //     .onTrue(new ElevatorCommand(elevatorSubsystem, 1));
        
        // //GREEN Target for level 2
        // new JoystickButton(operatorJoystick, OIConstants.kLevelTwoButton)
        //     .onTrue(new ElevatorCommand(elevatorSubsystem, 2));

        // //BLUE Target for level 3
        // new JoystickButton(operatorJoystick, OIConstants.kLevelThreeButton)
        //     .onTrue(new ElevatorCommand(elevatorSubsystem, 3));

        // new JoystickButton(operatorJoystick,10)
        //     .onTrue(new ElevatorCommand(elevatorSubsystem, 0));

        new JoystickButton(operatorJoystick, OIConstants.kShoot)
            .whileTrue(new InstantCommand(() -> intakeSubsystem.shoot()))
            .onFalse(new InstantCommand(() -> intakeSubsystem.stopIntake()));
    }

    //this stops the intake with piece
    private void configureTriggers() {
        // new Trigger(shooterSubsystem.m_sensor::get)
        // .onFalse(new InstantCommand(() -> { // we need to add a few conditionals here. IE: when we are shooting, we don't want the shooter to stop when it senses a piece. MrD
        //     intakeSubsystem.stopIntake(); // we have two stop intakes? one in intakesubsys and the oher in shootersubsys? why? MrD
        //     shooterSubsystem.stopIntake(); 
        // }));
    }
    public LEDSubsystem getLEDSubsystem() {
         return ledSubsystem;
    }

    public Command getAutonomousCommand() {
        //return new PathPlannerAuto("New Auto");
        switch (_autoChooser.getSelected()) {
            case kMobility:
                return autoCommands.Mobility();
            case kCoralDrop:
                return autoCommands.CoralDrop();
            // case kMobilityBackward:
            //     return autoCommands.MobilityBackwardCommand();
            default:
                return autoCommands.doNothing();
        }
    }
}


