package frc.robot.subsystems;


import com.revrobotics.spark.SparkLowLevel.MotorType;

import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.Constants.ShooterIntakeMotorConstants;


public class IntakeSubsystem extends SubsystemBase {
     private final LEDSubsystem ledSubsystem;
     private final SparkMax intakeMotor = new SparkMax(ShooterIntakeMotorConstants.kMotorPort, MotorType.kBrushless);
     private final SparkMax intakeMotor2 = new SparkMax(ShooterIntakeMotorConstants.kMotorPort2, MotorType.kBrushless);
     public boolean isFinished = false;


     public boolean isIntaking = false;

     public IntakeSubsystem(LEDSubsystem ledSubsystem) {
          this.ledSubsystem = ledSubsystem;
      }

     public void startIntake() {          
          intakeMotor.set(1.5);
          intakeMotor2.set(-1.5);

          isIntaking = true;
          // if (sensor.get()) {
          //      intakeMotor.stopMotor();
          //      isFinished = true;
          // } else {
          //      intakeMotor.set(-.5);
          // }
     }

     public void stopIntake() {
          intakeMotor.set(0);
          intakeMotor2.set(0);

          isIntaking = false;
     }

     public void shoot() {
          ledSubsystem.setMode(LEDSubsystem.LEDMode.SHOOTING);
          intakeMotor.set(-1.5);
          intakeMotor2.set(1.5);

          new WaitCommand(4.0).andThen(() -> ledSubsystem.setMode(LEDSubsystem.LEDMode.ENABLED)).schedule();
     }

     public void slow() {
          intakeMotor.set(-.5);
          intakeMotor2.set(.5);
     }

     @Override
     public void periodic(){
     }
}
