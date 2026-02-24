package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ArmConstants;


public class ArmSubsystem extends SubsystemBase {
     private final SparkMax armMotor = new SparkMax(ArmConstants.kMotorPort, MotorType.kBrushless);
     private final DigitalInput UpperLimitSwitch = new DigitalInput(1);
     public boolean isFinished = false;

     private static final double INTAKE_POSITION = 60.0; //66 as low as we should go
     private static final double REEF_POSITION = 66.0; //
     private static final double START_POSITION = 0;
     private static final double TOLERANCE = 1;  // Encoder position tolerance

     public boolean isRaising = false;
     public boolean isLowering = false;

     public double currentState = 0;
     public RelativeEncoder _encoder;
     private double _currentPosition;

     public ArmSubsystem(ElevatorSubsystem elevatorSubsystem) {
          _encoder = armMotor.getEncoder();
          _encoder.setPosition(0);
     }

     public void setPower(double power) {
          armMotor.set(power); // Replace 'motor' with your actual motor controller variable
      }



     public boolean isAtMiddle() {
          if (_encoder.getPosition() <= 15) {
               return false;
          }

          return true;
     }

     public void move(double speed){
          // adjust the input by the max speed
          speed *= ArmConstants.kMaxSpeed;

          if(speed > 0){
              isRaising = true;
          }else{
              isRaising = false;
          }

          if (!isAtLimit()) {
          // add code here to handle arm encoder reporting zero when switch is NOT pressed
          // this will allow it to go very slowly until the switch is hit. JD
              if (isRaising && _encoder.getPosition() <= 0) {
                    armMotor.set(speed * -0.1); 
               }
                else {
                    armMotor.set(speed * -1);
               }
          }
      }

      public void moveAuto(double speed) {
          // if(speed > 0){
          //     isRaising = true;
          // }else{
          //     isRaising = false;
          // }

          armMotor.set(speed);

          // if (!isAtLimit()) {
          //      armMotor.set(speed * -1);
          // }
      }

      public boolean isAtUpperLimit() {
          if (UpperLimitSwitch.get()) {
               stop();
               _encoder.setPosition(0);
               return true;
          }
          return false;
      }

      public boolean isAtLimit(){ 
          if (isRaising && UpperLimitSwitch.get()) {
              stop();
              _encoder.setPosition(0);
              currentState = 3;
              return true;
          }

          if (!isRaising && (REEF_POSITION - _encoder.getPosition() <= TOLERANCE)) {
               stop();
               return true;
          }
  
          return false;
      }
     public void raise() {
          if (!UpperLimitSwitch.get()) { // don't raise if the upper limit is hit
               isRaising = true;
               armMotor.set(-.60);
          }
     }

     public void lower() {
          isRaising = false;
          armMotor.set(.60);
     }

     public void stop() {
          armMotor.set(0);
     }

     private void moveToPosition(double targetPosition) {
          _currentPosition = _encoder.getPosition();  // Get updated position
  
          if (Math.abs(_currentPosition - targetPosition) <= TOLERANCE) {
              stop();
          } else if (_currentPosition < targetPosition) {
              raise(); // I think these are wrong. do we "raise" to move the arm down? JD
          } else {
              lower();
          }
      }
    
      private boolean stopAtPosition(double targetPosition) {
           if (targetPosition - _currentPosition <= TOLERANCE) {
                stop();
                return true;
           }
           return false;
      }
  
     // public void reset() {
     //      armEncoder.setPosition(0);
     // }

     // public boolean testBounds(double low, double high) {
     //      // if ((isRaising && currentPosition < low) || (isLowering && currentPosition > high)) {
     //      //      armMotor.set(0);
     //      //      isFinished = true;
     //      //      isRaising = false;
     //      //      isLowering = false;
     //      //      return true;
     //      // }

     //      if ((isRaising && currentPosition < low) || (!isRaising && currentPosition > high)) {
     //           armMotor.set(0);
     //           isFinished = true;
     //           isRaising = false;
     //           return true;
     //      }

     //      return false;
     // }

     public void gotoReef() {
          if (stopAtPosition(REEF_POSITION)) {
               currentState = 1;
           } else {
               moveToPosition(REEF_POSITION);
           }
     }

     public void gotoIntake() {
          if (stopAtPosition(INTAKE_POSITION)) {
               currentState = 2;
          } else {
               moveToPosition(INTAKE_POSITION);
          }
     }

     public void goToStart(){
          if (isRaising && UpperLimitSwitch.get()) { // when switch is pressed it is TRUE
               stop();
               currentState = 0;
          }
          if (stopAtPosition(START_POSITION)) {
               currentState = 0;
          } else {
               moveToPosition(START_POSITION);
          }
     }

     public void resetEncoder() {
          _encoder.setPosition(0);
          _currentPosition = 0;
     }

     @Override
     public void periodic() {

          SmartDashboard.putNumber("Arm Encoder", _encoder.getPosition());
          SmartDashboard.putBoolean("Arm Sensor", !UpperLimitSwitch.get());
         // _currentPosition = _encoder.getPosition();
          // if (isRaising && UpperLimitSwitch.get()) {
          //      stop();
          //      _encoder.setPosition(0);
          // }

          // TODO: Check state of elevator
     }
}
