package frc.robot.subsystems;

import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.RelativeEncoder;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConstants;

public class ElevatorSubsystem extends SubsystemBase {
    private final SparkMax elevatorMotor = new SparkMax(ElevatorConstants.kMotorPort, MotorType.kBrushless); // CAN ID 51
    private final SparkFlex elevatorMotor2 = new SparkFlex(ElevatorConstants.KMotorPortFlex, MotorType.kBrushless); //CAN ID 50
    
    //Limit switches
    private final DigitalInput UpperLimitSwitch = new DigitalInput(0);
    //Optical sensors for safety
    private final DigitalInput lowerOpticalSensor = new DigitalInput(2); // DIO port 2
    //private final DigitalInput upperOpticalSensor = new DigitalInput(0); // DIO port 0
    private double _speed = 1.0; //change this to lower speed eventually

    private RelativeEncoder _encoder;
    private double _currentPosition;

    // Elevator target positions (encoder units)
    private static final double PROCESSOR_POSITION = 62.0;
    private static final double LEVEL_ONE_POSITION = 190.0;  // Adjust these values
    private static final double LEVEL_TWO_POSITION = 150.0;
    private static final double LEVEL_THREE_POSITION = 322.0;
    private static final double TOLERANCE = 3.0;  // Encoder position tolerance

    public boolean isRaising = false;
    public boolean isLowering = false;
    public boolean isFinished = false;
    public boolean cruise = false;

    public double currentState = 0;
    private RelativeEncoder _encoderFlex;

    public ElevatorSubsystem() {
        _encoder = elevatorMotor.getEncoder();
        _encoderFlex = elevatorMotor2.getEncoder();
        _encoder.setPosition(0);
        _encoderFlex.setPosition(0);  // Ensure encoder starts at 0 when the robot initializes
    }

    public void setElevatorMotors(double power1, double power2) {
        elevatorMotor.set(power1);  // Set power to Spark Max
        elevatorMotor2.set(power2);  // Set opposite power to Spark Flex
    }
    public double getHeight() {
        // Assume your encoder gives the height in some units (inches, cm, etc.)
        return _encoder.getPosition();
    }
    
    /** Stops the elevator */
    public void stop() {
        elevatorMotor.set(0);
        elevatorMotor2.set(0);
        isFinished = true;
    }

    // public void cruise(){

    // }

    /** Moves to a specific target position */
    private void moveToPosition(double targetPosition) {
        _currentPosition = _encoder.getPosition();  // Get updated position

        if (Math.abs(_currentPosition - targetPosition) <= TOLERANCE) {
            stop();
        } else if (_currentPosition < targetPosition) {
            raise();
        } else {
            lower();
        }
    }

    /** Stops the elevator when it reaches a target position */
    private boolean stopAtPosition(double targetPosition) {
        // if (Math.abs(_currentPosition - targetPosition) <= TOLERANCE && (cruise = false)) {
            if (Math.abs(_currentPosition - targetPosition) <= TOLERANCE ) {
            stop();
            return true;
        }
        return false;
    }

    public void move(double speed){
        if(speed > 0){
            isRaising = true;
        }else{
            isRaising = false;
        }

        if (!isAtLimit()) {
            elevatorMotor.set(speed);
            elevatorMotor2.set(speed * -1);
        }
    }



    public void raise() {
        if (!UpperLimitSwitch.get()) { // don't raise if the upper limit is hit
        // the upper limit switch is normally closed, and opens when hit. 
        // WPLib treats a closed switch as false, and an open one as true. 
        // this is because closed it shorted to ground, and open is "flying high". JD

        isRaising = true;
        elevatorMotor.set(_speed);
        elevatorMotor2.set(_speed * -1);
        }
        
    }

    public void lower() {
        isRaising = false;
        elevatorMotor.set(_speed * -1);
        elevatorMotor2.set(_speed);
    }

    public void goToBottom() {
        // if (stopAtPosition(BOTTOM_POSITION) || !lowerOpticalSensor.get()) {
        //     _encoder.setPosition(0); // Reset encoder at bottom for accuracy
        //     stop();
        //     currentState = 0;
        // } else {
        //     moveToPosition(BOTTOM_POSITION);
        // }
        lower();
    }

    // public void gotoProcessor(){
    //     if (stopAtPosition(PROCESSOR_POSITION)) {
    //         currentState = 0.5;
    //     } else {
    //         moveToPosition(PROCESSOR_POSITION);
    //     }
    // }
    // public void goToLevelOne() {
    //     if (stopAtPosition(LEVEL_ONE_POSITION)) {
    //         currentState = 1;
    //     } else {
    //         moveToPosition(LEVEL_ONE_POSITION);
    //     }
    // }

    // public void goToLevelTwo() {
    //     if (stopAtPosition(LEVEL_TWO_POSITION)) {
    //         currentState = 2;
    //     } else {
    //         moveToPosition(LEVEL_TWO_POSITION);
    //     }
    // }

    // public void goToLevelThree() {
    //     if (stopAtPosition(LEVEL_THREE_POSITION)) {
    //         currentState = 3;
    //     } else {
    //         moveToPosition(LEVEL_THREE_POSITION);
    //     }
    // }

    public boolean isAtLimit(){
        // Stop the elevator if it hits the upper limit
        // note that WPLib treats a closed switch as false, and an open switch as true. JD
        if (isRaising && UpperLimitSwitch.get()) {
            stop();
            currentState = 3;
            return true;
        }

        // If the elevator reaches the lower limit, reset the encoder for accuracy
        // note WPLIb treats OPTICAL sensors as false when they are sensing! JD
        if (!isRaising && !lowerOpticalSensor.get()) {
            _encoder.setPosition(0);
            stop();
            currentState = 0;
            return true;
        }

        if (isRaising && (Math.abs(LEVEL_TWO_POSITION - _encoder.getPosition()) <= TOLERANCE) && cruise) { // if we are lowering and the cruise trigger is not held, stop at level two
            stop();
            currentState = 2;
            return true;
        }

        if (!isRaising && (Math.abs(LEVEL_TWO_POSITION - _encoder.getPosition()) <= TOLERANCE) && cruise) { // if we are lowering and the cruise trigger is not held, stop at level two
            stop();            
            currentState = 2;   
            return true;
        }
        
        return false;
    }

        
    @Override
    public void periodic() {
        _currentPosition = _encoder.getPosition();  // Continuously update position

        SmartDashboard.putNumber("Elevator Encoder", _currentPosition);
        SmartDashboard.putBoolean("Upper Sensor", !UpperLimitSwitch.get());
        SmartDashboard.putBoolean("Lower Sensor", lowerOpticalSensor.get());
        SmartDashboard.putBoolean("elevatorRaising", isRaising);

        // Stop the elevator if it hits the upper limit
        // note that WPLib treats a closed switch as false, and an open switch as true. JD
        if (isRaising && UpperLimitSwitch.get()) {
            stop();
            currentState = 3;
        }

        // If the elevator reaches the lower limit, reset the encoder for accuracy
        // note WPLIb treats OPTICAL sensors as false when they are sensing! JD
        if (!isRaising && !lowerOpticalSensor.get()) {
            _encoder.setPosition(0);
            stop();
            currentState = 0;
        }
    }
}