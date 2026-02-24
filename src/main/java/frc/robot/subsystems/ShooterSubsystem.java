package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.RelativeEncoder;
//import com.revrobotics.spark.SparkBase.IdleMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.OIConstants;
import frc.robot.Constants.ShooterMotor1Constants;
import frc.robot.Constants.ShooterMotor2Constants;
import frc.robot.commands.AutoCommands;
import edu.wpi.first.wpilibj.RobotBase;

public class ShooterSubsystem extends SubsystemBase {
    private final SparkMax shooterMotor1 = new SparkMax(Constants.ShooterMotor1Constants.kMotorPort, MotorType.kBrushless);
    private final SparkMax shooterMotor2 = new SparkMax(Constants.ShooterMotor2Constants.kMotorPort, MotorType.kBrushless);
    public final SparkMax armMotor = new SparkMax(Constants.ArmConstants.kMotorPort, MotorType.kBrushless);
    public final DigitalInput m_sensor = new DigitalInput(Constants.IntakeConstants.kSensorPort);

    private RelativeEncoder armEncoder;
    private RelativeEncoder shooterEncoder1;
    private RelativeEncoder shooterEncoder2;

    private boolean isRaisingLevelOne = false;
    private boolean isRaisingLevelTwo = false;
    private boolean isRaisingLevelThree = false;
    private boolean isShooting = false;
    // private boolean isShootingAmp = false;
    private boolean isLoading = false;//rewinding shooterMotor 1 to get some speed on shooterMotor 2
    private boolean isLoaded = false;//we have already loaded dont reload a second time
    // private boolean windingUP = false;

    public ShooterSubsystem() {
        shooterEncoder1 = shooterMotor1.getEncoder();
        shooterEncoder2 = shooterMotor2.getEncoder();
        shooterEncoder1.setPosition(0);
        armEncoder = armMotor.getEncoder();
        armEncoder.setPosition(0);
        
        //armMotor.setIdleMode(IdleMode.kBrake);
    }

    private boolean armShooting = false;
    @Override
    public void periodic() {
        SmartDashboard.putNumber("Arm Position", armEncoder.getPosition());
    
        //arm angle for level one
        if (isRaisingLevelOne){
            if (armEncoder.getPosition() >=175 && !isReturning) {
                armMotor.set(0);
            }
        }

        //arm angle for upper two levels
        if (isRaisingLevelTwo){
            if (armEncoder.getPosition() >=30 && !isReturning) {
                armMotor.set(0);
            }
        }

        if (isRaisingLevelThree){
            if (armEncoder.getPosition() >=30 && !isReturning) {
                armMotor.set(0);
            }
        }

        // if (windingUP){ // we need to rework this so it only starts when the arm is raised.
        //     if (isLoading && !isLoaded && armEncoder.getPosition() >=30 && !isReturning) {
        //     shooterEncoder1.setPosition(0);//resets the position of motor 1 to 0
        //     shooterMotor1.set(Constants.ShooterMotor1Constants.kSpeakerSpeed * 0.5);
        //     windingUP = false; //we only want to do this one time when called
        //     }
        // }
        

        //return
        if (armEncoder.getPosition() <= 0 && isReturning) {
            armMotor.set(0);
        }

        //shooting
        
        if(isShootingSpeaker){// the orange button is pressed, speakerShoot is run,
            
            if(isLoading){ // speakerShoot sets this to true, and speaker windup starts spinning the motor1 backwards to retract (preload) the note
               if(shooterEncoder1.getPosition()>= 10){// check to see if the note has been preloaded far enough and don't let it overshoot.
                shooterMotor1.set(0); //sets speed to stop
                isLoaded = true; // now we are ready to spool up motor2
                shooterMotor2.set(Constants.ShooterMotor2Constants.kSpeakerSpeed * -1);
                }
            } else { // this assumes we are nolonger loading. which happens when the orange button is released
                if(shooterEncoder2.getVelocity() > 3500){ // we only want to shoot if the velocity is high enough, 
                    shooterMotor1.set(Constants.ShooterMotor1Constants.kSpeakerSpeed * -1);
                    if(shooterEncoder1.getPosition()<= -50){
                        isLoaded = false;
                        shooterMotor1.set(0);
                        shooterMotor2.set(0);
                        isShootingSpeaker = false;
                    }
                }
            }
            if (DriverStation.isAutonomousEnabled()) { // this will override the lack of orangebutton control when in autonomous mode. 
                 if(shooterEncoder2.getVelocity() > 3500){ // we still only want to shoot if the velocity is high enough, 
                    shooterMotor1.set(Constants.ShooterMotor1Constants.kSpeakerSpeed * -1); //spit out the pice
                    if(shooterEncoder1.getPosition()<= -50){ // don't stop the motors until the note is totally fired out. 
                        isLoaded = false;
                        isLoading = false; // this might be required, or it might be a bad idea. 
                        shooterMotor1.set(0);
                        shooterMotor2.set(0);
                        isShootingSpeaker = false;
                        speakerReturn();// we do this here during autonomous so it only drops down when its fired the shot. 
                    }
                }
            }
        }

        if(isShootingAmp){
            if(isLoading){
               if(shooterEncoder1.getPosition()>= 5){
                shooterMotor1.set(0);
                isLoading = false;
                isLoaded = true;
                shooterMotor2.set(Constants.ShooterMotor2Constants.kAmpSpeed * -1);
                }
            }
            if(shooterEncoder2.getVelocity() > 500){
                shooterMotor1.set(Constants.ShooterMotor1Constants.kAmpSpeed * -1);
                isLoaded = false;
            }
        }

    }

    private Boolean isReversing = false;

    private String shootMode = "AMP";

    // public void ampWindUp() {
    //     if (isLoading){
    //         if(!isLoaded){
    //         shooterEncoder1.setPosition(0);//resets the position of motor 1 to 0
    //         shooterMotor1.set(Constants.ShooterMotor1Constants.kAmpSpeed * 0.5);
    //         }
            
    //     }
        
    // }

    public void shoot() {
        isShooting = true;
        isLoading = true;
        // shooterMotor1.set(Constants.ShooterMotor1Constants.kAmpSpeed * -1);
        // shooterMotor2.set(Constants.ShooterMotor2Constants.kAmpSpeed * -1);
    }

    public void stopShoot() {
        shooterMotor1.set(0);
        shooterMotor2.set(0);
        isShooting = false;
        isLoading = false;
    }
    
//where do we want the arm to return back to??
    public void ampReturn() {
        isReturning = true;
        isRaisingAmp = false;
        armMotor.set(Constants.ArmConstants.kSpeed * -1);
    }

    public void ampStop() {
  
        armMotor.set(0);
    }

    //level one
    private Boolean isReturning = false;
    public void levelOne(){
 
        isReturning = false;
        isRaisingLevelOne = true;
        armMotor.set(Constants.ArmConstants.kSpeed);
    }
    //adding the other levels
    public void levelTwo(){
 
        isReturning = false;
        isRaisingLevelTwo = true;
        armMotor.set(Constants.ArmConstants.kSpeed);
    }
    public void levelThree(){
 
        isReturning = false;
        isRaisingLevelThree = true;
        armMotor.set(Constants.ArmConstants.kSpeed);
    }

    //pull back for preparation to shoot speaker
    // public void speakerWindUp() {  // we need to rework this so it only gets called when the arm is raised.
    //     if (isLoading){
    //         //if(armEncoder.getPosition() >=35 && !isReturning){} // this would fail because windup only gets called once. 
    //         if(!isLoaded){ 
    //         // shooterMotor1CurrentPosition = shooterEncoder1.getPosition();
    //         shooterEncoder1.setPosition(0);//resets the position of motor 1 to 0
    //         shooterMotor1.set(Constants.ShooterMotor1Constants.kSpeakerSpeed * 0.5);
    //         }

    //     }
        
    // }

    //starts the first motor forewards into the spinning mass
    // public void speakerShoot() {
    //     isShootingSpeaker = true;
    //     isLoading = true;
    //     windingUP = true;
    //     //speakerWindUp();
    //     //shooterMotor1.set(Constants.ShooterMotor1Constants.kSpeakerSpeed * -1);
    //     //shooterMotor2.set(Constants.ShooterMotor2Constants.kSpeakerSpeed * -1);
    // }

    //stops the wheels and preps to set arm back down
    // public void speakerStopShoot() {
    //     // shooterMotor1.set(0);
    //     // shooterMotor2.set(0);
    //     // isShootingSpeaker = false;
    //     if(isLoaded){
    //         isLoading = false; // this might be a mistake. We shouldnt say we are UNloaded if we havent made the shot. 
    //     }
    // }

    //sets arm down
    public void speakerReturn() {
        isReturning = true;
        isRaisingSpeaker = false;
        armMotor.set(Constants.ArmConstants.kSpeed * -1);
    }

    //arm motor set
    public void speaker(){
        //this is where we are telling our arm to move to speaker position
        isReturning = false;

        isRaisingSpeaker = true;

        armMotor.set(Constants.ArmConstants.kSpeed);//telling motor that the arm should start lifting
        // this function gets called when the blue button is pressed or when auto tells it to hapen. But it returns immediately to auto, which makes it proceed to the next step without lifting first. 
    }

    public void startIntake() {
        //if(!isRaisingSpeaker && !isRaisingAmp){
            shooterMotor1.set(-0.5);
        //}
        // shooterMotor2.set(0);
    }


    public void stopIntake() {
        if (isShooting) { // ummmm. these could be wrong too...
            return;
        }
        // if (isShootingAmp) {
        //     return;
        // }
        shooterMotor1.set(0);
    
    }

    public void stop(){
        shooterMotor1.set(0);
        armMotor.set(0); // wait, why stop the arm? MrD
    }
}
