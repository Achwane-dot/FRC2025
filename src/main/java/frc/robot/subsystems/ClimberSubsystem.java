package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import com.revrobotics.RelativeEncoder;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.ClimberConstants;
import frc.robot.subsystems.LEDSubsystem.LEDMode;

public class ClimberSubsystem extends SubsystemBase {
    private final SparkMax _climberMotor = new SparkMax(ClimberConstants.kMotorPort, MotorType.kBrushless); // CAN ID 55

    private RelativeEncoder _encoder;

    public boolean _isRaising = false;
    public boolean _isLowering = false;

    private SendableChooser<String> _modeChooser = new SendableChooser<>();
    
    private LEDSubsystem _ledSubsystem;
    private static final String kdefaultMode = "Default";
    private static final String koverrideMode = "Override";


    public ClimberSubsystem(LEDSubsystem ledSubsystem) {
        _encoder = _climberMotor.getEncoder();
        _encoder.setPosition(0);

        _ledSubsystem = ledSubsystem;

        SmartDashboard.putData("Climber Mode", _modeChooser);
        _modeChooser.setDefaultOption("With Limits", kdefaultMode);
        _modeChooser.addOption("Override", koverrideMode);
    }
    
    /** Stops the climber */
    public void stop() {
        _climberMotor.set(0);
        _isRaising = false;
        _isLowering = false;
    }

    public void raise() {
        if (_modeChooser.getSelected() == koverrideMode) {
            _climberMotor.set(.25);
        } else {
            _climberMotor.set(Constants.ClimberConstants.kSpeed);
        }
        _isRaising = true;
    }

    public void lower() {
        if (_modeChooser.getSelected() == koverrideMode) {
            _climberMotor.set(-.25);
        } else {
            _climberMotor.set(Constants.ClimberConstants.kSpeed * -1);
        }
        _isLowering = true;
    }
        
    @Override
    public void periodic() {
        double currentPosition = _encoder.getPosition();  // Continuously update position

        SmartDashboard.putNumber("Climber Encoder", currentPosition);

        if (_modeChooser.getSelected() == kdefaultMode) {

            if (Math.abs(_encoder.getPosition()) > 150 && Math.abs(_encoder.getPosition()) < 180) {
                _ledSubsystem.currentMode = LEDMode.CLIMBMAX;
                // _climberMotor.set(_travelSpeed * .5);
            } else {
                // _climberMotor.set(_travelSpeed);
                _ledSubsystem.currentMode = LEDMode.ENABLED;
            }

            if (_isRaising && Math.abs(_encoder.getPosition()) > 350) {
                stop();
            }
    
            if (_isLowering && _encoder.getPosition() <= 20) {
                stop();
            }    
        }
        // if (_isLowering && Math.abs(_encoder.getPosition()) >= 65) {
        //     stop();
        // }

        // if (_isRaising && Math.abs(_encoder.getPosition()) >= 0) {
        //     stop();
        // }
    }
}