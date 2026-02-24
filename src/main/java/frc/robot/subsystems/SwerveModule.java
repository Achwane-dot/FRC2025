package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Radians;

import com.ctre.phoenix6.hardware.CANcoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ModuleConstants;

public class SwerveModule {

    private final SparkMax driveMotor;
    private final SparkMax turningMotor;

    private final RelativeEncoder driveEncoder;
    private final RelativeEncoder turningEncoder;

    private final PIDController turningPidController;

    private final CANcoder absoluteEncoder;
    private final boolean absoluteEncoderReversed;
    private final double absoluteEncoderOffsetRad;

    public SwerveModule(int driveMotorId, int turningMotorId, boolean driveMotorReversed, boolean turningMotorReversed,
            int absoluteEncoderId, double absoluteEncoderOffset, boolean absoluteEncoderReversed) {

        this.absoluteEncoderOffsetRad = absoluteEncoderOffset;
        this.absoluteEncoderReversed = absoluteEncoderReversed;


        driveMotor = new SparkMax(driveMotorId, MotorType.kBrushless);
        SparkMaxConfig driveConfig = new SparkMaxConfig();
        driveConfig
            .inverted(driveMotorReversed)
            .idleMode(IdleMode.kBrake);
        driveConfig.encoder
            .positionConversionFactor(ModuleConstants.kDriveEncoderRot2Meter)
            .velocityConversionFactor(ModuleConstants.kDriveEncoderRPM2MeterPerSec);
        // driveConfig.closedLoop
        //     .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
        //     .pid(1.0, 0.0, 0.0);
    
        driveMotor.configure(driveConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        turningMotor = new SparkMax(turningMotorId, MotorType.kBrushless);
        SparkMaxConfig turnConfig = new SparkMaxConfig();
        turnConfig
            .inverted(turningMotorReversed)
            .idleMode(IdleMode.kBrake);
        turnConfig.encoder
            .positionConversionFactor(ModuleConstants.kTurningEncoderRot2Rad)
            .velocityConversionFactor(ModuleConstants.kTurningEncoderRPM2RadPerSec);
        turnConfig.closedLoop
            .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
            .pid(1.0, 0.0, 0.0);
    
        turningMotor.configure(turnConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);


        driveEncoder = driveMotor.getEncoder();
        turningEncoder = turningMotor.getEncoder();

        //driveMotor.setInverted(driveMotorReversed);
        //turningMotor.setInverted(turningMotorReversed);

        absoluteEncoder = new CANcoder(absoluteEncoderId);
        // absoluteEncoder.setPosition(0);// THIS!!!!!!! This line was resetting our Absolutes to zero on boot! Who put that here? lol!


        //driveEncoder.setPositionConversionFactor(ModuleConstants.kDriveEncoderRot2Meter);
        //driveEncoder.setVelocityConversionFactor(ModuleConstants.kDriveEncoderRPM2MeterPerSec);

        // turningEncoder.setPositionConversionFactor(ModuleConstants.kTurningEncoderRot2Rad);
        // turningEncoder.setVelocityConversionFactor(ModuleConstants.kTurningEncoderRPM2RadPerSec);
        
        turningPidController = new PIDController(ModuleConstants.kPTurning, 0, 0);
        turningPidController.enableContinuousInput(-Math.PI, Math.PI);

        // resetEncoders();
        
    }

    public double getDrivePosition() {
        return driveEncoder.getPosition();
    }

    public double getTurningPosition() {
        return turningEncoder.getPosition();
        //return getAbsoluteEncoderPosition();
        // return absoluteEncoder.getAbsolutePosition().getValueAsDouble();
    }

    public double getDriveVelocity() {
        return driveEncoder.getVelocity();
    }

    public double getTurningVelocity() {
        return turningEncoder.getVelocity();
    }

    public SwerveModulePosition getPosition() {
        // Apply chassis angular offset to the encoder position to get the position
        // relative to the chassis.
        return new SwerveModulePosition(getDrivePosition(), new Rotation2d(getTurningPosition() ));
    }

    // public double getAbsoluteEncoderPosition() {
    //     return absoluteEncoder.getAbsolutePosition().getValueAsDouble();
    // }

    // public double getAbsoluteEncoderAngle() {
    //    return absoluteEncoder.getAbsolutePosition().getValueAsDouble(); 
    // }

    public double getAbsoluteEncoderRad() {
        //it's either base magnitude or magnitude
        // double angle = absoluteEncoder.getAbsolutePosition().getValue().baseUnitMagnitude();
        // angle *= 2.0 * Math.PI;
        var angle = absoluteEncoder.getAbsolutePosition().getValue();
        //angle -= absoluteEncoderOffsetRad;
        return angle.in(Radians) * (absoluteEncoderReversed ? -1.0 : 1.0);
    }

    public void resetEncoders() {
        driveEncoder.setPosition(0);
        turningEncoder.setPosition(getAbsoluteEncoderRad()); //Takes the reading from ctre
    }
    

    // public void resetEncoders1() {
    //     driveEncoder.setPosition(0);
    //     turningEncoder.setPosition(getAbsoluteEncoderPosition()); // * 2.0 * Math.PI) ?
    //     //SmartDashboard.putNumber("Swerve abs[" + absoluteEncoder.getDeviceID() + "] state", getAbsoluteEncoderPosition());
    //     //turningEncoder.getPosition();
    // }

    public SwerveModuleState getState() {
        return new SwerveModuleState(getDriveVelocity(), new Rotation2d(getTurningPosition()));
    }

    public void setDesiredState(SwerveModuleState state) {
        if (Math.abs(state.speedMetersPerSecond) < 0.001) {
            stop();
            return;
        }
        //state = SwerveModuleState.optimize(state, getState().angle);
        state.optimize(getState().angle);
        driveMotor.set(state.speedMetersPerSecond / DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
        turningMotor.set(turningPidController.calculate(getTurningPosition(), state.angle.getRadians()));
        SmartDashboard.putString("Swerve[" + absoluteEncoder.getDeviceID() + "] state", state.toString());
    }

    public void stop() {
        driveMotor.set(0);
        turningMotor.set(0);
    }

    public void log() {
        SmartDashboard.putNumber(absoluteEncoder.getDeviceID() + "/AbsolutePosRad", getAbsoluteEncoderRad());
        // SmartDashboard.putNumber(absoluteEncoder.getDeviceID() + "/AbsolutePosNoOffset", get);
        SmartDashboard.putNumber(absoluteEncoder.getDeviceID() + "/TurningEncoderRad", getTurningPosition());
    }
}