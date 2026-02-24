package frc.robot.subsystems;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.ADIS16470_IMU;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.DriveConstants;
import frc.robot.subsystems.SwerveModule;

public class SwerveSubsystem extends SubsystemBase {
    private final SwerveModule frontLeft = new SwerveModule(
            DriveConstants.kFrontLeftDriveMotorPort,
            DriveConstants.kFrontLeftTurningMotorPort,
            DriveConstants.kFrontLeftDriveEncoderReversed,
            DriveConstants.kFrontLeftTurningEncoderReversed,
            DriveConstants.kFrontLeftSwerveAbsoluteEncoderPort,
            DriveConstants.kFrontLeftSwerveAbsoluteEncoderOffsetRad,
            DriveConstants.kFrontLeftSwerveAbsoluteEncoderReversed);

    private final SwerveModule frontRight = new SwerveModule(
            DriveConstants.kFrontRightDriveMotorPort,
            DriveConstants.kFrontRightTurningMotorPort,
            DriveConstants.kFrontRightDriveEncoderReversed,
            DriveConstants.kFrontRightTurningEncoderReversed,
            DriveConstants.kFrontRightSwerveAbsoluteEncoderPort,
            DriveConstants.kFrontRightSwerveAbsoluteEncoderOffsetRad,
            DriveConstants.kFrontRightSwerveAbsoluteEncoderReversed);

    private final SwerveModule backLeft = new SwerveModule(
            DriveConstants.kBackLeftDriveMotorPort,
            DriveConstants.kBackLeftTurningMotorPort,
            DriveConstants.kBackLeftDriveEncoderReversed,
            DriveConstants.kBackLeftTurningEncoderReversed,
            DriveConstants.kBackLeftSwerveAbsoluteEncoderPort,
            DriveConstants.kBackLeftSwerveAbsoluteEncoderOffsetRad,
            DriveConstants.kBackLeftSwerveAbsoluteEncoderReversed);

    private final SwerveModule backRight = new SwerveModule(
            DriveConstants.kBackRightDriveMotorPort,
            DriveConstants.kBackRightTurningMotorPort,
            DriveConstants.kBackRightDriveEncoderReversed,
            DriveConstants.kBackRightTurningEncoderReversed,
            DriveConstants.kBackRightSwerveAbsoluteEncoderPort,
            DriveConstants.kBackRightSwerveAbsoluteEncoderOffsetRad,
            DriveConstants.kBackRightSwerveAbsoluteEncoderReversed);

    private ADIS16470_IMU gyro = new ADIS16470_IMU();
    
    public void resetWheelsToForward() {
        // Get the current encoder positions (assuming 0 is the forward direction)
        double frontLeftAngle = frontLeft.getAbsoluteEncoderRad();
        double frontRightAngle = frontRight.getAbsoluteEncoderRad();
        double backLeftAngle = backLeft.getAbsoluteEncoderRad();
        double backRightAngle = backRight.getAbsoluteEncoderRad();
        
        // Reset the modules to the forward position (angle 0)
        SwerveModuleState frontLeftState = new SwerveModuleState(0.0, Rotation2d.fromRadians(frontLeftAngle));
        SwerveModuleState frontRightState = new SwerveModuleState(0.0, Rotation2d.fromRadians(frontRightAngle + Math.PI)); // Opposite direction for front-right
        SwerveModuleState backLeftState = new SwerveModuleState(0.0, Rotation2d.fromRadians(backLeftAngle + Math.PI)); // Opposite direction for back-left
        SwerveModuleState backRightState = new SwerveModuleState(0.0, Rotation2d.fromRadians(backRightAngle));
    
        // Apply these states to the wheels
        frontLeft.setDesiredState(frontLeftState);
        frontRight.setDesiredState(frontRightState);
        backLeft.setDesiredState(backLeftState);
        backRight.setDesiredState(backRightState);
        
        System.out.println("Reset wheels to forward using absolute encoders.");
    }
    public final SwerveDriveOdometry kOdometry = new SwerveDriveOdometry(
            Constants.DriveConstants.kDriveKinematics, getRotation2d(),
            new SwerveModulePosition[] {
              backLeft.getPosition(),
              backRight.getPosition(),
              frontLeft.getPosition(),
              frontRight.getPosition()
            }, new Pose2d(0, 0, new Rotation2d()));

    public SwerveSubsystem() {
        RobotConfig config;
        try {
            config = RobotConfig.fromGUISettings();
            AutoBuilder.configure(
                this::getPose, // Robot pose supplier
                this::resetOdometry, // Method to reset odometry
                this::getRobotRelativeSpeeds, // ChassisSpeeds supplier (MUST BE ROBOT RELATIVE)
                (speeds, feedforwards) -> driveRobotRelative(speeds), // Drive method
                new PPHolonomicDriveController(
                    new PIDConstants(5.0, 0.0, 0.0), // Translation PID
                    new PIDConstants(5.0, 0.0, 0.0)  // Rotation PID
                ),
                config, // Robot configuration from PathPlanner
                () -> {
                    var alliance = DriverStation.getAlliance();
                    return alliance.isPresent() && alliance.get() == DriverStation.Alliance.Red;
                },
                this // Reference to subsystem
            );
            System.out.println("AutoBuilder successfully configured!");
        } catch (Exception e) {
            System.err.println("Error configuring AutoBuilder: " + e.getMessage());
            e.printStackTrace();
        }
    
            
        new Thread(() -> {
            try {
                Thread.sleep(1000);
                resetTurningEncoders();
                zeroHeading();
            } catch (Exception e) {
            }
        }).start();
    }
    public void driveRobotRelative(ChassisSpeeds speeds){
        SwerveModuleState[] moduleStates = DriveConstants.kDriveKinematics.toSwerveModuleStates(speeds);

        setModuleStates(moduleStates);
    }
    public ChassisSpeeds getRobotRelativeSpeeds(){
        return DriveConstants.kDriveKinematics.toChassisSpeeds(frontLeft.getState(),
                                                         frontRight.getState(),
                                                         backLeft.getState(),
                                                         backRight.getState());
    }
    public void resetTurningEncoders() { //
        frontLeft.resetEncoders();
        frontRight.resetEncoders();
        backLeft.resetEncoders();
        backRight.resetEncoders();
    }
    
    // public void resetHeading() {
    //     for (SwerveModule module : 0) {
    //         module.resetEncoders();
    //     }
    //     gyro.reset();
    // }

    public void zeroHeading() {
        System.out.println("Gyro Reset");
        gyro.setGyroAngleZ(0);
    }

    public double getHeading() {
        return Math.IEEEremainder(DriveConstants.kGyroReversed ? gyro.getAngle(gyro.getYawAxis()) * -1 : gyro.getAngle(gyro.getYawAxis()), 360);
    }
    
    public Rotation2d getRotation2d() {
        return Rotation2d.fromDegrees(getHeading());
    }

    public Pose2d getPose() {
        return kOdometry.getPoseMeters();
    }

    // called from auto
    public void resetOdometry(Pose2d pose) {
        Rotation2d rot = Rotation2d.fromDegrees(180);
        kOdometry.resetPosition(rot, new SwerveModulePosition[] {
            backLeft.getPosition(),
            backRight.getPosition(),
            frontLeft.getPosition(),
            frontRight.getPosition()
          }, pose);
    }

    @Override
    public void periodic() {
        backLeft.log();
        backRight.log();
        frontLeft.log();
        frontRight.log();
        kOdometry.update(getRotation2d(), new SwerveModulePosition[] {
            backLeft.getPosition(),
            backRight.getPosition(),
            frontLeft.getPosition(),
            frontRight.getPosition()
          });
          SmartDashboard.putNumber("Robot Heading", getHeading());
          SmartDashboard.putString("Robot Location", getPose().getTranslation().toString());
    }

    public void stopModules() {
        frontLeft.stop();
        frontRight.stop();
        backLeft.stop();
        backRight.stop();
    }
    
    public void setModuleStates(SwerveModuleState[] desiredStates) {
        SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, DriveConstants.kPhysicalMaxSpeedMetersPerSecond);
        frontLeft.setDesiredState(desiredStates[0]);
        frontRight.setDesiredState(desiredStates[1]);
        backLeft.setDesiredState(desiredStates[2]);
        backRight.setDesiredState(desiredStates[3]);
    }
}