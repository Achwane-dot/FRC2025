package frc.robot.commands;

import java.util.List;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.trajectory.TrajectoryConfig;
import edu.wpi.first.math.trajectory.TrajectoryGenerator;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.SwerveControllerCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.subsystems.SwerveSubsystem;
import frc.robot.subsystems.ArmSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem;

public class AutoCommands {
    private SwerveSubsystem swerveSubsystem;
    private IntakeSubsystem _intakeSubsystem;
    private ArmSubsystem _armSubsystem;

    public AutoCommands(SwerveSubsystem swerveSubsystem, ShooterSubsystem shooterSubsystem,
            IntakeSubsystem intakeSubsystem,
            ArmSubsystem armSubsystem) {
        this.swerveSubsystem = swerveSubsystem;
        _intakeSubsystem = intakeSubsystem;
        _armSubsystem = armSubsystem;
    }

    public Command doNothing() {
        return new InstantCommand(() -> swerveSubsystem.stopModules());
    }

    public Command moveCommand(double x1, double y1, double rot1, double translation2dX, double translation2dY,
            double x2, double y2, double rot2) {
        // 1. Create trajectory settings
        TrajectoryConfig trajectoryConfig = new TrajectoryConfig(
                AutoConstants.kMaxSpeedMetersPerSecond,
                AutoConstants.kMaxAccelerationMetersPerSecondSquared)
                .setKinematics(DriveConstants.kDriveKinematics);

        // 2. Generate trajectory
        Trajectory trajectory = TrajectoryGenerator.generateTrajectory(
                new Pose2d(x1, y1, new Rotation2d(rot1)),
                List.of(
                        new Translation2d(translation2dX, translation2dY)),
                new Pose2d(x2, y2, Rotation2d.fromDegrees(rot2)),
                trajectoryConfig);

        // 3. Define PID controllers for tracking trajectory
        PIDController xController = new PIDController(AutoConstants.kPXController, 0, 0);
        PIDController yController = new PIDController(AutoConstants.kPYController, 0, 0);
        ProfiledPIDController thetaController = new ProfiledPIDController(
                AutoConstants.kPThetaController, 0, 0, AutoConstants.kThetaControllerConstraints);
        thetaController.enableContinuousInput(-Math.PI, Math.PI);

        // 4. Construct command to follow trajectory
        SwerveControllerCommand swerveControllerCommand = new SwerveControllerCommand(
                trajectory,
                swerveSubsystem::getPose,
                DriveConstants.kDriveKinematics,
                xController,
                yController,
                thetaController,
                swerveSubsystem::setModuleStates,
                swerveSubsystem);

        // 5. Add some init and wrap-up, and return everything
        return new SequentialCommandGroup(
                new InstantCommand(() -> swerveSubsystem.resetOdometry(trajectory.getInitialPose())),
                swerveControllerCommand,
                new InstantCommand(() -> swerveSubsystem.stopModules()));

    }

    // Trajectory trajectory = TrajectoryGenerator.generateTrajectory(
    // new Pose2d(2, 7, new Rotation2d(0)),
    // List.of(
    // new Translation2d(2.61,7)),
    // new Pose2d(3, 7, Rotation2d.fromDegrees(0)),
    // trajectoryConfig);

    public Command Mobility() {
        return new SequentialCommandGroup(moveCommand(2, 7, 0, 2.61, 7, 3, 7, 0));
    }

    public Command MobilityBackwardCommand() {
        return new SequentialCommandGroup(moveCommand(2, 7, -180, 2.61, 7, 3, 7, -180));
        //return new SequentialCommandGroup(moveCommand(4, 6, 0, 3.75, 6, 3, 6, 0));
    }

    public Command CoralDrop() {
        return new SequentialCommandGroup(
                // new InstantCommand((() -> Mobility())),
                new LowerArmCommand(_armSubsystem),
                new RunCommand((() -> _intakeSubsystem.shoot()))
                    .withTimeout(2),
                new RunCommand((() -> _intakeSubsystem.stopIntake())),
                new RaiseArmCommand(_armSubsystem)
        // new InstantCommand((() -> )) //for the moving back
        );
    }
    // public Command OneNotePlusMobility(){
    // return null;
    // //return new SequentialCommandGroup(new InstantCommand(() ->
    // shooterSubsystem.speakerShoot()), moveCommand(2, 7, 0, 2.61, 7, 3, 7, 0));
    // }

    // public Command twoNoteAuto(){// LOL! yeah no.
    // return new SequentialCommandGroup(
    // // new InstantCommand(shooterSubsystem::speaker),// raise arm for speaker
    // shot
    // // new InstantCommand(shooterSubsystem::speakerShoot), //try to spit the note
    // out.
    // // new InstantCommand(shooterSubsystem::speakerStopShoot),
    // // new InstantCommand(intakeSubsystem::startIntake),
    // // moveCommand(6, 7, 0, 2.46, 7, 2.92, 7, 0),// see if we can grab another
    // note?
    // // new InstantCommand(intakeSubsystem::stopIntake), // this should stop on
    // its own if it senses a note is held, but we NEED this if it doesnt get one so
    // it won't risk getting one stuck.
    // // moveCommand(0, 0, 0, 2.46, 0, 0, 0, 0),
    // // new InstantCommand(shooterSubsystem::speaker),// raise arm for speaker
    // shot
    // // new InstantCommand(shooterSubsystem::speakerShoot), //try to spit the note
    // out.
    // // new InstantCommand(shooterSubsystem::speakerStopShoot)
    // );
    // }

    // public Command getSimpleShootSpeakerCommand(){// simulate pressing the blue
    // button and then the orange button.
    // return new SequentialCommandGroup(
    // // new InstantCommand(() -> shooterSubsystem.speaker()),// raise arm for
    // speaker shot
    // // new InstantCommand(() -> shooterSubsystem.speakerShoot()), //try to spit
    // the note out.
    // // new InstantCommand(() -> shooterSubsystem.speakerStopShoot())
    // // // new InstantCommand(() -> shooterSubsystem.speakerReturn())//
    // );
    // }

}
