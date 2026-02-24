package frc.robot.subsystems;

import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class VisionSubsystem extends SubsystemBase {

     public VisionSubsystem() {
        // Initialize the Limelight here
    }

    public double getTargetAngle() {
        return NetworkTableInstance.getDefault().getTable("limelight").getEntry("tx").getDouble(0.0);
    }

    public double getTargetY() {
        return NetworkTableInstance.getDefault().getTable("limelight").getEntry("ty").getDouble(0.0);
    }

    public double getTargetX() {
        return NetworkTableInstance.getDefault().getTable("limelight").getEntry("tx").getDouble(0.0);
    }
    public double getFiducialID() {
        return NetworkTableInstance.getDefault().getTable("limelight").getEntry("tid").getDouble(0);
    }
    public double[] get3DPose() {
        return NetworkTableInstance.getDefault().getTable("limelight").getEntry("camtran").getDoubleArray(new double[6]);
    }
    public void turnOffLight() {
        NetworkTableInstance.getDefault().getTable("limelight").getEntry("ledMode").setDouble(1);

    }

    public void turnOnLight() {
        NetworkTableInstance.getDefault().getTable("limelight").getEntry("ledMode").setDouble(0);

    }
    
}
