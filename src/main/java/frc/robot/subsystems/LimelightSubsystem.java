package frc.robot.subsystems;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class LimelightSubsystem extends SubsystemBase {

    
  // NetworkTable for the Limelight camera (contains list of NetworkTableEntries, which are bits of a continuous data stream)
  NetworkTable table;
  // NetworkTable data stream (aka an entry) for horizontal angle displacement, vertical angle displacement, and target area
  public static NetworkTableEntry tx;
  NetworkTableEntry ty;
  NetworkTableEntry ta;

  // Variables for storing the Limelight NetworkTable stream updates
  double xDisplacement;
  double yDisplacement;
  double targetArea;

  public static double x;
  public static double y;
  public static double area;

  double desiredDistance;
  double DESIRED_TARGET;

 public LimelightSubsystem() {
    table = NetworkTableInstance.getDefault().getTable("limelight");
    tx = table.getEntry("tx");
    ty = table.getEntry("ty");
    ta = table.getEntry("ta");

    DESIRED_TARGET = 5;

    
 }
    public double getTx() {
        double x = tx.getDouble(0.0);
        return x;
    }
    public boolean targetAreaReached() {
        double area = ta.getDouble(0.0);
        if (area >= DESIRED_TARGET) {
          return true;
        }
        return false;
      }
    
      public double getSteer() {
        double tx = NetworkTableInstance.getDefault().getTable("limelight").getEntry("tx").getDouble(0);
    
        final double STEER_K = 0.06;
        // Start with proportional steering
        double steer = tx * STEER_K;
        return steer;
      }
    
      // This is a double getter method for retrieving the horizontal angle displacement
      public double getXDisplacement() {
        xDisplacement = tx.getDouble(0.0);
        return xDisplacement;
      }
    
      // This is a double getter method for retrieving the vertical angle displacement
      public double getYDisplacement() {
        yDisplacement = ty.getDouble(0.0);
        return yDisplacement;
      }
    
      // This is a double getter method for retrieving the target area
      public double getTargetArea() {
        targetArea = ta.getDouble(0.0);
        return targetArea;
      }
    
      @Override
      public void periodic() {
        // This method will be called once per scheduler run
        //read values periodically
        x = tx.getDouble(0.0);
        y = ty.getDouble(0.0);
        area = ta.getDouble(0.0);
     
        
    
      }
    

}
