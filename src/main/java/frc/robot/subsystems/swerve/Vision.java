package frc.robot.subsystems.swerve;

import frc.lib.util.Limelight;
import frc.lib.util.Limelight.ledStates;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.net.PortForwarder;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;



public class Vision extends SubsystemBase {
    private PoseEstimator s_PoseEstimator;
    public Limelight limelight;

    private static final int TARGET_TAG_ID = 5;
    private static final double MAX_DISTANCE_METERS = 0.5;
    
    public Vision(PoseEstimator s_PoseEstimator) {
        this.s_PoseEstimator = s_PoseEstimator;
        limelight = new Limelight("limelight");
        
    }
    
    public boolean hasTarget(){
        return (limelight.getBlueBotPose2d().getX() != 0 && limelight.getBlueBotPose2d().getY() != 0);
    }


    // public boolean isTags5WithinRange() {
    //     if (!limelight.hasTargetTest()) return false;

    //     if (limelight.getFiducialID() != TARGET_TAG_ID) return false;

    //     Pose3d tagPose = limelight.getTargetPose3d_RobotSpace();
    //     if (tagPose == null) return false;

    //     Translation3d translation = tagPose.getTranslation();

    //     double distance = translation.getNorm(); // distância real 3D

    //     return distance <= MAX_DISTANCE_METERS;
    // }
    
    public void updateVision(){
        double limelightX = limelight.getRedBotPose2d().getX();
        double limelightY = limelight.getRedBotPose2d().getY();
        boolean Ltarget = (limelightX != 0 && limelightY != 0);
        if(Ltarget){
            Pose2d LLpose = new Pose2d(limelightX, limelightY, Rotation2d.fromDegrees(0.0));
            double LLlatency = limelight.getLatency();
            s_PoseEstimator.updateVision(LLpose, LLlatency);


            limelight.ledState(ledStates.on);

        }
    }

    

    @Override
    public void periodic(){
        SmartDashboard.putNumber("limelight, X", limelight.getBlueBotPose2d().getX());
        SmartDashboard.putNumber("limelight, Y", limelight.getBlueBotPose2d().getY());
        limelight.ledState(ledStates.off);

        if(s_PoseEstimator.readyToUpdateVision()){
            updateVision();
        }

    }

    public static void setupPortForwardingUSB(int usbIndex) {
        String ip = "172.29." + usbIndex + ".1";
        int basePort = 5800 + (usbIndex * 10);

        for (int i = 0; i < 10; i++) {
            PortForwarder.add(basePort + i, ip, 5800 + i);
        }
    }


    public static boolean getTV(String limelightName) {
        return 1.0 == getLimelightNTDouble(limelightName, "tv");
    }

    public static double getLimelightNTDouble(String tableName, String entryName) {
        return getLimelightNTTableEntry(tableName, entryName).getDouble(0.0);
    }

    public static NetworkTableEntry getLimelightNTTableEntry(String tableName, String entryName) {
        return getLimelightNTTable(tableName).getEntry(entryName);
    }

    public static NetworkTable getLimelightNTTable(String tableName) {
        return NetworkTableInstance.getDefault().getTable(sanitizeName(tableName));
    }

    static final String sanitizeName(String name) {
        if (name == "" || name == null) {
            return "limelight";
        }
        return name;
    }

    public static double getFiducialID(String limelightName) {
        return getLimelightNTDouble(limelightName, "tid");
    }
  
}
