
package frc.robot.subsystems.swerve;

import frc.robot.SwerveMod;
import frc.robot.Constants;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;

import java.util.Set;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.util.PathPlannerLogging;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.SwerveControllerCommand;

public class Swerve extends SubsystemBase {
    private PoseEstimator s_PoseEstimator = new PoseEstimator();

    public SwerveDriveOdometry swerveOdometry;
    public SwerveMod[] mSwerveMods;
    public Pigeon2 gyro;
    public RobotConfig config;
    private Field2d field = new Field2d();

    private Rotation2d initialHeading;

    private SwerveModuleState[] desiredStates = new SwerveModuleState[] {
        new SwerveModuleState(0.0, new Rotation2d()),
        new SwerveModuleState(0.0, new Rotation2d()),
        new SwerveModuleState(0.0, new Rotation2d()),
        new SwerveModuleState(0.0, new Rotation2d())
    };


    public Swerve(PoseEstimator s_PoseEstimator) {

        this.s_PoseEstimator = s_PoseEstimator;

        config = new RobotConfig(
          Constants.AutoConstants.ROBOT_MASS_KG,
          Constants.AutoConstants.ROBOT_MOI,
          Constants.AutoConstants.moduleConfig,
          Constants.Swerve.trackWidth);

        gyro = new Pigeon2(Constants.Swerve.pigeonID);
        //gyro.configFactoryDefault();
        // gyro.setYaw(0);
        

        mSwerveMods = new SwerveMod[] {
            new SwerveMod(0, Constants.Swerve.Mod0.constants),
            new SwerveMod(1, Constants.Swerve.Mod1.constants),
            new SwerveMod(2, Constants.Swerve.Mod2.constants),
            new SwerveMod(3, Constants.Swerve.Mod3.constants)
        };

        swerveOdometry = new SwerveDriveOdometry(Constants.Swerve.swerveKinematics, getGyroYaw(), getModulePositions());
        System.out.println(getPose().getX());
        
        // swerveOdometry.resetPose(new Pose2d(2.0, 4.0, Rotation2d.fromDegrees(0)));

        
        AutoBuilder.configure(
            this::getPose, // Robot pose supplier
            this::resetOdometry, // Method to reset odometry (will be called if your auto has a starting pose)
            this::getRobotRelativeSpeeds, // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
            this::driveRobotRelative, // Method that will drive the robot given ROBOT RELATIVE ChassisSpeeds. Also optionally outputs individual module feedforwards
            new PPHolonomicDriveController( // PPHolonomicController is the built in path following controller for holonomic drive trains
                Constants.AutoConstants.translationPID, // Translation PID constants
                Constants.AutoConstants.rotationPID    // Rotation PID constants
            ),
            config, // The robot configuration
            () -> {
                // Boolean supplier that controls when the path will be mirrored for the red alliance
              // This will flip the path being followed to the red side of the field.
              // THE ORIGIN WILL REMAIN ON THE BLUE SIDE
              
              var alliance = DriverStation.getAlliance();
              if (alliance.isPresent()) {
                  return alliance.get() == DriverStation.Alliance.Red;
                }
                return false;
            },
            this // Reference to this subsystem to set requirements  
            
        );
            
        // resetOdometry(new Pose2d(1.0, 4.0, Rotation2d.fromDegrees(0)));

        // swerveOdometry.resetPose(new Pose2d(2.0, 4.0, Rotation2d.fromDegrees(0)));
        
        // Set up custom logging to add the current path to a field 2d widget
        PathPlannerLogging.setLogActivePathCallback((poses) -> field.getObject("path").setPoses(poses));
        

        SmartDashboard.putData("Field", field);
    }

    public void drive(Translation2d translation, double rotation, boolean fieldRelative, boolean isOpenLoop) {

        SwerveModuleState[] swerveModuleStates =
            Constants.Swerve.swerveKinematics.toSwerveModuleStates(
                fieldRelative ? ChassisSpeeds.fromFieldRelativeSpeeds(
                                    translation.getX(), 
                                    translation.getY(), 
                                    rotation, 
                                    getHeading()
                                )
                                : new ChassisSpeeds(
                                    translation.getX(), 
                                    translation.getY(), 
                                    rotation
                                )
            );
        SwerveDriveKinematics.desaturateWheelSpeeds(swerveModuleStates, Constants.Swerve.maxSpeed);

        desiredStates = swerveModuleStates;

        for(SwerveMod mod : mSwerveMods){
            mod.setDesiredState(swerveModuleStates[mod.moduleNumber], isOpenLoop);
        }
    }    

    /* Used by Pathplanner autobuilder */
    public void setModuleStates(SwerveModuleState[] desiredStates) {
        SwerveDriveKinematics.desaturateWheelSpeeds(desiredStates, Constants.Swerve.maxSpeed);
        
        this.desiredStates = desiredStates;

        for(SwerveMod mod : mSwerveMods){
            mod.setDesiredState(desiredStates[mod.moduleNumber], true);
        }
    }    

    public Pose2d getPose() {
        return swerveOdometry.getPoseMeters();
    }

    public Pose2d getEstimatedPosition() {
        return s_PoseEstimator.getEstimatedPosition();
    }

    public void resetOdometry(Pose2d pose) {
        gyro.setYaw(pose.getRotation().getDegrees());
        swerveOdometry.resetPosition(getHeading(), getModulePositions(), pose); // First used to be getHeading()
        
        // s_PoseEstimator.sEstimator.resetPosition(getGyroYaw(), getModulePositions(), pose);

    }

    public SwerveModuleState[] getModuleStates(){
        SwerveModuleState[] states = new SwerveModuleState[4];
        for(SwerveMod mod : mSwerveMods){
            states[mod.moduleNumber] = mod.getState();
        }
        return states;
    }

    public SwerveModulePosition[] getModulePositions(){
        SwerveModulePosition[] positions = new SwerveModulePosition[4];
        for(SwerveMod mod : mSwerveMods){
            positions[mod.moduleNumber] = mod.getPosition();
        }
        return positions;
    }

    public ChassisSpeeds getRobotRelativeSpeeds(){
        return Constants.Swerve.swerveKinematics.toChassisSpeeds(getModuleStates());
    }

    public void driveRobotRelative(ChassisSpeeds speeds){
        SwerveModuleState[] states = Constants.Swerve.swerveKinematics.toSwerveModuleStates(speeds);
        SwerveDriveKinematics.desaturateWheelSpeeds(states, Constants.Swerve.maxSpeed);
        setModuleStates(states);
    }

    public Rotation2d getHeading() {
        return getPose().getRotation();
    }

    public Rotation2d getGyroYaw() {
        return Rotation2d.fromDegrees(gyro.getYaw().getValueAsDouble());
    }


    public void setHeading(Rotation2d heading){
        swerveOdometry.resetPosition(getGyroYaw(), getModulePositions(), new Pose2d(getPose().getTranslation(), heading));
    }

    public void zeroHeading(){
        swerveOdometry.resetPosition(getGyroYaw(), getModulePositions(), new Pose2d(getPose().getTranslation(), new Rotation2d()));
    }

    public void resetModulesToAbsolute(){
        for(SwerveMod mod : mSwerveMods){
            mod.resetToAbsolute();
        }
    }

    @Override
    public void periodic(){
        swerveOdometry.update(getGyroYaw(), getModulePositions()); 
        // s_PoseEstimator.updateSwerve(getGyroYaw(), getModulePositions());
        field.setRobotPose(getPose());

        // field.setRobotPose(getPose());

        SmartDashboard.putNumber("Swerve/Position X", swerveOdometry.getPoseMeters().getX());
        SmartDashboard.putNumber("Swerve/Position Y", swerveOdometry.getPoseMeters().getY());
        SmartDashboard.putNumber("Swerve/Position Rotation", swerveOdometry.getPoseMeters().getRotation().getRadians());

        SmartDashboard.putNumber("Get Gyro", getGyroYaw().getDegrees());
        SmartDashboard.putNumber("Get Heading", getHeading().getDegrees());

        for(SwerveMod mod : mSwerveMods){
            SmartDashboard.putNumber("Mod/ " + mod.moduleNumber + " /Cancoder", mod.getCANcoder().getDegrees());
            SmartDashboard.putNumber("Mod/ " + mod.moduleNumber + " /Integrated", mod.getPosition().angle.getDegrees());
            SmartDashboard.putNumber("Mod/ " + mod.moduleNumber + " /Velocity", mod.getState().speedMetersPerSecond); 
        }


        advantageScopeData();
    }

    private void advantageScopeData() {
        SwerveModuleState[] states = getModuleStates();

        NetworkTableInstance.getDefault()
            .getEntry("/SwerveStates/Measured")
            .setDoubleArray(new double[] {
                states[0].angle.getRadians(), states[0].speedMetersPerSecond,
                states[1].angle.getRadians(), states[1].speedMetersPerSecond,
                states[2].angle.getRadians(), states[2].speedMetersPerSecond,
                states[3].angle.getRadians(), states[3].speedMetersPerSecond
        });

        NetworkTableInstance.getDefault()
        .getEntry("/SwerveStates/Desired")
        .setDoubleArray(new double[] {
            desiredStates[0].angle.getRadians(), desiredStates[0].speedMetersPerSecond,
            desiredStates[1].angle.getRadians(), desiredStates[1].speedMetersPerSecond,
            desiredStates[2].angle.getRadians(), desiredStates[2].speedMetersPerSecond,
            desiredStates[3].angle.getRadians(), desiredStates[3].speedMetersPerSecond
        });

        // NetworkTableInstance.getDefault()
        // .getEntry("/SwerveStates/Target Error")
        // .setDoubleArray(new double[])

    }

    public Command GotoPose(Pose2d targetPose) {
        // Rotation2d desiredHeading = initialHeading.minus(Rotation2d.fromDegrees(targetPose.getRotation().getDegrees()));

        // Pose2d finalTarget = new Pose2d(
        //     targetPose.getTranslation(),
        //     desiredHeading
        // );

        return AutoBuilder.pathfindToPose(
            targetPose, 
            new PathConstraints(
                2.0,
                0.7, 
                Units.degreesToRadians(720), 
                Units.degreesToRadians(540)),
            0.0);

/* 
                    return AutoBuilder.pathfindToPose(targetPose, new PathConstraints(
            3.0,
            4.0, 
            540, 
            720),
            0.0); */
    }

    public Command getAutonomousCommand(String name) {
        field.setRobotPose(getPose());
        return new PathPlannerAuto(name);
    }
}