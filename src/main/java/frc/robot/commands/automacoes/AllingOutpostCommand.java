
package frc.robot.commands.automacoes;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.States;
import frc.robot.subsystems.swerve.PoseEstimator;
import frc.robot.subsystems.swerve.Swerve;

public class AllingOutpostCommand extends Command {
  private final Swerve swerve;
  private final PoseEstimator poseEstimator;

  private final PIDController xController = new PIDController(1.8, 0, 0);
  private final PIDController yController = new PIDController(1.8, 0, 0);

  private Pose2d targetPoseBlue = new Pose2d(0.46, 0.65, Rotation2d.fromDegrees(0));

  private final PIDController tethaController = new PIDController(4.0, 0, 0);  

  // Lado vermelho com coordenadas de acordo com o PathPlanner
  //private Pose2d targetPoseRed = new Pose2d(16.0, 7.4, Rotation2d.fromDegrees(180));

  public AllingOutpostCommand(Swerve s_Swerve, PoseEstimator poseEstimator) {
    this.swerve = s_Swerve;
    this.poseEstimator = poseEstimator;

    addRequirements(swerve);

    xController.setTolerance(0.05);
    yController.setTolerance(0.05);
  }

  @Override
  public void initialize() {}

  @Override
  public void execute() {

    // States.driveState = States.DriveStates.forwardHold; // Heading a 0°

    tethaController.enableContinuousInput(-Math.PI, Math.PI);

    Pose2d currentPose = poseEstimator.getEstimatedPosition();

    double xSpeed = xController.calculate(
      currentPose.getX(),
      targetPoseBlue.getX()
    );

    double ySpeed = yController.calculate(
      currentPose.getY(),
      targetPoseBlue.getY()
    );

    double rotSpeed = MathUtil.clamp( tethaController.calculate(
      currentPose.getRotation().getRadians(),
      targetPoseBlue.getRotation().getRadians()),
      -3.0,
      3.0
    );

    double angleError = Math.abs(currentPose.getRotation().minus(targetPoseBlue.getRotation()).getRadians());

    double headingScale = MathUtil.clamp(
      1.0 - (angleError - Math.PI),
      0.2,
      1.0    
    );

    Translation2d translation = 
      new Translation2d(xSpeed, ySpeed).times(Constants.Swerve.maxSpeed * 0.4 * headingScale);

    swerve.drive(translation, rotSpeed, true, true);
  }

  @Override
  public void end(boolean interrupted) {}

  @Override
  public boolean isFinished() {
    return false;
  }
}
