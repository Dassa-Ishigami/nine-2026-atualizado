
package frc.robot.commands.automacoes;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.mecanisms.ShooterSubsystem;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.twinDex.TwinDexSubsystem;

public class ShooterInterpolation extends Command {

  private ShooterSubsystem shooter;
  private TwinDexSubsystem twindex;
  private Swerve swerve;

  private Translation2d TARGET = new Translation2d(4.620, 4.04);

  private InterpolatingDoubleTreeMap kShooterPose = new InterpolatingDoubleTreeMap();
   
        

  public ShooterInterpolation(Swerve s_Swerve, ShooterSubsystem m_shooter, TwinDexSubsystem m_twindex) {
    this.shooter = m_shooter;
    this.twindex = m_twindex;
    this.swerve = s_Swerve;

    addRequirements(shooter, twindex);

    kShooterPose.put(0.0, 0.0);
    kShooterPose.put(0.5, 0.0);
    kShooterPose.put(1.0, 0.0);
    kShooterPose.put(1.5, 4000.0);
    kShooterPose.put(2.0, 5000.0);
    kShooterPose.put(2.5, 6000.0);

  }


  @Override
  public void initialize() {}


  @Override
  public void execute() {

    Pose2d robotPose = swerve.getPose();
    double distance = robotPose.getTranslation().getDistance(TARGET);

    double shooterNewSpeed = kShooterPose.get(distance);

    shooter.setShooterSpeed(shooterNewSpeed);
    twindex.stopTwindex().withTimeout(0.5).andThen(twindex.setTwindexSpeed(shooterNewSpeed * 0.6));

  }


  @Override
  public void end(boolean interrupted) {}


  @Override
  public boolean isFinished() {
    return false;
  }
}

/* Lógica a ser seguida:
 * 1) o shooter e o twindex devem girar em uma velocidade específica dependendo da distância
 * 2) para isso, usar o interpolatingDoubletreemap
 * 3) na table serão recebidos os valores das distâncias e das velocidades que serão retornadas
 * 4) esses valores serão analisados e condicionados 
 * 5) deverá ser retornado o valor de acordo com a comparação usando a limelight como ponto de referência
 */
