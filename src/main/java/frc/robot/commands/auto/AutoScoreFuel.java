
package frc.robot.commands.auto;

import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.mecanisms.ShooterSubsystem;
import frc.robot.subsystems.twinDex.TwinDexSubsystem;

public class AutoScoreFuel extends ParallelCommandGroup {

  public AutoScoreFuel(ShooterSubsystem shooter, TwinDexSubsystem twindex) {
    
    addCommands(

      new ParallelCommandGroup(

        shooter.setShooterSpeed(6000),
        new SequentialCommandGroup(
          twindex.setTwindexSpeed(-3500).withTimeout(0.5),
          twindex.setTwindexSpeed(3500)
        )

      ).withTimeout(5.0)

    );
  }
}
