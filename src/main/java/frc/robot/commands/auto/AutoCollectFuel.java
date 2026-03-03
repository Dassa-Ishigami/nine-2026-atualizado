
package frc.robot.commands.auto;

import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.subsystems.mecanisms.collect.ArmSubsystem;
import frc.robot.subsystems.mecanisms.collect.CollectSubsystem;


public class AutoCollectFuel extends SequentialCommandGroup {
  // Coletar na Zona Neutra: Left or Right

  public AutoCollectFuel(CollectSubsystem collect, ArmSubsystem arm) {
    addCommands(
      new SequentialCommandGroup(
        //new WaitCommand(1.6),

        new ParallelCommandGroup(
          collect.setCollectSpeed(5000),
          arm.armToPosition(-28.0)
        ).withTimeout(2.5),

        new ParallelCommandGroup(
          collect.stopCollect(),
          arm.armToPosition(90.0)
        )
      )
    );
  }
}
