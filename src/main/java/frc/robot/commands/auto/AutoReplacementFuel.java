
package frc.robot.commands.auto;

import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.twinDex.TwinDexSubsystem;


public class AutoReplacementFuel extends SequentialCommandGroup {

  public AutoReplacementFuel(TwinDexSubsystem twindex) {
  
    addCommands(

      twindex.setTwindexSpeed(-3000).withTimeout(0.5),
      twindex.setTwindexSpeed(3500).withTimeout(0.5),
      twindex.setTwindexSpeed(-3000).withTimeout(0.5),
      twindex.setTwindexSpeed(3500).withTimeout(0.5),

      twindex.stopTwindex()
    );
  }
}
