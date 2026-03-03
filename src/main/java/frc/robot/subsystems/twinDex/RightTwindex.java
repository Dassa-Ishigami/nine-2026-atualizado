
package frc.robot.subsystems.twinDex;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.controller.BangBangController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.TwindexConstants;

public class RightTwindex extends SubsystemBase {
  private SparkMax rightTwindex;
  private SparkMaxConfig rightConfig;

    private SparkClosedLoopController rightController;
    private BangBangController bangbang = new BangBangController();

  /** Creates a new RightTwindex. */
  public RightTwindex() {
    rightTwindex = new SparkMax(TwindexConstants.ID_RIGHT, MotorType.kBrushless);
    rightConfig = new SparkMaxConfig();

    rightConfig
        .smartCurrentLimit(40, 60)
        .idleMode(IdleMode.kCoast)
        .inverted(true)
        .closedLoop
          .p(0.00015)
          .i(0.0)
          .d(0.0)
          .velocityFF(0.00017);

    rightTwindex.configure(rightConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    rightController = rightTwindex.getClosedLoopController();

  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    SmartDashboard.putNumber("Conveyor/Right Conveyor SetPoint", rightController.getSetpoint());

  }

  public Command setRightTwindexSpeed(double speed) {
    return run(() -> 
      rightController.setSetpoint(speed, ControlType.kVelocity));
      //rightTwindex.set(speed));
      //rightController.setSetpoint(bangbang.calculate(rightTwindex.getEncoder().getVelocity(),speed)));
  }

  public Command stopTwindex() {
    return run(() -> 
      rightTwindex.stopMotor());
  }

  public double getTwindexSpeed() {
    return rightTwindex.getEncoder().getVelocity();
  }

}
