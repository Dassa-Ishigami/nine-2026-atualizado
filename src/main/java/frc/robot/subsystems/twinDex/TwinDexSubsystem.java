
package frc.robot.subsystems.twinDex;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.controller.BangBangController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.TwindexConstants;

public class TwinDexSubsystem extends SubsystemBase {

  private SparkMax leftTwindex;
  private SparkMaxConfig leftConfig;

  // private SparkMax rightTwindex;
  // private SparkMaxConfig rightConfig;

  private SparkClosedLoopController leftController;
  private BangBangController bangbang = new BangBangController();

  public TwinDexSubsystem() {

    leftTwindex = new SparkMax(TwindexConstants.ID_LEFT, MotorType.kBrushless);
    leftConfig = new SparkMaxConfig();

    leftConfig
        .smartCurrentLimit(40, 60)
        .idleMode(IdleMode.kCoast)
        .inverted(true)
        .closedLoop
          .p(0.00015)
          .i(0.0)
          .d(0.0)
          .velocityFF(0.00017);

    

    leftTwindex.configure(leftConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  
    leftController = leftTwindex.getClosedLoopController();
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Conveyor/Conveyor Speed", getTwindexSpeed());
    SmartDashboard.putNumber("Conveyor/Left Conveyor SetPoint", leftController.getSetpoint());
    
  }

  public Command setTwindexSpeed(double speed) {
    return run(() -> 
      leftController.setSetpoint(speed, ControlType.kVelocity));
      //leftTwindex.set(speed));
      //leftTwindex.set(bangbang.calculate(leftTwindex.getEncoder().getVelocity(),speed)));
  }

  public Command stopTwindex() {
    return run(() -> 
      leftTwindex.stopMotor());
  }

  public double getTwindexSpeed() {
    return leftTwindex.getEncoder().getVelocity();
  }

}
