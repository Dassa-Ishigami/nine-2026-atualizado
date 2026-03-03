
package frc.robot.subsystems.mecanisms.collect;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.IntakeConstants;

public class CollectSubsystem extends SubsystemBase {

  private SparkMax collectMotor;
  private SparkMaxConfig collectConfig;

  // private SparkClosedLoopController controller;


  public CollectSubsystem() {

    collectMotor = new SparkMax(IntakeConstants.ID_COLLECT, MotorType.kBrushless);
    collectConfig = new SparkMaxConfig();

    collectConfig
    .smartCurrentLimit(40, 60)
    .idleMode(IdleMode.kBrake)
    .inverted(false);
    // .openLoopRampRate(0.3)
    // .closedLoop
    //     .p(0.00015)
    //     .i(0.0)
    //     .d(0.0)
    //     .velocityFF(0.00017);  
    

    collectMotor.configure(collectConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
 
    // controller = collectMotor.getClosedLoopController();
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Collect/Collect Speed", getIntakeSpeed());
    // SmartDashboard.putNumber("Shooter/Shooter Setpoint", controller.getSetpoint());
  }


  public Command setCollectSpeed(double speed) {
    return run(() -> { 
      // controller.setSetpoint(speed, ControlType.kVelocity);
      collectMotor.set(speed);
    });
    // return run(() -> collectMotor.set(speed));
  }



  public Command stopCollect() {
    return run(() -> collectMotor.stopMotor());
  }

  private double getIntakeSpeed() {
    return collectMotor.getEncoder().getVelocity();
  }
}
