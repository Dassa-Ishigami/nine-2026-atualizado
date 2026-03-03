
package frc.robot.subsystems.mecanisms.collect;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ArmConstants;
import edu.wpi.first.wpilibj2.command.Command;

public class ArmSubsystem extends SubsystemBase {

  private SparkMax armMotor;
  private SparkMaxConfig armConfig;

  private final TrapezoidProfile.Constraints constraints;
  private final ProfiledPIDController pidController;


  public ArmSubsystem() {

    armMotor = new SparkMax(ArmConstants.ID_ARM, MotorType.kBrushless);
    armConfig = new SparkMaxConfig();

    armConfig
      .smartCurrentLimit(40, 60)
      .idleMode(IdleMode.kBrake)
      .inverted(false)
      .encoder.positionConversionFactor(360.0 / 25.0);

    constraints = new TrapezoidProfile.Constraints(1, 2);
    pidController = new ProfiledPIDController(0.029, 11.0, 0.00005, constraints);
    pidController.setTolerance(1.2);
    pidController.setIZone(15.0);
    pidController.setIntegratorRange(-20, 2);
    

    armMotor.configure(armConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    armMotor.getEncoder().setPosition(ArmConstants.SETPOINT);

  }

  @Override

  public void periodic() {
    // Mostrar a posição do encoder
    SmartDashboard.putNumber("Arm/Encoder Position", getPosition());
    SmartDashboard.putNumber("Arm/Encoder Error", pidController.getPositionError());
  }

  public double getPosition() {
    return armMotor.getEncoder().getPosition();
  }

  public Command armToPosition(double setpoint) {
    
    double kG = 0.8011;

    return run(() -> {
      pidController.reset(setpoint);
      double gravity = kG * Math.cos(Math.toRadians(getPosition()));
      armMotor.setVoltage(pidController.calculate(getPosition(), setpoint) + gravity);

    });
    
  }
  
  public Command stopArm() {
    return run(() -> armMotor.stopMotor());
  }

}
