
package frc.robot.subsystems.mecanisms;

import com.ctre.phoenix6.swerve.utility.WheelForceCalculator.Feedforwards;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.controller.BangBangController;
import edu.wpi.first.math.controller.ElevatorFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
// import edu.wpi.first.math.controller.PIDController;
// import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.IntakeConstants;

public class ShooterSubsystem extends SubsystemBase {

  public SparkMax shooterMotor;
  public SparkMaxConfig shooterConfig;
  
  private SparkClosedLoopController controller;
  private BangBangController bangbang = new BangBangController();

  private ElevatorFeedforward feedforwards;


  private final TrapezoidProfile.Constraints constraints;
  private final ProfiledPIDController pidController;
  

  public ShooterSubsystem() {

    shooterMotor = new SparkMax(IntakeConstants.ID_SHOOTER, MotorType.kBrushless);
    shooterConfig = new SparkMaxConfig();

    feedforwards = new ElevatorFeedforward(0.25,0,1.5,0.05);

    shooterConfig
      .smartCurrentLimit(40, 60)
      .idleMode(IdleMode.kCoast)
      .inverted(true)
      .closedLoop
        .p(0.00015)
        .i(0.0)
        .d(0.0)
        .velocityFF(0.00017);  

    constraints = new TrapezoidProfile.Constraints(1, 2);
    pidController = new ProfiledPIDController(0.03, 11.0, 0.00005, constraints);
    pidController.setTolerance(1.0);
    pidController.setIZone(15.0);
    pidController.setIntegratorRange(-20, 2);

    shooterMotor.configure(shooterConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    controller = shooterMotor.getClosedLoopController();
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Shooter/Shooter Speed", getShooterSpeed());
    SmartDashboard.putNumber("Shooter/Shooter Setpoint", controller.getSetpoint());
  }

  
  public Command setShooterSpeed(double speed) {
    return run(() -> { 
      //controller.setSetpoint(speed, ControlType.kVelocity);
      //shooterMotor.set(speed);
      shooterMotor.set(bangbang.calculate(shooterMotor.getAbsoluteEncoder().getVelocity(),speed));
      //shooterMotor.set(bangbang.calculate(shooterMotor.getEncoder().getVelocity(), speed) * 12.0 + 0.9 * feedforwards.calculate(speed));
      //shooterMotor.setVoltage(pidController.calculate(shooterMotor.getEncoder().getVelocity(), speed));
    });
  }


  public Command stopShooter() {
    return run(() -> shooterMotor.stopMotor());
  }

  private double getShooterSpeed() {
    return shooterMotor.getEncoder().getVelocity();
  }
}


