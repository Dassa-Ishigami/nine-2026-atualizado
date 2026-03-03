package frc.robot;

import static edu.wpi.first.units.Units.RevolutionsPerSecond;

import javax.print.attribute.standard.MediaSize.NA;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.util.PathPlannerLogging;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.vision.VisionPipeline;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SwerveControllerCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.PoseOutpost;
import frc.robot.commands.SwerveCommand;
import frc.robot.commands.auto.AutoCollectFuel;
import frc.robot.commands.auto.AutoReplacementFuel;
import frc.robot.commands.auto.AutoScoreFuel;
import frc.robot.commands.auto.AutoSlowScore;
import frc.robot.commands.automacoes.AllingOutpostCommand;
import frc.robot.commands.automacoes.OrbitAimCommand;
// import frc.robot.commands.automacoes.ShooterInterpolation;
import frc.robot.subsystems.mecanisms.ShooterSubsystem;
import frc.robot.subsystems.mecanisms.collect.ArmSubsystem;
import frc.robot.subsystems.mecanisms.collect.CollectSubsystem;
import frc.robot.subsystems.swerve.*;
import frc.robot.subsystems.twinDex.RightTwindex;
import frc.robot.subsystems.twinDex.TwinDexSubsystem;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
 * the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  /* Controllers */
  private final XboxController driver = new XboxController(0);
  private final CommandXboxController commandDriver = new CommandXboxController(0);

  private final XboxController operator = new XboxController(1);
  private final CommandXboxController operatorDriver = new CommandXboxController(1);

  /* Driver Buttons */
  private final JoystickButton zeroGyro = new JoystickButton(driver, XboxController.Button.kY.value);

  private final JoystickButton DynamicLock = new JoystickButton(driver, XboxController.Button.kX.value);

  // private final Trigger forwardHold = new Trigger(() -> (driver.getRawAxis(4) > 0.75));
  // private final Trigger backwardHold = new Trigger(() -> (driver.getRawAxis(4) < -0.75));

  /* Subsystems */
  private final PoseEstimator s_PoseEstimator = new PoseEstimator();
  private final Swerve s_Swerve = new Swerve(s_PoseEstimator);

  private final ShooterSubsystem shooter = new ShooterSubsystem();
  private final CollectSubsystem collect = new CollectSubsystem();
  // private final ElevatorSubsystem elevator = new ElevatorSubsystem();
  private final TwinDexSubsystem twindex = new TwinDexSubsystem();
  private final RightTwindex twindexRight = new RightTwindex();

  private final ArmSubsystem arm = new ArmSubsystem();

  private final Vision s_Vision = new Vision(s_PoseEstimator);

  /* AutoChooser */
  private SendableChooser<String> autoChooser = new SendableChooser<>();
  private final Field2d field = new Field2d();

  /**
   * The container for the robot. Contains subsystems, OI devices, and commands.
   */
  public RobotContainer() {
    s_Swerve.setDefaultCommand(
        new SwerveCommand(
            s_Swerve,
            () -> -driver.getLeftY(),
            () -> -driver.getLeftX(),
            () -> -driver.getRightX(),
            () -> false, //commandDriver.rightTrigger().getAsBoolean(),
            () -> commandDriver.leftTrigger().getAsBoolean(),
            () -> 0 // Dynamic heading placeholder
        ));

    // Configure the button bindings
    configureButtonBindings();
    controllerBindingsXbox();
    operatorBindings();
    
    //testAprilTag();

    // Pathplanner commands - templates
    configureCommandsHUB();
    // configureLog();
    configurePathChooser(); 

  }

  /**
   * Use this method to define your button->command mappings. Buttons can be
   * created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing
   * it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
    // /* Driver Buttons */
    // zeroGyro.onTrue(new InstantCommand(() -> s_Swerve.zeroHeading()));
    // // Heading lock bindings
    // forwardHold.onTrue(
    //   new InstantCommand(() -> States.driveState =
    //     States.DriveStates.forwardHold)).onFalse(
    //       new InstantCommand(
    //         () -> States.driveState = States.DriveStates.standard));
    // backwardHold.onTrue(
    //   new InstantCommand(() -> States.driveState =
    //     States.DriveStates.backwardHold)).onFalse(
    //       new InstantCommand(
    //         () -> States.driveState = States.DriveStates.standard));
    // DynamicLock.onTrue(
    //   new InstantCommand(() -> States.driveState =
    //     States.DriveStates.DynamicLock)).onFalse(
    //       new InstantCommand(
    //         () -> States.driveState = States.DriveStates.standard));

    // Alinhar o robô com as coordenadas do HUB
    commandDriver.start().whileTrue(new OrbitAimCommand(s_Swerve, () -> driver.getLeftX()));

    // Alinhar o robô com o Ponto de Apoio
    commandDriver.a().whileTrue(s_Swerve.GotoPose(PoseOutpost.outpost));
  }



  private void controllerBindingsXbox() {
    // DefaultCommands
    collect.setDefaultCommand(collect.setCollectSpeed(0));
    arm.setDefaultCommand(arm.armToPosition(100.0));
   
    // Coletar e abaixar o arm
    commandDriver.rightBumper().whileTrue(new ParallelCommandGroup(
        collect.setCollectSpeed(1.0),
        arm.armToPosition(0.0)
    ));

    // Abaixar o arm para passar na trincheira
    commandDriver.y().whileTrue(arm.armToPosition(0.0));

    // Lança as bolas agarradas no collect
    commandDriver.leftBumper().whileTrue(new ParallelCommandGroup(
        collect.setCollectSpeed(-0.6),
        arm.armToPosition(0.0)
    ));

  }


  private void operatorBindings() {
    // Defaults
    shooter.setDefaultCommand(shooter.setShooterSpeed(0));
    twindex.setDefaultCommand(twindex.stopTwindex());
    twindexRight.setDefaultCommand(twindexRight.stopTwindex());


    // Pontua no HUB enquanto a esteira roda
    operatorDriver.rightBumper().whileTrue(new ParallelCommandGroup(
        shooter.setShooterSpeed(1),
        twindex.stopTwindex().withTimeout(1).andThen(
          new ParallelCommandGroup(
            twindex.setTwindexSpeed(4500),
            twindexRight.setRightTwindexSpeed(4500)
          )
        )
      )
    );
 // Pontua no HUB enquanto a esteira roda com vel invertidas
    operatorDriver.leftBumper().whileTrue(new ParallelCommandGroup(
        shooter.setShooterSpeed(1),
        twindex.stopTwindex().withTimeout(0.5).andThen(
          new ParallelCommandGroup(
            twindex.setTwindexSpeed(6000),
            twindexRight.setRightTwindexSpeed(6000)
          )
        )
      )
    );

    // Atirar com a esteira mais rápida
    // operatorDriver.leftBumper().whileTrue(new ParallelCommandGroup( 
    //     shooter.setShooterSpeed(6000),
    //     twindex.stopTwindex().withTimeout(0.5).andThen(twindex.setTwindexSpeed(4000))
    //   )
    // );

    // Roda a esteira ao contrário
    operatorDriver.x().whileTrue(new ParallelCommandGroup(
        twindex.setTwindexSpeed(-4500),
        twindexRight.setRightTwindexSpeed(-4500)
      )
    );

    // Roda a esteira com direção normal
    // operatorDriver.a().whileTrue(twindex.setTwindexSpeed(3500));
    operatorDriver.a().whileTrue(new ParallelCommandGroup(
        twindex.setTwindexSpeed(3500),
        twindexRight.setRightTwindexSpeed(4000)
      )
    );

    operatorDriver.y().whileTrue(shooter.setShooterSpeed(6000));

    // Calcular a posição e mudar a velocidade do shooter e do twindex
    //operatorDriver.leftTrigger().whileTrue(new ShooterInterpolation(s_Swerve, shooter, twindex));

    // Botões do elevador
    // elevatorCommands();
  }

  private void configureLog() { 
      // Logging callback for current robot pose
    PathPlannerLogging.setLogCurrentPoseCallback((pose) -> {
      // Do whatever you want with the pose here
      field.setRobotPose(pose);
    });

    // Logging callback for target robot pose
    PathPlannerLogging.setLogTargetPoseCallback((pose) -> {
        // Do whatever you want with the pose here
      field.getObject("target pose").setPose(pose);
    });

    // Logging callback for the active path, this is sent as a list of poses
    PathPlannerLogging.setLogActivePathCallback((poses) -> {
        // Do whatever you want with the poses here
      field.getObject("path").setPoses(poses);
    });


  }

  private void configureCommandsHUB() {

    NamedCommands.registerCommand("AutoCollectFuel", new AutoCollectFuel(collect, arm));

    NamedCommands.registerCommand("AutoScoreFuel", new AutoScoreFuel(shooter, twindex));

    NamedCommands.registerCommand("AutoSlowScore", new AutoSlowScore(shooter, twindex));

    NamedCommands.registerCommand("AutoReplacementFuel", new AutoReplacementFuel(twindex));

  }

  public void configurePathChooser() {
    SmartDashboard.putData("Autonomous Choises", autoChooser);

    autoChooser.setDefaultOption("Stay", "Stay Auto");
    autoChooser.addOption("Teste", "Teste");


    autoChooser.addOption("Center Outpost", "Center Outpost");
    autoChooser.addOption("Center Left Neutral Zone", "Center Left Neutral Z");
    autoChooser.addOption("Center Right Neutral Zone", "Center Right Neutral Z");
    
    autoChooser.addOption("Left Neutral Zone", "Left Neutral Z");
    
    autoChooser.addOption("Right Neutral Zone", "Right Neutral Z");
    autoChooser.addOption("Right Depot", "Right Depot");

  }
    
  // private void testAprilTag() {
  //   shooter.setDefaultCommand(shooter.stopShooter());
  //   new Trigger(() -> Vision.getTV("nine") && (int) Vision.getFiducialID("nine")
  //   == 5)
  //   .whileTrue(shooter.setShooterSpeed(0.3));
  // }

  // private void elevatorCommands() {
    // elevator.setDefaultCommand(elevator.stopElevator());
    //Sobe o elevador
    // operatorDriver.button(ButtonConstants.B_ELEVATOR_UP).whileTrue(elevator.setElevatorSpeed(0.7).withTimeout(10));
    // //Abaixa o elevador
    // operatorDriver.button(ButtonConstants.B_ELEVATOR_DOWN).whileTrue(elevator.setElevatorSpeed(-0.4).withTimeout(5));
  // }


  public Command getAutonomousCommand() {
    return s_Swerve.getAutonomousCommand(autoChooser.getSelected());
    // return new TesteAuto(s_Swerve);
  }
}