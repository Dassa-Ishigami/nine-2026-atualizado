package frc.robot.commands.automacoes;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.*;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.swerve.Swerve;

import java.util.function.DoubleSupplier;

public class OrbitAimCommand extends Command {

    private final Swerve swerve;
    private final DoubleSupplier tangentialInput;

    private final Translation2d target = new Translation2d(4.62, 4.0);
    private final double desiredRadius = 2.8;
    private final Rotation2d shooterOffset = Rotation2d.fromDegrees(5);

    // ===== PID ANGULAR SIMPLES E ESTÁVEL =====
    private final PIDController thetaPID = new PIDController(
            5.0,   // KP
            0.0,
            0.35   // KD
    );

    // ===== PID DISTÂNCIA =====
    private final PIDController radiusPID = new PIDController(
            3.0,
            0.0,
            0.2
    );

    private static final double MAX_OMEGA = 3.0;
    private static final double MAX_RADIAL_SPEED = 2.0;

    public OrbitAimCommand(Swerve swerve, DoubleSupplier tangentialInput) {
        this.swerve = swerve;
        this.tangentialInput = tangentialInput;
        addRequirements(swerve);

        thetaPID.enableContinuousInput(-Math.PI, Math.PI);
        thetaPID.setTolerance(Math.toRadians(1.5));

        radiusPID.setTolerance(0.04);
    }

    @Override
    public void initialize() {
        thetaPID.reset();
        radiusPID.reset();
    }

    @Override
    public void execute() {

        Pose2d pose = swerve.getPose();
        Translation2d robotPos = pose.getTranslation();

        Translation2d toTarget = target.minus(robotPos);
        double distance = toTarget.getNorm();

        if (distance < 0.001) return;

        Translation2d radialDir = toTarget.div(distance);

        // ===== HEADING DESEJADO =====
        double desiredHeading = Math.atan2(
                toTarget.getY(),
                toTarget.getX()
        ) + shooterOffset.getRadians();

        double currentHeading = pose.getRotation().getRadians();

        // erro angular SEM salto de 360
        double headingError = MathUtil.angleModulus(
                desiredHeading - currentHeading
        );

        double omega = thetaPID.calculate(headingError, 0);

        // deadband real
        if (Math.abs(headingError) < Math.toRadians(1.0)) {
            omega = 0;
        }

        omega = MathUtil.clamp(omega, -MAX_OMEGA, MAX_OMEGA);

        // ===== CONTROLE DE DISTÂNCIA =====
        double radialSpeed = radiusPID.calculate(distance, desiredRadius);

        if (Math.abs(radiusPID.getPositionError()) < 0.03) {
            radialSpeed = 0;
        }

        radialSpeed = MathUtil.clamp(radialSpeed, -MAX_RADIAL_SPEED, MAX_RADIAL_SPEED);

        Translation2d radialVelocity = radialDir.times(radialSpeed);

        // ===== MOVIMENTO TANGENCIAL =====
        double orbitSpeed = tangentialInput.getAsDouble() * 2.0;

        Translation2d tangentialDir = new Translation2d(
                -radialDir.getY(),
                radialDir.getX()
        );

        Translation2d tangentialVelocity = tangentialDir.times(orbitSpeed);

        Translation2d finalVelocity = radialVelocity.plus(tangentialVelocity);

        swerve.drive(
                finalVelocity,
                omega,
                true,
                true
        );

        SmartDashboard.putNumber("Orbital/Heading Error Deg",
                Math.toDegrees(headingError));
        SmartDashboard.putNumber("Orbital/Omega Command", omega);
        SmartDashboard.putNumber("Orbital/Distance Error",
                radiusPID.getPositionError());
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}