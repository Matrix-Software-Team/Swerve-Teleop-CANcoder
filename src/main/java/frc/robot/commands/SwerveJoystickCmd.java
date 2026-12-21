package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.subsystems.SwerveSubsystem;
import java.util.function.Supplier;

public class SwerveJoystickCmd extends Command {
    private final SwerveSubsystem swerveSubsystem;
    private final Supplier<Double> xSpdFunction;
    private final Supplier<Double> ySpdFunction;
    private final Supplier<Double> turningSpdFunction;
    private final Supplier<Boolean> fieldOrientedFunction;
    private final SlewRateLimiter xLimiter;
    private final SlewRateLimiter yLimiter;
    private final SlewRateLimiter turningLimiter;
    private boolean armed;

    public SwerveJoystickCmd(
            SwerveSubsystem swerveSubsystem,
            Supplier<Double> xSpdFunction,
            Supplier<Double> ySpdFunction,
            Supplier<Double> turningSpdFunction,
            Supplier<Boolean> fieldOrientedFunction) {
        this.swerveSubsystem = swerveSubsystem;
        this.xSpdFunction = xSpdFunction;
        this.ySpdFunction = ySpdFunction;
        this.turningSpdFunction = turningSpdFunction;
        this.fieldOrientedFunction = fieldOrientedFunction;
        xLimiter = new SlewRateLimiter(DriveConstants.kTeleDriveMaxAccelerationUnitsPerSecond);
        yLimiter = new SlewRateLimiter(DriveConstants.kTeleDriveMaxAccelerationUnitsPerSecond);
        turningLimiter = new SlewRateLimiter(
                DriveConstants.kTeleDriveMaxAngularAccelerationUnitsPerSecond);
        addRequirements(swerveSubsystem);
    }

    @Override
    public void initialize() {
        disarm();
    }

    private void disarm() {
        armed = false;
        xLimiter.reset(0.0);
        yLimiter.reset(0.0);
        turningLimiter.reset(0.0);
        swerveSubsystem.stopModules();
        SmartDashboard.putBoolean("Swerve/Joystick Armed", false);
    }

    @Override
    public void execute() {
        int port = OIConstants.kDriverControllerPort;
        if (!DriverStation.isTeleopEnabled() || !DriverStation.isJoystickConnected(port)
                || DriverStation.getStickAxisCount(port) <= XboxController.Axis.kRightX.value
                || DriverStation.getStickButtonCount(port) < XboxController.Button.kB.value
                || !swerveSubsystem.modulesSynchronized()) {
            disarm();
            return;
        }
        boolean fieldRelative = fieldOrientedFunction.get();
        if (fieldRelative && !swerveSubsystem.isGyroReady()) {
            disarm();
            return;
        }
        double xSpeed = MathUtil.applyDeadband(xSpdFunction.get(), OIConstants.kDeadband);
        double ySpeed = MathUtil.applyDeadband(ySpdFunction.get(), OIConstants.kDeadband);
        double turningSpeed =
                MathUtil.applyDeadband(turningSpdFunction.get(), OIConstants.kDeadband);
        if (!Double.isFinite(xSpeed) || !Double.isFinite(ySpeed) || !Double.isFinite(turningSpeed)) {
            disarm();
            return;
        }
        // Require neutral after enable, reconnection or a fault.
        if (!armed) {
            disarm();
            armed = xSpeed == 0 && ySpeed == 0 && turningSpeed == 0;
            SmartDashboard.putBoolean("Swerve/Joystick Armed", armed);
            return;
        }

        xSpeed = xLimiter.calculate(xSpeed) * DriveConstants.kTeleDriveMaxSpeedMetersPerSecond;
        ySpeed = yLimiter.calculate(ySpeed) * DriveConstants.kTeleDriveMaxSpeedMetersPerSecond;
        turningSpeed = turningLimiter.calculate(turningSpeed)
                * DriveConstants.kTeleDriveMaxAngularSpeedRadiansPerSecond;

        ChassisSpeeds chassisSpeeds = fieldRelative
                ? ChassisSpeeds.fromFieldRelativeSpeeds(
                        xSpeed, ySpeed, turningSpeed, swerveSubsystem.getRotation2d())
                : new ChassisSpeeds(xSpeed, ySpeed, turningSpeed);

        SwerveModuleState[] moduleStates =
                DriveConstants.kDriveKinematics.toSwerveModuleStates(chassisSpeeds);
        swerveSubsystem.setModuleStates(moduleStates);
    }

    @Override
    public void end(boolean interrupted) {
        disarm();
    }
}
