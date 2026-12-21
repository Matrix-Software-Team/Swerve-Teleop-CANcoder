package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Radians;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.MagnetHealthValue;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ModuleConstants;

public class SwerveModule {
    private final SparkMax driveMotor;
    private final SparkMax turningMotor;
    private final RelativeEncoder driveEncoder;
    private final RelativeEncoder turningEncoder;
    private final PIDController turningPidController;
    private final StatusSignal<Angle> absolutePosition;
    private final StatusSignal<MagnetHealthValue> magnetHealth;
    private final String dashboardPrefix;
    private final boolean configured;
    private boolean syncPending;
    private boolean turningEncoderSynchronized;
    private double steeringRadians;
    private double distanceMeters;
    private double velocityMetersPerSecond;
    private SwerveModuleState lastCommand;

    public SwerveModule(
            int driveMotorId,
            int turningMotorId,
            boolean driveMotorReversed,
            boolean turningMotorReversed,
            int cancoderId) {
        CANcoder cancoder = new CANcoder(cancoderId, CANBus.roboRIO());
        absolutePosition = cancoder.getAbsolutePosition();
        magnetHealth = cancoder.getMagnetHealth();
        dashboardPrefix = "Swerve/CANcoder " + cancoderId + "/";

        driveMotor = new SparkMax(driveMotorId, MotorType.kBrushless);
        turningMotor = new SparkMax(turningMotorId, MotorType.kBrushless);
        driveEncoder = driveMotor.getEncoder();
        turningEncoder = turningMotor.getEncoder();

        SparkMaxConfig driveConfig = new SparkMaxConfig();
        driveConfig
                .inverted(driveMotorReversed)
                .idleMode(IdleMode.kBrake)
                .smartCurrentLimit(ModuleConstants.kMotorCurrentLimitAmps);
        driveConfig.encoder
                .positionConversionFactor(ModuleConstants.kDriveEncoderRot2Meter)
                .velocityConversionFactor(ModuleConstants.kDriveEncoderRPM2MeterPerSec);

        SparkMaxConfig turningConfig = new SparkMaxConfig();
        turningConfig
                .inverted(turningMotorReversed)
                .idleMode(IdleMode.kBrake)
                .smartCurrentLimit(ModuleConstants.kMotorCurrentLimitAmps);
        turningConfig.encoder
                .positionConversionFactor(ModuleConstants.kTurningEncoderRot2Rad)
                .velocityConversionFactor(ModuleConstants.kTurningEncoderRPM2RadPerSec);

        REVLibError driveResult = driveMotor.configure(
                driveConfig,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);
        REVLibError turnResult = turningMotor.configure(
                turningConfig,
                ResetMode.kResetSafeParameters,
                PersistMode.kPersistParameters);

        turningPidController = new PIDController(
                ModuleConstants.kPTurning,
                ModuleConstants.kITurning,
                ModuleConstants.kDTurning);
        turningPidController.enableContinuousInput(-Math.PI, Math.PI);

        REVLibError zeroResult = driveEncoder.setPosition(0.0);
        configured = driveResult == REVLibError.kOk && turnResult == REVLibError.kOk
                && zeroResult == REVLibError.kOk;
        SmartDashboard.putBoolean(dashboardPrefix + "Configured", configured);
        if (!configured) {
            DriverStation.reportError(dashboardPrefix + "SPARK configuration failed. Drive "
                    + driveResult + ", steer " + turnResult + ", drive zero " + zeroResult, false);
        }
    }

    public double getDrivePosition() {
        return distanceMeters;
    }

    public double getTurningPosition() {
        return steeringRadians;
    }

    public double getDriveVelocity() {
        return velocityMetersPerSecond;
    }

    public double getTurningVelocity() {
        return turningEncoder.getVelocity();
    }

    private static boolean fresh(StatusSignal<?> signal, double maxAge) {
        double age = signal.getTimestamp().getLatency();
        return signal.getStatus().isOK() && signal.getTimestamp().isValid()
                && age >= 0 && age <= maxAge;
    }

    private boolean sampleMotors() {
        if (!configured || driveMotor.hasActiveFault() || driveMotor.getLastError() != REVLibError.kOk
                || turningMotor.hasActiveFault() || turningMotor.getLastError() != REVLibError.kOk) {
            return false;
        }
        double position = driveEncoder.getPosition();
        if (driveMotor.getLastError() != REVLibError.kOk || !Double.isFinite(position)) {
            return false;
        }
        double speed = driveEncoder.getVelocity();
        if (driveMotor.getLastError() != REVLibError.kOk || !Double.isFinite(speed)) {
            return false;
        }
        double angle = turningEncoder.getPosition();
        if (turningMotor.getLastError() != REVLibError.kOk || !Double.isFinite(angle)) {
            return false;
        }
        distanceMeters = position;
        velocityMetersPerSecond = speed;
        steeringRadians = MathUtil.angleModulus(angle);
        return true;
    }

    public void updateCANcoder(boolean robotDisabled) {
        absolutePosition.refresh();
        magnetHealth.refresh();

        MagnetHealthValue health = magnetHealth.getValue();
        double raw = absolutePosition.getValue().in(Radians);
        boolean valid = Double.isFinite(raw)
                && fresh(absolutePosition, ModuleConstants.kMaxAngleAgeSeconds)
                && fresh(magnetHealth, ModuleConstants.kMaxHealthAgeSeconds)
                && (health == MagnetHealthValue.Magnet_Green
                        || health == MagnetHealthValue.Magnet_Orange);
        boolean motorsOk = sampleMotors();
        double angle = valid ? MathUtil.angleModulus(raw) : Double.NaN;
        double difference = motorsOk && valid
                ? Math.abs(MathUtil.angleModulus(angle - steeringRadians)) : Double.NaN;

        // A bad reading disarms this module until a disabled sync and readback.
        if (!valid || !motorsOk) {
            turningEncoderSynchronized = false;
            syncPending = false;
        } else if (turningEncoderSynchronized) {
            if (difference > ModuleConstants.kMaxAngleMismatchRad) {
                turningEncoderSynchronized = false;
                DriverStation.reportError(dashboardPrefix + "Steering encoders disagree by "
                        + Math.toDegrees(difference) + " degrees", false);
            }
        } else if (!robotDisabled) {
            syncPending = false;
        } else if (!syncPending) {
            // Phoenix Tuner X stores direction and mechanical zero.
            syncPending = turningEncoder.setPosition(angle) == REVLibError.kOk;
        } else if (difference <= ModuleConstants.kSyncToleranceRad) {
            turningEncoderSynchronized = true;
            syncPending = false;
        }

        SmartDashboard.putBoolean(dashboardPrefix + "Valid", valid);
        SmartDashboard.putBoolean(dashboardPrefix + "Motors OK", motorsOk);
        SmartDashboard.putNumber(dashboardPrefix + "Difference Degrees", Math.toDegrees(difference));
        SmartDashboard.putBoolean(dashboardPrefix + "Synchronized", turningEncoderSynchronized);
        SmartDashboard.putNumber(dashboardPrefix + "Absolute Degrees", Math.toDegrees(angle));
        SmartDashboard.putNumber(dashboardPrefix + "Relative Degrees",
                motorsOk ? Math.toDegrees(steeringRadians) : Double.NaN);
    }

    public boolean isTurningEncoderSynchronized() {
        return turningEncoderSynchronized;
    }

    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(getDrivePosition(), Rotation2d.fromRadians(getTurningPosition()));
    }

    public SwerveModuleState getState() {
        return new SwerveModuleState(getDriveVelocity(), Rotation2d.fromRadians(getTurningPosition()));
    }

    public void setDesiredState(SwerveModuleState state) {
        if (!turningEncoderSynchronized || Math.abs(state.speedMetersPerSecond) < 0.001) {
            stop();
            return;
        }

        Rotation2d current = Rotation2d.fromRadians(steeringRadians);
        SwerveModuleState optimizedState = new SwerveModuleState(state.speedMetersPerSecond, state.angle);
        optimizedState.optimize(current);
        optimizedState.cosineScale(current);
        double driveOutput = optimizedState.speedMetersPerSecond
                / DriveConstants.kPhysicalMaxSpeedMetersPerSecond;

        double turningOutput = turningPidController.calculate(
                getTurningPosition(), optimizedState.angle.getRadians());
        double limit = ModuleConstants.kMaxDuty;
        driveMotor.set(MathUtil.clamp(driveOutput, -limit, limit));
        turningMotor.set(MathUtil.clamp(turningOutput, -limit, limit));

        lastCommand = optimizedState;
        SmartDashboard.putNumber(dashboardPrefix + "Target Degrees", optimizedState.angle.getDegrees());
        SmartDashboard.putNumber(dashboardPrefix + "Drive Duty", driveMotor.get());
        SmartDashboard.putNumber(dashboardPrefix + "Steer Duty", turningMotor.get());
    }

    public void stop() {
        turningPidController.reset();
        driveMotor.set(0.0);
        turningMotor.set(0.0);
        lastCommand = null;
        SmartDashboard.putNumber(dashboardPrefix + "Target Degrees", Double.NaN);
        SmartDashboard.putNumber(dashboardPrefix + "Drive Duty", 0.0);
        SmartDashboard.putNumber(dashboardPrefix + "Steer Duty", 0.0);
    }

    void publishState() {
        if (lastCommand == null) {
            SmartDashboard.putString(dashboardPrefix + "State", "Stopped");
            return;
        }
        double speed = Math.round(lastCommand.speedMetersPerSecond * 100) / 100.0;
        double degrees = Math.round(lastCommand.angle.getDegrees() * 10) / 10.0;
        SmartDashboard.putString(dashboardPrefix + "State", speed + " m/s, " + degrees + " deg");
    }
}
