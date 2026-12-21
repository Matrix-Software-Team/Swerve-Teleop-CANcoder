package frc.robot.subsystems;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ModuleConstants;
import frc.robot.Constants.PathPlannerConstants;

public class SwerveSubsystem extends SubsystemBase {
    private final SwerveModule frontLeft = new SwerveModule(
            DriveConstants.kFrontLeftDriveMotorCanId,
            DriveConstants.kFrontLeftTurningMotorCanId,
            DriveConstants.kFrontLeftDriveMotorInverted,
            DriveConstants.kFrontLeftTurningMotorInverted,
            DriveConstants.kFrontLeftCANcoderId);

    private final SwerveModule frontRight = new SwerveModule(
            DriveConstants.kFrontRightDriveMotorCanId,
            DriveConstants.kFrontRightTurningMotorCanId,
            DriveConstants.kFrontRightDriveMotorInverted,
            DriveConstants.kFrontRightTurningMotorInverted,
            DriveConstants.kFrontRightCANcoderId);

    private final SwerveModule backLeft = new SwerveModule(
            DriveConstants.kBackLeftDriveMotorCanId,
            DriveConstants.kBackLeftTurningMotorCanId,
            DriveConstants.kBackLeftDriveMotorInverted,
            DriveConstants.kBackLeftTurningMotorInverted,
            DriveConstants.kBackLeftCANcoderId);

    private final SwerveModule backRight = new SwerveModule(
            DriveConstants.kBackRightDriveMotorCanId,
            DriveConstants.kBackRightTurningMotorCanId,
            DriveConstants.kBackRightDriveMotorInverted,
            DriveConstants.kBackRightTurningMotorInverted,
            DriveConstants.kBackRightCANcoderId);

    private final AHRS gyro = new AHRS(NavXComType.kMXP_SPI);
    private Rotation2d gyroOffset = new Rotation2d();
    private Rotation2d heading = new Rotation2d();
    private boolean gyroInitialized;
    private boolean gyroReady;
    private boolean odometryTracking;
    private int telemetryCycle;
    private final SwerveDriveOdometry odometry = new SwerveDriveOdometry(
            DriveConstants.kDriveKinematics, getRotation2d(), getModulePositions());
    private final RobotConfig pathPlannerConfig;

    public SwerveSubsystem() {
        pathPlannerConfig = createPathPlannerConfig();

        SmartDashboard.putBoolean("Swerve/Commissioning", ModuleConstants.kCommissioningMode);

        AutoBuilder.configure(
                this::getPose,
                this::resetPose,
                this::getRobotRelativeSpeeds,
                (robotRelativeSpeeds, feedforwards) -> driveRobotRelative(robotRelativeSpeeds),
                new PPHolonomicDriveController(
                        new PIDConstants(
                                PathPlannerConstants.kTranslationP,
                                PathPlannerConstants.kTranslationI,
                                PathPlannerConstants.kTranslationD),
                        new PIDConstants(
                                PathPlannerConstants.kRotationP,
                                PathPlannerConstants.kRotationI,
                                PathPlannerConstants.kRotationD)),
                pathPlannerConfig,
                () -> DriverStation.getAlliance()
                        .map(alliance -> alliance == DriverStation.Alliance.Red)
                        .orElse(false),
                this);
    }

    public void zeroHeading() {
        if (gyroReady) {
            // Set a software offset synchronously. Never reset the gyro on a timer.
            gyroOffset = gyroOffset.plus(heading);
            heading = new Rotation2d();
            resetPose(new Pose2d(getPose().getTranslation(), heading));
        }
    }

    private void sampleGyro(boolean disabled) {
        // Studica getRotation2d() converts clockwise-positive yaw to WPILib CCW.
        Rotation2d raw = gyro.getRotation2d();
        if (!gyro.isConnected() || gyro.isCalibrating() || !Double.isFinite(raw.getRadians())) {
            gyroReady = false;
            return;
        }
        if (disabled && !gyroInitialized) {
            gyroOffset = raw;
            gyroInitialized = true;
        }
        // After a gyro fault require disabled before allowing field commands again.
        gyroReady = gyroInitialized && (disabled || gyroReady);
        if (gyroReady) {
            heading = raw.minus(gyroOffset);
        }
    }

    public boolean isGyroReady() {
        return gyroReady;
    }

    public double getHeading() {
        return heading.getDegrees();
    }

    public Rotation2d getRotation2d() {
        return heading;
    }

    public Pose2d getPose() {
        return odometry.getPoseMeters();
    }

    public void resetPose(Pose2d pose) {
        odometry.resetPosition(getRotation2d(), getModulePositions(), pose);
    }

    public ChassisSpeeds getRobotRelativeSpeeds() {
        return DriveConstants.kDriveKinematics.toChassisSpeeds(
                frontLeft.getState(),
                frontRight.getState(),
                backLeft.getState(),
                backRight.getState());
    }

    public void driveRobotRelative(ChassisSpeeds robotRelativeSpeeds) {
        if (!DriverStation.isAutonomousEnabled() || !gyroReady) {
            stopModules();
            return;
        }
        SwerveModuleState[] moduleStates =
                DriveConstants.kDriveKinematics.toSwerveModuleStates(robotRelativeSpeeds);
        setModuleStates(moduleStates);
    }

    public SwerveModulePosition[] getModulePositions() {
        return new SwerveModulePosition[] {
            frontLeft.getPosition(),
            frontRight.getPosition(),
            backLeft.getPosition(),
            backRight.getPosition()
        };
    }

    @Override
    public void periodic() {
        boolean robotDisabled = DriverStation.isDisabled();
        sampleGyro(robotDisabled);
        frontLeft.updateCANcoder(robotDisabled);
        frontRight.updateCANcoder(robotDisabled);
        backLeft.updateCANcoder(robotDisabled);
        backRight.updateCANcoder(robotDisabled);

        boolean swerveReady = modulesSynchronized();
        SmartDashboard.putBoolean("Swerve/Ready", swerveReady);
        SmartDashboard.putBoolean("Swerve/Gyro Ready", gyroReady);
        if (!swerveReady || robotDisabled || DriverStation.isTest()
                || (DriverStation.isAutonomous() && !gyroReady)) {
            stopModules();
        }
        if (swerveReady && gyroReady) {
            if (!odometryTracking) {
                // Do not integrate wheel movement across a gap in valid samples.
                resetPose(getPose());
            }
            odometry.update(getRotation2d(), getModulePositions());
        }
        odometryTracking = swerveReady && gyroReady;
        SmartDashboard.putNumber("Robot Heading", getHeading());
        SmartDashboard.putNumber("Swerve/Pose X m", getPose().getX());
        SmartDashboard.putNumber("Swerve/Pose Y m", getPose().getY());
        // Keep the original human-readable dashboard fields at 5 Hz.
        if (++telemetryCycle == 10) {
            telemetryCycle = 0;
            double x = Math.round(getPose().getX() * 100) / 100.0;
            double y = Math.round(getPose().getY() * 100) / 100.0;
            SmartDashboard.putString("Robot Location", "X " + x + " m, Y " + y + " m");
            frontLeft.publishState();
            frontRight.publishState();
            backLeft.publishState();
            backRight.publishState();
        }
    }

    public void stopModules() {
        frontLeft.stop();
        frontRight.stop();
        backLeft.stop();
        backRight.stop();
    }

    public boolean modulesSynchronized() {
        return frontLeft.isTurningEncoderSynchronized()
                && frontRight.isTurningEncoderSynchronized()
                && backLeft.isTurningEncoderSynchronized()
                && backRight.isTurningEncoderSynchronized();
    }

    public void setModuleStates(SwerveModuleState[] desiredStates) {
        if (!modulesSynchronized() || (!DriverStation.isTeleopEnabled()
                && !(DriverStation.isAutonomousEnabled() && gyroReady))
                || desiredStates == null || desiredStates.length != 4) {
            stopModules();
            return;
        }
        for (SwerveModuleState state : desiredStates) {
            if (state == null || state.angle == null || !Double.isFinite(state.angle.getRadians())
                    || !Double.isFinite(state.speedMetersPerSecond)) {
                stopModules();
                return;
            }
        }

        SwerveDriveKinematics.desaturateWheelSpeeds(
                desiredStates, DriveConstants.kPhysicalMaxSpeedMetersPerSecond * ModuleConstants.kMaxDuty);
        frontLeft.setDesiredState(desiredStates[0]);
        frontRight.setDesiredState(desiredStates[1]);
        backLeft.setDesiredState(desiredStates[2]);
        backRight.setDesiredState(desiredStates[3]);
    }

    private RobotConfig createPathPlannerConfig() {
        try {
            return RobotConfig.fromGUISettings();
        } catch (Exception e) {
            DriverStation.reportWarning(
                    "PathPlanner GUI settings missing, using fallback robot config", false);

            ModuleConfig moduleConfig = new ModuleConfig(
                    ModuleConstants.kWheelDiameterMeters / 2.0,
                    DriveConstants.kPhysicalMaxSpeedMetersPerSecond,
                    PathPlannerConstants.kWheelCOF,
                    PathPlannerConstants.kDriveMotorGearbox,
                    PathPlannerConstants.kDriveCurrentLimitAmps,
                    PathPlannerConstants.kDriveMotorsPerModule);

            return new RobotConfig(
                    PathPlannerConstants.kRobotMassKg,
                    PathPlannerConstants.kRobotMOI,
                    moduleConfig,
                    new edu.wpi.first.math.geometry.Translation2d(
                            DriveConstants.kWheelBase / 2.0,
                            DriveConstants.kTrackWidth / 2.0),
                    new edu.wpi.first.math.geometry.Translation2d(
                            DriveConstants.kWheelBase / 2.0,
                            -DriveConstants.kTrackWidth / 2.0),
                    new edu.wpi.first.math.geometry.Translation2d(
                            -DriveConstants.kWheelBase / 2.0,
                            DriveConstants.kTrackWidth / 2.0),
                    new edu.wpi.first.math.geometry.Translation2d(
                            -DriveConstants.kWheelBase / 2.0,
                            -DriveConstants.kTrackWidth / 2.0));
        }
    }
}
