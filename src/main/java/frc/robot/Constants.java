package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;

public final class Constants {
    private Constants() {
    }

    public static final class ModuleConstants {
        public static final int kMotorCurrentLimitAmps = 30;
        // First bench tests only. Limits duty cycle, not measured speed or current.
        public static final boolean kCommissioningMode = true;
        public static final double kMaxDuty = kCommissioningMode ? 0.10 : 1.0;
        public static final double kMaxAngleAgeSeconds = 0.10;
        // MagnetHealth defaults to 4 Hz on the roboRIO CAN bus.
        public static final double kMaxHealthAgeSeconds = 0.60;
        public static final double kMaxAngleMismatchRad = Math.toRadians(20);
        public static final double kSyncToleranceRad = Math.toRadians(3);
        public static final double kWheelDiameterMeters = Units.inchesToMeters(4.0);
        public static final double kDriveMotorGearRatio = 1.0 / 5.8462;
        public static final double kTurningMotorGearRatio = 1.0 / 18.0;

        public static final double kDriveEncoderRot2Meter =
                kDriveMotorGearRatio * Math.PI * kWheelDiameterMeters;
        public static final double kTurningEncoderRot2Rad =
                kTurningMotorGearRatio * 2.0 * Math.PI;
        public static final double kDriveEncoderRPM2MeterPerSec =
                kDriveEncoderRot2Meter / 60.0;
        public static final double kTurningEncoderRPM2RadPerSec =
                kTurningEncoderRot2Rad / 60.0;

        public static final double kPTurning = 0.5;
        public static final double kITurning = 0.0;
        public static final double kDTurning = 0.0;
    }

    public static final class DriveConstants {
        public static final double kTrackWidth = Units.inchesToMeters(21.0);
        public static final double kWheelBase = Units.inchesToMeters(25.5);
        public static final double kDriveBaseRadius =
                Math.hypot(kWheelBase / 2.0, kTrackWidth / 2.0);

        public static final SwerveDriveKinematics kDriveKinematics =
                new SwerveDriveKinematics(
                        new Translation2d(kWheelBase / 2.0, kTrackWidth / 2.0),
                        new Translation2d(kWheelBase / 2.0, -kTrackWidth / 2.0),
                        new Translation2d(-kWheelBase / 2.0, kTrackWidth / 2.0),
                        new Translation2d(-kWheelBase / 2.0, -kTrackWidth / 2.0));

        // CAN IDs configured on the devices. CANcoders use the roboRIO CAN bus.
        public static final int kFrontLeftDriveMotorCanId = 8;
        public static final int kFrontLeftTurningMotorCanId = 7;
        public static final int kFrontLeftCANcoderId = 11;

        public static final int kFrontRightDriveMotorCanId = 6;
        public static final int kFrontRightTurningMotorCanId = 5;
        public static final int kFrontRightCANcoderId = 12;

        public static final int kBackLeftDriveMotorCanId = 2;
        public static final int kBackLeftTurningMotorCanId = 1;
        public static final int kBackLeftCANcoderId = 13;

        public static final int kBackRightDriveMotorCanId = 4;
        public static final int kBackRightTurningMotorCanId = 3;
        public static final int kBackRightCANcoderId = 14;

        public static final boolean kFrontLeftTurningMotorInverted = true;
        public static final boolean kFrontRightTurningMotorInverted = true;
        public static final boolean kBackLeftTurningMotorInverted = true;
        public static final boolean kBackRightTurningMotorInverted = true;

        public static final boolean kFrontLeftDriveMotorInverted = true;
        public static final boolean kFrontRightDriveMotorInverted = false;
        public static final boolean kBackLeftDriveMotorInverted = true;
        public static final boolean kBackRightDriveMotorInverted = false;

        public static final double kPhysicalMaxSpeedMetersPerSecond = 5.0;
        public static final double kPhysicalMaxAngularSpeedRadiansPerSecond = 4.0 * Math.PI;

        public static final double kTeleDriveMaxSpeedMetersPerSecond =
                kPhysicalMaxSpeedMetersPerSecond / 4.0;
        public static final double kTeleDriveMaxAngularSpeedRadiansPerSecond =
                kPhysicalMaxAngularSpeedRadiansPerSecond / 4.0;
        public static final double kTeleDriveMaxAccelerationUnitsPerSecond = 3.0;
        public static final double kTeleDriveMaxAngularAccelerationUnitsPerSecond = 3.0;
    }

    public static final class PathPlannerConstants {
        public static final double kRobotMassKg = 50.0;
        public static final double kRobotMOI = 3.0;
        public static final double kWheelCOF = 1.0;
        public static final double kDriveCurrentLimitAmps = ModuleConstants.kMotorCurrentLimitAmps;
        public static final int kDriveMotorsPerModule = 1;
        public static final DCMotor kDriveMotorGearbox = DCMotor.getNEO(kDriveMotorsPerModule)
                .withReduction(1.0 / ModuleConstants.kDriveMotorGearRatio);

        public static final double kTranslationP = 5.0;
        public static final double kTranslationI = 0.0;
        public static final double kTranslationD = 0.0;
        public static final double kRotationP = 5.0;
        public static final double kRotationI = 0.0;
        public static final double kRotationD = 0.0;
    }

    public static final class OIConstants {
        public static final int kDriverControllerPort = 0;
        public static final double kDeadband = 0.05;
    }
}
