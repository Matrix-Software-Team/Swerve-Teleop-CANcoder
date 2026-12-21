package frc.robot;

import static org.junit.jupiter.api.Assertions.*;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.core.CoreCANcoder;
import com.ctre.phoenix6.signals.MagnetHealthValue;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimDeviceSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ModuleConstants;
import frc.robot.subsystems.SwerveSubsystem;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.Test;

/** Desktop HAL regression. Check the requested motor duties, not physical wheel motion. */
class SwerveSafetyTest {
    private final SparkMax[] drives = new SparkMax[4];
    private final SparkMax[] steers = new SparkMax[4];

    // Inspect the actual controllers without adding public motor access to robot code.
    private static Object read(Object owner, String name) throws ReflectiveOperationException {
        var field = owner.getClass().getDeclaredField(name);
        field.setAccessible(true);
        return field.get(owner);
    }

    private void tick() throws InterruptedException {
        DriverStationSim.notifyNewData();
        CommandScheduler.getInstance().run();
        for (int i = 0; i < 4; i++) {
            assertTrue(Math.abs(drives[i].get()) <= ModuleConstants.kMaxDuty + 1e-9);
            assertTrue(Math.abs(steers[i].get()) <= ModuleConstants.kMaxDuty + 1e-9);
        }
        Thread.sleep(20); // Allow native Phoenix and REV simulation frames to arrive.
    }

    private void stopped() {
        for (int i = 0; i < 4; i++) {
            assertEquals(0.0, drives[i].get(), 1e-9, "drive " + i);
            assertEquals(0.0, steers[i].get(), 1e-9, "steer " + i);
        }
    }

    private void expectStopped() throws InterruptedException {
        for (int i = 0; i < 6; i++) {
            tick();
            stopped();
        }
    }

    private void await(BooleanSupplier condition, String message) throws InterruptedException {
        for (int i = 0; i < 100; i++) {
            tick();
            if (condition.getAsBoolean()) return;
        }
        fail(message);
    }

    @Test
    void checkModesAndSensorRecovery() throws Exception {
        assertTrue(HAL.initialize(500, 0));
        assertTrue(RobotBase.isSimulation());
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(false);
        DriverStationSim.setJoystickAxisCount(0, 6);
        DriverStationSim.setJoystickButtonCount(0, 12);
        DriverStationSim.setJoystickButton(0, 1, true); // Robot-relative
        DriverStationSim.setJoystickAxis(0, 1, -0.5);
        DriverStationSim.notifyNewData();
        var robot = new RobotContainer();
        var swerve = (SwerveSubsystem) read(robot, "swerveSubsystem");
        String[] corners = {"frontLeft", "frontRight", "backLeft", "backRight"};
        for (int i = 0; i < corners.length; i++) {
            Object module = read(swerve, corners[i]);
            drives[i] = (SparkMax) read(module, "driveMotor");
            steers[i] = (SparkMax) read(module, "turningMotor");
        }
        var encoder = new CoreCANcoder(DriveConstants.kFrontLeftCANcoderId, CANBus.roboRIO());
        var sim = encoder.getSimState();
        try {
            await(swerve::modulesSynchronized, "No disabled startup sync");
            await(swerve::isGyroReady, "navX did not finish initialization");
            var yaw = new SimDeviceSim("navX-Sensor", 4).getDouble("Yaw");
            assertNotNull(yaw);
            yaw.set(-30);
            await(() -> Math.abs(swerve.getHeading() - 30) < 0.1, "Left turn should be positive");
            yaw.set(0);
            await(() -> Math.abs(swerve.getHeading()) < 0.1, "Heading did not return to zero");
            expectStopped();
            DriverStationSim.setAutonomous(true);
            DriverStationSim.setEnabled(true);
            expectStopped();
            DriverStationSim.setAutonomous(false);
            DriverStationSim.setTest(true);
            expectStopped();
            DriverStationSim.setTest(false);
            expectStopped(); // Entering teleop with a stick already held.
            DriverStationSim.setJoystickAxis(0, 1, 0);
            expectStopped();
            // Fixed simulated wheels at zero degrees. A sideways request should
            // turn all four modules but cosine compensation should suppress drive.
            DriverStationSim.setJoystickAxis(0, 0, 0.5);
            await(() -> Math.abs(steers[0].get()) > 0.01, "No steering output");
            for (int i = 0; i < 4; i++) {
                assertEquals(0, drives[i].get(), 1e-6);
                assertTrue(Math.abs(steers[i].get()) > 0.01);
            }
            DriverStationSim.setJoystickAxis(0, 0, 0);
            await(() -> Math.abs(steers[0].get()) < 1e-9, "Steering failed to stop");
            DriverStationSim.setJoystickAxis(0, 1, -0.5);
            await(() -> drives[0].get() > 0.01, "Neutral should arm teleop");
            for (var drive : drives) assertTrue(drive.get() > 0);

            DriverStationSim.setJoystickAxisCount(0, 0);
            expectStopped();
            DriverStationSim.setJoystickAxisCount(0, 6);
            DriverStationSim.setJoystickAxis(0, 1, -0.5);
            expectStopped();
            DriverStationSim.setJoystickAxis(0, 1, 0);
            expectStopped();
            DriverStationSim.setJoystickAxis(0, 1, -0.5);
            await(() -> drives[0].get() > 0.01, "No drive after joystick recovery");
            assertTrue(sim.setMagnetHealth(MagnetHealthValue.Magnet_Red).isOK());
            await(() -> !swerve.modulesSynchronized(), "Bad magnet did not disarm");
            stopped();
            assertFalse(SmartDashboard.getBoolean("Swerve/Ready", true));
            assertTrue(sim.setMagnetHealth(MagnetHealthValue.Magnet_Green).isOK());
            await(() -> SmartDashboard.getBoolean("Swerve/CANcoder "
                    + DriveConstants.kFrontLeftCANcoderId + "/Valid", false), "No magnet recovery");
            expectStopped();
            assertFalse(swerve.modulesSynchronized());
            DriverStationSim.setEnabled(false);
            await(swerve::modulesSynchronized, "No disabled recovery");
            DriverStationSim.setJoystickAxis(0, 1, 0);
            DriverStationSim.setEnabled(true);
            expectStopped();
            DriverStationSim.setJoystickAxis(0, 1, -0.5);
            await(() -> drives[0].get() > 0.01, "No drive after disabled recovery");
            assertTrue(sim.setRawPosition(0.25).isOK());
            await(() -> !swerve.modulesSynchronized(), "90 degree disagreement did not disarm");
            stopped();
        } finally {
            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();
            CommandScheduler.getInstance().cancelAll();
            swerve.stopModules();
            sim.setRawPosition(0);
            sim.setMagnetHealth(MagnetHealthValue.Magnet_Green);
        }
    }

    @Test
    void angleOptimizationPreservesDirectionAndReducesSidewaysDrive() {
        var state = new SwerveModuleState(0.5, Rotation2d.fromDegrees(150));
        var forward = new Rotation2d();
        state.optimize(forward);
        assertEquals(-30, state.angle.getDegrees(), 1e-6);
        state.cosineScale(forward);
        assertEquals(-0.5 * Math.cos(Math.toRadians(30)), state.speedMetersPerSecond, 1e-6);
    }
}
