// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.thrifty.nova.*;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig;
import com.thrifty.core.MotorConfigBatch;
import com.thrifty.core.MotorControl;
import com.thrifty.core.Motor.AbsoluteEncoderType;
import com.thrifty.core.Motor.Direction;
import com.thrifty.core.Motor.FeedbackSensorType;
import com.thrifty.core.Motor.MotorType;
import com.thrifty.core.Motor.Slot;

import static com.thrifty.core.CANDeviceConfig.factoryReset;
import static com.thrifty.core.MotorConfig.*;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
// import org.wpilib.math.kinematics.SwerveModuleState;
import org.wpilib.hardware.rotation.AnalogEncoder;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import frc.robot.generated.SwerveConstants;
import frc.robot.generated.SwerveConstants.ModuleConstants;

public class SwerveModule {
    private static final NetworkTable TABLE = NetworkTableInstance.getDefault().getTable("SmartDashboard");

    // Motors
    private final Nova m_driveMotor;
    private final Nova m_azimuthMotor;

    // Encoder (only used for Thrifty absolute encoder)
    private final AnalogEncoder m_thriftyEncoder;

    // Encoder configuration
    private final double m_encoderTicksPerRevolution;
    private double m_encoderOffsetTicks; // Used only for Thrifty encoder (RoboRIO reading), Nova just stores for
                                         // persistence
    private final String m_moduleName;

    // Per-module inversion configuration
    private final boolean m_driveInverted;
    private final boolean m_azimuthInverted;
    private final boolean m_azimuthEncoderInverted;

    // PID controller for Thrifty encoder (RIO-side control)
    private PIDController m_turningPID = new PIDController(0.2, 0.0, 0.0);

    private Rotation2d m_desiredAngle = new Rotation2d();

    // (removed unused m_hasCheckedSavedOffset flag)

    // Drive motor conversion factors

    private static final int NEO_ENCODER_TICKS_PER_REV = 42;

    private static final double DRIVE_TICKS_TO_METERS = (SwerveConstants.WHEEL_DIAMETER_METERS * Math.PI)
            / (NEO_ENCODER_TICKS_PER_REV * SwerveConstants.DRIVE_GEAR_RATIO);

    public SwerveModule(int busId, int driveMotorId, int azimuthMotorId, int encoderPort,
            double encoderTicksPerRevolution, double constantsOffset, String moduleName,
            boolean driveInverted, boolean azimuthInverted, boolean azimuthEncoderInverted) {

        m_moduleName = moduleName;
        m_encoderTicksPerRevolution = encoderTicksPerRevolution;
        m_driveInverted = driveInverted;
        m_azimuthInverted = azimuthInverted;
        m_azimuthEncoderInverted = azimuthEncoderInverted;

        // Initialize motors
        m_driveMotor = new Nova(busId, driveMotorId, MotorType.NEO);
        m_azimuthMotor = new Nova(busId, azimuthMotorId, MotorType.NEO);
        // Set full range and expected zero so ticks map 1:1 with the configured encoder
        m_thriftyEncoder = new AnalogEncoder(encoderPort, m_encoderTicksPerRevolution, 0.0);

        configureDriveMotor();
        configureAzimuthMotor(constantsOffset);
        // initializeOffset(encoderOffsetTicks);

        // Configure turning PID for continuous input (-180 to 180 degrees)
        m_turningPID.enableContinuousInput(-Math.PI, Math.PI);

        System.out.println(m_moduleName + " module initialized successfully");
    }

    /**
     * Configure the drive motor with PID and feedforward
     */
    private void configureDriveMotor() {
        // m_driveMotor.factoryReset();

        // Configure drive PID and feedforward
        // PID tuned for rotation units instead of ticks (scaled up by
        // NEO_ENCODER_TICKS_PER_REV = 42)

        // Set feedforward based on mechanism characteristics:
        // FF = 1.0 / maxRevPerSec (for velocity control in rotations/sec)
        double estimatedMaxMps = SwerveConstants.TOP_SPEED_METERS_PER_SEC;
        double maxRevPerSec = estimatedMaxMps
                / (SwerveConstants.WHEEL_DIAMETER_METERS * Math.PI / SwerveConstants.DRIVE_GEAR_RATIO);

        m_driveMotor.configure(factoryReset());

        m_driveMotor.configure(
                // factoryReset(),
                brakeMode(true),
                pid0(0.00042, 0.0, 0, 0.003, 0, 0),
                useSlot(Slot.SLOT0),
                direction(Direction.fromInverted(m_driveInverted)));
    }

    /**
     * Configure the azimuth motor based on encoder type
     * 
     * @param constantsOffset Takes in the offset of the encoder in rotations
     */
    private void configureAzimuthMotor(double constantsOffset) {

        m_azimuthMotor.configure(factoryReset());

        // Create a config batch
        MotorConfigBatch configs = new MotorConfigBatch(
                // factoryReset(),
                useSlot(Slot.SLOT0),
                absWrapping(true),
                absoluteDirection(Direction.fromInverted(m_azimuthEncoderInverted)),
                brakeMode(true));

        switch (ModuleConstants.ENCODER_SELECTED) {
            case REDUX_ENCODER:
                // Set REDUX encoder and appropriate PID values
                configs.add(
                        feedbackSensor(FeedbackSensorType.ABS),
                        absoluteEncoderType(AbsoluteEncoderType.REDUX_ENCODER),
                        pid0(0.0336, 0, 0.00042, 0, 0, 0));

                break;

            case SRX_MAG_ENCODER:
                // Set SRX_MAG encoder and appropriate PID values
                configs.add(
                        feedbackSensor(FeedbackSensorType.ABS),
                        absoluteEncoderType(AbsoluteEncoderType.SRX_MAG_ENCODER),
                        pid0(0.0336, 0, 0.00126, 0, 0, 0));
                break;

            case REV_ENCODER:
                //
                configs.add(
                        feedbackSensor(FeedbackSensorType.ABS),
                        absoluteEncoderType(AbsoluteEncoderType.REV_ENCODER),
                        pid0(0.0336, 0, 0.00126, 0, 0, 0));

                break;

            case THRIFTY_ABSOLUTE_ENCODER:
                // No motor controller configuration needed - using RIO PID
                break;

            case THRIFTY_10PIN_ENCODER:
                configs.add(
                        feedbackSensor(FeedbackSensorType.ABS),
                        absoluteEncoderType(AbsoluteEncoderType.THRIFTY_10_PIN_ENCODER),
                        // Last arg is allowable error (rotations); keep it at the azimuth deadband
                        pid0(4, 0, 0.0001, 0, 0, SwerveConstants.AZIMUTH_DEADBAND_DEG / 360.0));

                break;

            default:
                System.err.println("Unknown encoder type for " + m_moduleName);
                break;
        }

        // Handle Offset

        // For controller-handled encoders (Redux/SRX/REV), invert motor direction.
        if (ModuleConstants.ENCODER_SELECTED != SwerveConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER) {
            configs.add(direction(Direction.fromInverted(m_azimuthInverted)));
        }

        if (ModuleConstants.ENCODER_SELECTED == SwerveConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER) {
            // Thrifty encoder: Use constants for initial setup, will check saved values
            // later in periodic
            m_encoderOffsetTicks = constantsOffset;
            System.out.println(m_moduleName + " Thrifty encoder initialized with constants: " +
                    ticksToDegrees(constantsOffset) + " degrees");
        } else {
            // Redux/SRX/REV: Set constants to Nova if provided, otherwise Nova will use
            // whatever is saved
            configs.add(absOffset(constantsOffset));
            System.out.println(m_moduleName + " Nova encoder set to constants: " +
                    rotationsToDegrees(constantsOffset) + " degrees");

            // Nova handles offset automatically, Java doesn't need to track it
            m_encoderOffsetTicks = 0;
        }

        m_azimuthMotor.configureMotor(configs);
    }

    /**
     * Get raw encoder reading in ticks
     * 
     */
    @Deprecated
    private double getRawEncoderTicks() {
        double raw;
        if (ModuleConstants.ENCODER_SELECTED == SwerveConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER) {
            raw = m_thriftyEncoder.get();
        } else {
            raw = m_azimuthMotor.status().getAbsPosition() / m_encoderTicksPerRevolution;
        }
        // For THRIFTY_ABSOLUTE_ENCODER, use azimuthInverted to invert
        // sensor phase when required; otherwise, motor controller manages this.
        if (ModuleConstants.ENCODER_SELECTED == SwerveConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER
                && m_azimuthInverted) {
            return -raw;
        }
        return raw;
    }

    /**
     * Get current encoder position in rotations, accounting for offset
     */
    public double getEncoderPosition() {
        if (ModuleConstants.ENCODER_SELECTED == SwerveConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER) {
            double raw = m_thriftyEncoder.get();

            // For THRIFTY_ABSOLUTE_ENCODER, use azimuthInverted to invert
            // sensor phase when required; otherwise, motor controller manages this.
            if (m_azimuthInverted) {
                raw = -raw;
            }
            // Thrifty encoder: motor controller doesn't apply offset, so we do it in
            // software
            double adjustedTicks = raw - m_encoderOffsetTicks;
            return ticksToRotations(adjustedTicks);
        } else {
            return m_azimuthMotor.status().getAbsPosition();
        }
    }

    /**
     * Get current swerve module state
     */
    public SwerveModuleVelocity getSwerveState() {
        double velocityRevPerSec = m_driveMotor.status().getIntVelocity();
        double velocityMPS = velocityRevPerSec * (SwerveConstants.WHEEL_DIAMETER_METERS * Math.PI)
                / SwerveConstants.DRIVE_GEAR_RATIO;
        return new SwerveModuleVelocity(velocityMPS, Rotation2d.fromRotations(getEncoderPosition()));
    }

    /**
     * Get current swerve module position
     */
    public SwerveModulePosition getSwervePosition() {
        double positionRotations = m_driveMotor.status().getIntPosition();
        double positionMeters = positionRotations * (SwerveConstants.WHEEL_DIAMETER_METERS * Math.PI)
                / SwerveConstants.DRIVE_GEAR_RATIO;
        return new SwerveModulePosition(positionMeters, Rotation2d.fromRotations(getEncoderPosition()));
    }

    /**
     * Set the desired state for this swerve module
     */
    public void setDesiredState(SwerveModuleVelocity desiredState) {
        // Skip optimization and hold position when not actually moving
        if (Math.abs(desiredState.velocity) < 0.01) {
            m_driveMotor.setThrottle(0);
            return;
        }

        // desiredState = desiredState.optimize(currentAngle);
        desiredState = optimize(desiredState);

        double targetRevPerSec = desiredState.velocity / (SwerveConstants.WHEEL_DIAMETER_METERS * Math.PI)
                * SwerveConstants.DRIVE_GEAR_RATIO;
        m_driveMotor.control(MotorControl.voltageVelocity(targetRevPerSec));

        m_desiredAngle = desiredState.angle;
        setAzimuthPosition(desiredState.angle.getRotations());
    }

    private SwerveModuleVelocity optimize(SwerveModuleVelocity desiredState) {
        // Both angles into [0, 1) so the difference below is well defined. The current
        // angle can be negative on the Thrifty encoder, which subtracts its offset in
        // software, so it needs wrapping too.
        double currAz = wrapToOne(getEncoderPosition());
        double desiredAz = wrapToOne(desiredState.angle.getRotations());

        // Shortest signed path from desired to current, in [-0.5, 0.5).
        double error = wrapToOne(currAz - desiredAz);
        if (error > 0.5) {
            error -= 1.0;
        }

        double velocity = desiredState.velocity;

        // More than a quarter turn away: aim the module the opposite way and drive in
        // reverse instead, which is never more than a quarter turn of travel.
        if (Math.abs(error) > 0.25) {
            desiredAz = wrapToOne(desiredAz + 0.5);
            velocity = -velocity;
        }

        if (desiredAz > 0.5) {
            desiredAz -= 1;
        }

        return new SwerveModuleVelocity(velocity, Rotation2d.fromRotations(desiredAz));
    }

    /**
     * Wraps rotations into the range [0, 1).
     *
     * Examples:
     * 1.2 -> 0.2
     * -0.1 -> 0.9
     * 1.0 -> 0.0
     */
    private static double wrapToOne(double rotations) {
        rotations %= 1.0;

        if (rotations < 0.0) {
            rotations += 1.0;
        }

        return rotations;
    }

    /**
     * Point the module at an angle without driving. setDesiredState ignores
     * anything under the velocity deadband, so formations like X need this.
     */
    public void setAzimuthOnly(Rotation2d angle) {
        m_driveMotor.setThrottle(0);
        m_desiredAngle = angle;
        setAzimuthPosition(wrapToOne(angle.getRotations()));
    }

    /**
     * Set azimuth motor to target angle in rotations
     */
    private void setAzimuthPosition(double targetRotations) {
        m_azimuthMotor.control(MotorControl.voltagePosition(targetRotations));
    }

    /**
     * Set current position as the new zero offset
     */
    public void setZeroOffset() {
        double currentRawTicks = getRawEncoderTicks();

        if (ModuleConstants.ENCODER_SELECTED == SwerveConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER) {
            // Thrifty encoder: Read through RoboRIO AnalogEncoder, not Nova
            // Java does "position = raw - offset"
            // To make current position = 0: 0 = raw - offset, so offset = raw
            m_encoderOffsetTicks = currentRawTicks;

            // Save to Nova for persistence, but Nova doesn't use it for Thrifty encoder
            // control
            // (This is just for storing the value between code deploys)
            // setAbsOffset expects ticks (as int)
            m_azimuthMotor.configure(absOffset((int) currentRawTicks));

            System.out.println(m_moduleName + " Thrifty encoder zeroed. Java offset: " + currentRawTicks +
                    " ticks (" + ticksToDegrees(currentRawTicks) + " degrees)");
        } else {
            // Redux/SRX/REV: Nova automatically applies offset to readings
            // Nova does "position = raw + offset"
            // To make current position = 0: 0 = raw + offset, so offset = -raw
            // setAbsOffset expects ticks (as int)
            int newOffset = -(int) currentRawTicks;
            m_azimuthMotor.configure(absOffset(newOffset));

            System.out.println(m_moduleName + " Nova encoder zeroed. Raw: " + (int) currentRawTicks +
                    " ticks, Nova offset: " + newOffset + " ticks");
        }

        // Verify the zero worked by checking position
        System.out.println(m_moduleName + " Position after zero: " +
                Math.toDegrees(getEncoderPosition()) + " degrees");
    }

    /**
     * Stop both motors
     */
    public void stop() {
        m_driveMotor.setThrottle(0.0);
        m_azimuthMotor.setThrottle(0.0);
    }

    /**
     * Update SmartDashboard with module information and handle zero button
     */
    public void updateSmartDashboard() {
        // Display encoder values
        TABLE.getEntry(m_moduleName + " Raw Encoder (ticks)").setDouble(getRawEncoderTicks());
        TABLE.getEntry(m_moduleName + " Position (deg)").setDouble((getEncoderPosition() * 360));
        TABLE.getEntry(m_moduleName + " Position (rotations)").setDouble(getEncoderPosition());
        TABLE.getEntry(m_moduleName + " desired angle (rotations)").setDouble(m_desiredAngle.getRotations());

        // Display offset info based on encoder type
        if (ModuleConstants.ENCODER_SELECTED == SwerveConstants.EncoderType.THRIFTY_ABSOLUTE_ENCODER) {
            TABLE.getEntry(m_moduleName + " Java Offset (ticks)").setDouble(m_encoderOffsetTicks);
            TABLE.getEntry(m_moduleName + " Java Offset (deg)").setDouble(ticksToDegrees(m_encoderOffsetTicks));
        }

        // Raw encoder readings from Nova (in rotations, 0-1 range)
        TABLE.getEntry(m_moduleName + " Raw getPositionAbs (rotations)")
                .setDouble(m_azimuthMotor.status().getAbsPosition());
        TABLE.getEntry(m_moduleName + " Raw getPosition (rotations)")
                .setDouble(m_azimuthMotor.status().getIntPosition());
        // TABLE.getEntry(m_moduleName + " Raw getPositionInternal
        // (rotations)").setDouble(m_azimuthMotor.status().getIntPosition());
        // TABLE.getEntry(m_moduleName + " Raw as Ticks
        // (x4096)").setDouble(m_azimuthMotor.status().getAbsPosition() *
        // m_encoderTicksPerRevolution);

        // Display drive motor info
        TABLE.getEntry(m_moduleName + " Drive Velocity").setDouble(getSwerveState().velocity);
        TABLE.getEntry(m_moduleName + " Drive Position").setDouble(getSwervePosition().distance);
    }

    // Utility methods for unit conversions
    private double ticksToRadians(double ticks) {
        return (ticks / m_encoderTicksPerRevolution) * (2 * Math.PI);
    }

    private double ticksToDegrees(double ticks) {
        return (ticks / m_encoderTicksPerRevolution) * 360.0;
    }

    private double ticksToRotations(double ticks) {
        return (ticks / m_encoderTicksPerRevolution);
    }

    private double rotationsToDegrees(double rotations) {
        return rotations * 360;
    }
}