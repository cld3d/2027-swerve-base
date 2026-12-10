// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveDriveOdometry;
import org.wpilib.math.kinematics.SwerveModulePosition;
// import org.wpilib.math.kinematics.SwerveModuleState;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;

import frc.robot.generated.SwerveConstants;
import frc.robot.generated.SwerveConstants.ModuleConstants;

import java.util.function.Supplier;
import org.wpilib.command2.SubsystemBase;

/** Represents a swerve drive style drivetrain. */
public class Drivetrain extends SubsystemBase {
    private static final NetworkTable TABLE = NetworkTableInstance.getDefault().getTable("SmartDashboard");

    public static final double kMaxAngularSpeed = Math.PI; // 1/2 rotation per second

    private final SwerveModule m_frontLeft = new SwerveModule(
            ModuleConstants.FRONT_LEFT_SWERVE_BUS_ID,
            ModuleConstants.FRONT_LEFT_DRIVE_MOTOR_ID,
            ModuleConstants.FRONT_LEFT_AZIMUTH_MOTOR_ID,
            ModuleConstants.FRONT_LEFT_ENCODER_PORT,
            ModuleConstants.ENCODER_TICKS_PER_ROTATION,
            ModuleConstants.FRONT_LEFT_ENCODER_OFFSET,
            "Front Left",
            ModuleConstants.FRONT_LEFT_DRIVE_MOTOR_INVERTED,
            ModuleConstants.FRONT_LEFT_AZIMUTH_MOTOR_INVERTED,
            ModuleConstants.FRONT_LEFT_AZIMUTH_ENCODER_INVERTED);

    private final SwerveModule m_frontRight = new SwerveModule(
            ModuleConstants.FRONT_RIGHT_SWERVE_BUS_ID,
            ModuleConstants.FRONT_RIGHT_DRIVE_MOTOR_ID,
            ModuleConstants.FRONT_RIGHT_AZIMUTH_MOTOR_ID,
            ModuleConstants.FRONT_RIGHT_ENCODER_PORT,
            ModuleConstants.ENCODER_TICKS_PER_ROTATION,
            ModuleConstants.FRONT_RIGHT_ENCODER_OFFSET,
            "Front Right",
            ModuleConstants.FRONT_RIGHT_DRIVE_MOTOR_INVERTED,
            ModuleConstants.FRONT_RIGHT_AZIMUTH_MOTOR_INVERTED,
            ModuleConstants.FRONT_RIGHT_AZIMUTH_ENCODER_INVERTED);

    private final SwerveModule m_backLeft = new SwerveModule(
            ModuleConstants.BACK_LEFT_SWERVE_BUS_ID,
            ModuleConstants.BACK_LEFT_DRIVE_MOTOR_ID,
            ModuleConstants.BACK_LEFT_AZIMUTH_MOTOR_ID,
            ModuleConstants.BACK_LEFT_ENCODER_PORT,
            ModuleConstants.ENCODER_TICKS_PER_ROTATION,
            ModuleConstants.BACK_LEFT_ENCODER_OFFSET,
            "Back Left",
            ModuleConstants.BACK_LEFT_DRIVE_MOTOR_INVERTED,
            ModuleConstants.BACK_LEFT_AZIMUTH_MOTOR_INVERTED,
            ModuleConstants.BACK_LEFT_AZIMUTH_ENCODER_INVERTED);

    private final SwerveModule m_backRight = new SwerveModule(
            ModuleConstants.BACK_RIGHT_SWERVE_BUS_ID,
            ModuleConstants.BACK_RIGHT_DRIVE_MOTOR_ID,
            ModuleConstants.BACK_RIGHT_AZIMUTH_MOTOR_ID,
            ModuleConstants.BACK_RIGHT_ENCODER_PORT,
            ModuleConstants.ENCODER_TICKS_PER_ROTATION,
            ModuleConstants.BACK_RIGHT_ENCODER_OFFSET,
            "Back Right",
            ModuleConstants.BACK_RIGHT_DRIVE_MOTOR_INVERTED,
            ModuleConstants.BACK_RIGHT_AZIMUTH_MOTOR_INVERTED,
            ModuleConstants.BACK_RIGHT_AZIMUTH_ENCODER_INVERTED);

    private final Supplier<Rotation2d> m_gyroSupplier;

    private final SwerveDriveKinematics m_kinematics = new SwerveDriveKinematics(
            SwerveConstants.FRONT_LEFT_LOCATION, SwerveConstants.FRONT_RIGHT_LOCATION,
            SwerveConstants.BACK_LEFT_LOCATION, SwerveConstants.BACK_RIGHT_LOCATION);

    private final SwerveDriveOdometry m_odometry;

    /**
     * Constructs the Drivetrain with a supplier that returns the current robot
     * heading.
     *
     * @param gyroSupplier A lambda or method reference that returns current heading
     *                     as Rotation2d
     * @param initialPose  The initial pose of the robot
     */
    public Drivetrain(Supplier<Rotation2d> gyroSupplier, Pose2d initialPose) {
        this.m_gyroSupplier = gyroSupplier;

        m_odometry = new SwerveDriveOdometry(
                m_kinematics,
                m_gyroSupplier.get(),
                new SwerveModulePosition[] {
                        m_frontLeft.getSwervePosition(),
                        m_frontRight.getSwervePosition(),
                        m_backLeft.getSwervePosition(),
                        m_backRight.getSwervePosition()
                },
                initialPose);
    }

    /**
     * Drives the robot using desired speeds and rotation.
     *
     * @param xSpeed        Speed in the X direction (forward).
     * @param ySpeed        Speed in the Y direction (sideways).
     * @param rot           Angular speed (radians/sec).
     * @param fieldRelative Whether movement should be relative to the field.
     * @param periodSeconds The loop period (dt).
     */
    public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative, double periodSeconds) {
        var chassisVelocities = new ChassisVelocities(xSpeed, ySpeed, rot);

        if (fieldRelative) {
            chassisVelocities = chassisVelocities.toRobotRelative(m_gyroSupplier.get());
        }

        driveRobotRelative(chassisVelocities, periodSeconds);
    }

    /** Applies a robot-relative velocity request in m/s and rad/s. */
    public void driveRobotRelative(ChassisVelocities chassisVelocities, double periodSeconds) {
        chassisVelocities = chassisVelocities.discretize(periodSeconds);
        // Prevent over-speed by scaling wheel speeds to the configured maximum
        var velocities = SwerveDriveKinematics.desaturateWheelVelocities(m_kinematics.toWheelVelocities(chassisVelocities), SwerveConstants.TOP_SPEED_METERS_PER_SEC);

        m_frontLeft.setDesiredState(velocities[0]);
        m_frontRight.setDesiredState(velocities[1]);
        m_backLeft.setDesiredState(velocities[2]);
        m_backRight.setDesiredState(velocities[3]);
    }

    /** Updates the field relative position of the robot. */
    public void updateOdometry() {
        m_odometry.update(
                m_gyroSupplier.get(),
                new SwerveModulePosition[] {
                        m_frontLeft.getSwervePosition(),
                        m_frontRight.getSwervePosition(),
                        m_backLeft.getSwervePosition(),
                        m_backRight.getSwervePosition()
                });
    }

    /**
     * Gets the current robot pose
     */
    public Pose2d getPose() {
        return m_odometry.getPose();
    }

    /**
     * Resets the odometry to a specific pose
     */
    public void resetOdometry(Pose2d pose) {
        m_odometry.resetPosition(
                m_gyroSupplier.get(),
                new SwerveModulePosition[] {
                        m_frontLeft.getSwervePosition(),
                        m_frontRight.getSwervePosition(),
                        m_backLeft.getSwervePosition(),
                        m_backRight.getSwervePosition()
                },
                pose);
    }

    /**
     * Stops all swerve modules
     */
    public void stopModules() {
        m_frontLeft.stop();
        m_frontRight.stop();
        m_backLeft.stop();
        m_backRight.stop();
    }

    /**
     * Sets all modules to X formation for defense
     */
    public void setX() {
        m_frontLeft.setAzimuthOnly(Rotation2d.fromDegrees(45));
        m_frontRight.setAzimuthOnly(Rotation2d.fromDegrees(-45));
        m_backLeft.setAzimuthOnly(Rotation2d.fromDegrees(-45));
        m_backRight.setAzimuthOnly(Rotation2d.fromDegrees(45));
    }

    /**
     * Gets measured robot-relative chassis velocities in m/s and rad/s.
     */
    public ChassisVelocities getChassisVelocities() {
        return m_kinematics.toChassisVelocities(
                m_frontLeft.getSwerveState(),
                m_frontRight.getSwerveState(),
                m_backLeft.getSwerveState(),
                m_backRight.getSwerveState());
    }

    /**
     * Should be called periodically to update odometry and SmartDashboard
     */
    public void periodic() {
        // Update odometry
        updateOdometry();

        // Update module calibration info on SmartDashboard (no parameters needed)
        m_frontLeft.updateSmartDashboard();
        m_frontRight.updateSmartDashboard();
        m_backLeft.updateSmartDashboard();
        m_backRight.updateSmartDashboard();

        // Robot pose information
        Pose2d currentPose = getPose();
        TABLE.getEntry("Robot X (m)").setDouble(currentPose.getX());
        TABLE.getEntry("Robot Y (m)").setDouble(currentPose.getY());
        TABLE.getEntry("Robot Rotation (deg)").setDouble(currentPose.getRotation().getDegrees());

        // Gyro information
        TABLE.getEntry("Gyro Angle (deg)").setDouble(m_gyroSupplier.get().getDegrees());

        // Current chassis speeds
        ChassisVelocities speeds = getChassisVelocities();
        TABLE.getEntry("Chassis X Speed (m/s)").setDouble(speeds.vx);
        TABLE.getEntry("Chassis Y Speed (m/s)").setDouble(speeds.vy);
        TABLE.getEntry("Chassis Angular Speed (rad/s)").setDouble(speeds.omega);

        // Module states for debugging
        TABLE.getEntry("FL Speed (m/s)").setDouble(m_frontLeft.getSwerveState().velocity);
        TABLE.getEntry("FL Angle (deg)").setDouble(m_frontLeft.getSwerveState().angle.getDegrees());

        TABLE.getEntry("FR Speed (m/s)").setDouble(m_frontRight.getSwerveState().velocity);
        TABLE.getEntry("FR Angle (deg)").setDouble(m_frontRight.getSwerveState().angle.getDegrees());

        TABLE.getEntry("BL Speed (m/s)").setDouble(m_backLeft.getSwerveState().velocity);
        TABLE.getEntry("BL Angle (deg)").setDouble(m_backLeft.getSwerveState().angle.getDegrees());

        TABLE.getEntry("BR Speed (m/s)").setDouble(m_backRight.getSwerveState().velocity);
        TABLE.getEntry("BR Angle (deg)").setDouble(m_backRight.getSwerveState().angle.getDegrees());

        // Control buttons
        handleSmartDashboardButtons();
    }

    /**
     * Handle SmartDashboard button inputs
     */
    private void handleSmartDashboardButtons() {
        // Initialize buttons if they don't exist
        if (!TABLE.containsKey("Reset Odometry")) {
            TABLE.getEntry("Reset Odometry").setBoolean(false);
        }
        if (!TABLE.containsKey("Set X Formation")) {
            TABLE.getEntry("Set X Formation").setBoolean(false);
        }
        if (!TABLE.containsKey("Stop All Modules")) {
            TABLE.getEntry("Stop All Modules").setBoolean(false);
        }

        // Reset odometry button
        if (TABLE.getEntry("Reset Odometry").getBoolean(false)) {
            resetOdometry(new Pose2d());
            TABLE.getEntry("Reset Odometry").setBoolean(false);
            System.out.println("Odometry reset to origin");
        }

        // X formation button
        if (TABLE.getEntry("Set X Formation").getBoolean(false)) {
            setX();
            TABLE.getEntry("Set X Formation").setBoolean(false);
            System.out.println("Set to X formation");
        }

        // Stop all modules button
        if (TABLE.getEntry("Stop All Modules").getBoolean(false)) {
            stopModules();
            TABLE.getEntry("Stop All Modules").setBoolean(false);
            System.out.println("All modules stopped");
        }
    }

    
    // public void configPathPlanner() {
    //     try {
    //     var config = RobotConfig.fromGUISettings();

    //     AutoBuilder.configure(()-> this.getPose(), resetOdometry(new Pose2d(0,0, new Rotation2d(0))), ()-> this.getChassisVelocities(), (speeds, feedforwards) -> drive(kMaxAngularSpeed, kMaxAngularSpeed, kMaxAngularSpeed, false, kMaxAngularSpeed),
    //     null, config, null, null);
    //     }
    // }
}
