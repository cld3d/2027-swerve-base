package frc.robot;

import bline.commands.FollowPathV2;
import bline.following.DriveType;
import bline.path.Path;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.RobotState;
import org.wpilib.framework.TimedRobot;
import org.wpilib.command2.Command;
import org.wpilib.command2.RunCommand;
import frc.robot.generated.SwerveConstants;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

public class RobotContainer {
  private static final double LOOP_PERIOD_SECONDS = TimedRobot.DEFAULT_PERIOD;

  // Driver controller
  private final Gamepad m_controller = new Gamepad(0);

  // Gyro supplier created via factory and constants
  private final GyroSupplier m_gyro =
      GyroFactory.createGyro(
          SwerveConstants.GyroConstants.GYRO_TYPE,
          SwerveConstants.GyroConstants.GYRO_INVERTED,
          SwerveConstants.GyroConstants.GYRO_PARAMS);

  // Swerve drivetrain subsystem
  private final Drivetrain m_swerve = new Drivetrain(m_gyro::getRotation2d, new Pose2d());
  // private final SimDrivetrain m_simSwerve = new SimDrivetrain(new Pose2d());

  private final Selectable<Command> m_autoChooser = new Selectable<>();

  // Slew rate limiters take 50 ms to ramp joystick inputs from 0 to 1.
  private final SlewRateLimiter m_xSlewLimiter = new SlewRateLimiter(20);
  private final SlewRateLimiter m_ySlewLimiter = new SlewRateLimiter(20);
  private final SlewRateLimiter m_rotSlewLimiter = new SlewRateLimiter(20);


  public RobotContainer() {
    configureBindings();
    configureDefaultCommands();
    configureAutonomous();
  }

  private void configureBindings() {
    // Example for later:
    // new JoystickButton(m_controller, XboxController.Button.kA.value)
    //     .whileTrue(new SomeCommand(m_swerve));
  }

  //Only used for DT testing with network table input
  private final TunableDouble manXSpeed = Tunables.addDouble("Man DT X Speed", 0.0);
  private final TunableDouble manYSpeed = Tunables.addDouble("Man DT Y Speed", 0.0);
  private final TunableDouble manRotSpeed = Tunables.addDouble("Man DT ROT Speed", 0.0);


  private void configureDefaultCommands() {
    // Default drive command: run every scheduler cycle in teleop
    // Reset the slew limiters on every (re)entry, not just teleop init, so a
    // command interrupting the default drive mid-teleop can't cause a jump.
    var defaultDrive = new RunCommand(
        () -> {
              if (RobotState.isAutonomous()) {
                m_swerve.stopModules();
                return;
              }

              // Get the x speed. We are inverting this because Xbox controllers return
              // negative values when we push forward.
              final var xSpeed =
                  -m_xSlewLimiter.calculate(
                          MathUtil.applyDeadband(m_controller.getLeftY(), 0.05))
                      * SwerveConstants.TOP_SPEED_METERS_PER_SEC;

              final var ySpeed =
                  m_ySlewLimiter.calculate(
                          MathUtil.applyDeadband(-m_controller.getLeftX(), 0.05))
                      * SwerveConstants.TOP_SPEED_METERS_PER_SEC;

              // Get the rate of angular rotation. We are inverting this because we want a
              // positive value when we pull to the left (remember, CCW is positive in
              // mathematics). Xbox controllers return positive values when you pull to
              // the right by default.
              final var rot = -m_rotSlewLimiter.calculate(
                          MathUtil.applyDeadband(m_controller.getRightX(), 0.05))
                      * Drivetrain.kMaxAngularSpeed;

              // Only used for DT tuning/netowrk table input // m_swerve.drive(manXSpeed.get(), manYSpeed.get(), manRotSpeed.get(), true, 0.02);
              m_swerve.drive(xSpeed, ySpeed, rot, true, LOOP_PERIOD_SECONDS);

              // m_simSwerve.drive(xSpeed, ySpeed, rot, true, 0.02);
            },
            m_swerve) {
          @Override
          public void initialize() {
            super.initialize();
            resetDriveSlewLimiters();
          }
        };
    m_swerve.setDefaultCommand(defaultDrive);
  }

  private void configureAutonomous() {
    m_autoChooser.addDefault("Do Nothing", null);
    addBLineAuto("BLine: Straight Test", "straight-test");
    Tunables.publish("Auto Chooser", m_autoChooser);
  }

  // Register complete, standalone autos here. Reset odometry only on the first path of a sequence.
  private void addBLineAuto(String label, String pathName) {
    try {
      Path path = new Path(pathName);
      if (!path.isValid()) {
        throw new IllegalArgumentException("Path is not executable");
      }

      // Starting gains for path following; tune on this chassis.
      var follower = new FollowPathV2.Builder(
          DriveType.SWERVE,
          m_swerve,
          m_swerve::getPose,
          m_swerve::resetOdometry,
          m_swerve::getChassisVelocities,
          velocities -> m_swerve.driveRobotRelative(velocities, LOOP_PERIOD_SECONDS),
          new PIDController(1.125, 0.0, 0.0, LOOP_PERIOD_SECONDS),
          new PIDController(2.0, 0.0, 0.0, LOOP_PERIOD_SECONDS),
          new PIDController(0.1, 0.0, 0.0, LOOP_PERIOD_SECONDS))
          // Uses BLine's 16.54 m by 8.07 m practice-field defaults.
          // Verify the dimensions and rotational symmetry before using competition paths.
          .withDefaultShouldFlip()
          .build(path)
          .withPoseReset();
      m_autoChooser.add(label, follower);
    } catch (RuntimeException | LinkageError exception) {
      DriverStationErrors.reportError(
          "Skipping BLine auto '" + pathName + "': " + exception, exception.getStackTrace());
    }
  }

  void resetDriveSlewLimiters() {
    m_xSlewLimiter.reset(0.0);
    m_ySlewLimiter.reset(0.0);
    m_rotSlewLimiter.reset(0.0);
  }

  public Command getAutonomousCommand() {
    return m_autoChooser.getSelected();
  }

  // Optional: expose drivetrain / controller if you need them elsewhere
  public Drivetrain getDrivetrain() {
    return m_swerve;
  }

  public Gamepad getDriverController() {
    return m_controller;
  }
}
