package frc.robot;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.command2.Command;
import org.wpilib.command2.RunCommand;
import frc.robot.generated.SwerveConstants;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig; 

public class RobotContainer {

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

  // Slew rate limiters to make joystick inputs more gentle; 1/3 sec from 0 to 1.
  private final SlewRateLimiter m_xSlewLimiter = new SlewRateLimiter(20);
  private final SlewRateLimiter m_ySlewLimiter = new SlewRateLimiter(20);
  private final SlewRateLimiter m_rotSlewLimiter = new SlewRateLimiter(20);


  public RobotContainer() {
    configureBindings();
    configureDefaultCommands();
  }

  private void configureBindings() {
    // Example for later:
    // new JoystickButton(m_controller, XboxController.Button.kA.value)
    //     .whileTrue(new SomeCommand(m_swerve));
  }

  private final TunableDouble manXSpeed = Tunables.addDouble("Man DT X Speed", 0.0);
  private final TunableDouble manYSpeed = Tunables.addDouble("Man DT Y Speed", 0.0);
  private final TunableDouble manRotSpeed = Tunables.addDouble("Man DT ROT Speed", 0.0);


  private void configureDefaultCommands() {
    // Default drive command: run every scheduler cycle in teleop
    m_swerve.setDefaultCommand(
        new RunCommand(
            () -> {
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

              // Command the drivetrain. 0.02 is the nominal TimedRobot loop period (20 ms).
              m_swerve.drive(manXSpeed.get(), manYSpeed.get(), manRotSpeed.get(), true, 0.02);
//              m_swerve.drive(xSpeed, ySpeed, rot, true, 0.02);

              // m_simSwerve.drive(xSpeed, ySpeed, rot, true, 0.02);
            },
            m_swerve));
  }

  private double tempSetAngle(){
    if (m_controller.getDpadDownButton()){
      return 0;
    } else if (m_controller.getDpadRightButton()){
      return 90;
    } else if (m_controller.getDpadUpButton()){
      return 180;
    } else {
      return 270;
    }
  }

  /** Replace this with your real autonomous routine later. */
  public Command getAutonomousCommand() {
    // e.g. return Autos.exampleAuto(m_swerve);
    return null;
  }

  // Optional: expose drivetrain / controller if you need them elsewhere
  public Drivetrain getDrivetrain() {
    return m_swerve;
  }

  public Gamepad getDriverController() {
    return m_controller;
  }
}
