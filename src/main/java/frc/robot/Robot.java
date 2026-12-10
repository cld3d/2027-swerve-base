// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.framework.TimedRobot;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;

public class Robot extends TimedRobot {
  private RobotContainer m_robotContainer;
  private Command m_autonomousCommand;

  
  public Robot() {
    // Instantiate RobotContainer, which configures subsystems, commands, and button bindings.
    m_robotContainer = new RobotContainer();
    
  
  }

  @Override
  public void robotPeriodic() {
    // Run the command scheduler in all modes (disabled, auto, teleop, test).
    CommandScheduler.getInstance().run();

  }

  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    if (m_autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(m_autonomousCommand);
    }
  }

  @Override
  public void autonomousExit() {
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  @Override
  public void teleopInit() {
    // Make sure autonomous is not still running when teleop begins.
    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
    m_robotContainer.resetDriveSlewLimiters();
  }

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void teleopPeriodic() {
    // Nothing here; driving is handled by the default command on the drivetrain.
  }

  @Override
  public void utilityInit() {
    // Cancel all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();

    

  }

  @Override
  public void utilityPeriodic() {}
}
