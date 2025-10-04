// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends TimedRobot {

  // Robot Container
  private RobotContainer m_robotContainer;

  // Autonomous Command
  private Command m_autonomousCommand;

  /** Called when the robot is initially powered. */
  @Override
  public void robotInit() {
    // Disable joystick connection warnings so that the log will not be saturated.
    DriverStation.silenceJoystickConnectionWarning(true);

    // Instantiate the RobotContainer; assign all button bindings and put the
    // autonomous chooser on the dashboard.
    m_robotContainer = new RobotContainer();

  }

  /**
   * Called every 20 ms, no matter the mode.
   *
   * <p>Runs after the mode specific periodic functions, but before LiveWindow and SmartDashboard
   * integrated updating.
   */
  @Override
  public void robotPeriodic() {
    // Run the Scheduler; responsible for polling buttons, adding newly-scheduled
    // commands, running already-scheduled commands, removing finished or interrupted commands,
    // and running subsystem periodic() methods; must be called from the robot's periodic
    // block in order for anything in the Command-based framework to work.
    CommandScheduler.getInstance().run();

  }

  /** Called once each time the robot enters disabled mode. */
  @Override
  public void disabledInit() {}

  /** Called periodically when the robot is disabled. */
  @Override
  public void disabledPeriodic() {}

  /** Called once each time the robot enters autonomous mode. */
  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousInitCommand();

    // Schedule the autonomous command.
    if (m_autonomousCommand != null) m_autonomousCommand.schedule();
  }

  /** Called periodically during autonomous mode. */
  @Override
  public void autonomousPeriodic() {}

  /** Called once each time the robot enters operator control. */
  @Override
  public void teleopInit() {
    // Ensure the autonomous command is canceled when transitioning to teleoperated control.
    if (m_autonomousCommand != null) m_autonomousCommand.cancel();

    // Schedule the teleoperated initialization command.
    m_robotContainer.getTeleoperatedInitCommand().schedule();
  }

  /** Called periodically during operator control. */
  @Override
  public void teleopPeriodic() {}
}
