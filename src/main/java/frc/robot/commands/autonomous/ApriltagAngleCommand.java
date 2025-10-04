// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

package frc.robot.commands.autonomous;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.input.F310Controller;
import frc.robot.input.F310Controller.Hand;
import frc.robot.subsystems.DrivetrainSubsystem;
import frc.robot.subsystems.LauncherSubsystem;
import frc.robot.subsystems.NavigationSubsystem;

/** Sets subsystems in intended states to navigate to an AprilTag. */
public class ApriltagAngleCommand extends Command {

  // Subsystems
  private final LauncherSubsystem m_launcherSubsystem;

  // Whether or not the robot initially sees an AprilTag.
  private boolean m_initially_sees_apriltag = false;

  private boolean m_isFinished = false;

  // A variable to hold the transform to the target.
  private Transform3d m_transform;
  
  // Variables to store the initial values of x, y, and z from PhotonVision.
  private double distance = 0;

  // Variable to store angle to shoot at.
  private double m_angle = 0;

  /**
   * Instantiates the drivetrain and vision subsystems when creating the command.
   */
  public ApriltagAngleCommand(
    LauncherSubsystem launcherSubsystem) {
      m_launcherSubsystem = launcherSubsystem;

    addRequirements(m_launcherSubsystem);
  }

  /** Initializes the command. */
  @Override
  public void initialize() {
    if (m_launcherSubsystem.hasTarget() == 1) {

      m_initially_sees_apriltag = true;
      
      // Get the distance to the target.
      distance = m_launcherSubsystem.getDistance(); // inches

      // LINEAR REGRESSION
      m_angle = 59.05 - (0.3886 * distance); 

    } else {
      m_initially_sees_apriltag = false;
    }
  }

  /** Runs periodically while the command is scheduled. */
  @Override
  public void execute() {
    if (m_initially_sees_apriltag) {
        m_launcherSubsystem.setDesiredLauncherAngle(m_angle);
        new RescheduleAutoAdjustCommand(m_launcherSubsystem).schedule();
    }
    m_isFinished = true;
  }

  /**
   * @return Whether the command has finished. Once a command finishes, the
   *         scheduler will call its
   *         end() method and un-schedule it.
   */
  @Override
  public boolean isFinished() {
    return m_isFinished;
  }
}
