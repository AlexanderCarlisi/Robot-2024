// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

package frc.robot.commands.autonomous;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.DrivetrainSubsystem;
import frc.robot.subsystems.NavigationSubsystem;

// positive is rotate right

/** Sets subysystems in intended states for when rotating a set angle. */
public class RotateCommand extends Command {

  /** Drivetrain Subsystem to drive the Robot. */
  private final DrivetrainSubsystem m_drivetrainSubsystem;

  /** Drivetrain Subsystem to get current Angle from Gyroscope. */
  private final NavigationSubsystem m_navigationSubsystem;

  /** To update desired speed based on currentPosition and setPoint. */
  private final PIDController m_PIDController = new PIDController(0.03, 0, 0);

  /** The Speed to Clamp PIDOutput to, Meters per Second. */
  private final double kMaxSpeed = 0.3;

  /** Tolerance to End Command once angle is within Range. */
  private final double kTolerance = 0.3;
  private final double degreesToRotate;

  /** The Initial Angle of the Robot, to simplify m_currentAngle. */
  private double kInitialAngle;

  /** Current Angle read by Gyroscope. Simplified by kInitialAngle. */
  private double m_currentAngle;

  /** Ends the command on True. */
  private boolean m_isFinished = false;

  /**
   * Constructs a command that sets the rotational speed of the drivetrain until
   * the angle is
   * rotated.
   *
   * @param drivetrainSubsystem The drivetrain subsystem.
   * @param navigationSubsystem The navigation subsystem.
   * @param degrees             The angle in degrees to rotate the robot, where counter clockwise is Positive.
   */
  public RotateCommand(DrivetrainSubsystem drivetrainSubsystem, NavigationSubsystem navigationSubsystem, double degrees) {
    m_drivetrainSubsystem = drivetrainSubsystem;
    m_navigationSubsystem = navigationSubsystem;

    degreesToRotate = degrees;

    addRequirements(m_drivetrainSubsystem, m_navigationSubsystem);
  }

  /** Initializes the command. */
  @Override
  public void initialize() {
    kInitialAngle = m_navigationSubsystem.getGyroAngle();
    m_PIDController.setSetpoint(kInitialAngle + degreesToRotate);
    m_PIDController.setTolerance(kTolerance);
  }

  /** Runs periodically while the command is scheduled. */
  @Override
  public void execute() {
    m_currentAngle = m_navigationSubsystem.getGyroAngle();
    double output = m_PIDController.calculate(m_currentAngle);
    output = MathUtil.clamp(output, -kMaxSpeed, kMaxSpeed);
    m_drivetrainSubsystem.mecanumDrive(0, 0, output);
    if (m_PIDController.atSetpoint()) {
      System.out.println("EMDED WPWPWPWPWPW\n\n\n\n\n\n\n\n\n");
      m_isFinished = true;
    }
  }

  @Override
  public void end(boolean interrupted) {
    m_drivetrainSubsystem.mecanumDrive(0, 0, 0);
  }

  /** Stops the command. */
  @Override
  public boolean isFinished() {
    return m_isFinished;
  }
}
