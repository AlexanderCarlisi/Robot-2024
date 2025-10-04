// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

package frc.robot.commands.initialization;

import com.revrobotics.CANSparkBase.IdleMode;

import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.DrivetrainSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.LauncherSubsystem;
import frc.robot.subsystems.NavigationSubsystem;

/** Sets subsystems in intended states for autonomous mode. */
public class AutonomousInitCommand extends Command {

  // Subsystems
  private final DrivetrainSubsystem m_drivetrainSubsystem;
  private final NavigationSubsystem m_navigationSubsystem;
  private final IntakeSubsystem m_intakeSubsystem;

  // Whether the initialization has occurred.
  private boolean m_hasInitialized = false;

  /** Instantiates subsystems when creating the command. */
  public AutonomousInitCommand(DrivetrainSubsystem drivetrainSubsystem, NavigationSubsystem navigationSubsystem, IntakeSubsystem intakeSubsystem) {
    m_drivetrainSubsystem = drivetrainSubsystem;
    m_navigationSubsystem = navigationSubsystem;
    m_intakeSubsystem = intakeSubsystem;

    addRequirements(drivetrainSubsystem, navigationSubsystem);
  }

  /** Initializes the command. */
  @Override
  public void initialize() {
    // Set the initialization to false to ensure the command is not returned as
    // finished upon being
    // called for the first time.
    m_hasInitialized = false;
  }

  /** Runs periodically while the command is scheduled. */
  @Override
  public void execute() {
    // Set the idle mode of the drive motors to coast.
    m_drivetrainSubsystem.setIdleMode(IdleMode.kBrake);
    // Reset the drivetrain encoders.
    m_drivetrainSubsystem.resetOdometry();
    // Reset the navx board gyro
    m_navigationSubsystem.resetOdometry();
    // Reset Angular Motor
    m_intakeSubsystem.resetAngularEncoder();

    // Set the boolean to true so that the command can terminate.
    m_hasInitialized = true;
  }

  /**
   * @return Whether the command has finished. Once a command finishes, the
   *         scheduler will call its
   *         end() method and un-schedule it.
   */
  @Override
  public boolean isFinished() {
    return m_hasInitialized;
  }
}
