package frc.robot.commands.autonomous;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.DrivetrainSubsystem;

public class DriveEncoderCommand extends Command {

  // Subsystems
  private final DrivetrainSubsystem m_driveSubsystem;

  // Set a boolean for targetReached
  private boolean m_atTarget = false;

  // Set a double for distance to travel in inches.
  private double m_distance = 72;

  // Set a double for speed
  private double m_speed = 0;

  /**
   * Instantiates the drivetrain and vision subsystems when creating the command.
   */
  public DriveEncoderCommand(
      DrivetrainSubsystem driveSubsystem) {
    m_driveSubsystem = driveSubsystem;

    addRequirements(m_driveSubsystem);
  }

  /** Initializes the command. */
  @Override
  public void initialize() {
    // Reset the odometry in the drivetrainSubsystem
    m_driveSubsystem.resetOdometry();

    // Set the initial values for the encoder distances from the drivetrain
    // encoders.
    double frontLeftEncoderDistance = m_driveSubsystem.m_encoderFrontLeftDistance;
    double backLeftEncoderDistance = m_driveSubsystem.m_encoderBackLeftDistance;
    double frontRightEncoderDistance = m_driveSubsystem.m_encoderFrontRightDistance;
    double backRightEncoderDistance = m_driveSubsystem.m_encoderBackRightDistance;

  }

  /** Runs periodically while the command is scheduled. */
  @Override
  public void execute() {
    // Average out the four distances for accuracy.
    // double averageEncoderDistance = (m_driveSubsystem.m_encoderFrontRightDistance
    // + m_driveSubsystem.m_encoderBackRightDistance +
    // m_driveSubsystem.m_encoderFrontLeftDistance
    // + m_driveSubsystem.m_encoderBackLeftDistance) / 4;
    double averageEncoderDistance = m_driveSubsystem.m_encoderBackRightDistance;

    // Set the starting value of m_speed to 0.5. As we get closer to our target
    // distance, slow down proportionally to distance we have travelled so far. That
    // way, a visual decrease in speed that looks logarithmic occurs.
    // m_speed = 0.99 - (averageEncoderDistance / m_distance);
    m_speed = 0.15;

    // Drive forwards until the m_distance is reached. Where
    // drivetrainSubsystem.mecanumDrive(0, x, 0); is for driving
    if (m_distance > averageEncoderDistance) {
      // Drive forwards
      m_driveSubsystem.mecanumDrive(0, m_speed, 0);
    }
    // Else drive backwards very slowly until the motors reach a speed of 0.
    else {
      // Drive backwards
      m_driveSubsystem.mecanumDrive(0, 0, 0);
      m_atTarget = true;
    }
  }

  /**
   * @return Whether the command has finished. Once a command finishes, the
   *         scheduler will call its
   *         end() method and un-schedule it.
   */
  @Override
  public boolean isFinished() {
    return m_atTarget;
  }

}
