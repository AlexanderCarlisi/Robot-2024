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

/** Sets subysystems in intended states for when rotating a set angle. */
public class DriveStrafeCommand extends Command {
    
    // Subsystems
    private final DrivetrainSubsystem m_drivetrainSubsystem;
    private final NavigationSubsystem m_navigationSubsystem;
    
    /** Controller to get Output from. */
    private final PIDController m_PIDController = new PIDController(4, 0, 0);
    
    /** Max Speed in Meters per Second to travel. PID-Output is Clamped to this Number. */
    private final double kMaxSpeed = 1;
    
    /** PIDController Tolerance, to end the Command. */
    private final double kTolerance = 0.1;

    /** Distance for the Robot to Travel in Inches. */
    private final double kSetPoint;

    private double sigNum;

    private double m_initialPosition;
    
    /** End the Command on True. */
    private boolean m_isFinished = false;
    
    /**
    */
    public DriveStrafeCommand(DrivetrainSubsystem drivetrainSubsystem, NavigationSubsystem navigationSubsystem, double distanceInches) {
        m_drivetrainSubsystem = drivetrainSubsystem;
        m_navigationSubsystem = navigationSubsystem;
        kSetPoint = distanceInches;
        
        addRequirements(m_drivetrainSubsystem, m_navigationSubsystem);
    }
    
    /** Initializes the command. */
    @Override
    public void initialize() {
        m_PIDController.setTolerance(kTolerance);
        m_PIDController.setSetpoint(Math.abs(kSetPoint));
        sigNum = Math.signum(kSetPoint);

        m_initialPosition = getAverage();
    }
    
    /** Runs periodically while the command is scheduled. */
    @Override
    public void execute() {
        // Average Distance of the Encoders
        double currentDistance = Math.abs(getAverage() - m_initialPosition);

        // Calculate Speed
        double strafeSpeed = m_PIDController.calculate(currentDistance);
        strafeSpeed *= sigNum;

        // Clamp Speed down, to make sure we don't go faster than we want.
        strafeSpeed = MathUtil.clamp(strafeSpeed, -kMaxSpeed, kMaxSpeed);

        // Drive the Robot.
        m_drivetrainSubsystem.PIDDrive(0, strafeSpeed, 0, m_navigationSubsystem.getRotation2d());

        // End Command Conditional
        if (m_PIDController.atSetpoint()) m_isFinished = true;

        // Display to Dashboard
        SmartDashboard.putNumber("FrontLeft Distance", m_drivetrainSubsystem.m_encoderFrontLeftDistance);
        SmartDashboard.putNumber("FrontRight Distance", m_drivetrainSubsystem.m_encoderFrontRightDistance);
        SmartDashboard.putNumber("BackLeft Distance", m_drivetrainSubsystem.m_encoderBackLeftDistance);
        SmartDashboard.putNumber("BackRight Distance", m_drivetrainSubsystem.m_encoderBackRightDistance);
        SmartDashboard.putNumber("Average Distance", getAverage());
        SmartDashboard.putNumber("Current Distance", currentDistance);
        SmartDashboard.putNumber("Strafe Speed", strafeSpeed);
    }

    private double getAverage() {
        return (m_drivetrainSubsystem.m_encoderFrontLeftDistance + m_drivetrainSubsystem.m_encoderFrontRightDistance +
            m_drivetrainSubsystem.m_encoderBackLeftDistance + m_drivetrainSubsystem.m_encoderBackRightDistance) / 4;
    }
    
    /** Stops the command. */
    @Override
    public boolean isFinished() {
        return m_isFinished;
    }
}
