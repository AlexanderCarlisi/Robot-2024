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
public class DriveForwardCommand extends Command {
    
    // Subsystems
    private final DrivetrainSubsystem m_drivetrainSubsystem;
    
    /** Controller to get Output from. */
    private final PIDController m_PIDController = new PIDController(4, 0, 0);
    
    /** Max Speed in Meters per Second to travel. PID-Output is Clamped to this Number. */
    private final double kMaxSpeed = 0.5;
    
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
    public DriveForwardCommand(DrivetrainSubsystem drivetrainSubsystem, double distanceInches) {
        m_drivetrainSubsystem = drivetrainSubsystem;
        kSetPoint = distanceInches;
        
        addRequirements(m_drivetrainSubsystem);
    }
    
    /** Initializes the command. */
    @Override
    public void initialize() {
        m_PIDController.setTolerance(kTolerance);
        m_PIDController.setSetpoint(Math.abs(kSetPoint));
        sigNum = Math.signum(kSetPoint);

        m_initialPosition = m_drivetrainSubsystem.m_encoderBackRightDistance;
    }
    
    /** Runs periodically while the command is scheduled. */
    @Override
    public void execute() {
        // Average Distance of the Encoders
        double currentDistance = Math.abs(m_drivetrainSubsystem.m_encoderBackRightDistance) - m_initialPosition;

        // Calculate Speed
        double forwardSpeed = m_PIDController.calculate(currentDistance);
        forwardSpeed *= sigNum;

        SmartDashboard.putNumber("Current Distance", currentDistance);

        // Clamp Speed down, to make sure we don't go faster than we want.
        forwardSpeed = MathUtil.clamp(forwardSpeed, -kMaxSpeed, kMaxSpeed);

        SmartDashboard.putNumber("Forward Speed", forwardSpeed);

        // Drive the Robot.
        m_drivetrainSubsystem.mecanumDrive(forwardSpeed, 0, 0);

        // End Command Conditional
        if (m_PIDController.atSetpoint()) m_isFinished = true;
    }
    
    /** Stops the command. */
    @Override
    public boolean isFinished() {
        return m_isFinished;
    }
}
