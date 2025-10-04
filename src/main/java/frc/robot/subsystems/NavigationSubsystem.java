// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.ADXRS450_Gyro;
import edu.wpi.first.wpilibj.SPI;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.kauailabs.navx.frc.AHRS;

/**
 * Encompasses relevant sensors on the NavX MXP, including the accelerometer and
 * gyroscope.
 */
public class NavigationSubsystem extends SubsystemBase {

  // NavX MXP
  private AHRS m_navx;
  // Analog Gyro
  private ADXRS450_Gyro m_analogGyro;

  // Gyro Angle
  double m_gyroAngle = 0;

  // Yaw Angle
  double m_pitchAngle = 0;

  // Testing Analog Gyro Angle
  double m_analogGyroAngle = 0;

  // Dashboard
  private final ShuffleboardTab m_tab = Shuffleboard.getTab("Navigation");
  private final GenericEntry m_entryGyroAngle = m_tab.add("Gyro Angle", 0).getEntry();

  /** Instantiates the navigation subsystem. */
  public NavigationSubsystem() {
    m_navx = new AHRS(SPI.Port.kMXP);
    m_analogGyro = new ADXRS450_Gyro();
  }

  /** Runs continuously as the subsystem is scheduled. */
  @Override
  public void periodic() {
    m_gyroAngle = m_navx.getAngle();
    m_pitchAngle = m_navx.getPitch();
    m_analogGyroAngle = m_analogGyro.getAngle();

    m_entryGyroAngle.setDouble(m_gyroAngle);
  }

  /**
   * @return The accelerometer's X value.
   */
  public double getAccelerometerX() {
    return m_navx.getWorldLinearAccelX();
  }

  /**
   * @return The accelerometer's Y value.
   */
  public double getAccelerometerY() {
    return m_navx.getWorldLinearAccelY();
  }

  /**
   * @return The accelerometer's Z value.
   */
  public double getAccelerometerZ() {
    return m_navx.getWorldLinearAccelZ();
  }

  /**
   * @return The angle in degrees of the gyroscope.
   */
  public double getGyroAngle() {
    return m_gyroAngle;
  }

  /**
   * @return The angle velocity in degrees per second measured by the gyroscope.
   */
  public double getGyroRate() {
    return m_navx.getRate();
  }

  /**
   * @return The angle in degrees of the pitch.
   */
  public double getPitchAngle() {
    return m_pitchAngle;
  }

  /**
   * @return The X displacement.
   */
  public double getDisplacementX() {
    return m_navx.getDisplacementX();
  }

  /**
   * @return The Y displacement.
   */
  public double getDisplacementY() {
    return m_navx.getDisplacementY();
  }

  /**
   * @return The robot's current pose2D.
   */
  public Pose2d getPose() {
    return new Pose2d(new Translation2d(getDisplacementX(), getDisplacementY()), new Rotation2d(getGyroAngle()));
  }

  // Reset the robot's pose
  public void resetPose() {
    m_navx.resetDisplacement();
    m_gyroAngle = 0;
  }

  // Reset odometry method
  public void resetOdometry() {
    m_navx.reset();
    m_gyroAngle = 0;
    m_analogGyro.reset();
  }

  public Rotation2d getRotation2d() {
    return m_navx.getRotation2d();
  }
}
