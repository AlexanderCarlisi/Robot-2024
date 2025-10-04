// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

package frc.robot.subsystems;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.estimator.MecanumDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.MecanumDriveKinematics;
import edu.wpi.first.math.kinematics.MecanumDriveWheelPositions;
import edu.wpi.first.math.kinematics.MecanumDriveWheelSpeeds;
import edu.wpi.first.networktables.GenericEntry;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import com.revrobotics.CANSparkMax;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.CANSparkBase.IdleMode;
import com.revrobotics.CANSparkLowLevel.MotorType;

import frc.robot.LimelightHelpers;
import frc.robot.Constants.DrivetrainConstants;
import frc.robot.Constants.PID;
import frc.robot.Constants.RoboRIO.CAN;

/**
 * Encompasses the motor controllers used to send voltages to the drive motors
 * and the encoders that
 * determine attributes of the resultant travel.
 */
public class DrivetrainSubsystem extends SubsystemBase {

  // Motor Controllers
  private final CANSparkMax m_motorFrontLeft = new CANSparkMax(CAN.kPortMotorDriveFrontLeft, MotorType.kBrushless);
  private final CANSparkMax m_motorBackLeft = new CANSparkMax(CAN.kPortMotorDriveBackLeft, MotorType.kBrushless);
  private final CANSparkMax m_motorFrontRight = new CANSparkMax(CAN.kPortMotorDriveFrontRight, MotorType.kBrushless);
  private final CANSparkMax m_motorBackRight = new CANSparkMax(CAN.kPortMotorDriveBackRight, MotorType.kBrushless);

  // Mecanum Drive
  private final MecanumDrive m_mecanumDrive = new MecanumDrive(m_motorFrontLeft, m_motorBackLeft, m_motorFrontRight,
      m_motorBackRight);

  private final RelativeEncoder m_encoderFrontLeft = m_motorFrontLeft.getEncoder();
  private final RelativeEncoder m_encoderFrontRight = m_motorFrontRight.getEncoder();
  private final RelativeEncoder m_encoderBackLeft = m_motorFrontLeft.getEncoder();
  private final RelativeEncoder m_encoderBackRight = m_motorFrontRight.getEncoder();

  // PID Controllers for each Wheel.
  private final PIDController m_controllerFrontLeft = new PIDController(PID.FrontLeft.kP, PID.FrontLeft.kI, PID.FrontLeft.kD);
  private final PIDController m_controllerFrontRight = new PIDController(PID.FrontRight.kP, PID.FrontRight.kI, PID.FrontRight.kD);
  private final PIDController m_controllerBackLeft = new PIDController(PID.BackLeft.kP, PID.BackLeft.kI, PID.BackLeft.kD);
  private final PIDController m_controllerBackRight = new PIDController(PID.BackRight.kP, PID.BackRight.kI, PID.BackRight.kD);

  // Feedforward Control
  private final SimpleMotorFeedforward m_feedForward = new SimpleMotorFeedforward(0.172, 2.775);

  // Locations for kinematics.
  private final Translation2d m_frontLeftLocation = new Translation2d(0.3556, 0.2667);
  private final Translation2d m_frontRightLocation = new Translation2d(0.3429, -0.254);
  private final Translation2d m_backLeftLocation = new Translation2d(-0.3429, 0.254);
  private final Translation2d m_backRightLocation = new Translation2d(-0.3556, -0.2667);

  /** Mecanum Kinematics Object for Odometry and PID. */
  public final MecanumDriveKinematics m_kinematics = new MecanumDriveKinematics(
    m_frontLeftLocation, m_frontRightLocation, m_backLeftLocation, m_backRightLocation);

  /** Max theoretical speed of the Motors in MetersPerSecond, used to desaturate speeds in PID. */
  private final double kMaxSpeed = 4;

  private final double kGearRatio = 10.71;

  // Quadrature Encoder Distance
  public double m_encoderFrontLeftDistance = 0;

  public double m_encoderBackLeftDistance = 0;

  public double m_encoderFrontRightDistance = 0;

  public double m_encoderBackRightDistance = 0;

  /** Previous call to PIDDrive Method. */
  private double previousTimeStamp;

  private MecanumDrivePoseEstimator m_poseEstimator = new MecanumDrivePoseEstimator(
    m_kinematics, 
    new Rotation2d(0), 
    new MecanumDriveWheelPositions(0, 0, 0, 0), 
    new Pose2d());

  // Shuffleboard Tabs
  public final ShuffleboardTab m_tabDrivetrain = Shuffleboard.getTab("Drivetrain");
  public final ShuffleboardTab m_tabPID = Shuffleboard.getTab("DrivetrainPID");

  // Shuffleboard Entries DT TAB
  public final GenericEntry m_entrySpeedFL = m_tabDrivetrain.add("DT: FL Speed", 0).getEntry();
  public final GenericEntry m_entrySpeedFR = m_tabDrivetrain.add("DT: FR Speed", 0).getEntry();
  public final GenericEntry m_entrySpeedBL = m_tabDrivetrain.add("DT: BL Speed", 0).getEntry();
  public final GenericEntry m_entrySpeedBR = m_tabDrivetrain.add("DT: BR Speed", 0).getEntry();
  private final GenericEntry m_entryAverageSpeed = m_tabDrivetrain.add("DT: Average Speed", 0).getEntry();

  private final GenericEntry m_entryRPMFL = m_tabDrivetrain.add("DT: FL RPM", 0).getEntry();
  private final GenericEntry m_entryRPMFR = m_tabDrivetrain.add("DT: FR RPM", 0).getEntry();
  private final GenericEntry m_entryRPMBL = m_tabDrivetrain.add("DT: BL RPM", 0).getEntry();
  private final GenericEntry m_entryRPMBR = m_tabDrivetrain.add("DT: BR RPM", 0).getEntry();
  
  private final GenericEntry m_entryPosFL = m_tabDrivetrain.add("DT: FL Position", 0).getEntry();
  private final GenericEntry m_entryPosFR = m_tabDrivetrain.add("DT: FR Position", 0).getEntry();
  private final GenericEntry m_entryPosBL = m_tabDrivetrain.add("DT: BL Position", 0).getEntry();
  private final GenericEntry m_entryPosBR = m_tabDrivetrain.add("DT: BR Position", 0).getEntry();

  private final GenericEntry m_entryVV = m_tabDrivetrain.add("DT: Voltage", 0).getEntry();

  // Shuffleboard Entries DT PID Tab
  private final GenericEntry m_entrykP = m_tabPID.add("DT PID: kP", 0).getEntry();
  private final GenericEntry m_entrykI = m_tabPID.add("DT PID: kI", 0).getEntry();
  private final GenericEntry m_entrykD = m_tabPID.add("DT PID: kD", 0).getEntry();
  private final GenericEntry m_entryFF = m_tabPID.add("DT PID: FeedForward", false).getEntry();
  private final GenericEntry m_entryCS = m_tabPID.add("DT PID: Current Speed", 0).getEntry();
  private final GenericEntry m_entryVolt = m_tabPID.add("DT PID: Voltage", 0).getEntry();
  private final PIDController m_tuneController = new PIDController(0, 0, 0); // Controller for Tuning.
  private final GenericEntry m_entryDesiredSpeed = m_tabPID.add("DT PID: Desired Speed", 0).getEntry();

  public final GenericEntry m_entryCurrentDistance = m_tabDrivetrain.add("COMMAND: Current Distance", 0).getEntry();
  public final GenericEntry m_entrySetPoint = m_tabDrivetrain.add("COMMAND: SetPoint", 0).getEntry();

  // Quadrature Encoders
  // private final Encoder m_encoderLeft =
  // new Encoder(DIO.kPortEncoderDriveLeft[0], DIO.kPortEncoderDriveLeft[1]);
  // private final Encoder m_encoderRight =
  // new Encoder(DIO.kPortEncoderDriveRight[0], DIO.kPortEncoderDriveRight[1]);

  // // Quadrature Encoder Distance
  // @Log(
  // name = "Encoder Left Distance",
  // width = 2,
  // height = 1,
  // rowIndex = 3,
  // columnIndex = 0,
  // tabName = "Driver View")
  // private double m_encoderLeftDistance = 0;

  // @Log(
  // name = "Encoder Right Distance",
  // width = 2,
  // height = 1,
  // rowIndex = 3,
  // columnIndex = 2,
  // tabName = "Driver View")
  // private double m_encoderRightDistance = 0;

  /** Instantiates the drivetrain subsystem. */
  public DrivetrainSubsystem() {
    // Invert the left side encoders since they spin the opposite direction so the
    // values need to be inverted
    // m_encoderFrontLeft.setInverted(true);
    // m_encoderBackLeft.setInverted(true);

    // Configure the encoders.
    // m_encoderLeft.setSamplesToAverage(DrivetrainConstants.kEncoderSamplesToAverage);
    // m_encoderLeft.setDistancePerPulse(DrivetrainConstants.kEncoderDistancePerPulse);
    // m_encoderRight.setSamplesToAverage(DrivetrainConstants.kEncoderSamplesToAverage);
    // m_encoderRight.setDistancePerPulse(DrivetrainConstants.kEncoderDistancePerPulse);

    resetOdometry();

    previousTimeStamp = Timer.getFPGATimestamp();

    // Invert Motors
    m_motorBackRight.setInverted(true);

    // Disable the safety features.
    m_mecanumDrive.setSafetyEnabled(false);
  }

  /** Runs continuously as the subsystem is scheduled. */
  @Override
  public void periodic() {
    // Potential PathPlanner viability with Multiple Limelights for RobotPose Estimation.
    // updateVisionOdoemtry("Camera1");
    // updateVisionOdoemtry("Camera2");
    // updateVisionOdoemtry("Camera3");

    // Distance
    double[] positions = getCurrentPositionsInches();
    
    m_encoderFrontLeftDistance = positions[0];
    m_encoderBackLeftDistance = positions[1];
    m_encoderFrontRightDistance = positions[2];
    m_encoderBackRightDistance = positions[3];
    m_entryPosFL.setDouble(positions[0]);
    m_entryPosFR.setDouble(positions[1]);
    m_entryPosBL.setDouble(positions[2]);
    m_entryPosBR.setDouble(positions[3]);

    // Motor Speeds
    double[] speeds = getCurrentSpeedsMeters();

    m_entrySpeedFL.setDouble(speeds[0]);
    m_entrySpeedFR.setDouble(speeds[1]);
    m_entrySpeedBL.setDouble(speeds[2]);
    m_entrySpeedBR.setDouble(speeds[3]);

    m_entryRPMFL.setDouble(m_encoderFrontLeft.getVelocity());
    m_entryRPMFR.setDouble(m_encoderFrontRight.getVelocity());
    m_entryRPMBL.setDouble(m_encoderBackLeft.getVelocity());
    m_entryRPMBR.setDouble(m_encoderBackRight.getVelocity());

    // PID Tune Controller
    m_tuneController.setPID(
      m_entrykP.getDouble(0), 
      m_entrykI.getDouble(0), 
      m_entrykD.getDouble(0));

    m_entryAverageSpeed.setDouble(getAverageSpeedMeters());
  }

  /**
   * Sets the idle mode of the drive motors.
   *
   * @param mode The CANSparkMAX {@IdleMode}.
   */
  public void setIdleMode(IdleMode mode) {
    m_motorFrontLeft.setIdleMode(mode);
    m_motorFrontRight.setIdleMode(mode);
    m_motorBackLeft.setIdleMode(mode);
    m_motorBackRight.setIdleMode(mode);
  }

  /**
   * Sets proportion of the maximum voltage at which the robot will drive.
   *
   * @param output A proportion of the max voltage the motor is capable of
   *               producing [0..1].
   */
  public void setMaxDriveOutput(double output) {
    m_mecanumDrive.setMaxOutput(output);
  }

  /**
   * Drives the robot using mecanum drive with the given inputs.
   *
   * @param xSpeed    The robot's speed along the X-axis (forward and backward).
   * @param ySpeed    The robot's speed along the Y-axis (strafe left and right).
   * @param zRotation The robot's rotation rate (turning).
   *                  <p>
   *                  Info on Mecanum Drive Modes:
   *                  https://docs.wpilib.org/en/stable/docs/software/hardware-apis/motors/wpi-drive-classes.html#:~:text=%7D-,Mecanum%20Drive%20Modes,-%EF%83%81
   */
  public void mecanumDrive(double xSpeed, double ySpeed, double zRotation) {
    m_mecanumDrive.driveCartesian(xSpeed, ySpeed, zRotation);
  }

  // Make a similar method for mecanumDrive with field-oriented drive (gyro angle)
  /**
   * Drives the robot using mecanum drive with the given inputs.
   *
   * @param xSpeed    The robot's speed along the X-axis (forward and backward).
   * @param ySpeed    The robot's speed along the Y-axis (strafe left and right).
   * @param zRotation The robot's rotation rate (turning).
   * @param gyroAngle The current angle reading from the gyro.
   *                  <p>
   *                  Gyro angle allows the robot to drive in a field-oriented
   *                  manner, meaning that the robot
   *                  will drive in the direction of the joystick, regardless of
   *                  the robot's current heading.
   *                  More info on this can be found here:
   *                  https://docs.wpilib.org/en/stable/docs/software/hardware-apis/motors/wpi-drive-classes.html#:~:text=0)%3B%0A%7D-,Field%2DOriented%20Driving,-%EF%83%81
   */
  public void mecanumDrive(double xSpeed, double ySpeed, double zRotation, Rotation2d gyroAngle) {
    m_mecanumDrive.driveCartesian(xSpeed, ySpeed, zRotation, gyroAngle);
  }

  /** Resets the drivetrain encoders. */
  public void resetOdometry() {
    // Reset the relative encoders.
    m_encoderFrontLeft.setPosition(0);
    m_encoderBackLeft.setPosition(0);
    m_encoderFrontRight.setPosition(0);
    m_encoderBackRight.setPosition(0);
  }

  /**
   * Set the desired speeds for each wheel.
   *
   * @param speeds The desired wheel speeds.
   */
  public void setSpeeds(MecanumDriveWheelSpeeds desiredSpeeds) {
    // Feedforward
    double frontLeftFeedForward = m_feedForward.calculate(desiredSpeeds.frontLeftMetersPerSecond);
    double frontRightFeedForward = m_feedForward.calculate(desiredSpeeds.frontRightMetersPerSecond);
    double backLeftFeedForward = m_feedForward.calculate(desiredSpeeds.rearLeftMetersPerSecond);
    double backRightFeedForward = m_feedForward.calculate(desiredSpeeds.rearRightMetersPerSecond);

    // Calculate PID Loop output Voltage
    double frontLeftOutput = m_controllerFrontLeft.calculate(
      m_encoderFrontLeft.getVelocity() * DrivetrainConstants.kEncoderRPMPerMeter, desiredSpeeds.frontLeftMetersPerSecond
    );
    double frontRightOutput = m_controllerFrontRight.calculate(
      m_encoderFrontRight.getVelocity() * DrivetrainConstants.kEncoderRPMPerMeter, desiredSpeeds.frontRightMetersPerSecond
    );
    double backLeftOutput = m_controllerBackLeft.calculate(
      m_encoderBackLeft.getVelocity() * DrivetrainConstants.kEncoderRPMPerMeter, desiredSpeeds.rearLeftMetersPerSecond
    );
    double backRightOutput = m_controllerBackRight.calculate(
      m_encoderBackRight.getVelocity() * DrivetrainConstants.kEncoderRPMPerMeter, desiredSpeeds.rearRightMetersPerSecond
    );

    // Set voltage of each Motor
    m_motorFrontLeft.setVoltage(frontLeftOutput + frontLeftFeedForward);
    m_motorFrontRight.setVoltage(frontRightOutput + frontRightFeedForward);
    m_motorBackLeft.setVoltage(backLeftOutput + backLeftFeedForward);
    m_motorBackRight.setVoltage(backRightOutput + backRightFeedForward);
  }

  /**
   * Method to drive the robot using joystick info.
   *
   * @param xSpeed Speed of the robot in the x direction (forward).
   * @param ySpeed Speed of the robot in the y direction (sideways).
   * @param rot Angular rate of the robot.
   * @param robotAngle Current Rotation of the Robot for Field Relative Drive.
   */
  public void PIDDrive(double xSpeed, double ySpeed, double rot, Rotation2d robotAngle) {
    /** Duration the PIDDrive Speeds should be applied for. */
    final double period = Timer.getFPGATimestamp() - previousTimeStamp;

    MecanumDriveWheelSpeeds mecanumDriveWheelSpeeds =
        m_kinematics.toWheelSpeeds(
            ChassisSpeeds.discretize(
              ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, rot, robotAngle),
              period)
            );
    mecanumDriveWheelSpeeds.desaturate(kMaxSpeed);
    setSpeeds(mecanumDriveWheelSpeeds);

    // Update Timestamp
    previousTimeStamp = Timer.getFPGATimestamp();
  }

  /**
   * PID Tune the Hardcoded Motor
   * 
   * @param kP  : New kP value to set Controller
   * @param kI  : New kI value to set Controller
   * @param kD  : New kD value to set Controller
   */
  public void PIDTuneMotor() {
    // Setup Controller
    m_tuneController.setPID(m_entrykP.getDouble(0), m_entrykI.getDouble(0), m_entrykD.getDouble(0));
    m_tuneController.setSetpoint(m_entryDesiredSpeed.getDouble(0));

    // Feedforward
    double feedForwardVoltage = m_feedForward.calculate(m_entryDesiredSpeed.getDouble(0));

    // PID
    double currentSpeed = Math.abs((m_encoderFrontLeft.getVelocity() / 10.71)) * DrivetrainConstants.kEncoderRPMPerMeter;
    double pidOutput = m_tuneController.calculate(currentSpeed);

    // Set Motor to Voltage
    double voltage = (m_entryFF.getBoolean(false)) ? pidOutput + feedForwardVoltage : pidOutput;
    m_motorFrontLeft.setVoltage(voltage);

    m_entryCS.setDouble(currentSpeed);
    m_entryVolt.setDouble(voltage);
  }

  /**
   * Set all the Motors to the given Voltage.
   * @param voltage
   */
  public void setAllMotorsToVoltage() {
    m_motorFrontLeft.setVoltage(m_entryVV.getDouble(0));
    m_motorFrontRight.setVoltage(m_entryVV.getDouble(0));
    m_motorBackLeft.setVoltage(m_entryVV.getDouble(0));
    m_motorBackRight.setVoltage(m_entryVV.getDouble(0));
    m_entryAverageSpeed.setDouble(getAverageSpeedMeters());
  }

  /**
   * Current Velocity of Drivetrain Motors in Meters per Second
   * @return {frontleft, frontright, backleft, backright}
   */
  public double[] getCurrentSpeedsMeters() {
    return new double[] {
      (m_encoderFrontLeft.getVelocity() / (kGearRatio)) * DrivetrainConstants.kEncoderRPMPerMeter,
      (m_encoderFrontRight.getVelocity() / (kGearRatio)) * DrivetrainConstants.kEncoderRPMPerMeter,
      (m_encoderBackLeft.getVelocity() / (kGearRatio)) * DrivetrainConstants.kEncoderRPMPerMeter,
      (m_encoderBackRight.getVelocity() / (kGearRatio)) * DrivetrainConstants.kEncoderRPMPerMeter
    };
  }

  /**
   * Current Distances of the Drivetrain motors in Inches.
   * @return  {frontleft, frontright, backleft, backright}
   */
  public double[] getCurrentPositionsInches() {
    return new double[] {
      m_encoderFrontLeft.getPosition() / kGearRatio * DrivetrainConstants.kEncoderDistancePerPulseInches,
      m_encoderFrontRight.getPosition() / kGearRatio * DrivetrainConstants.kEncoderDistancePerPulseInches,
      m_encoderBackLeft.getPosition() / kGearRatio * DrivetrainConstants.kEncoderDistancePerPulseInches,
      m_encoderBackRight.getPosition() / kGearRatio * DrivetrainConstants.kEncoderDistancePerPulseInches
    };
  }

  /**
   * Get the Average Speed of each Drive Motor.
   * @return
   */
  public double getAverageSpeedMeters() {
    double[] speeds = getCurrentSpeedsMeters();
    double average = 0;
    for (double speed : speeds) average += speed;
    return average / 4;
  }

  /**
   * Update the vision odometry using the limelight.
   */
  @SuppressWarnings("unlikely-arg-type")
  public void updateVisionOdoemtry(String limelightName) {
    LimelightHelpers.PoseEstimate limelightMeasurement = (DriverStation.getAlliance().equals(Alliance.Blue)) ?
    LimelightHelpers.getBotPoseEstimate_wpiBlue(limelightName) : LimelightHelpers.getBotPoseEstimate_wpiRed(limelightName);
    if(limelightMeasurement.tagCount >= 2)
      m_poseEstimator.addVisionMeasurement(limelightMeasurement.pose, limelightMeasurement.timestampSeconds, VecBuilder.fill(.7,.7,9999999));
  }

  /**
   * The distance traveled recorded by drivetrain encoders.
   *
   * @return The average distance traveled as determined by the two drive
   *         encoders.
   */
  // public double getDistance() {
  // return (m_encoderLeftDistance + m_encoderRightDistance) / 2.0;
  // }

  /**
   * The gross distance traveled recorded by the drivetrain encoders.
   *
   * @return The average distance traveled as determined by the absolute values of
   *         the two drive
   *         encoders.
   */
  // public double getAbsoluteDistance() {
  // return (Math.abs(m_encoderLeftDistance) + Math.abs(m_encoderRightDistance)) /
  // 2.0;
  // }
}
