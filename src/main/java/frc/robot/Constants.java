// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide
 * numerical or boolean
 * constants. This class should not be used for any other purpose. All constants
 * should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>
 * It is advised to statically import this class (or one of its inner classes)
 * wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {

  /** Constants for ports that are on the driver station. */
  public static final class OperatorConstants {
    /** The port of the left drive Logitech Extreme 3D Pro joystick. */
    // public static final int kDriverJoystickLeft = 0;
    /** The port of the right drive Logitech Extreme 3D Pro joystick. */
    // public static final int kDriverJoystickRight = 1;
    /** The port of the manipulator Logitech Extreme 3D Pro joystick. */
    /**
     * The port of the driver joystick (we opt for one joystick for mecanum drive)
     */
    public static final int kDriverJoystick = 0;

    public static final int kManipulatorJoystick = 1;
  }

  /** Constants for ports that are on the roboRIO. */
  public static final class RoboRIO {
    /** Constants for the Control Area Network bus. */
    public static final class CAN {
      /** The port of the front left drive motor. */
      public static final int kPortMotorDriveFrontLeft = 4;
      /** The port of the back left drive motor. */
      public static final int kPortMotorDriveBackLeft = 1;
      /** The port of the front right drive motor. */
      public static final int kPortMotorDriveFrontRight = 3;
      /** The port of the back right drive motor. */
      public static final int kPortMotorDriveBackRight = 2;
      /** The port of the shooter motor (LEFT). */
      public static final int kPortMotorShootFrontLeft = 5;
      /** The port of the shooter motor (RIGHT). */
      public static final int kPortMotorShootFrontRight = 6;
      /** The port of the shooter motor (BACK LEFT) */
      public static final int kPortMotorShootBackLeft = 11;
      /** The port of the shooter motor (BACK RIGHT) */
      public static final int kPortMotorShootbackRight = 12;
      /** The port of the angle adjustment motor (LEFT) */
      public static final int kPortMotorAngleAdjustLeft = 7;
      /** The port of the angle adjustment motor (RIGHT) */
      public static final int kPortMotorAngleAdjustRight = 8;
      /** The port of the intake wheel motor */
      public static final int kPortMotorIntakeWheel = 9;
      /** The port of the intake angle motor */
      public static final int kPortMotorIntakeAngle = 10;
      /** The port of the Climber's Right Motor. */
      public static final int kPortClimberRight = 13;
      /** The port of the Climber's Right Motor. */
      public static final int kPortClimberLeft = 14;

      /** The port of the pneumatics control module. */
      public static final int kPortPCM = 15;
    }

    /** Constants for the Digital Input/Output ports. */
    public static final class DIO {
      /** The port of the lower arm limit switch. */
      public static final int kPortLimitSwitchArmLower = 0;
      /** The port of the grabber limit switch. */
      public static final int kPortLimitSwitchGrabber = 2;
      /** The port of the arm REV Through Bore encoder. */
      public static final int[] kPortEncoderArm = { 3, 4 };
      /** The port of the front left drive REV Through Bore encoder. */
      public static final int[] kPortEncoderDriveLeft = { 5, 6 };
      /** The port of the front right drive REV Through Bore encoder. */
      public static final int[] kPortEncoderDriveRight = { 7, 8 };
      /** The port of the Launcher's Angle Absolute Encoder. */
      public static final int kPortAbsoluteEncoderLauncher = 8;
      /** The port of the Intake's ANgle Absolute Encoder. */
      public static final int kPortAbsoluteEncoderIntake = 9;
    }

    /** Constants for the Pneumatics Control Module ports. */
    public static final class PCM {
      /** The port of the dropper grabber double solenoid. */
      public static final int[] kPortDoubleSolenoidGrabberDropper = { 0, 1 };
      /** The port of the extension grabber double solenoid. */
      public static final int[] kPortDoubleSolenoidGrabberExtension = { 2, 4 };
    }

    /** Constants for the pulse-width modulators. */
    public static final class PWM {
      /** The port of the LED controller. */
      public static final int kPortControllerLed = 0;
    }
  }

  /**
   * Constants for the arm subsystem.
   *
   * <p>
   * Since these measurements are prone to unit errors, they are listed before
   * each variable is
   * defined.
   */
  public static final class ArmConstants {
    /**
     * The diameter of the arm encoder shaft.
     *
     * <p>
     * Inches.
     */
    public static final double kEncoderShaftDiameter = 0.25;
    /**
     * The arm encoder distance per revolution.
     *
     * <p>
     * Inches / Revolution.
     */
    public static final double kEncoderDistancePerPulse = Math.PI * kEncoderShaftDiameter / 360;
    /**
     * The arm encoder value when in the low position.
     *
     * <p>
     * Degrees.
     */
    public static final double kValueEncoderLow = 24.1;
    /**
     * The arm encoder value when in the mid position.
     *
     * <p>
     * Degrees.
     */
    public static final double kValueEncoderMid = 64;
    /**
     * The arm encoder value when in the high position.
     *
     * <p>
     * Degrees.
     */
    public static final double kValueEncoderHigh = 72;
  }

  /** Constants for the USB camera. */
  public static final class CameraConstants {
    /**
     * The name of the camera.
     *
     * <p>
     * Used to identify the camera in PhotonVision.
     */
    public static final String kCameraName = "FRC5642023Lifecam";
  }

  /**
   * Constants for the drivetrain subsystem.
   *
   * <p>
   * Since these measurements are prone to unit errors, they are listed before
   * each variable is
   * defined.
   */
  public static final class DrivetrainConstants {
    /**
     * The trackwidth of the drivetrain.
     *
     * <p>
     * Meters.
     */
    public static final double kTrackWidth = Units.inchesToMeters(22);
    /**
     * The diameter of the wheels.
     *
     * <p>
     * Meters.
     */
    public static final double kWheelDiameter = Units.inchesToMeters(6);
    /**
     * The number of encoder samples to average. Set to greater than the default to
     * reduce noise.
     *
     * <p>
     * Samples.
     */
    public static final int kEncoderSamplesToAverage = 5;
    /**
     * The pulses per revolution outputted by the encoder.
     *
     * <p>
     * Pulses / Revolutions.
     */
    private static final int kEncoderPulsesPerRevolution = 2048;
    /**
     * The distance traveled in one pulse.
     *
     * <p>
     * Meters.
     */
    public static final double kEncoderDistancePerPulse = Math.PI * kWheelDiameter / kEncoderPulsesPerRevolution;

    /**
     * The transformation from encoder unit to distance in inches.
     * 
     * <p>
     * Pulses / Inches
     */
    public static final double kEncoderDistancePerPulseInches = 18.85;

    /**
     * Convert RPM to Feet per Second
     * <p>
     * (6in * pi) / (60seconds * 12in)
     */
    public static final double kEncoderRPMPerFoot = (6.0 * Math.PI) / (60.0 * 12.0);

    /**
     * Convert RPM to Meters per Second
     * <p>
     * InchesToMeters(6) * pi / 60
     */
    public static final double kEncoderRPMPerMeter = Units.inchesToMeters(6) * Math.PI / 60;
  }

  /**
   * Constants for the field arena.
   *
   * <p>
   * Since these measurements are prone to unit errors, they are listed before
   * each variable is
   * defined.
   */
  public static final class FieldConstants {
    /**
     * The ground height of AprilTag locations.
     *
     * <p>
     * Meters.
     */
    public static final double kAprilTagHeight = Units.inchesToMeters(17);
  }

  /**
  * Constants for PID Terms
  * 
  * These Terms are utilized in Robot Container as the Default values for each entry
  */
  public static final class PID {

    /** Front Left Motor PID Terms */
    public static final class FrontLeft {
      /**
      * Proportional Term
      */
      public static final double kP = 0;
      
      /**
      * Integral Term
      */
      public static final double kI = 0;
      
      /**
      * Derivitive Term
      */
      public static final double kD = 0;
    }

    /** Front Right Motor PID Terms */
    public static final class FrontRight {
      /**
      * Proportional Term
      */
      public static final double kP = 0;
      
      /**
      * Integral Term
      */
      public static final double kI = 0;
      
      /**
      * Derivitive Term
      */
      public static final double kD = 0;
    }

    /** Back Left Motor PID Terms */
    public static final class BackLeft {
      /**
      * Proportional Term
      */
      public static final double kP = 0;
      
      /**
      * Integral Term
      */
      public static final double kI = 0;
      
      /**
      * Derivitive Term
      */
      public static final double kD = 0;
    }

    /** Back Right Motor PID Terms */
    public static final class BackRight {
      /**
      * Proportional Term
      */
      public static final double kP = 0;
      
      /**
      * Integral Term
      */
      public static final double kI = 0;
      
      /**
      * Derivitive Term
      */
      public static final double kD = 0;
    }
  }

  public static final class ShooterConstants {
    /** Angle to Keep the Launcher at Naturally. */
    public static final double kDefaultAngle = 60;
    /** Angle for the Human Player Station. */
    public static final double kHumanPlayerStationAngle = 56; 
    /** Angle for Shooting into the Speaker Centered at the Subwoofer. */
    public static final double kSubwooferAngle = 55; // 55
    /** Angle for Shooting into the Speaker Centered 40 inches away. */
    public static final double kSubwooferAngle40inAway = 46.5;
    /** Angle for Shooting into the Speaker Centered 60 inches away. */
    public static final double kSubwooferANgle60inAway = 45;
    /** Angle for Shooting into the Speakering on the Side of the Subwoofer. */
    public static final double kSubwooferSideAngle = 56; // Apriltag says 59.35
    /** Angle for Shooting into the AMP. */
    public static final double kAMP = 46;
    /** Angle the Intake Intakes Nodes at. */
    public static final double kIntakeAngle = -10;
  }

  public static final class IntakeConstants {
    /** Angle read off the Intake when at the Ground. */
    //public static final double kFallGroundAngle = 6762;

    /** Angle the Intake will reach and start natually falling from Gravity. GOING TO SHOOTER. */
    public static final double kFallLauncherAngle = -200;
  }

  public static final class ClimberConstants {
    /** The distance the Climber will extend. */
    public static final double kClimberExtendDistance = 180;

    /** The distance the Climber needs to extend for climbing */
    public static final double kClimberClimbDistance = 160;
  }

  public static final class LimelightConstants {
    /** The name of the Limelight for the Intake. */
    public static final String INTAKE_NAME = "limelight-intake";

    /** The name of the Limelight for the Shooter. */
    public static final String SHOOTER_NAME = "limelight-shooter";

    public static final int kNeuralPipeline = 2;
  }
}
