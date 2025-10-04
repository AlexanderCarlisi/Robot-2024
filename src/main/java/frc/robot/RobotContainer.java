// Copyright (c) Team 564.
// Open Source Software; you can modify and/or share it under the terms of
// the BSD license file in the root directory of this project.

package frc.robot;

import java.time.Instant;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.ScheduleCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants.OperatorConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.commands.autonomous.AdjustLauncherAngleCommand;
import frc.robot.commands.autonomous.AlignToNoteCommand;
import frc.robot.commands.autonomous.ApriltagAngleCommand;
import frc.robot.commands.autonomous.BringClimberDownCommand;
import frc.robot.commands.autonomous.BringClimberUpCommand;
import frc.robot.commands.autonomous.IntakeToLauncherCommand;
import frc.robot.commands.autonomous.IntakeToGroundCommand;
import frc.robot.commands.autonomous.DriveDistanceCommand;
import frc.robot.commands.autonomous.DriveEncoderCommand;
import frc.robot.commands.autonomous.DriveForwardCommand;
import frc.robot.commands.autonomous.FeedCommand;
import frc.robot.commands.autonomous.IntakeAngleTimeCommand;
import frc.robot.commands.autonomous.RotateCommand;
import frc.robot.commands.autonomous.ShootCommand;
import frc.robot.commands.autonomous.SpecialScheduleCommand;
import frc.robot.commands.autonomous.Autos.DriveAndIntakeAuto;
import frc.robot.commands.autonomous.Autos.IntakeAuto;
import frc.robot.commands.autonomous.Autos.ShootAutonomous;
import frc.robot.commands.initialization.AutonomousInitCommand;
import frc.robot.commands.initialization.TeleoperatedInitCommand;
import frc.robot.input.F310Controller;
import frc.robot.input.F310Controller.Hand;
import frc.robot.subsystems.ClimberSubsystem;
import frc.robot.subsystems.DrivetrainSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.LauncherSubsystem;
import frc.robot.subsystems.NavigationSubsystem;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
 * the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {

        // Subsystems
        private final DrivetrainSubsystem m_drivetrainSubsystem = new DrivetrainSubsystem();
        private final NavigationSubsystem m_navigationSubsystem = new NavigationSubsystem();
        private final LauncherSubsystem m_launcherSubsystem = new LauncherSubsystem();
        private final IntakeSubsystem m_intakeSubsystem = new IntakeSubsystem();
        // private final ClimberSubsystem m_climberSubsystem = new ClimberSubsystem();

        // Commands
        private final Command m_autonomousInitCommand = new AutonomousInitCommand(m_drivetrainSubsystem,
                        m_navigationSubsystem, m_intakeSubsystem);
        private final Command m_teleoperatedInitCommand = new TeleoperatedInitCommand(m_drivetrainSubsystem,
                        m_navigationSubsystem, m_launcherSubsystem);

        // Compressor
        // private final Compressor m_compressor = new Compressor(CAN.kPortPCM,
        // PneumaticsModuleType.REVPH);

        // Input Devices
        private final F310Controller m_controllerDrive = new F310Controller(OperatorConstants.kDriverJoystick);
        private final F310Controller m_controllerManip = new F310Controller(OperatorConstants.kManipulatorJoystick);
        private final F310Controller m_controllerFun = new F310Controller(2);

        // Autonomous Mode Selector
        private final SendableChooser<Command> m_autonomousChooser = new SendableChooser<>();

        private boolean m_kidController = true;

        /**
         * The container for the robot. Contains subsystems, OI devices, and commands.
         */
        public RobotContainer() {
                // Configure Autonomous Selector
                // m_autonomousChooser.setDefaultOption(
                // "[Routine] Autonomous Center Grid",
                // m_autonomousDeadReckonCommand.getCenterGridCommand());
                // m_autonomousChooser.addOption(
                // "[Routine] Autonomous Side Grid Basic",
                // m_autonomousDeadReckonCommand.getSideBasicCommand());
                // m_autonomousChooser.addOption(
                // "[Routine] Autonomous Side Grid AprilTag",
                // m_autonomousDeadReckonCommand.getSideAprilTagCommand());
                // m_autonomousChooser.addOption(
                // "[Routine] Autonomous Exit then Return",
                // m_autonomousDeadReckonCommand.getExitThenReturnCommand());


                // Configure Autonomous Selector
                m_autonomousChooser.setDefaultOption(
                        "Center: 2 Note Auto",
                        new SequentialCommandGroup(
                                new InstantCommand(
                                       () -> m_launcherSubsystem.setDesiredLauncherAngle(ShooterConstants.kSubwooferAngle)
                                ),
                                new ShootCommand(m_launcherSubsystem, m_intakeSubsystem),
                                new IntakeToGroundCommand(m_intakeSubsystem),
                                new DriveAndIntakeAuto(m_drivetrainSubsystem, m_intakeSubsystem, -48),
                                // new IntakeToLauncherCommand(m_intakeSubsystem),
                                new WaitCommand(.2),
                                new DriveDistanceCommand(m_drivetrainSubsystem, 48).alongWith(new IntakeToLauncherCommand(m_intakeSubsystem)),
                                new ShootCommand(m_launcherSubsystem, m_intakeSubsystem)
                ));

                m_autonomousChooser.addOption(
                        "Left Side: 2 Note Auto", 
                        new SequentialCommandGroup(
                                new InstantCommand(
                                        () -> m_launcherSubsystem.setDesiredLauncherAngle(ShooterConstants.kSubwooferSideAngle)
                                ),
                                new ShootCommand(m_launcherSubsystem, m_intakeSubsystem),
                                new DriveDistanceCommand(m_drivetrainSubsystem, -7.5),
                                new RotateCommand(m_drivetrainSubsystem, m_navigationSubsystem, -60).alongWith(new IntakeToGroundCommand(m_intakeSubsystem)),
                                new DriveDistanceCommand(m_drivetrainSubsystem, -48),
                                new DriveAndIntakeAuto(m_drivetrainSubsystem, m_intakeSubsystem, -22),
                                new WaitCommand(.2),
                                new DriveDistanceCommand(m_drivetrainSubsystem, 70).alongWith(new IntakeToLauncherCommand(m_intakeSubsystem)),
                                new RotateCommand(m_drivetrainSubsystem, m_navigationSubsystem, 60),
                                new DriveDistanceCommand(m_drivetrainSubsystem, 7.5),
                                new ShootCommand(m_launcherSubsystem, m_intakeSubsystem)
                        )
                );

                m_autonomousChooser.addOption(
                        "Right Side: 2 Note Auto",
                        new SequentialCommandGroup(
                                new InstantCommand(
                                        () -> m_launcherSubsystem.setDesiredLauncherAngle(ShooterConstants.kSubwooferSideAngle)
                                ),
                                new ShootCommand(m_launcherSubsystem, m_intakeSubsystem),
                                new DriveDistanceCommand(m_drivetrainSubsystem, -7.5),
                                new RotateCommand(m_drivetrainSubsystem, m_navigationSubsystem, 60).alongWith(new IntakeToGroundCommand(m_intakeSubsystem)),
                                new DriveDistanceCommand(m_drivetrainSubsystem, -48),
                                new DriveAndIntakeAuto(m_drivetrainSubsystem, m_intakeSubsystem, -22),
                                new WaitCommand(.2),
                                new DriveDistanceCommand(m_drivetrainSubsystem, 70).alongWith(new IntakeToLauncherCommand(m_intakeSubsystem)),
                                new RotateCommand(m_drivetrainSubsystem, m_navigationSubsystem, -60),
                                new DriveDistanceCommand(m_drivetrainSubsystem, 7.5),
                                new ShootCommand(m_launcherSubsystem, m_intakeSubsystem)
                        ) 

                );

                m_autonomousChooser.addOption(
                        "AMP Side: Shoot and Leave",
                        new SequentialCommandGroup(
                                new InstantCommand(
                                       () -> m_launcherSubsystem.setDesiredLauncherAngle(ShooterConstants.kSubwooferSideAngle)
                                ),
                                new ShootCommand(m_launcherSubsystem, m_intakeSubsystem),
                                new WaitCommand(2),
                                new DriveDistanceCommand(m_drivetrainSubsystem, -6),
                                new WaitCommand(.5),
                                new RotateCommand(m_drivetrainSubsystem, m_navigationSubsystem, 60),
                                new WaitCommand(.5),
                                new DriveDistanceCommand(m_drivetrainSubsystem, -12)
                        ));

                m_autonomousChooser.addOption(
                        "Not AMP Side: Shoot and Leave",
                        new SequentialCommandGroup(
                                new InstantCommand(
                                       () -> m_launcherSubsystem.setDesiredLauncherAngle(ShooterConstants.kSubwooferSideAngle)
                                ),
                                new ShootCommand(m_launcherSubsystem, m_intakeSubsystem),
                                new WaitCommand(5),
                                new DriveDistanceCommand(m_drivetrainSubsystem, -6),
                                new WaitCommand(.5),
                                new RotateCommand(m_drivetrainSubsystem, m_navigationSubsystem, -60),
                                new WaitCommand(.5),
                                new DriveDistanceCommand(m_drivetrainSubsystem, -44)
                        ));

                m_autonomousChooser.addOption(
                        "Shoot and Back 200",
                        new SequentialCommandGroup(
                                new InstantCommand(
                                       () -> m_launcherSubsystem.setDesiredLauncherAngle(ShooterConstants.kSubwooferSideAngle)
                                ),
                                new ShootCommand(m_launcherSubsystem, m_intakeSubsystem),
                                new WaitCommand(1),
                                new DriveDistanceCommand(m_drivetrainSubsystem, -200)
                        ));

                // m_autonomousChooser.addOption(
                //                 "Center: 2 Note Auto APRILTAG (Not Working)",
                //                 new SequentialCommandGroup(
                //                         new ShootCommand(m_launcherSubsystem, m_intakeSubsystem),
                //                         new BringIntakeToGroundCommand(m_intakeSubsystem),
                //                         new DriveAndIntakeAuto(m_drivetrainSubsystem, m_intakeSubsystem, -44),
                //                         new InstantCommand(() -> m_launcherSubsystem.setDesiredLauncherAngle(m_visionSubsystem.getShotAngleFromPhotonvision())),
                //                         new BringIntakeToShooterCommand(m_intakeSubsystem),
                //                         new ShootCommand(m_launcherSubsystem, m_intakeSubsystem)
                //                 )
                // );
                m_autonomousChooser.addOption(
                                "Side: 1 Note Auto",
                                new SequentialCommandGroup(
                                        new InstantCommand(
                                                () -> m_launcherSubsystem.setDesiredLauncherAngle(ShooterConstants.kSubwooferSideAngle)
                                        ),
                                        new ShootCommand(m_launcherSubsystem, m_intakeSubsystem)
                                ));

                m_autonomousChooser.addOption(
                                "Center: 1 Note Auto",
                                new SequentialCommandGroup(
                                        new InstantCommand(
                                                () -> m_launcherSubsystem.setDesiredLauncherAngle(ShooterConstants.kSubwooferAngle)
                                        ),
                                        new ShootCommand(m_launcherSubsystem, m_intakeSubsystem)
                                ));

                m_autonomousChooser.addOption(
                        "Center RED: Three Note Auto",
                        new SequentialCommandGroup(
                                new InstantCommand(
                                       () -> m_launcherSubsystem.setDesiredLauncherAngle(ShooterConstants.kSubwooferAngle)
                                ),
                                new InstantCommand(
                                        () -> m_launcherSubsystem.setShooterSpeedsDifferential()
                                ),
                                new FeedCommand(m_intakeSubsystem),
                                // new ShootCommand(m_launcherSubsystem, m_intakeSubsystem),
                                // new IntakeToGroundCommand(m_intakeSubsystem),
                                new DriveAndIntakeAuto(m_drivetrainSubsystem, m_intakeSubsystem, -48).alongWith(new IntakeToGroundCommand(m_intakeSubsystem)),
                                new WaitCommand(.2),
                                new IntakeToLauncherCommand(m_intakeSubsystem).alongWith(new InstantCommand(
                                        () -> m_launcherSubsystem.setDesiredLauncherAngle(m_launcherSubsystem.getShotAngle())
                                )),
                                // new DriveDistanceCommand(m_drivetrainSubsystem, 48).alongWith(new IntakeToLauncherCommand(m_intakeSubsystem)),
                                // new ShootCommand(m_launcherSubsystem, m_intakeSubsystem)
                                new FeedCommand(m_intakeSubsystem),
                                new DriveDistanceCommand(m_drivetrainSubsystem, 4),
                                new WaitCommand(.2),
                                new RotateCommand(m_drivetrainSubsystem, m_navigationSubsystem, 90),
                                new DriveAndIntakeAuto(m_drivetrainSubsystem, m_intakeSubsystem, -64).alongWith(new IntakeToGroundCommand(m_intakeSubsystem)),
                                new WaitCommand(.2),
                                new RotateCommand(m_drivetrainSubsystem, m_navigationSubsystem, -45).alongWith(new IntakeToLauncherCommand(m_intakeSubsystem)),
                                new DriveDistanceCommand(m_drivetrainSubsystem, 18),
                                new FeedCommand(m_intakeSubsystem)
                ));

                m_autonomousChooser.addOption(
                        "Center BLUE: Three Note Auto",
                        new SequentialCommandGroup(
                                new InstantCommand(
                                       () -> m_launcherSubsystem.setDesiredLauncherAngle(ShooterConstants.kSubwooferAngle)
                                ),
                                new InstantCommand(
                                        () -> m_launcherSubsystem.setShooterSpeedsDifferential()
                                ),
                                new FeedCommand(m_intakeSubsystem),
                                // new ShootCommand(m_launcherSubsystem, m_intakeSubsystem),
                                // new IntakeToGroundCommand(m_intakeSubsystem),
                                new DriveAndIntakeAuto(m_drivetrainSubsystem, m_intakeSubsystem, -48).alongWith(new IntakeToGroundCommand(m_intakeSubsystem)),
                                new WaitCommand(.2),
                                new IntakeToLauncherCommand(m_intakeSubsystem).alongWith(new InstantCommand(
                                        () -> m_launcherSubsystem.setDesiredLauncherAngle(m_launcherSubsystem.getShotAngle())
                                )),
                                // new DriveDistanceCommand(m_drivetrainSubsystem, 48).alongWith(new IntakeToLauncherCommand(m_intakeSubsystem)),
                                // new ShootCommand(m_launcherSubsystem, m_intakeSubsystem)
                                new FeedCommand(m_intakeSubsystem),
                                new DriveDistanceCommand(m_drivetrainSubsystem, 4),
                                new WaitCommand(.2),
                                new RotateCommand(m_drivetrainSubsystem, m_navigationSubsystem, -90),
                                new DriveAndIntakeAuto(m_drivetrainSubsystem, m_intakeSubsystem, -64).alongWith(new IntakeToGroundCommand(m_intakeSubsystem)),
                                new WaitCommand(.2),
                                new RotateCommand(m_drivetrainSubsystem, m_navigationSubsystem, 45).alongWith(new IntakeToLauncherCommand(m_intakeSubsystem)),
                                new DriveDistanceCommand(m_drivetrainSubsystem, 18),
                                new FeedCommand(m_intakeSubsystem)
                ));
                
                // m_autonomousChooser.addOption(
                // "[Test] Autonomous AprilTag Follow",
                // new DriveToAprilTagCommand(m_drivetrainSubsystem, m_visionSubsystem));

                // Configure the default drivetrain subsystem command.
                // Enable the compressor when the robot is enabled.
                // m_compressor.enableDigital();

                // Configures the default drivetrain subsystem command.
                // m_drivetrainSubsystem.setDefaultCommand(
                // new RunCommand(
                // () ->
                // m_drivetrainSubsystem.mecanumDrive(
                // -m_driverJoystick.getY(), m_driverJoystick.getX(), -m_driverJoystick.getZ()),
                // m_drivetrainSubsystem));
                
                // m_drivetrainSubsystem.setDefaultCommand(
                //                 new RunCommand(
                //                                 () -> m_drivetrainSubsystem.PIDDrive(
                //                                                 m_controllerDrive.getIntensityY(Hand.kLeft),
                //                                                 -m_controllerDrive.getIntensityX(Hand.kLeft),
                //                                                 -m_controllerDrive.getIntensityX(Hand.kRight),
                //                                                 m_navigationSubsystem.getRotation2d()),
                //                                 m_drivetrainSubsystem));



                // Normal
                m_drivetrainSubsystem.setDefaultCommand(
                                new RunCommand(
                                                () -> m_drivetrainSubsystem.mecanumDrive(
                                                                m_controllerDrive.getIntensityYZoned(Hand.kLeft),
                                                                m_controllerDrive.getIntensityXZoned(Hand.kLeft),
                                                                m_controllerDrive.getIntensityXZoned(Hand.kRight),
                                                                Rotation2d.fromDegrees(m_navigationSubsystem.getGyroAngle())),
                                                m_drivetrainSubsystem));

                // // Brian's Idea
                // m_drivetrainSubsystem.setDefaultCommand(
                //                 new RunCommand(
                //                                 () -> m_drivetrainSubsystem.mecanumDrive(
                //                                                 getBrianY(Hand.kLeft),
                //                                                 getBrianX(Hand.kLeft),
                //                                                 getBrianX(Hand.kRight),
                //                                                 Rotation2d.fromDegrees(m_navigationSubsystem.getGyroAngle())),
                //                                 m_drivetrainSubsystem));

                // m_launcherSubsystem.setDefaultCommand(
                //         new RunCommand(
                //                 () -> m_launcherSubsystem.setAngularSpeed(m_controllerManip.getIntensityY(Hand.kRight)), m_launcherSubsystem
                //         )
                // );

                // m_intakeSubsystem.setDefaultCommand(
                //         new RunCommand(
                //                 () -> m_intakeSubsystem.setAngularSpeed(m_controllerManip.getIntensityY(Hand.kLeft)), m_intakeSubsystem
                //         )
                // );

                // m_drivetrainSubsystem.setDefaultCommand(
                // new RunCommand(
                // () ->
                // m_drivetrainSubsystem.mecanumDrive(
                // m_controllerDrive.getLeftIntensityY(),
                // m_controllerDrive.getLeftIntensityX(),
                // -m_controllerDrive.getRightIntensityY()),
                // m_drivetrainSubsystem));

                SmartDashboard.putData("Autonomous Mode", m_autonomousChooser);

                // Configure the trigger bindings.
                configureBindings();
        }

        /** Configures Logitech Extreme 3D {@link Joystick} button mappings. */
        private void configureBindings() {

                /** 
                 * 
                 * Controller Fun Bindings 
                 * 
                 */

                /*
                 * FUN: LAUNCHER BINDINGS 
                 */

                // Adjust Launcher Auto Adjust Angle.
                m_controllerFun.buttonRb.onTrue(
                        new InstantCommand(
                                () -> m_launcherSubsystem.setDesiredLauncherAngle(m_launcherSubsystem.getDesiredLauncherAngle() + 1)
                        )
                );
                m_controllerFun.axisRt.onTrue(
                        new InstantCommand(
                                () -> m_launcherSubsystem.setDesiredLauncherAngle(m_launcherSubsystem.getDesiredLauncherAngle() - 1)
                        )
                );

                // Set to Vision Angle
                m_controllerFun.buttonY.onTrue(
                        new SequentialCommandGroup(
                                new IntakeAngleTimeCommand(m_intakeSubsystem, 0.1),
                                new InstantCommand(
                                        () -> m_launcherSubsystem.setDesiredLauncherAngle(m_launcherSubsystem.getShotAngle()), m_launcherSubsystem
                                )
                ));

                // Set to Subwoofer Angle
                m_controllerFun.buttonA.onTrue(
                        new SequentialCommandGroup(
                                new IntakeAngleTimeCommand(m_intakeSubsystem, 0.1),
                                new InstantCommand(
                                        () -> m_launcherSubsystem.setDesiredLauncherAngle(ShooterConstants.kSubwooferAngle), m_launcherSubsystem
                                )
                ));

                // Set Desired to Amp Angle
                m_controllerFun.buttonB.onTrue(
                        new SequentialCommandGroup(
                                new IntakeAngleTimeCommand(m_intakeSubsystem, 0.1),
                                new InstantCommand(
                                        () -> m_launcherSubsystem.setDesiredLauncherAngle(ShooterConstants.kAMP), m_launcherSubsystem
                                )
                ));

                // Set Desired to Human Player Station Angle
                m_controllerFun.buttonX.onTrue(
                        new SequentialCommandGroup(
                                new IntakeAngleTimeCommand(m_intakeSubsystem, 0.1),
                                new InstantCommand(
                                        () -> m_launcherSubsystem.setDesiredLauncherAngle(ShooterConstants.kHumanPlayerStationAngle), m_launcherSubsystem
                                )
                ));

                // Go under stage
                m_controllerFun.buttonLb.onTrue(
                        new InstantCommand(
                                () -> new IntakeAngleTimeCommand(m_intakeSubsystem, 0.314).andThen(new InstantCommand(
                                        () -> m_launcherSubsystem.setDesiredLauncherAngle(25), m_launcherSubsystem
                                )).schedule(), m_intakeSubsystem
                        )     
                );

                // Stop Shot Motors
                m_controllerFun.axisLt.onTrue(
                        new InstantCommand(
                                () -> m_launcherSubsystem.stopShotMotors()
                        )
                );

                /*
                 * FUN: CLIMBER BINDINGS 
                 */
                // m_controllerFun.buttonLb.whileTrue(
                //         new RunCommand(
                //                 () -> m_climberSubsystem.setBothSpeeds(0.8)
                //         )
                // );
                // m_controllerFun.axisLt.whileTrue(
                //         new RunCommand(
                //                 () -> m_climberSubsystem.setBothSpeeds(-0.8)
                //         )
                // );

                /*
                 * FUN: TEST BINDINGS
                 */
                // m_controllerFun.buttonLs.onTrue(
                //         new InstantCommand(
                //                 () -> new IntakeToGroundCommand(m_intakeSubsystem).schedule(), m_intakeSubsystem
                //         )
                // );
                // m_controllerFun.buttonRs.onTrue(
                //         new InstantCommand(
                //                 () -> new IntakeToLauncherCommand(m_intakeSubsystem).schedule(), m_intakeSubsystem
                //         )
                // );

                // m_controllerFun.buttonLs.whileTrue(
                //         new RunCommand(
                //                 () -> m_drivetrainSubsystem.PIDTuneMotor()
                //         )
                // );
                // m_controllerFun.buttonRs.whileTrue(
                //         new RunCommand(
                //                 () -> m_drivetrainSubsystem.setAllMotorsToVoltage()
                //         )
                // );

                // m_controllerFun.buttonLs.onTrue(
                //         new InstantCommand(
                //                 () -> new BringClimberDownCommand(m_climberSubsystem).schedule(), m_climberSubsystem
                //         )
                // );
                // m_controllerFun.buttonRs.onTrue(
                //         new InstantCommand(
                //                 () -> new BringClimberUpCommand(m_climberSubsystem).schedule(), m_climberSubsystem
                //         )
                // );



                /** 
                 * 
                 * DRIVE CONTROLLER BINDINGS 
                 * 
                 */

                /*
                 * DRIVE: DRIVETRAIN BINDINGS
                 */

                // Reset Gyro
                m_controllerDrive.povRight.onTrue(
                        new InstantCommand(
                                () -> m_navigationSubsystem.resetOdometry()
                        )
                );

                // Drive
                m_controllerDrive.buttonRb.whileTrue(
                        new RunCommand(
                                () -> m_drivetrainSubsystem.mecanumDrive(0.2, 0, 0)
                        )
                );
                m_controllerDrive.buttonLb.whileTrue(
                        new RunCommand(
                                () -> m_drivetrainSubsystem.mecanumDrive(-0.2, 0, 0)
                        )
                );

                // Rotate
                m_controllerDrive.axisLt.whileTrue(
                        new RunCommand(
                                () -> m_drivetrainSubsystem.mecanumDrive(0, 0, -0.2)                   
                        )
                );
                m_controllerDrive.axisRt.whileTrue(
                        new RunCommand(
                                () -> m_drivetrainSubsystem.mecanumDrive(0, 0, 0.2)
                        )
                );

                // Strafe
                m_controllerDrive.buttonB.whileTrue(
                        new RunCommand(
                                () -> m_drivetrainSubsystem.mecanumDrive(0, 0.2, 0)
                        )
                );
                m_controllerDrive.buttonX.whileTrue(
                        new RunCommand(
                                () -> m_drivetrainSubsystem.mecanumDrive(0, -0.2, 0)
                        )
                );

                /*
                 * DRIVE: CLIMBER BINDINGS
                 */

                m_controllerDrive.buttonA.whileTrue(
                        new SequentialCommandGroup(
                                new AlignToNoteCommand(m_drivetrainSubsystem),
                                new IntakeToGroundCommand(m_intakeSubsystem),
                                new DriveAndIntakeAuto(m_drivetrainSubsystem, m_intakeSubsystem, 20),
                                new IntakeToLauncherCommand(m_intakeSubsystem)
                        )
                );
                

                /** 
                 * 
                 * MANIPULATOR CONTROLLER BINDINGS 
                 * 
                 */

                /*
                 * MANIPULATOR: Intake BINDINGS
                 */

                // Push Intakes
                m_controllerManip.buttonY.whileTrue(
                        new RunCommand(
                                () -> m_intakeSubsystem.setAngularSpeed(-.15)
                        )
                );
                m_controllerManip.buttonA.whileTrue(
                        new RunCommand(
                                () -> m_intakeSubsystem.setAngularSpeed(.15)
                        )
                );
                m_controllerManip.buttonY.onFalse(
                        new RunCommand(
                                () -> m_intakeSubsystem.stopAngularMotor()
                        )
                );
                m_controllerManip.buttonA.onFalse(
                        new RunCommand(
                                () -> m_intakeSubsystem.stopAngularMotor()
                        )
                );

                // Feed
                m_controllerManip.buttonRb.whileTrue(
                        new RunCommand(
                                () -> m_intakeSubsystem.feed()
                        )
                );
                m_controllerManip.buttonRb.onFalse(
                        new RunCommand(
                                () -> m_intakeSubsystem.stopIntakeMotor()
                        )
                );

                // Intake off Ground
                m_controllerManip.buttonLb.whileTrue(
                        new RunCommand(
                                () -> m_intakeSubsystem.setIntakeSpeed(m_intakeSubsystem.getIntakeSpeed())
                        )
                );
                m_controllerManip.buttonLb.onFalse(
                        new RunCommand(
                                () -> m_intakeSubsystem.stopIntakeMotor()
                        )
                );

                // Feed Slow
                m_controllerManip.buttonX.whileTrue(
                        new RunCommand(
                                () -> m_intakeSubsystem.setIntakeSpeed(0.2)
                        )
                );
                m_controllerManip.buttonX.onFalse(
                        new InstantCommand(
                                () -> m_intakeSubsystem.stopIntakeMotor()
                        )
                );

                /*
                 * MANIPULATOR: Launcher BINDINGS
                 */

                // Run Shot Motors
                m_controllerManip.axisRt.whileTrue(
                        new RunCommand(
                                () -> m_launcherSubsystem.setShooterSpeedsDifferential()
                        )
                );
                m_controllerManip.axisRt.onFalse(
                        new RunCommand(
                                () -> m_launcherSubsystem.stopShotMotors()
                        )
                );

                // Intake through Launcher
                m_controllerManip.axisLt.whileTrue(
                        new RunCommand(
                                () -> m_launcherSubsystem.setShooterSpeed(-0.2)
                        )
                );
                m_controllerManip.axisLt.onFalse(
                        new RunCommand(
                                () -> m_launcherSubsystem.stopShotMotors()
                        )
                );

                // Push Launcher
                m_controllerManip.povUp.whileTrue(
                        new RunCommand(
                                () -> m_launcherSubsystem.pushLauncherUp()
                        )
                );
                m_controllerManip.povUp.onFalse(
                        new RunCommand(
                                () -> m_launcherSubsystem.stopAngularMotors()
                        )
                );
                m_controllerManip.povDown.whileTrue(
                        new RunCommand(
                                () -> m_launcherSubsystem.pushLauncherDown()
                        )
                );
                m_controllerManip.povDown.onFalse(
                        new RunCommand(
                                () -> m_launcherSubsystem.stopAngularMotors()
                        )
                );

                // Shoot Slow
                m_controllerManip.povLeft.whileTrue(
                        new RunCommand(
                                () -> m_launcherSubsystem.setShooterSpeed(.2)
                        )
                );
                m_controllerManip.povLeft.onFalse(
                        new RunCommand(
                                () -> m_launcherSubsystem.stopShotMotors()
                        )
                );
        }

        /**
         * Used to pass the autonomous command to the main {@link Robot} class.
         *
         * @return The command to run in autonomous.
         */
        public Command getAutonomousInitCommand() {
                Command selectedCommand = m_autonomousChooser.getSelected();

                // Cancel and clear all existing commands.
                CommandScheduler.getInstance().cancelAll();
                CommandScheduler.getInstance().clearComposedCommands();

                return m_autonomousInitCommand.andThen(selectedCommand);
        }

        /**
         * Used to pass the teleoperated init command to the main {@link Robot} class.
         *
         * @return The command to initialize the teleoperated mode.
         */
        public Command getTeleoperatedInitCommand() {
                return m_teleoperatedInitCommand;
        }


        // Brian's idea
        private double getBrianY(Hand kHand) {
                return (m_kidController) ? m_controllerDrive.getIntensityYZoned(kHand) : m_controllerManip.getIntensityYZoned(kHand);
        }
        private double getBrianX(Hand kHand) {
                return (m_kidController) ? m_controllerDrive.getIntensityXZoned(kHand) : m_controllerManip.getIntensityXZoned(kHand);
        }
        private void toogleKidController() {
                m_kidController = !m_kidController;
        }
}
