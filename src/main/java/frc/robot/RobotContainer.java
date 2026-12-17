// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import choreo.auto.AutoRoutine;
import choreo.auto.AutoTrajectory;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.commands.DriveCommands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.conveyor.Conveyor;
import frc.robot.subsystems.conveyor.ConveyorIO;
import frc.robot.subsystems.conveyor.ConveyorIOSim;
import frc.robot.subsystems.conveyor.ConveyorIOSparkMax;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterIO;
import frc.robot.subsystems.shooter.ShooterIOSim;
import frc.robot.subsystems.shooter.ShooterIOTalonFX;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionConstants;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

public class RobotContainer {
  // Subsystems
  private final Drive drive;
  private final Vision vision;
  private final Conveyor conveyor;
  private final Shooter shooter;

  private final CommandXboxController controller = new CommandXboxController(0);
  private final LoggedDashboardChooser<Command> autoChooser;
  private final AutoFactory autoFactory;

  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        drive = new Drive(new GyroIOPigeon2(),
            new ModuleIOTalonFX(TunerConstants.FrontLeft),
            new ModuleIOTalonFX(TunerConstants.FrontRight),
            new ModuleIOTalonFX(TunerConstants.BackLeft),
            new ModuleIOTalonFX(TunerConstants.BackRight));

        vision = new Vision(drive::addVisionMeasurement,
            new VisionIOPhotonVision(
                VisionConstants.rightCameraName, VisionConstants.rightCameraTransform),
            new VisionIOPhotonVision(
                VisionConstants.leftCameraName, VisionConstants.leftCameraTransform)
        );

        // conveyor = new Conveyor(new ConveyorIOSparkMax());
        // shooter = new Shooter(new ShooterIOTalonFX());    
        conveyor = new Conveyor(new ConveyorIOSim());
        shooter = new Shooter(new ShooterIOSim());
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive = new Drive(new GyroIO() {},
            new ModuleIOSim(TunerConstants.FrontLeft),
            new ModuleIOSim(TunerConstants.FrontRight),
            new ModuleIOSim(TunerConstants.BackLeft),
            new ModuleIOSim(TunerConstants.BackRight));

        vision = new Vision(drive::addVisionMeasurement,
            new VisionIOPhotonVisionSim(
                VisionConstants.rightCameraName,
                VisionConstants.rightCameraTransform,
                drive::getPose),
            new VisionIOPhotonVisionSim(
                VisionConstants.leftCameraName,
                VisionConstants.leftCameraTransform,
                drive::getPose));

        conveyor = new Conveyor(new ConveyorIOSim());
        shooter = new Shooter(new ShooterIOSim());
        break;

      default:
        // Replayed robot, disable IO implementations
        drive = new Drive(new GyroIO() {},
            new ModuleIO() {},
            new ModuleIO() {},
            new ModuleIO() {},
            new ModuleIO() {});

        vision = new Vision(drive::addVisionMeasurement, new VisionIO() {}, new VisionIO() {});
        conveyor = new Conveyor(new ConveyorIO() {});
        shooter = new Shooter(new ShooterIO() {});
        break;
    }

     autoFactory = new AutoFactory(
            drive::getPose,       // Pose supplier
            drive::setPose,     // Pose consumer (resets odometry at auto start)
            drive::followTrajectory,  // Trajectory follower from Step 2
            true,                      // Flip paths automatically for Red Alliance
            drive                 // Subsystem requirement
        );

        // autoChooser = new AutoChooser(); //needs the correct names and gives error 
        // autoChooser.addRoutine("TwoPieceAuto", this::buildTwoPieceAuto);
        // SmartDashboard.putData("Auto Selector", autoChooser);

    conveyor.setDefaultCommand(conveyor.idle());
    shooter.setDefaultCommand(shooter.clearAndStop());
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

    // Set up SysId routines
    autoChooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

    configureButtonBindings();
  }

  private AutoRoutine buildTwoPieceAuto() {
        AutoRoutine routine = autoFactory.newRoutine("TwoPieceAuto");
        AutoTrajectory leg1 = routine.trajectory("StartToPiece");

        routine.active().onTrue(
            leg1.resetOdometry().andThen(leg1.cmd())
        );

        return routine;
    }

  private void configureButtonBindings() {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(DriveCommands.joystickDrive(drive,
        () -> -controller.getLeftY(),
        () -> -controller.getLeftX(),
        () -> -controller.getRightX()));

    // Lock to 0° when A button is held
    controller.a().whileTrue(DriveCommands.joystickDriveAtAngle(drive,
        () -> -controller.getLeftY(),
        () -> -controller.getLeftX(),
        () -> Rotation2d.kZero));

    // Switch to X pattern when X button is pressed
    controller.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

    // Reset gyro to 0° when B button is pressed
    controller.b().onTrue(Commands.runOnce(
        () -> drive.setPose(new Pose2d(drive.getPose().getTranslation(), Rotation2d.kZero)), drive)
        .ignoringDisable(true));

    controller.povUp().whileTrue(conveyor.convey(() -> 0.75));
    controller.povDown().whileTrue(conveyor.unloadFuel(() -> true));
    controller.rightTrigger().whileTrue(shooter.spinUp(() -> 75.0));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
