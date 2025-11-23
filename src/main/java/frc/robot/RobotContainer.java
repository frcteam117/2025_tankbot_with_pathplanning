// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.CommandOnFly;
import frc.robot.commands.JoystickDrive;
import frc.robot.subsystems.ArmSubsystem;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.subsystems.IntakeSubsystem;

import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandPS5Controller;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final DriveSubsystem drive = new DriveSubsystem();
  private final ElevatorSubsystem elevator = new ElevatorSubsystem();
  private final ArmSubsystem arm = new ArmSubsystem();
  private final IntakeSubsystem intake = new IntakeSubsystem();

  // Replace with CommandPS4Controller or CommandJoystick if needed
  private final CommandPS5Controller driverController =
      new CommandPS5Controller(OperatorConstants.kDriverControllerPort);
  private final CommandJoystick operatorBoard = 
      new CommandJoystick(OperatorConstants.kOperatorBoardPort);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    NamedCommands.registerCommand("setPose2Reef", drive.setPose2Reef());
    NamedCommands.registerCommand("raise2Coral", arm.commandArmTo(ArmConstants.posAuto));
    NamedCommands.registerCommand("outtakeCoral", intake.outtakeCoral());
    NamedCommands.registerCommand("raise2LowAlgae", arm.commandArmTo(ArmConstants.posDown));
    NamedCommands.registerCommand("intakeAlgae", intake.intakeAlgae());
    NamedCommands.registerCommand("lowerClaw", arm.commandArmTo(ArmConstants.posStow));
    NamedCommands.registerCommand("raise2Barge", arm.commandArmTo(ArmConstants.posUp));
    NamedCommands.registerCommand("outtakeAlgae", intake.outtakeAlgae());

    drive.setDefaultCommand(new JoystickDrive(drive, () -> {return driverController.getRawAxis(1);}, () -> {return driverController.getRawAxis(0);}, elevator::getCurrentHeight));
    // Configure the trigger bindings
    configureBindings();
  }

  private void configureBindings() {
    driverController.L1().onTrue(intake.intakeAlgae());
    driverController.R1().onTrue(intake.outtakeAlgae()).onFalse(intake.stop());
    driverController.povUp().whileTrue(elevator.commandManual(true));
    driverController.povDown().whileTrue(elevator.commandManual(false));
    driverController.R2().whileTrue(arm.commandManual(true)).onFalse(arm.commandStop());
    driverController.L2().whileTrue(arm.commandManual(false)).onFalse(arm.commandStop());
    driverController.triangle().onTrue(Commands.runOnce(() -> {}).finallyDo(() -> drive.pathToReef(drive::getPose, driverController.triangle()::getAsBoolean).schedule()));
    driverController.square().whileTrue(Commands.runOnce(() -> {}).finallyDo(() -> drive.pathToReef(drive::getPose, driverController.square()::getAsBoolean).schedule()));
    driverController.circle().onTrue(drive.commandResetPoseWithVision());
    driverController.cross().onTrue(Commands.none());
    Trigger elevatorLimitSwitch = new Trigger(elevator::isLimitSwitchTriggered);
    elevatorLimitSwitch.onTrue(elevator.commandStopAndReset());
    Trigger armLimits = new Trigger(arm::exceededLimits);
    armLimits.onTrue(arm.commandStop());

    operatorBoard.button(1).onTrue(elevator.commandElevatorTo(ElevatorConstants.posDown).alongWith(arm.commandArmTo(ArmConstants.posDown)));
    operatorBoard.button(2).onTrue(elevator.commandElevatorTo(ElevatorConstants.posAlgaeOnCoral).alongWith(arm.commandArmTo(ArmConstants.posDown)));
    operatorBoard.button(3).onTrue(elevator.commandElevatorTo(ElevatorConstants.posAlgaeOnReef1).alongWith(arm.commandArmTo(ArmConstants.posDown)));
    operatorBoard.button(4).onTrue(elevator.commandElevatorTo(ElevatorConstants.posAlgaeOnReef2).alongWith(arm.commandArmTo(ArmConstants.posDown)));
    operatorBoard.button(5).onTrue(elevator.commandElevatorTo(ElevatorConstants.posProcessor).alongWith(arm.commandArmTo(ArmConstants.posDown)));
    operatorBoard.button(6).onTrue(elevator.commandElevatorTo(ElevatorConstants.posBarge).alongWith(arm.commandArmTo(ArmConstants.posUp)));
    operatorBoard.button(7).onTrue(elevator.commandElevatorTo(ElevatorConstants.posDown).alongWith(arm.commandArmTo(ArmConstants.posStow)));
    operatorBoard.button(8).onTrue(elevator.commandElevatorTo(ElevatorConstants.posDown).alongWith(arm.commandArmTo(ArmConstants.posStart)));
  }

  public Command teleopCommand() {
    return new Command() {
      
    };
  }

  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return new PathPlannerAuto("New Auto");
  }

}
