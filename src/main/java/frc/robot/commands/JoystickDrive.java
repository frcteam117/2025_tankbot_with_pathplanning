// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import frc.robot.subsystems.DriveSubsystem;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;

/** An example command that uses an example subsystem. */
public class JoystickDrive extends Command {
  @SuppressWarnings({"PMD.UnusedPrivateField", "PMD.SingularField"})
  private final DriveSubsystem drive;
  private final DoubleSupplier leftY;
  private final DoubleSupplier rightX;
  private final DoubleSupplier height;

  /**
   * Creates a new ExampleCommand.
   *
   * @param subsystem The subsystem used by this command.
   */
  public JoystickDrive(DriveSubsystem driveSubsystem, DoubleSupplier getLeftY, DoubleSupplier getRightX, DoubleSupplier getHeight) {
    drive = driveSubsystem;
    this.leftY = getLeftY;
    this.rightX = getRightX;
    this.height = getHeight;
    // Use addRequirements() here to declare subsystem dependencies.
    addRequirements(driveSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    double scaleSpeed = .8 - (.55 * (height.getAsDouble() / 50));
    double scaleRotation = .4 - (.2 * (height.getAsDouble() / 50));
    drive.driveManual(-leftY.getAsDouble(), rightX.getAsDouble(), scaleSpeed, scaleRotation);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {}

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
