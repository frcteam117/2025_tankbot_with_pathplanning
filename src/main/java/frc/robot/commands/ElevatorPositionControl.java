package frc.robot.commands;

import frc.robot.subsystems.ElevatorSubsystem;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;

import edu.wpi.first.wpilibj2.command.Command;



public class ElevatorPositionControl extends Command {
  private final ElevatorSubsystem elevator;

  public ElevatorPositionControl(ElevatorSubsystem elevator) {
    this.elevator = elevator;

    addRequirements(elevator);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {}

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    // closedLoopController.setReference(
    //   elevator.targetHeight,
    //   ControlType.kPosition,
    //   ClosedLoopSlot.kSlot0,
    //   gravityFeedforward.getValue(),
    //   ArbFFUnits.kPercentOut);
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