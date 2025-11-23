// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.IntakeConstants;

public class IntakeSubsystem extends SubsystemBase {

  private SparkMax motor = new SparkMax(IntakeConstants.CANMotorId, MotorType.kBrushless);

  public IntakeSubsystem() {
    motor.configure(IntakeConstants.motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  public Command outtakeCoral() {
    return runOnce(() -> motor.set(.18));
  }

  public Command outtakeAlgae() {
    return runOnce(() -> motor.set(1));
  }

  public Command stop() {
    return runOnce(() -> motor.set(0));
  }

  public Command intakeAlgae() {
    return runOnce(() -> motor.set(-1));
  }

  /**
   * An example method querying a boolean state of the subsystem (for example, a digital sensor).
   *
   * @return value of some boolean subsystem state, such as a digital sensor.
   */
  public boolean exampleCondition() {
    // Query some boolean state, such as a digital sensor.
    return false;
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }
}
