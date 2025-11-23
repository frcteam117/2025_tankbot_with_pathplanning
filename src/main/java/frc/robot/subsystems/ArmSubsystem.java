// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.gos.lib.properties.GosDoubleProperty;
import com.gos.lib.properties.pid.PidProperty;
import com.gos.lib.rev.properties.pid.RevPidPropertyBuilder;
import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.DriveConstants;

public class ArmSubsystem extends SubsystemBase {

  private SparkMax motor;
  private AbsoluteEncoder encoder;
  private SparkClosedLoopController closedLoopController;
  private double targetAngle;
  private PidProperty pidArmPosition;
  private PidProperty pidArmVelocity;
  private GosDoubleProperty manualSpeed;



  public ArmSubsystem() {
    motor = new SparkMax(ArmConstants.CANMotorId, MotorType.kBrushless);
    motor.configure(ArmConstants.motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    encoder = motor.getAbsoluteEncoder();
    closedLoopController = motor.getClosedLoopController();
    targetAngle = ArmConstants.posStart;//rotations
    pidArmPosition = new RevPidPropertyBuilder("pidArmPosition", false, motor, DriveConstants.motorConfig, ClosedLoopSlot.kSlot0)
      .addP(0)
      .addI(0)
      .addD(0)
      .addFF(0)
      .build();
    pidArmVelocity = new RevPidPropertyBuilder("pidArmVelocity", false, motor, DriveConstants.motorConfig, ClosedLoopSlot.kSlot1)
      .addP(0)
      .addI(0)
      .addD(0)
      .addFF(0)
      .build();
    manualSpeed = new GosDoubleProperty(false, "ArmManualSpeed", .2);
  }



  public double getCurrentAngle() {
    return encoder.getPosition();
  }


  public void setTargetAngle(double rotations) {
    this.targetAngle = rotations;
    closedLoopController.setReference(targetAngle, ControlType.kMAXMotionPositionControl, ClosedLoopSlot.kSlot0, 0, ArbFFUnits.kPercentOut);
  }

  public void stop() {
    this.targetAngle = encoder.getPosition();
    closedLoopController.setReference(targetAngle, ControlType.kMAXMotionPositionControl, ClosedLoopSlot.kSlot0, 0, ArbFFUnits.kPercentOut);
  }

  public boolean exceededLimits() {
    return (encoder.getPosition() < .15) || (encoder.getPosition() > .37);
  } 

  @Override
  public void periodic() {
    pidArmPosition.updateIfChanged();
    pidArmVelocity.updateIfChanged();
    SmartDashboard.putNumber("ArmOutput", motor.getAppliedOutput());
  }

  @Override
  public void simulationPeriodic() {}


  public Command commandArmTo(double rotations) {
    return runOnce(() -> {
      this.targetAngle = rotations;
      closedLoopController.setReference(this.targetAngle, ControlType.kPosition, ClosedLoopSlot.kSlot0, 0, ArbFFUnits.kPercentOut);
    });
  }

  public Command commandManual(boolean up) {
    return startEnd(
      () -> {
        double velocity = up ? manualSpeed.getValue() : -manualSpeed.getValue();
        closedLoopController.setReference(velocity, ControlType.kVelocity, ClosedLoopSlot.kSlot1, 0, ArbFFUnits.kPercentOut);
      }, 
      this::stop);
    
  }

  public Command commandStop() {
    return runOnce(this::stop);
  }
}
