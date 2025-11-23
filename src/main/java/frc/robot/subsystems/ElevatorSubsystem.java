// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.gos.lib.properties.GosDoubleProperty;
import com.gos.lib.properties.pid.PidProperty;
import com.gos.lib.rev.properties.pid.RevPidPropertyBuilder;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLimitSwitch;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.trajectory.TrapezoidProfile.State;
import edu.wpi.first.networktables.TimestampedDouble;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ElevatorConstants;



public class ElevatorSubsystem extends SubsystemBase {

  private SparkMax topMotor;
  private SparkMax bottomMotor;
  private SparkLimitSwitch limitSwitch;
  private RelativeEncoder encoder;
  private SparkClosedLoopController closedLoopController;
  private double targetHeight;
  private int manualTarget;
  private PidProperty pidElevatorPosition;
  private PidProperty pidElevatorVelocity;
  private GosDoubleProperty gravityFeedforward;
  private GosDoubleProperty maxV;
  private GosDoubleProperty maxA;
  private GosDoubleProperty manualSpeed;
  private TrapezoidProfile positionProfile;
  private TrapezoidProfile manualProfile;



  public ElevatorSubsystem() {
    topMotor = new SparkMax(ElevatorConstants.topCANMotorId, MotorType.kBrushless);
    bottomMotor = new SparkMax(ElevatorConstants.bottomCANMotorId, MotorType.kBrushless);
    topMotor.configure(ElevatorConstants.motorConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    bottomMotor.configure(ElevatorConstants.motorConfig.follow(topMotor, true), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    limitSwitch = topMotor.getReverseLimitSwitch();
    encoder = topMotor.getEncoder();
    encoder.setPosition(0);
    closedLoopController = topMotor.getClosedLoopController();
    targetHeight = ElevatorConstants.posDown;
    manualTarget = 0;
    
    pidElevatorPosition = new RevPidPropertyBuilder("pidElevatorPosition", false, topMotor, DriveConstants.motorConfig, ClosedLoopSlot.kSlot0)
      .addP(0)
      .addI(0)
      .addD(0)
      .addFF(0)
      .build();
    pidElevatorVelocity = new RevPidPropertyBuilder("pidElevatorVelocity", false, topMotor, DriveConstants.motorConfig, ClosedLoopSlot.kSlot1)
      .addP(0)
      .addI(0)
      .addD(0)
      .addFF(0)
      .build();
    gravityFeedforward = new GosDoubleProperty(false, "gravityFeedforwardPercent", 0);
    maxV = new GosDoubleProperty(false, "elevatorMaxV", ElevatorConstants.maxVelocity);
    maxA = new GosDoubleProperty(false, "elevatorMaxA", ElevatorConstants.maxAcceleration);
    manualSpeed = new GosDoubleProperty(false, "elevatorManualSpeed", ElevatorConstants.manualSpeed);

    setTargetHeight(ElevatorConstants.posDown);
    
    positionProfile = new TrapezoidProfile(new Constraints(maxV.getValue(), maxA.getValue()));
    manualProfile = new TrapezoidProfile(new Constraints(manualSpeed.getValue(), maxA.getValue()));

  }



  public boolean isLimitSwitchTriggered() {
    return limitSwitch.isPressed();
  }

  public double getCurrentHeight() {
    return encoder.getPosition();
  }

  public Command commandStopAndReset() {
    return runOnce(() -> {
      topMotor.set(0);
      encoder.setPosition(0);
    });
  }

  public void stop() {
    this.targetHeight = encoder.getPosition();
    closedLoopController.setReference(targetHeight, ControlType.kMAXMotionPositionControl, ClosedLoopSlot.kSlot0, gravityFeedforward.getValue(), ArbFFUnits.kPercentOut);
  }

  public void setTargetHeight(double targetHeight) {
    this.targetHeight = targetHeight;
    closedLoopController.setReference(targetHeight, ControlType.kMAXMotionPositionControl, ClosedLoopSlot.kSlot0, gravityFeedforward.getValue(), ArbFFUnits.kPercentOut);
  }

  @Override
  public void periodic() {
    pidElevatorPosition.updateIfChanged();
    pidElevatorVelocity.updateIfChanged();
  }

  @Override
  public void simulationPeriodic() {}


  public Command commandElevatorTo(double height) {
    return runOnce(() -> setTargetHeight(height));
  }

  public Command commandManual(boolean up) {
    return startEnd(
      () -> {
        double velocity = up ? ElevatorConstants.manualSpeed : -ElevatorConstants.manualSpeed;
        closedLoopController.setReference(velocity, ControlType.kMAXMotionVelocityControl, ClosedLoopSlot.kSlot1, gravityFeedforward.getValue(), ArbFFUnits.kPercentOut);
      }, 
      () -> {closedLoopController.setReference(0, ControlType.kMAXMotionVelocityControl, ClosedLoopSlot.kSlot1, gravityFeedforward.getValue(), ArbFFUnits.kPercentOut);});
  }

  public Command ElevatorPositionControl(ElevatorSubsystem elevator) {
    return new FunctionalCommand(
      () -> {},
      () -> {},
      (Boolean interrupted) -> {},
      () -> {return false;},
      elevator
    );
  }
}