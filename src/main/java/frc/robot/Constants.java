// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.MAXMotionConfig.MAXMotionPositionMode;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class RobotConstants {
    public static final double nominalVoltage = 12;
    public static final double trackWidthInMeters = 0.551;
    public static final double timeStepSeconds = 0.02;
  }



  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
    public static final int kOperatorBoardPort = 1;
  }



  public static class GyroConstants {
    public static final double kVoltsPerDegreePerSecond = 0.0128; // check this value
  }



  public static class CameraConstants {
    public static final AprilTagFieldLayout kTagLayout = AprilTagFieldLayout.loadField(AprilTagFields.kDefaultField);
    public static final Transform3d kRobotToCam = new Transform3d(new Translation3d(
      Units.inchesToMeters(12), 
      Units.inchesToMeters(6.25), 
      Units.inchesToMeters(17.5)), 
      new Rotation3d(0, 0, 0));

    public static final double zError = .7;
    public static final double horizontalError = 1.3;
    public static final double angleError = .7;
  }



  public static class DriveConstants {
    public static final int lfCANMotorId = 17;
    public static final int lbCANMotorId = 6;
    public static final int rfCANMotorId = 4;
    public static final int rbCANMotorId = 21;
    public static final SparkMaxConfig motorConfig = new SparkMaxConfig();

    public static final double metersPerMotorRotation = (1 / 8.46) * (6 * 3.14159265) * (0.0254); // (wheel rot / motor rot) * (inch / wheel rot) * (meter / inch)

    public static final double autoDistance = 0;

    public static final double maxLinSpeedmps = 4;
    public static final double maxAngSpeedradps = 3;
    

    static {

      motorConfig
        .smartCurrentLimit(40,40)
        .voltageCompensation(RobotConstants.nominalVoltage)
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        // Set PID values for position control
        .pidf(0.0, 0.0, 0.0, 0.00309224258681,ClosedLoopSlot.kSlot0)
        //.outputRange(-1, 1)
        /*.maxMotion
        // Set MAXMotion parameters for position control
        .maxVelocity(25)
        .maxAcceleration(50)
        .allowedClosedLoopError(0.0005)
        .positionMode(MAXMotionPositionMode.kMAXMotionTrapezoidal)*/;
      motorConfig.encoder
        .positionConversionFactor(metersPerMotorRotation)
        .velocityConversionFactor(metersPerMotorRotation / 60);

    }
  }



  public static class IntakeConstants {
    public static final int CANMotorId = 2;
    public static final SparkMaxConfig motorConfig = new SparkMaxConfig();
    static {
      motorConfig
        .smartCurrentLimit(40)
        .voltageCompensation(RobotConstants.nominalVoltage)
        .inverted(true);
    }
  }



  public static class ArmConstants {
    public static final int CANMotorId = 20;
    public static final double degreesPerEncoderTick = 1;
    public static final SparkMaxConfig motorConfig = new SparkMaxConfig();

    public static final double manualSpeed = .13;

    public static final double positionP = .8;
    public static final double positionI = 0.0;
    public static final double positionD = 0.03;
    public static final double positionFF = 0.0;
    public static final double velocityP = 0.03;
    public static final double velocityI = 0.0;
    public static final double velocityD = 0.0;
    public static final double velocityFF = 0.0;

    public static final double maxOutput = 1;

    public static final double posUp = 0.36;
    public static final double posDown = .143;
    public static final double posStow = 0.29;
    public static final double posStart = .38;
    public static final double posAuto = .26;

    static {
      motorConfig
        .smartCurrentLimit(15,15)
        .voltageCompensation(RobotConstants.nominalVoltage)
        .closedLoop
        .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
        // Set PID values for position control
        .pidf(positionP, positionI, positionD, positionFF, ClosedLoopSlot.kSlot0)
        .pidf(velocityP, velocityI, velocityD, velocityFF, ClosedLoopSlot.kSlot1)
        .outputRange(-maxOutput, maxOutput)
        .maxMotion
        // Set MAXMotion parameters for position control
        .maxVelocity(.5)
        .maxAcceleration(1)
        .allowedClosedLoopError(0.0005)
        .positionMode(MAXMotionPositionMode.kMAXMotionTrapezoidal);
      motorConfig.encoder
        .positionConversionFactor(degreesPerEncoderTick)
        .velocityConversionFactor(degreesPerEncoderTick / 60);
    }
  }



  public static class ElevatorConstants {
    public static final int topCANMotorId = 10;
    public static final int bottomCANMotorId = 11;
    public static final SparkMaxConfig motorConfig = new SparkMaxConfig();

    public static final double upperLimit = 55; //please tune to the actual limit
    public static final double lowerLimit = 0;
    public static final double manualSpeed = 15;
    public static final double gravityFeedforwardPercent = 0;
    public static final double maxVelocity = 30;
    public static final double maxAcceleration = 50;

    public static final double positionP = 0.02;
    public static final double positionI = 0.0;
    public static final double positionD = 0.001;
    public static final double positionFF = 0.0;
    public static final double velocityP = 0.001;
    public static final double velocityI = 0.0;
    public static final double velocityD = 0.0;
    public static final double velocityFF = 0.0;

    public static final double maxOutput = 1;

    public static final double posDown = 0;
    public static final double posProcessor = 8.83;
    public static final double posAlgaeOnCoral = 12.92;
    public static final double posAlgaeOnReef1 = 31;
    public static final double posAlgaeOnReef2 = 47;
    public static final double posBarge = 53;
    public static final double posAutoCoral = 29;

    static {
      motorConfig
        .smartCurrentLimit(20,40)
        .voltageCompensation(RobotConstants.nominalVoltage)
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        // Set PID values for position control
        .pidf(positionP, positionI, positionD, positionFF, ClosedLoopSlot.kSlot0)
        .pidf(velocityP, velocityI, velocityD, velocityFF, ClosedLoopSlot.kSlot1)
        .outputRange(-maxOutput, maxOutput)
        .maxMotion
        // Set MAXMotion parameters for position control
        .maxVelocity(maxVelocity)
        .maxAcceleration(maxAcceleration)
        .allowedClosedLoopError(0.0005)
        .positionMode(MAXMotionPositionMode.kMAXMotionTrapezoidal, ClosedLoopSlot.kSlot0);
      motorConfig.encoder
        .positionConversionFactor(1)
        .velocityConversionFactor(1.0 / 60.0);
    }
  }
}

