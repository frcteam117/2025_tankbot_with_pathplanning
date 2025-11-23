// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;

import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.PhotonPoseEstimator.PoseStrategy;

import com.gos.lib.properties.pid.PidProperty;
import com.gos.lib.rev.properties.pid.RevPidPropertyBuilder;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPLTVController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.util.DriveFeedforwards;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;

import edu.wpi.first.math.estimator.DifferentialDrivePoseEstimator;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelRaceGroup;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WrapperCommand;
import edu.wpi.first.wpilibj2.command.Command.InterruptionBehavior;
import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.CameraConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.RobotConstants;

public class DriveSubsystem extends SubsystemBase {
  AHRS gyro;
  PhotonCamera camera;
  PhotonPoseEstimator photonEstimator;
  Pose2d reasonableVisionPose;

  SlewRateLimiter speedFilter;
  SlewRateLimiter rotationFilter;
  
  private SparkMax leftDriveFront;
  private SparkMax leftDriveRear;
  private SparkMax rightDriveFront;
  private SparkMax rightDriveRear;

  private SparkClosedLoopController leftcontroller;
  private SparkClosedLoopController rightcontroller;
  private RelativeEncoder leftEncoder;
  private RelativeEncoder rightEncoder;

  private DifferentialDriveKinematics kinematics;
  private DifferentialDrivePoseEstimator poseEstimator;

  StructPublisher<Pose3d> publisher;
  private PidProperty pidLeft;
  private PidProperty pidRight;
  private DifferentialDrive robotDrive;



  public DriveSubsystem() {
    
    gyro = new AHRS(NavXComType.kUSB1);
    camera = new PhotonCamera("PC_Camera");
    photonEstimator  = new PhotonPoseEstimator(CameraConstants.kTagLayout, PoseStrategy.MULTI_TAG_PNP_ON_COPROCESSOR, CameraConstants.kRobotToCam);
    reasonableVisionPose = new Pose2d(-3939, -3939, new Rotation2d(-3939));
    publisher = NetworkTableInstance.getDefault().getStructTopic("MyPose", Pose3d.struct).publish();

    speedFilter = new SlewRateLimiter(4.0);
    rotationFilter = new SlewRateLimiter(7.0);

    leftDriveFront = new SparkMax(DriveConstants.lfCANMotorId, MotorType.kBrushless);
    leftDriveRear = new SparkMax(DriveConstants.lbCANMotorId, MotorType.kBrushless);
    rightDriveFront = new SparkMax(DriveConstants.rfCANMotorId, MotorType.kBrushless);
    rightDriveRear = new SparkMax(DriveConstants.rbCANMotorId, MotorType.kBrushless);

    leftDriveFront.configure(new SparkMaxConfig().apply(DriveConstants.motorConfig), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    leftDriveRear.configure(new SparkMaxConfig().apply(DriveConstants.motorConfig).follow(DriveConstants.lfCANMotorId), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    rightDriveFront.configure(new SparkMaxConfig().apply(DriveConstants.motorConfig).inverted(true), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    rightDriveRear.configure(new SparkMaxConfig().apply(DriveConstants.motorConfig).follow(DriveConstants.rfCANMotorId), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    leftcontroller = leftDriveFront.getClosedLoopController();
    rightcontroller = rightDriveFront.getClosedLoopController();
    leftEncoder = leftDriveFront.getEncoder();
    rightEncoder = rightDriveFront.getEncoder();
    leftEncoder.setPosition(0);
    rightEncoder.setPosition(0);

    pidLeft = new RevPidPropertyBuilder("drivepid", false, leftDriveFront, DriveConstants.motorConfig, ClosedLoopSlot.kSlot0)
      .addP(0)
      .addI(0)
      .addD(0)
      .addFF(0.0030922426376491785)
      .build();
    pidRight = new RevPidPropertyBuilder("drivepid", false, rightDriveFront, new SparkMaxConfig().apply(DriveConstants.motorConfig).inverted(true), ClosedLoopSlot.kSlot0)
      .addP(0)
      .addI(0)
      .addD(0)
      .addFF(0.0030922426376491785)
      .build();
    robotDrive = new DifferentialDrive(leftDriveFront, rightDriveFront);



    kinematics = new DifferentialDriveKinematics(RobotConstants.trackWidthInMeters);
    poseEstimator = new DifferentialDrivePoseEstimator(
      kinematics, 
      Rotation2d.fromDegrees(gyro.getAngle()), 
      leftEncoder.getPosition(), 
      rightEncoder.getPosition(), 
      new Pose2d());

    RobotConfig config;
    try{
      config = RobotConfig.fromGUISettings();
      // System.out.println(config);
      AutoBuilder.configure(
        this::getPose, // Robot pose supplier
        this::resetPose, // Method to reset odometry (will be called if your auto has a starting pose)
        this::getRobotRelativeSpeeds, // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
        (speeds, feedforwards) -> driveRobotRelative(speeds, feedforwards), // Method that will drive the robot given ROBOT RELATIVE ChassisSpeeds. Also optionally outputs individual module feedforwards
        new PPLTVController(0.02), // PPLTVController is the built in path following controller for differential drive trains
        config, // The robot configuration
        () -> {
          // Boolean supplier that controls when the path will be mirrored for the red alliance
          // This will flip the path being followed to the red side of the field.
          // THE ORIGIN WILL REMAIN ON THE BLUE SIDE

          var alliance = DriverStation.getAlliance();
          if (alliance.isPresent()) {
            return alliance.get() == DriverStation.Alliance.Red;
          }
          return false;
        },
        this // Reference to this subsystem to set requirements
      );
    } catch (Exception e) {
      // Handle exception as needed
      e.printStackTrace();
    }
  }



  @Override
  public void periodic() {
    pidLeft.updateIfChanged();
    pidRight.updateIfChanged();
    // This method will be called once per scheduler run
    poseEstimator.update(Rotation2d.fromDegrees(gyro.getAngle()), leftEncoder.getPosition(), rightEncoder.getPosition());
    SmartDashboard.putNumber("leftEncoderMetersPerSecond", leftEncoder.getVelocity());
    SmartDashboard.putNumber("rightEncoderMetersPerSecond", rightEncoder.getVelocity());
    SmartDashboard.putNumber("leftEncoderMeters", leftEncoder.getPosition());
    SmartDashboard.putNumber("rightEncoderMeters", rightEncoder.getPosition());
    SmartDashboard.putNumber("leftOutput", leftDriveFront.getAppliedOutput());
    SmartDashboard.putNumber("rightOutput", rightDriveFront.getAppliedOutput());
    // System.out.println(pose);

    Pose2d odmPose = poseEstimator.getEstimatedPosition();

    Optional<EstimatedRobotPose> visionEst = Optional.empty();
    for (var change : camera.getAllUnreadResults()) {
      visionEst = photonEstimator.update(change);
      if (visionEst.isPresent()) {
        Pose3d visPose = visionEst.get().estimatedPose;
        Rotation3d visRot = visPose.getRotation();
        // System.out.println("estimate: " + visPose);
        publisher.set(visPose);
        if (Math.abs(visPose.getZ()) < CameraConstants.zError 
         && Math.sqrt(visRot.getX()*visRot.getX() + visRot.getY()*visRot.getY()) < CameraConstants.angleError) {
          this.reasonableVisionPose = visPose.toPose2d();
          if (Math.abs(visPose.getX() - odmPose.getX()) < CameraConstants.horizontalError
           && Math.abs(visPose.getY() - odmPose.getY()) < CameraConstants.horizontalError) {
            poseEstimator.addVisionMeasurement(visPose.toPose2d(),visionEst.get().timestampSeconds);
          }
        }
      }
    }
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }



  /**Returns current robot pose from the {@link DifferentialDrivePoseEstimator}*/
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /**Sets robot pose to given {@link Pose2d} */
  public void resetPose(Pose2d newPose) {
    poseEstimator.resetPose(newPose);
  }

  /**Resets the poseEstimator's pose using the last seen AprilTag.
   * <p>Recommended for resetting odometry when putting the robot on the field.
   */
  public Command commandResetPoseWithVision() {
    return runOnce(() -> {
    if (reasonableVisionPose != new Pose2d(-3939, -3939, new Rotation2d(-3939))) {
      poseEstimator.resetPose(reasonableVisionPose);
    }});
  }

  /**Returns the current robot velocity as wpimath ChassisSpeeds */
  public ChassisSpeeds getRobotRelativeSpeeds() {
    return kinematics.toChassisSpeeds(
      new DifferentialDriveWheelSpeeds(
        leftEncoder.getVelocity(),
        rightEncoder.getVelocity()));
  }

  public void driveRobotRelative(ChassisSpeeds speeds, DriveFeedforwards feedforwards) {
    DifferentialDriveWheelSpeeds targetWheelSpeeds = kinematics.toWheelSpeeds(speeds);
    SmartDashboard.putNumber("leftMetersPerSecond", targetWheelSpeeds.leftMetersPerSecond);
    SmartDashboard.putNumber("rightMetersPerSecond", targetWheelSpeeds.rightMetersPerSecond);
    leftcontroller.setReference(targetWheelSpeeds.leftMetersPerSecond, ControlType.kVelocity, ClosedLoopSlot.kSlot0,0,ArbFFUnits.kVoltage);
    rightcontroller.setReference(targetWheelSpeeds.rightMetersPerSecond, ControlType.kVelocity, ClosedLoopSlot.kSlot0,0,ArbFFUnits.kVoltage);
  }

  public void driveRobotRelative(ChassisSpeeds speeds) {
    DifferentialDriveWheelSpeeds targetWheelSpeeds = kinematics.toWheelSpeeds(speeds);
    SmartDashboard.putNumber("leftMetersPerSecond", targetWheelSpeeds.leftMetersPerSecond);
    SmartDashboard.putNumber("rightMetersPerSecond", targetWheelSpeeds.rightMetersPerSecond);
    leftcontroller.setReference(targetWheelSpeeds.leftMetersPerSecond, ControlType.kVelocity, ClosedLoopSlot.kSlot0,0,ArbFFUnits.kVoltage);
    rightcontroller.setReference(targetWheelSpeeds.rightMetersPerSecond, ControlType.kVelocity, ClosedLoopSlot.kSlot0,0,ArbFFUnits.kVoltage);
  }

  public void driveManual(double speed, double rotation, double scalespeed, double scalerotation) {
    double s;
    double r;
    double sfiltered = speedFilter.calculate(Math.pow(speed,3));
    if (Math.abs(speed) < .05 && Math.abs(sfiltered) < .05) {
      s = 0;
    } else {
      s = Math.signum(sfiltered) * 0.14 + sfiltered * .86 * scalespeed;
    }

    double rfiltered = rotationFilter.calculate(-Math.pow(rotation, 7) * .9);
    if (Math.abs(rotation) < .05 && Math.abs(rfiltered) < .05) {
      r = 0;
    } else {
      r = Math.signum(rfiltered)*0.22 + rfiltered * .78 * scalerotation;
    }
    // ChassisSpeeds targetSpeeds = new ChassisSpeeds(s * DriveConstants.maxLinSpeedmps,0,r * DriveConstants.maxAngSpeedradps);
    robotDrive.arcadeDrive(s, r);
    // driveRobotRelative(targetSpeeds);
  }

  public Command setPose2Reef() {
    return runOnce(() -> resetPose(new Pose2d(5.823,3.999,new Rotation2d(0.0))));
  }


  public Command pathToReef(Supplier<Pose2d> poseSupplier, BooleanSupplier getButton) {
    Pose2d waypoint;
    Pose2d waypoint1;
    Pose2d waypoint2;
    double x = poseSupplier.get().getX();
    double y = poseSupplier.get().getY();

    if (x < 4.489) {
      if (y < (0.5774 * x) + 1.4343) {
        waypoint = new Pose2d(3.389, 2.1207, Rotation2d.fromDegrees(60));
        waypoint1 = new Pose2d(3.534, 2.373, Rotation2d.fromDegrees(60));
        waypoint2 = new Pose2d(3.809, 2.849, Rotation2d.fromDegrees(60));
      } else if (y < (-0.5774 * x) + 6.6177) {
        waypoint = new Pose2d(2.289, 4.026, Rotation2d.fromDegrees(0));
        waypoint1 = new Pose2d(2.58, 4.026, Rotation2d.fromDegrees(0));
        waypoint2 = new Pose2d(3.13, 4.026, Rotation2d.fromDegrees(0));
      } else {
        waypoint = new Pose2d(3.389, 5.93126, Rotation2d.fromDegrees(300));
        waypoint1 = new Pose2d(3.534, 5.679, Rotation2d.fromDegrees(300));
        waypoint2 = new Pose2d(3.809, 5.203, Rotation2d.fromDegrees(300));
      }
    } else if (x < 8.775) {
      if (y < (-0.5774 * x) + 6.6177) {
        waypoint = new Pose2d(5.589, 2.12074, Rotation2d.fromDegrees(120));
        waypoint1 = new Pose2d(5.444, 2.373, Rotation2d.fromDegrees(120));
        waypoint2 = new Pose2d(5.169, 2.849, Rotation2d.fromDegrees(120));
      } else if (y < (0.5774 * x) + 1.4343) {
        waypoint = new Pose2d(6.689, 4.026, Rotation2d.fromDegrees(180));
        waypoint1 = new Pose2d(6.398, 4.026, Rotation2d.fromDegrees(180));
        waypoint2 = new Pose2d(5.848, 4.026, Rotation2d.fromDegrees(180));
      } else {
        waypoint = new Pose2d(5.589, 5.93126, Rotation2d.fromDegrees(240));
        waypoint1 = new Pose2d(5.444, 5.679, Rotation2d.fromDegrees(240));
        waypoint2 = new Pose2d(5.169, 5.203, Rotation2d.fromDegrees(240));
      }
    } else if (x > 13.061) {
      if (y < (-0.5774 * x) + 11.56677) {
        waypoint = new Pose2d(14.161, 2.12074, Rotation2d.fromDegrees(120));
        waypoint1 = new Pose2d(14.016, 2.373, Rotation2d.fromDegrees(120));
        waypoint2 = new Pose2d(13.741, 2.849, Rotation2d.fromDegrees(120));
      } else if (y < (0.5774 * x) - 3.51477) {
        waypoint = new Pose2d(15.261, 4.026, Rotation2d.fromDegrees(180));
        waypoint1 = new Pose2d(14.97, 4.026, Rotation2d.fromDegrees(180));
        waypoint2 = new Pose2d(14.42, 4.026, Rotation2d.fromDegrees(180));
      } else {
        waypoint = new Pose2d(14.161, 5.93126, Rotation2d.fromDegrees(240));
        waypoint1 = new Pose2d(14.016, 5.679, Rotation2d.fromDegrees(240));
        waypoint2 = new Pose2d(13.741, 5.203, Rotation2d.fromDegrees(240));
      }
    } else if (x > 8.775) {
      if (y < (0.5774 * x) - 3.51477) {
        waypoint = new Pose2d(11.961, 2.12074, Rotation2d.fromDegrees(60));
        waypoint1 = new Pose2d(12.106, 2.373, Rotation2d.fromDegrees(60));
        waypoint2 = new Pose2d(12.381, 2.849, Rotation2d.fromDegrees(60));
      } else if (y < (-0.5774 * x) + 11.56677) {
        waypoint = new Pose2d(10.861, 4.026, Rotation2d.fromDegrees(0));
        waypoint1 = new Pose2d(11.152, 4.026, Rotation2d.fromDegrees(0));
        waypoint2 = new Pose2d(11.702, 4.026, Rotation2d.fromDegrees(0));
      } else {
        waypoint = new Pose2d(11.961, 5.93126, Rotation2d.fromDegrees(300));
        waypoint1 = new Pose2d(12.106, 5.679, Rotation2d.fromDegrees(300));
        waypoint2 = new Pose2d(12.381, 5.203, Rotation2d.fromDegrees(300));
      }
    } else {
      return Commands.none();
    }

    PathConstraints constraints = new PathConstraints(3, 3, 5, 3, 12);
    PathConstraints constraintsSlow = new PathConstraints(1.8, 1.2, 3, 2, 12);
    // PathPlannerPath path =
    //     new PathPlannerPath(
    //         waypoints,
    //         constraints,
    //         null, // The ideal starting state, this is only relevant for pre-planned paths, so
    // can
    //         // be null for on-the-fly paths.
    //         new GoalEndState(
    //             0.0,
    //             Rotation2d.fromDegrees(
    //                 0)) // Goal end state. You can set a holonomic rotation here. If using a
    //         // differential drivetrain, the rotation will have no effect.
    //         );
    // path.preventFlipping = true;
    Command pathCommand =
        AutoBuilder.pathfindToPose(waypoint, constraints, constraintsSlow.maxVelocity());
    PathPlannerAuto pathAuto = new PathPlannerAuto(pathCommand);
    // if (algaePosition == 2) {
    // pathAuto
    //     .nearFieldPosition(waypoint1.getTranslation(), 0.2)
    //     .onTrue(
    //         AutoBuilder.pathfindThenFollowPath(path, constraintsSlow));
    // .alongWith(elevator.commandElevatorTo(ElevatorConstants.posAlgaeOnReef2))
    // .alongWith(arm.commandArmTo(ArmConstants.posDown))
    // .alongWith(intake.intakeAlgae())
    // .withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
    // .until(
    //     () -> {
    //       return !getButton.getAsBoolean();
    //     }));
    // } else {
    // .until(() -> {return !getButton.getAsBoolean();})
    //     );
    // }
    // pathAuto
    // pathAuto.until(
    //     () -> {
    //       return !getButton.getAsBoolean();
    //     });

    WrapperCommand wrapperAuto =
        pathAuto.finallyDo(
            () -> {
              List<Waypoint> waypointsSlow =
                  PathPlannerPath.waypointsFromPoses(poseSupplier.get(), waypoint1, waypoint2);
              PathPlannerPath pathSlow =
                  new PathPlannerPath(
                      waypointsSlow,
                      constraintsSlow,
                      null, // The ideal starting state, this is only relevant for pre-planned
                      // paths, so
                      // can
                      // be null for on-the-fly paths.
                      new GoalEndState(
                          0.0,
                          Rotation2d.fromDegrees(
                              0)) // Goal end state. You can set a holonomic rotation here. If using
                      // a
                      // differential drivetrain, the rotation will have no effect.
                      );
              pathSlow.preventFlipping = true;
              Command pathSlowCommand = AutoBuilder.followPath(pathSlow);
              // .alongWith(elevator.commandElevatorTo(ElevatorConstants.posAlgaeOnReef1))
              // .alongWith(arm.commandArmTo(ArmConstants.posDown))
              // .alongWith(intake.intakeAlgae())
              ParallelRaceGroup pathSlowCommandGroup =
                  pathSlowCommand
                      .withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
                      .onlyWhile(getButton);

              pathSlowCommandGroup.schedule();
            });
    ParallelRaceGroup finalPath =
        wrapperAuto
            .withInterruptBehavior(InterruptionBehavior.kCancelIncoming)
            .until(pathAuto.nearFieldPosition(waypoint1.getTranslation(), 0.65))
            .onlyWhile(getButton);
    return finalPath;
  }
}