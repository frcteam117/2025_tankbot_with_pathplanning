// // Copyright (c) FIRST and other WPILib contributors.
// // Open Source Software; you can modify and/or share it under the terms of
// // the WPILib BSD license file in the root directory of this project.

// // package frc.robot.commands;

// // import frc.robot.subsystems.ExampleSubsystem;
// // import edu.wpi.first.wpilibj2.command.Command;

// // /** An example command that uses an example subsystem. */
// // public class ExampleCommand extends Command {
// //   @SuppressWarnings({"PMD.UnusedPrivateField", "PMD.SingularField"})
// //   private final ExampleSubsystem m_subsystem;

// //   /**
// //    * Creates a new ExampleCommand.
// //    *
// //    * @param subsystem The subsystem used by this command.
// //    */
// //   public ExampleCommand(ExampleSubsystem subsystem) {
// //     m_subsystem = subsystem;
// //     // Use addRequirements() here to declare subsystem dependencies.
// //     addRequirements(subsystem);
// //   }

// //   // Called when the command is initially scheduled.
// //   @Override
// //   public void initialize() {}

// //   // Called every time the scheduler runs while the command is scheduled.
// //   @Override
// //   public void execute() {}

// //   // Called once the command ends or is interrupted.
// //   @Override
// //   public void end(boolean interrupted) {}

// //   // Returns true when the command should end.
// //   @Override
// //   public boolean isFinished() {
// //     return false;
// //   }
// // }



// // Load the path we want to pathfind to and follow
// PathPlannerPath path = PathPlannerPath.fromPathFile("Example Human Player Pickup");

// // Create the constraints to use while pathfinding. The constraints defined in the path will only be used for the path.
// PathConstraints constraints = new PathConstraints(
//         3.0, 4.0,
//         Units.degreesToRadians(540), Units.degreesToRadians(720));

// // Since AutoBuilder is configured, we can use it to build pathfinding commands
// Command pathfindingCommand = AutoBuilder.pathfindThenFollowPath(
//         path,
//         constraints);









// // Create a list of waypoints from poses. Each pose represents one waypoint.
// // The rotation component of the pose should be the direction of travel. Do not use holonomic rotation.
// List<Waypoint> waypoints = PathPlannerPath.waypointsFromPoses(
//         new Pose2d(1.0, 1.0, Rotation2d.fromDegrees(0)),
//         new Pose2d(3.0, 1.0, Rotation2d.fromDegrees(0)),
//         new Pose2d(5.0, 3.0, Rotation2d.fromDegrees(90))
// );

// PathConstraints constraints = new PathConstraints(3.0, 3.0, 2 * Math.PI, 4 * Math.PI); // The constraints for this path.
// // PathConstraints constraints = PathConstraints.unlimitedConstraints(12.0); // You can also use unlimited constraints, only limited by motor torque and nominal battery voltage

// // Create the path using the waypoints created above
// PathPlannerPath path = new PathPlannerPath(
//         waypoints,
//         constraints,
//         null, // The ideal starting state, this is only relevant for pre-planned paths, so can be null for on-the-fly paths.
//         new GoalEndState(0.0, Rotation2d.fromDegrees(-90)) // Goal end state. You can set a holonomic rotation here. If using a differential drivetrain, the rotation will have no effect.
// );

// // Prevent the path from being flipped if the coordinates are already correct
// path.preventFlipping = true;










// public class DriveSubsystem extends SubsystemBase {
//     public DriveSubsystem() {
//       // All other subsystem initialization
//       // ...
  
//       // Load the RobotConfig from the GUI settings. You should probably
//       // store this in your Constants file
//       RobotConfig config;
//       try{
//         config = RobotConfig.fromGUISettings();
//       } catch (Exception e) {
//         // Handle exception as needed
//         e.printStackTrace();
//       }
  
//       // Configure AutoBuilder last
//       AutoBuilder.configure(
//               this::getPose, // Robot pose supplier
//               this::resetPose, // Method to reset odometry (will be called if your auto has a starting pose)
//               this::getRobotRelativeSpeeds, // ChassisSpeeds supplier. MUST BE ROBOT RELATIVE
//               (speeds, feedforwards) -> driveRobotRelative(speeds), // Method that will drive the robot given ROBOT RELATIVE ChassisSpeeds. Also optionally outputs individual module feedforwards
//               new PPLTVController(0.02), // PPLTVController is the built in path following controller for differential drive trains
//               config, // The robot configuration
//               () -> {
//                 // Boolean supplier that controls when the path will be mirrored for the red alliance
//                 // This will flip the path being followed to the red side of the field.
//                 // THE ORIGIN WILL REMAIN ON THE BLUE SIDE
  
//                 var alliance = DriverStation.getAlliance();
//                 if (alliance.isPresent()) {
//                   return alliance.get() == DriverStation.Alliance.Red;
//                 }
//                 return false;
//               },
//               this // Reference to this subsystem to set requirements
//       );
//     }
//   }













//   public class RobotContainer() {
//     public RobotContainer() {
//         // Subsystem initialization
//         swerve = new Swerve();
//         exampleSubsystem = new ExampleSubsystem();

//         autoCommand = new PathPlannerAuto("Example Auto");
//         // PathPlannerAuto can also be created with a custom command
//         // autoCommand = new PathPlannerAuto(new CustomAutoCommand());

//         // Bind to different auto triggers
//         autoCommand.isRunning().onTrue(Commands.print("Example Auto started"));
//         autoCommand.timeElapsed(5).onTrue(Commands.print("5 seconds passed"));
//         autoCommand.timeRange(6, 8).whileTrue(Commands.print("between 6 and 8 seconds"));
//         autoCommand.event("Example Event Marker").onTrue(Commands.print("passed example event marker"));
//         autoCommand.pointTowardsZone("Speaker").onTrue(Commands.print("aiming at speaker"));
//         autoCommand.activePath("Example Path").onTrue(Commands.print("started following Example Path"));
//         autoCommand.nearFieldPosition(new Translation2d(2, 2), 0.5).whileTrue(Commands.print("within 0.5m of (2, 2)"));
//         autoCommand.inFieldArea(new Translation2d(2, 2), new Translation2d(4, 4)).whileTrue(Commands.print("in area of (2, 2) - (4, 4)"));

//         // Do all other initialization
//         configureButtonBindings();

//         // ...
//     }
// }