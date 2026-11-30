// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.drive.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.Vision;

/**
 * Convenience commands for aligning to AprilTags with specific distances
 */
public class AlignToTagWithDistance {

  /**
   * Creates a command to align to a tag and stop 1 meter away from it
   *
   * @param drivetrain The swerve drivetrain subsystem
   * @param vision The vision subsystem
   * @return Command that aligns to the tag and stops 1 meter away
   */
  public static Command alignOneMeterAway(CommandSwerveDrivetrain drivetrain, Vision vision) {
    // Calculate offset to position 1 meter away from the tag (backwards from tag direction)
    // This assumes we're facing the tag, so 1 meter back would be in the opposite direction
    return new AlignToAprilTag(drivetrain, vision, -1.0, 0.0);
  }

  /**
   * Creates a command to align to a tag and stop at a specific offset distance
   *
   * @param drivetrain The swerve drivetrain subsystem
   * @param vision The vision subsystem
   * @param offsetX Offset in X direction (meters) from tag center
   * @param offsetY Offset in Y direction (meters) from tag center
   * @return Command that aligns to the tag with custom offset
   */
  public static Command alignWithOffset(CommandSwerveDrivetrain drivetrain, Vision vision,
                                       double offsetX, double offsetY) {
    return new AlignToAprilTag(drivetrain, vision, offsetX, offsetY);
  }

  /**
   * Creates a command to align to a tag and stop at a specific distance in front of it
   *
   * @param drivetrain The swerve drivetrain subsystem
   * @param vision The vision subsystem
   * @param distanceMeters Distance from tag center (positive = in front, negative = behind)
   * @return Command that aligns to the tag and stops at specified distance
   */
  public static Command alignWithDistance(CommandSwerveDrivetrain drivetrain, Vision vision,
                                         double distanceMeters) {
    // Position at specified distance from tag (in direction robot is facing)
    return new AlignToAprilTag(drivetrain, vision, distanceMeters, 0.0);
  }

  /**
   * Creates a command to align to a tag and stop at a specific distance using constants
   *
   * @param drivetrain The swerve drivetrain subsystem
   * @param vision The vision subsystem
   * @param distanceMeters Distance from tag center (positive = in front, negative = behind)
   * @return Command that aligns to the tag and stops at specified distance
   */
  public static Command alignWithDistanceConstant(CommandSwerveDrivetrain drivetrain, Vision vision,
                                                 double distanceMeters) {
    return new AlignToAprilTag(drivetrain, vision, distanceMeters, 0.0);
  }
}