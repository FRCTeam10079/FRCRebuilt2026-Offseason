package frc.robot.constants;

public class HeadingControllerConstants {
  // SNAP gains - used for initial target acquisition (high aggression).
  public static final double SNAP_KP = 0.0225;
  public static final double SNAP_KI = 0.0;
  public static final double SNAP_KD = 0.00025;

  // MAINTAIN gains - used to hold heading while driving.
  // Set to the same as SNAP as no issues have arisen in testing with these
  public static final double MAINTAIN_KP = 0.0225;
  public static final double MAINTAIN_KI = 0.0;
  public static final double MAINTAIN_KD = 0.00025;

  // Tightened from 2.0 to 1.5 deg to 1 deg, 0.5 deg appeared to work
  // but barely was maintaining within the tolerance
  public static final double HEADING_TOLERANCE_DEGREES = 1;

  // If the heading error exceeds this while in MAINTAIN, re-enter SNAP.
  // This handles sudden large heading changes (e.g. driver reverses direction)
  // that the lower MAINTAIN gains can't recover from quickly enough.
  // 8 deg is conservative - can tighten to 5 deg after initial validation.
  public static final double RESNAP_THRESHOLD_DEGREES = 4.0;

  // ==================== LAUNCH MODE HEADING CONTROL ====================
  // These are used by the shoot-on-the-move heading controller.
  // The launch controller uses PD + angular velocity feedforward (NOT the
  // SNAP/MAINTAIN PID).
  // Gains are in radians (not degrees) - much more aggressive than SNAP/MAINTAIN.
  //
  // MA (6328) uses kP=8.0, kD=0.5 with radians. We use the same as a starting
  // point.

  /**
   * P gain for launch-mode heading control (rad/s output per radian of error).
   */
  public static final double LAUNCH_KP = 8.2;

  /**
   * D gain for launch-mode heading control (rad/s output per rad/s velocity
   * error).
   */
  public static final double LAUNCH_KD = 0.7;

  protected HeadingControllerConstants() {
  }
}
