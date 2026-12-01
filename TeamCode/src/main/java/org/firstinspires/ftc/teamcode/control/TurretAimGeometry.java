package org.firstinspires.ftc.teamcode.control;

/** Field-frame aiming geometry; angles are degrees CCW and distances share one unit. */
public final class TurretAimGeometry {
  private static final double MIN_TARGET_DISTANCE = 1e-9;

  private TurretAimGeometry() { }

  /** Select the right-side target using an explicitly configured field axis and boundary. */
  public static boolean rightSide(double x, double y, boolean splitOnX,
      double boundary, boolean rightOnGreaterSide) {
    if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(boundary)) {
      throw new IllegalArgumentException("Invalid field position or boundary");
    }
    double splitCoordinate = splitOnX ? x : y;
    boolean onGreaterSide = splitCoordinate >= boundary;
    return onGreaterSide == rightOnGreaterSide;
  }

  /** Returns NaN for invalid inputs or an undefined bearing at the target. */
  public static double targetDegrees(double robotX, double robotY, double headingDegrees,
      double turretForward, double turretLeft, double turretZeroDegrees,
      double targetX, double targetY) {
    double[] values = {robotX, robotY, headingDegrees, turretForward, turretLeft,
        turretZeroDegrees, targetX, targetY};
    for (double value : values) {
      if (!Double.isFinite(value)) {
        return Double.NaN;
      }
    }

    // Rotate the robot-relative pivot offset into field coordinates.
    double headingRadians = Math.toRadians(headingDegrees);
    double cosHeading = Math.cos(headingRadians);
    double sinHeading = Math.sin(headingRadians);
    double pivotX = robotX + turretForward * cosHeading - turretLeft * sinHeading;
    double pivotY = robotY + turretForward * sinHeading + turretLeft * cosHeading;

    double targetDeltaX = targetX - pivotX;
    double targetDeltaY = targetY - pivotY;
    if (Math.hypot(targetDeltaX, targetDeltaY) < MIN_TARGET_DISTANCE) {
      return Double.NaN;
    }
    double fieldBearingDegrees = Math.toDegrees(Math.atan2(targetDeltaY, targetDeltaX));
    double turretAngleDegrees = fieldBearingDegrees - headingDegrees - turretZeroDegrees;

    // Wrap the angle to [-180, 180), including negative inputs.
    return ((turretAngleDegrees + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
  }
}
