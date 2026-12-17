package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.constants.PanelsConfig.OdometryAimConfig;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.TurretConfig;

public final class MovingShotAim {
  private static final double PIVOT_FORWARD_IN =
      OdometryAimConfig.FIELD_UNIT.fromMm(TurretConfig.PIVOT_FORWARD_MM);

  public enum Side { PUBLICO, PUNTUACION }

  public static final class Solution {
    public final double x, y, angle;

    private Solution(double x, double y, double angle) {
      this.x = x;
      this.y = y;
      this.angle = angle;
    }
  }

  private final double boundary = OdometryAimConfig.sideBoundaryY;
  private final double margin = OdometryAimConfig.sideMarginIn;
  private final double publicX, publicY, scoringX, scoringY;
  private Side side;

  /** Fija las dos coordenadas de la alianza para la ejecución actual del OpMode. */
  public MovingShotAim(boolean red) {
    double offsetX = OdometryAimConfig.cellOffsetXInches;
    double offsetY = OdometryAimConfig.cellOffsetYInches;
    publicX = (red ? OdometryAimConfig.redPublicX : OdometryAimConfig.bluePublicX) + offsetX;
    publicY = (red ? OdometryAimConfig.redPublicY : OdometryAimConfig.bluePublicY) + offsetY;
    scoringX = (red ? OdometryAimConfig.redScoringX : OdometryAimConfig.blueScoringX) + offsetX;
    scoringY = (red ? OdometryAimConfig.redScoringY : OdometryAimConfig.blueScoringY) + offsetY;
  }

  public boolean validConfig() {
    return Double.isFinite(boundary) && Double.isFinite(margin) && margin >= 0
        && Double.isFinite(publicX) && Double.isFinite(scoringX)
        && Double.isFinite(publicY) && publicY < boundary
        && Double.isFinite(scoringY) && scoringY > boundary;
  }

  /** Conserva el lado dentro del margen. Devuelve true al cambiar entre dos lados ya definidos. */
  public boolean selectSide(double y) {
    Side previous = side;
    if (y < boundary - margin) side = Side.PUBLICO;
    if (y > boundary + margin) side = Side.PUNTUACION;
    return previous != null && side != previous;
  }

  public Side side() {
    return side;
  }

  public double cellX() {
    if (side == null) return Double.NaN;
    return side == Side.PUBLICO ? publicX : scoringX;
  }

  public double cellY() {
    if (side == null) return Double.NaN;
    return side == Side.PUBLICO ? publicY : scoringY;
  }

  /** Distancia horizontal del pivote a la CELL. Recibe la pose del centro del chasis. */
  public double distanceToCellInches(double x, double y, double heading) {
    if (side == null) return Double.NaN;
    double radians = Math.toRadians(heading);
    return Math.hypot(cellX() - pivotX(x, radians), cellY() - pivotY(y, radians));
  }

  /** Horizonte de compensación desde el primer avance hasta que la pieza llega a la CELL. */
  public static double measuredLeadSeconds() {
    double feed = TurretConfig.feedDelaySec;
    double flight = TurretConfig.flightTimeSec;
    return feed >= 0 && flight > 0 && Double.isFinite(feed + flight)
        ? feed + flight : Double.NaN;
  }

  /** Recibe la pose del chasis en pulgadas y grados, y su velocidad en pulgadas por segundo. */
  public Solution solve(double x, double y, double heading, double zeroHeading,
      double vx, double vy, double seconds) {
    if (side == null) return null;
    // Desplaza el blanco virtual en sentido opuesto al movimiento que se quiere compensar.
    double goalX = cellX() - vx * seconds;
    double goalY = cellY() - vy * seconds;
    double radians = Math.toRadians(heading);
    double dx = goalX - pivotX(x, radians);
    double dy = goalY - pivotY(y, radians);
    if (!Double.isFinite(dx) || !Double.isFinite(dy) || Math.hypot(dx, dy) < 1e-6) return null;
    // Convierte del rumbo de campo a un ángulo relativo al frente del shooter, en [-180°, 180°).
    double bearing = Math.toDegrees(Math.atan2(dy, dx));
    double angle = ((bearing - (heading + zeroHeading) + 180) % 360 + 360) % 360 - 180;
    return Double.isFinite(angle) ? new Solution(goalX, goalY, angle) : null;
  }

  private static double pivotX(double x, double headingRadians) {
    return x + PIVOT_FORWARD_IN * Math.cos(headingRadians);
  }

  private static double pivotY(double y, double headingRadians) {
    return y + PIVOT_FORWARD_IN * Math.sin(headingRadians);
  }
}
