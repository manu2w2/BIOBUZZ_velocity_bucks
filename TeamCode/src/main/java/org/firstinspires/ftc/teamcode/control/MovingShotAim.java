package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.constants.PanelsConfig.OdometryAimConfig;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.TurretConfig;

public final class MovingShotAim {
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
    publicX = red ? OdometryAimConfig.redPublicX : OdometryAimConfig.bluePublicX;
    publicY = red ? OdometryAimConfig.redPublicY : OdometryAimConfig.bluePublicY;
    scoringX = red ? OdometryAimConfig.redScoringX : OdometryAimConfig.blueScoringX;
    scoringY = red ? OdometryAimConfig.redScoringY : OdometryAimConfig.blueScoringY;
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

  /** Distancia horizontal en pulgadas a la CELL física seleccionada. */
  public double distanceToCellInches(double x, double y) {
    if (side == null) return Double.NaN;
    double cellX = side == Side.PUBLICO ? publicX : scoringX;
    double cellY = side == Side.PUBLICO ? publicY : scoringY;
    return Math.hypot(cellX - x, cellY - y);
  }

  /** Horizonte de compensación desde el primer avance hasta que la pieza llega a la CELL. */
  public static double measuredLeadSeconds() {
    double feed = TurretConfig.feedDelaySec;
    double flight = TurretConfig.flightTimeSec;
    return feed >= 0 && flight > 0 && Double.isFinite(feed + flight)
        ? feed + flight : Double.NaN;
  }

  /** Recibe posiciones en pulgadas, rumbo en grados y velocidad en pulgadas por segundo. */
  public Solution solve(double x, double y, double heading, double vx, double vy, double seconds) {
    if (side == null) return null;
    // Desplaza el blanco virtual en sentido opuesto al movimiento que se quiere compensar.
    double goalX = (side == Side.PUBLICO ? publicX : scoringX) - vx * seconds;
    double goalY = (side == Side.PUBLICO ? publicY : scoringY) - vy * seconds;
    double dx = goalX - x;
    double dy = goalY - y;
    if (!Double.isFinite(dx) || !Double.isFinite(dy) || Math.hypot(dx, dy) < 1e-6) return null;
    // Convierte del rumbo de campo a un ángulo relativo al frente del shooter, en [-180°, 180°).
    double bearing = Math.toDegrees(Math.atan2(dy, dx));
    double angle = ((bearing - heading + 180) % 360 + 360) % 360 - 180;
    return Double.isFinite(angle) ? new Solution(goalX, goalY, angle) : null;
  }
}
