package org.firstinspires.ftc.teamcode.control;

import java.util.Locale;

/** Mide la mayor caída de velocidad, la recuperación y el tiempo al límite durante una ráfaga. */
public final class ShooterRecovery {
  public double before = Double.NaN;
  public double minimum = Double.NaN;
  public double drop = Double.NaN;
  public double recovery = Double.NaN;
  public boolean reachedLimit;

  private final String[] previousSummaries = new String[2];
  private String currentSummary;
  private int shotNumber;
  private boolean previousRequest;
  private boolean observing;
  private boolean previousSaturated;
  private double previousTime;
  private double saturatedSeconds;
  private double peak;
  private double dipTime;
  private double withinSince = Double.NaN;

  public void sample(double now, boolean request, double velocity, double target, double band,
      boolean saturated) {
    // Atribuye el intervalo transcurrido a la potencia registrada en la muestra anterior.
    if (observing && previousSaturated) {
      saturatedSeconds += now - previousTime;
      currentSummary = null;
    }
    previousTime = now;
    previousSaturated = saturated;
    // Conserva las dos ráfagas anteriores para comparar con la actual en Panels.
    if (request && !previousRequest) {
      previousSummaries[1] = previousSummaries[0];
      previousSummaries[0] = summary(0);
      shotNumber++;
      before = minimum = peak = velocity;
      drop = 0;
      saturatedSeconds = 0;
      recovery = withinSince = Double.NaN;
      reachedLimit = false;
      observing = true;
    }
    previousRequest = request;
    if (!observing) return;
    currentSummary = null;
    if (!request && (drop == 0 || Double.isFinite(recovery))) {
      observing = false;
      return;
    }
    if (!Double.isFinite(velocity) || target <= 0) {
      if (request) drop = recovery = Double.NaN;
      saturatedSeconds = Double.NaN;
      observing = false;
      return;
    }
    reachedLimit |= saturated;
    if (request) {
      minimum = Math.min(minimum, velocity);
      peak = Math.max(peak, velocity);
      if (peak - velocity > drop) {
        drop = peak - velocity;
        dipTime = now;
        recovery = withinSince = Double.NaN;
      }
    }
    if (drop <= 0 || Double.isFinite(recovery)) return;
    double tolerance = target * (band > 0 && band < 100 ? band : 3) / 100;
    if (Math.abs(velocity - target) > tolerance) {
      withinSince = Double.NaN;
      return;
    }
    if (Double.isNaN(withinSince)) withinSince = now;
    // Confirma estabilidad por 250 ms, pero mide hasta la primera entrada a la banda.
    if (now - withinSince >= 0.25) {
      recovery = withinSince - dipTime;
      if (!request) observing = false;
    }
  }

  /** La fila cero es la ráfaga actual. Las anteriores se congelan al comenzar otra ráfaga. */
  public String summary(int age) {
    if (age > 0) return previousSummaries[age - 1];
    if (shotNumber == 0) return null;
    if (currentSummary == null) {
      currentSummary = "#" + shotNumber + " | " + measurement(drop, "%.1f ticks/s")
          + " | " + measurement(recovery, "%.3f s") + " | " + measurement(saturatedSeconds, "%.3f s");
    }
    return currentSummary;
  }

  private static String measurement(double value, String format) {
    return Double.isFinite(value) ? String.format(Locale.ROOT, format, value) : "sin confirmar";
  }
}
