package org.firstinspires.ftc.teamcode.control;

import java.util.Locale;

/** Tracks the largest peak-to-trough drop during a feed request. */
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

  public void sample(double now, boolean request, double rpm, double target, double band,
      boolean saturated) {
    // The power recorded at the previous sample was applied until this sample.
    if (observing && previousSaturated) {
      saturatedSeconds += now - previousTime;
      currentSummary = null;
    }
    previousTime = now;
    previousSaturated = saturated;
    if (request && !previousRequest) {
      previousSummaries[1] = previousSummaries[0];
      previousSummaries[0] = summary(0);
      shotNumber++;
      before = minimum = peak = rpm;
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
    if (!Double.isFinite(rpm) || target <= 0) {
      if (request) drop = recovery = Double.NaN;
      saturatedSeconds = Double.NaN;
      observing = false;
      return;
    }
    reachedLimit |= saturated;
    if (request) {
      minimum = Math.min(minimum, rpm);
      peak = Math.max(peak, rpm);
      if (peak - rpm > drop) {
        drop = peak - rpm;
        dipTime = now;
        recovery = withinSince = Double.NaN;
      }
    }
    if (drop <= 0 || Double.isFinite(recovery)) return;
    double tolerance = target * (band > 0 && band < 100 ? band : 3) / 100;
    if (Math.abs(rpm - target) > tolerance) {
      withinSince = Double.NaN;
      return;
    }
    if (Double.isNaN(withinSince)) withinSince = now;
    if (now - withinSince >= 0.25) {
      recovery = withinSince - dipTime;
      if (!request) observing = false;
    }
  }

  /** Age zero is the current attempt. Older rows are frozen at the next trigger press. */
  public String summary(int age) {
    if (age > 0) return previousSummaries[age - 1];
    if (shotNumber == 0) return null;
    if (currentSummary == null) {
      currentSummary = "#" + shotNumber + " | " + measurement(drop, "%.0f RPM")
          + " | " + measurement(recovery, "%.3f s") + " | " + measurement(saturatedSeconds, "%.3f s");
    }
    return currentSummary;
  }

  private static String measurement(double value, String format) {
    return Double.isFinite(value) ? String.format(Locale.ROOT, format, value) : "sin confirmar";
  }
}
