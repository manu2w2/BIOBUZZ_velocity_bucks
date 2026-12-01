package org.firstinspires.ftc.teamcode.control;

import java.util.Locale;

public final class ShooterStepMetrics {
  public final double target;
  private final double start, tolerance;
  private final double riseThreshold, initialRpm;
  private boolean previouslyAtLimit;
  private double last, inside = Double.NaN, peak, tailSum;
  private int tailCount;
  public double rise = Double.NaN, settled = Double.NaN, saturated;

  public ShooterStepMetrics(double now, double rpm, double bandPercent) {
    this(now, rpm, bandPercent, 0, false);
  }

  public ShooterStepMetrics(double now, double rpm, double bandPercent, double initialRpm,
      boolean initiallyAtLimit) {
    start = last = now;
    target = rpm;
    this.initialRpm = initialRpm;
    riseThreshold = initialRpm + 0.9 * (target - initialRpm);
    previouslyAtLimit = initiallyAtLimit;
    tolerance = rpm * bandPercent / 100;
  }

  public void sample(double now, double rpm, boolean atLimit) {
    if (previouslyAtLimit) saturated += now - last;
    previouslyAtLimit = atLimit;
    last = now;
    peak = Math.max(peak, rpm);
    if (Double.isNaN(rise) && ((target > initialRpm && rpm >= riseThreshold)
        || (target < initialRpm && rpm <= riseThreshold))) rise = now - start;
    if (Math.abs(rpm - target) <= tolerance) {
      if (Double.isNaN(inside)) inside = now;
      if (now - inside >= 0.25) settled = inside - start;
    } else {
      inside = settled = Double.NaN;
    }
    if (now - start >= 3.5) {
      tailSum += target - rpm;
      tailCount++;
    }
  }

  public double error() { return tailCount == 0 ? Double.NaN : tailSum / tailCount; }
  public double overshoot() { return Math.max(0, peak - target); }

  public String summary() {
    return String.format(Locale.ROOT,
        "%.0f RPM: error %s %.1f RPM, t90 %s, pico +%.0f RPM, estable %s, limite %.2f s",
        target, Double.isNaN(settled) ? "final" : "estable", error(), seconds(rise), overshoot(),
        seconds(settled), saturated);
  }

  private static String seconds(double value) {
    return Double.isFinite(value) ? String.format(Locale.ROOT, "%.2f s", value) : "sin medir";
  }
}
