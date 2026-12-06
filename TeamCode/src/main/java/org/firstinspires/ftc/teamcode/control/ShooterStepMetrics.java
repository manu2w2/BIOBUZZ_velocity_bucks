package org.firstinspires.ftc.teamcode.control;

import java.util.Locale;

/** Mide la respuesta del flywheel ante un cambio de velocidad objetivo. */
public final class ShooterStepMetrics {
  public final double target;
  private final double start, tolerance;
  private final double riseThreshold, initialVelocity;
  private boolean previouslyAtLimit;
  private double last, inside = Double.NaN, peak, tailSum;
  private int tailCount;
  public double rise = Double.NaN, settled = Double.NaN, saturated;

  public ShooterStepMetrics(double now, double velocity, double bandPercent) {
    this(now, velocity, bandPercent, 0, false);
  }

  public ShooterStepMetrics(double now, double velocity, double bandPercent, double initialVelocity,
      boolean initiallyAtLimit) {
    start = last = now;
    target = velocity;
    this.initialVelocity = initialVelocity;
    // t90 se calcula desde la velocidad real al arrancar el escalón, incluso si la rueda ya gira.
    riseThreshold = initialVelocity + 0.9 * (target - initialVelocity);
    previouslyAtLimit = initiallyAtLimit;
    tolerance = velocity * bandPercent / 100;
  }

  public void sample(double now, double velocity, boolean atLimit) {
    if (previouslyAtLimit) saturated += now - last;
    previouslyAtLimit = atLimit;
    last = now;
    peak = Math.max(peak, velocity);
    if (Double.isNaN(rise) && ((target > initialVelocity && velocity >= riseThreshold)
        || (target < initialVelocity && velocity <= riseThreshold))) rise = now - start;
    if (Math.abs(velocity - target) <= tolerance) {
      if (Double.isNaN(inside)) inside = now;
      if (now - inside >= 0.25) settled = inside - start;
    } else {
      inside = settled = Double.NaN;
    }
    // El ensayo dura cuatro segundos. Usa solo el tramo final para estimar el error residual.
    if (now - start >= 3.5) {
      tailSum += target - velocity;
      tailCount++;
    }
  }

  public double error() { return tailCount == 0 ? Double.NaN : tailSum / tailCount; }
  public double overshoot() { return Math.max(0, peak - target); }

  public String summary() {
    return String.format(Locale.ROOT,
        "%.1f ticks/s: error %s %.1f ticks/s, t90 %s, pico +%.1f ticks/s, estable %s, limite %.2f s",
        target, Double.isNaN(settled) ? "final" : "estable", error(), seconds(rise), overshoot(),
        seconds(settled), saturated);
  }

  private static String seconds(double value) {
    return Double.isFinite(value) ? String.format(Locale.ROOT, "%.2f s", value) : "sin medir";
  }
}
