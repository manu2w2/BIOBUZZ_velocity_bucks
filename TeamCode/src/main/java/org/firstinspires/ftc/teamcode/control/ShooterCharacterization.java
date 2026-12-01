package org.firstinspires.ftc.teamcode.control;

import java.util.Locale;

/** Samples describe the voltage applied during the preceding loop. */
public final class ShooterCharacterization {
  private final double ceiling;
  private final boolean encoderOnly;
  private final double[] speed = new double[5], volts = new double[5];
  private int level, count, movingWindows, lastTicks;
  private double levelStart, windowStart, rpmSum, voltSum;
  private int samples;
  private double previousMean = Double.NaN;
  public double requested = 0.2, breakaway = Double.NaN;
  public double kS = Double.NaN, kV = Double.NaN, rmse = Double.NaN;
  public boolean done;
  public String status = "Revisando encoder";

  public ShooterCharacterization(double now, double maximum, int ticks, boolean encoderOnly) {
    ceiling = maximum;
    this.encoderOnly = encoderOnly;
    windowStart = levelStart = now;
    lastTicks = ticks;
  }

  public void sample(double now, double rpm, int ticks, double applied) {
    if (done) return;
    if (rpm < -25 || ticks - lastTicks < -2) {
      finish("Encoder invertido: revisar signo");
      return;
    }
    if (Double.isNaN(breakaway)) {
      if (now - windowStart < 0.25) return;
      movingWindows = ticks - lastTicks > 0 && rpm > 0 ? movingWindows + 1 : 0;
      lastTicks = ticks;
      windowStart = now;
      if (movingWindows >= 2) {
        breakaway = applied;
        if (encoderOnly) finish("Encoder correcto");
        else nextLevel(now);
      } else if (movingWindows == 0) {
        if (requested >= ceiling || applied + 0.05 < requested) finish("Sin movimiento confirmado");
        else requested = Math.min(ceiling, requested + 0.2);
      }
      return;
    }
    if (now - levelStart >= 4 || applied + 0.05 < requested) {
      nextLevel(now);
      return;
    }
    rpmSum += rpm;
    voltSum += applied;
    samples++;
    if (now - windowStart < 0.5) return;
    double mean = rpmSum / samples;
    if (mean > 0 && Math.abs(mean - previousMean) <= Math.max(25, 0.02 * mean)) {
      double v = ShooterVelocityController.toTicksPerSecond(mean);
      if (count == 0 || v > speed[count - 1] + 1) {
        speed[count] = v;
        volts[count++] = voltSum / samples;
      }
      nextLevel(now);
    } else {
      previousMean = mean;
      clearWindow(now);
    }
  }

  private void clearWindow(double now) {
    windowStart = now;
    rpmSum = voltSum = 0;
    samples = 0;
  }

  private void nextLevel(double now) {
    if (++level > 5) {
      fit();
      return;
    }
    requested = breakaway + (ceiling - breakaway) * level / 5;
    status = "Nivel " + level + "/5";
    levelStart = now;
    previousMean = Double.NaN;
    clearWindow(now);
  }

  private void fit() {
    if (count < 3) {
      finish("Menos de tres velocidades estables");
      return;
    }
    double x = 0, y = 0, xx = 0, xy = 0;
    for (int i = 0; i < count; i++) {
      x += speed[i]; y += volts[i];
      xx += speed[i] * speed[i]; xy += speed[i] * volts[i];
    }
    double slope = (xy - x*y/count) / (xx - x*x/count);
    double intercept = (y - slope*x) / count;
    if (!(slope > 0 && intercept >= 0 && intercept < ceiling)) {
      finish("Ajuste invalido: revisar puntos y repetir");
      return;
    }
    kS = intercept;
    kV = slope;
    double sum = 0;
    for (int i = 0; i < count; i++) sum += Math.pow(volts[i] - kS - kV*speed[i], 2);
    rmse = Math.sqrt(sum/count);
    finish("Ajuste listo: suelta X, espera el reposo y pulsa A");
  }

  public String points() {
    StringBuilder result = new StringBuilder();
    for (int i = 0; i < count; i++) result.append(String.format(Locale.ROOT, "%.0f RPM/%.2f V  ",
        ShooterVelocityController.toRpm(speed[i]), volts[i]));
    return result.toString();
  }

  private void finish(String reason) {
    done = true;
    requested = 0;
    status = reason;
  }
}
