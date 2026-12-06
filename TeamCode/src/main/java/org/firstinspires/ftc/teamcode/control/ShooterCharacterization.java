package org.firstinspires.ftc.teamcode.control;

import java.util.Locale;

/** Estima kS y kV con voltajes y velocidades medidos a rueda libre. */
public final class ShooterCharacterization {
  private static final double SPEED_TOLERANCE_TICKS_PER_SECOND = 35.0 / 3;
  private final double ceiling;
  private final boolean encoderOnly;
  private final double[] speed = new double[5], volts = new double[5];
  private int level, count, movingWindows, lastTicks;
  private double levelStart, windowStart, velocitySum, voltSum;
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

  public void sample(double now, double velocity, int ticks, double applied) {
    if (done) return;
    if (velocity < -SPEED_TOLERANCE_TICKS_PER_SECOND || ticks - lastTicks < -2) {
      finish("Encoder invertido: revisar signo");
      return;
    }
    // Sube el voltaje poco a poco hasta confirmar avance sostenido en el sentido esperado.
    if (Double.isNaN(breakaway)) {
      if (now - windowStart < 0.25) return;
      movingWindows = ticks - lastTicks > 0 && velocity > 0 ? movingWindows + 1 : 0;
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
    // Descarta el nivel si el Hub no entrega el voltaje pedido o se agota el tiempo de medida.
    if (now - levelStart >= 4 || applied + 0.05 < requested) {
      nextLevel(now);
      return;
    }
    velocitySum += velocity;
    voltSum += applied;
    samples++;
    if (now - windowStart < 0.5) return;
    // Acepta el punto cuando las medias de dos ventanas consecutivas confirman una velocidad estable.
    double mean = velocitySum / samples;
    if (mean > 0 && Math.abs(mean - previousMean) <= Math.max(SPEED_TOLERANCE_TICKS_PER_SECOND, 0.02 * mean)) {
      if (count == 0 || mean > speed[count - 1] + 1) {
        speed[count] = mean;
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
    velocitySum = voltSum = 0;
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

  /** Ajusta V = kS + kV × velocidad. El error RMS resume cuánto se alejan los puntos de la recta. */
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
    for (int i = 0; i < count; i++) result.append(String.format(Locale.ROOT, "%.1f ticks/s / %.2f V  ",
        speed[i], volts[i]));
    return result.toString();
  }

  private void finish(String reason) {
    done = true;
    requested = 0;
    status = reason;
  }
}
