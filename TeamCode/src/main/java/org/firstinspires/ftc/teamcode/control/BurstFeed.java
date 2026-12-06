package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;

/** Controla una ráfaga por pulsación sostenida. Usa el encoder para medir la velocidad de la rueda. */
public final class BurstFeed {
  public enum State {
    IDLE, WAITING, OPENING, FEEDING, RECOVERING, REARM
  }

  private static final double MAX_SAMPLE_INTERVAL_SECONDS = 0.15;
  private State state = State.IDLE;
  private double readySince = Double.NaN;
  private double lastSample = Double.NaN;
  private double previousTarget = Double.NaN;
  private double openUntil;

  public State update(double now, boolean requested, boolean reverse, boolean gateReady,
      boolean readingsValid, double rpm, double target, boolean gateAvailable) {
    double readyBand = ShooterConfig.feedReadyBandPercent;
    double pauseBand = ShooterConfig.feedPauseBandPercent;
    double stableSeconds = ShooterConfig.feedStableSeconds;
    double openSeconds = ShooterConfig.topeOpenSeconds;
    // Una pausa del loop invalida la estabilidad que se había acumulado con muestras anteriores.
    boolean samplingGap = Double.isFinite(lastSample)
        && (now < lastSample || now - lastSample > MAX_SAMPLE_INTERVAL_SECONDS);
    lastSample = now;
    boolean valid = gateAvailable && readingsValid && target > 0 && Double.isFinite(target)
        && Double.isFinite(rpm) && readyBand > 0 && readyBand < 100
        && pauseBand >= readyBand && pauseBand < 100
        && boundedTime(stableSeconds) && boundedTime(openSeconds);
    double error = valid ? Math.abs(rpm - target) / target * 100.0 : Double.POSITIVE_INFINITY;
    if (samplingGap || target != previousTarget || !valid || error > readyBand || reverse) {
      readySince = Double.NaN;
    }
    previousTarget = target;
    if (valid && error <= readyBand && !reverse && !Double.isFinite(readySince)) readySince = now;
    boolean settled = valid && error <= readyBand && now - readySince >= stableSeconds;

    // Soltar el gatillo limpia el rearme. Con el tope abierto, perder una condición cancela la ráfaga.
    if (!requested) return state = State.IDLE;
    if (reverse || state == State.REARM || (gateOpen() && (samplingGap || !valid || !gateReady))) {
      return state = State.REARM;
    }
    if (!valid || !gateReady) return state = State.WAITING;

    switch (state) {
      case IDLE:
      case WAITING:
        // Abre solo después de mantener la velocidad en banda durante el tiempo configurado.
        if (!settled) return state = State.WAITING;
        openUntil = now + openSeconds;
        return state = State.OPENING;
      case OPENING:
        // Espera el recorrido del servo y vuelve a comprobar la velocidad antes de empujar piezas.
        if (now >= openUntil && settled) return state = State.FEEDING;
        return state;
      case FEEDING:
        if (ShooterConfig.pauseFeedForRecovery && error > pauseBand) {
          return state = State.RECOVERING;
        }
        return state;
      case RECOVERING:
        // El tope sigue abierto durante la pausa. Alimenta de nuevo cuando la rueda se estabiliza.
        if (settled) return state = State.FEEDING;
        return state;
      default:
        return state;
    }
  }

  public boolean gateOpen() {
    return state == State.OPENING || state == State.FEEDING || state == State.RECOVERING;
  }

  public void requireRelease() {
    state = State.REARM;
  }

  private static boolean boundedTime(double seconds) {
    return seconds > 0 && seconds <= 3;
  }
}
