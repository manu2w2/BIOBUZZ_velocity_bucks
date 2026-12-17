package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.TurretConfig;
import org.firstinspires.ftc.teamcode.control.MovingShotAim;
import org.firstinspires.ftc.teamcode.control.MovingShotAim.Side;
import org.firstinspires.ftc.teamcode.control.MovingShotAim.Solution;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem.Sample;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

/** Actualiza la torreta con Pinpoint y comunica a TeleOp cuándo el apuntado permite alimentar. */
public final class TurretAimCommand extends CommandBase {
  private final TurretSubsystem turret;
  private final PinpointSubsystem pinpoint;
  private final DoubleSupplier clock;
  private final MovingShotAim aim;
  // Los parámetros de apuntado se leen al construir el comando durante INIT.
  private final double zero = TurretConfig.zeroHeadingDeg;
  private final double maxSpeed = TurretConfig.maxSpeedIps;
  private final double maxTurn = TurretConfig.maxTurnDps;
  private final double stableSec = TurretConfig.aimStableSec;
  private final double maxGap = TurretConfig.maxPoseGapSec;
  private final double leadSec = TurretConfig.compensateMotion ? MovingShotAim.measuredLeadSeconds() : 0;
  private double headingTrimDegrees;
  private double lastSample = Double.NaN;
  private double alignedSince = Double.NaN;
  private boolean ready;
  private boolean sideChanged;
  private String status = "Esperando pose de Pinpoint";
  private Sample sample;
  private Solution solution;
  private double angle = Double.NaN;
  private double pinpointMs = Double.NaN;
  private double aimMs = Double.NaN;

  public TurretAimCommand(TurretSubsystem turret, PinpointSubsystem pinpoint, boolean red) {
    this(turret, pinpoint, red, () -> System.nanoTime() * 1e-9);
  }

  TurretAimCommand(TurretSubsystem turret, PinpointSubsystem pinpoint, boolean red, DoubleSupplier clock) {
    this.turret = turret;
    this.pinpoint = pinpoint;
    this.clock = clock;
    aim = new MovingShotAim(red);
    addRequirements(turret, pinpoint);
  }

  @Override
  public void initialize() {
    lastSample = Double.NaN;
    stopAiming("Esperando pose de Pinpoint");
  }

  @Override
  public void execute() {
    long started = System.nanoTime();
    sideChanged = false;
    sample = null;
    solution = null;
    angle = Double.NaN;
    pinpointMs = Double.NaN;
    try {
      updateAim();
    } catch (RuntimeException unavailable) {
      stopAiming("Error de Pinpoint o torreta");
    } finally {
      double elapsedMs = (System.nanoTime() - started) * 1e-6;
      aimMs = Double.isFinite(pinpointMs) ? elapsedMs - pinpointMs : elapsedMs;
    }
  }

  private void updateAim() {
    long started = System.nanoTime();
    sample = pinpoint.readSample();
    pinpointMs = (System.nanoTime() - started) * 1e-6;
    double now = clock.getAsDouble();
    double gap = now - lastSample;
    lastSample = now;
    if (sample == null) {
      stopAiming("Sin pose de Pinpoint (" + pinpoint.status() + ")");
      return;
    }
    if (pinpointMs > maxGap * 1000) {
      stopAiming("Lectura de Pinpoint lenta");
      return;
    }
    if (!validConfig()) {
      stopAiming("Revisar CELL, desfase, velocidades y tiempos");
      return;
    }
    if (!turret.sampleAngle() || !turret.isControlConfigured()) {
      stopAiming("Revisar cero, Kp, potencia y tolerancia");
      return;
    }
    angle = turret.getCurrentDegrees();
    sideChanged = aim.selectSide(sample.y);
    // Cada CELL requiere su propio intervalo de alineación para indicar estabilidad.
    // Una pose fresca permite corregir tras una pausa, pero no recuperar la estabilidad anterior.
    if (sideChanged || gap > maxGap || gap < 0) alignedSince = Double.NaN;
    if (aim.side() == null) {
      stopAiming("Fuera de lado definido: cruzar el margen");
      return;
    }
    // El solver resta el rumbo de referencia, así que restar el ajuste al cero suma al objetivo.
    solution = aim.solve(sample.x, sample.y, sample.heading, zero - headingTrimDegrees,
        sample.vx, sample.vy, leadSec);
    if (solution == null) {
      stopAiming("Sin angulo valido hacia la CELL");
      return;
    }
    if (!turret.setTargetDegrees(solution.angle)) {
      stopAiming("Objetivo fuera del recorrido de torreta");
      return;
    }
    boolean aligned = turret.update();
    boolean movingTooFast = Math.hypot(sample.vx, sample.vy) > maxSpeed
        || Math.abs(sample.turnRate) > maxTurn;
    if (aligned && !movingTooFast) {
      if (Double.isNaN(alignedSince)) alignedSince = now;
    } else {
      alignedSince = Double.NaN;
    }
    ready = now - alignedSince >= stableSec;
    if (movingTooFast) status = "Siguiendo; chasis supera el limite de estabilidad";
    else if (ready) status = "Apuntado estable";
    else status = aligned ? "Estabilizando apuntado" : "Corrigiendo angulo";
  }

  public double maxSpeed() { return maxSpeed; }
  public double maxTurn() { return maxTurn; }

  public void adjustHeadingDegrees(double delta) {
    headingTrimDegrees += delta;
    alignedSince = Double.NaN;
    ready = false;
  }

  public double headingTrimDegrees() { return headingTrimDegrees; }

  private boolean validConfig() {
    return aim.validConfig() && Double.isFinite(zero) && Double.isFinite(leadSec)
        && Double.isFinite(maxSpeed) && maxSpeed > 0 && Double.isFinite(maxTurn) && maxTurn > 0
        && Double.isFinite(stableSec) && stableSec > 0 && Double.isFinite(maxGap) && maxGap > 0;
  }

  private void stopAiming(String reason) {
    ready = false;
    alignedSince = Double.NaN;
    status = reason;
    turret.stop();
  }

  public boolean ready() { return ready; }
  public boolean sideChanged() { return sideChanged; }
  public Side side() { return aim.side(); }
  public double cellX() { return aim.cellX(); }
  public double cellY() { return aim.cellY(); }
  public double distanceToCellInches() {
    if (sample == null || pinpointMs > maxGap * 1000) return Double.NaN;
    return aim.distanceToCellInches(sample.x, sample.y, sample.heading);
  }
  public String status() { return status; }
  public Sample sample() { return sample; }
  public Solution solution() { return solution; }
  public double angle() { return angle; }
  public double pinpointMs() { return pinpointMs; }
  public double aimMs() { return aimMs; }

  @Override
  public void end(boolean interrupted) {
    sideChanged = false;
    stopAiming("Torreta detenida");
  }
}
