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
    // Tanto un ciclo atrasado como una lectura lenta pueden dejar una pose demasiado vieja para apuntar.
    if (sample == null || gap > maxGap || gap < 0 || pinpointMs > maxGap * 1000) {
      stopAiming("Pose de Pinpoint invalida o vencida");
      return;
    }
    if (!validConfig() || !turret.sampleAngle()) {
      stopAiming("Revisar cero, tiempos y configuracion de apuntado");
      return;
    }
    angle = turret.getCurrentDegrees();
    sideChanged = aim.selectSide(sample.y);
    // La alineación acumulada para una CELL no autoriza el disparo hacia otra.
    if (sideChanged) alignedSince = Double.NaN;
    if (aim.side() == null) {
      stopAiming("Fuera de lado definido: cruzar el margen");
      return;
    }
    if (Math.hypot(sample.vx, sample.vy) > maxSpeed || Math.abs(sample.turnRate) > maxTurn) {
      stopAiming("Chasis fuera del rango de velocidad");
      return;
    }
    solution = aim.solve(sample.x, sample.y, sample.heading + zero, sample.vx, sample.vy, leadSec);
    if (solution == null || !turret.setTargetDegrees(solution.angle)) {
      stopAiming("Objetivo fuera del recorrido de torreta");
      return;
    }
    // Exige permanecer dentro de la tolerancia durante todo el intervalo de alineación.
    if (turret.update()) {
      if (Double.isNaN(alignedSince)) alignedSince = now;
    } else {
      alignedSince = Double.NaN;
    }
    ready = now - alignedSince >= stableSec;
    status = ready ? "Alineada" : "Alineando";
  }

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
