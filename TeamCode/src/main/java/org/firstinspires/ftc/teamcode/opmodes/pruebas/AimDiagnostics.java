package org.firstinspires.ftc.teamcode.opmodes.pruebas;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.TurretConfig;
import org.firstinspires.ftc.teamcode.control.MovingShotAim;
import org.firstinspires.ftc.teamcode.control.MovingShotAim.Solution;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem.Sample;

/** Muestra el apuntado de ambas alianzas leyendo Pinpoint y el encoder, con los actuadores en reposo. */
@TeleOp(name = "Diagnostico de apuntado (solo telemetria)", group = "Pruebas")
public final class AimDiagnostics extends OpMode {
  private MovingShotAim red;
  private MovingShotAim blue;
  private PinpointSubsystem pinpoint;
  private DcMotor turret;
  private int zeroTicks;
  private int tickSign;
  private double ticksPerTurn;
  private double leadSec;
  private long previousLoop;

  @Override
  public void init() {
    telemetry.setMsTransmissionInterval(100);
    red = new MovingShotAim(true);
    blue = new MovingShotAim(false);
    ticksPerTurn = TurretConfig.ticksPerTurn();
    leadSec = MovingShotAim.measuredLeadSeconds();
    try {
      turret = hardwareMap.tryGet(DcMotor.class, TurretConfig.motorName);
      if (turret != null) {
        zeroTicks = turret.getCurrentPosition();
        boolean reversed = turret.getDirection() == DcMotor.Direction.REVERSE;
        // Report the sign TeleOp would see without changing the SDK motor direction.
        tickSign = reversed == TurretConfig.inverted ? 1 : -1;
      }
    } catch (RuntimeException unavailable) {
      turret = null;
    }
    try {
      pinpoint = new PinpointSubsystem(hardwareMap);
    } catch (RuntimeException unavailable) {
      pinpoint = null;
    }
    telemetry.addLine("Mantener el chasis quieto hasta que la pose este lista");
    telemetry.update();
  }

  @Override
  public void init_loop() {
    showDiagnostics();
  }

  @Override
  public void start() {
    if (pinpoint != null) pinpoint.finishInitialization();
    previousLoop = 0;
  }

  @Override
  public void loop() {
    showDiagnostics();
  }

  private void showDiagnostics() {
    long now = System.nanoTime();
    if (previousLoop != 0) {
      telemetry.addData("Ciclo (ms)", "%.1f", (now - previousLoop) * 1e-6);
    }
    previousLoop = now;
    double turretAngle = showTurret();
    telemetry.addData("Horizonte (s)", Double.isFinite(leadSec) ? leadSec : "Falta el tiempo de salida o vuelo");
    Sample pose = readPinpoint();
    if (pose != null) {
      telemetry.addData("Pedro X / Y / rumbo", "%.2f / %.2f pulg / %.1f grados",
          pose.x, pose.y, pose.heading);
      double speed = Math.hypot(pose.vx, pose.vy);
      telemetry.addData("vX / vY / giro", "%.2f / %.2f pulg/s / %.1f grados/s",
          pose.vx, pose.vy, pose.turnRate);
      telemetry.addData("Velocidad del chasis", "%.2f / %.2f pulg/s; giro %.1f / %.1f grados/s",
          speed, TurretConfig.maxSpeedIps, Math.abs(pose.turnRate), TurretConfig.maxTurnDps);
      showAim("Rojo", red, pose, turretAngle);
      showAim("Azul", blue, pose, turretAngle);
    }
    telemetry.update();
  }

  private Sample readPinpoint() {
    if (pinpoint == null) {
      telemetry.addData("Pinpoint", "Revisar Hardware Map y configuracion");
      return null;
    }
    long started = System.nanoTime();
    try {
      Sample pose = pinpoint.readSample();
      telemetry.addData("Pinpoint", pose != null ? "Pose lista" : "Sin pose valida");
      telemetry.addData("Estado del sensor", pinpoint.status());
      telemetry.addData("Lectura Pinpoint (ms)", "%.1f", (System.nanoTime() - started) * 1e-6);
      return pose;
    } catch (RuntimeException unavailable) {
      telemetry.addData("Pinpoint", "Error de lectura");
      return null;
    }
  }

  private double showTurret() {
    if (turret == null || !Double.isFinite(ticksPerTurn) || ticksPerTurn <= 0) {
      telemetry.addData("Torreta", "Revisar motor y relacion de engranes");
      return Double.NaN;
    }
    try {
      int ticks = turret.getCurrentPosition();
      double angle = tickSign * (ticks - (double) zeroTicks) * 360 / ticksPerTurn;
      telemetry.addData("Encoder actual / cero (ticks)", "%d / %d", ticks, zeroTicks);
      telemetry.addData("Angulo de torreta", "%.1f grados", angle);
      return angle;
    } catch (RuntimeException unavailable) {
      telemetry.addData("Torreta", "Error de lectura del encoder");
      return Double.NaN;
    }
  }

  private void showAim(String alliance, MovingShotAim aim, Sample pose, double turretAngle) {
    if (!aim.validConfig()) {
      telemetry.addData(alliance, "Configuracion de CELL invalida");
      return;
    }
    aim.selectSide(pose.y);
    double heading = pose.heading + TurretConfig.zeroHeadingDeg;
    // Calcula primero la referencia estática para comparar el ángulo con y sin compensación.
    Solution nominal = aim.solve(pose.x, pose.y, heading, 0, 0, 0);
    if (nominal == null) {
      telemetry.addData(alliance, aim.side() == null ? "Esperando salir del margen" : "Sin angulo valido");
      return;
    }
    telemetry.addData(alliance + " CELL / angulo nominal", "%s / %.1f grados",
        aim.side(), nominal.angle);
    Solution lead = Double.isFinite(leadSec)
        ? aim.solve(pose.x, pose.y, heading, pose.vx, pose.vy, leadSec) : null;
    if (lead != null) {
      double correction = AngleUnit.normalizeDegrees(lead.angle - nominal.angle);
      telemetry.addData(alliance + " virtual X/Y", "%.2f / %.2f pulg", lead.x, lead.y);
      telemetry.addData(alliance + " angulo / correccion", "%.1f / %+.1f grados", lead.angle, correction);
    }
    boolean compensated = TurretConfig.compensateMotion && lead != null;
    double target = compensated ? lead.angle : nominal.angle;
    boolean reachable = target >= TurretConfig.minAngleDegrees && target <= TurretConfig.maxAngleDegrees;
    String label = alliance + (compensated ? " compensado" : " nominal");
    telemetry.addData(label + " recorrido", reachable ? "Dentro" : "Fuera");
    if (Double.isFinite(turretAngle)) {
      telemetry.addData(label + " error", "%+.1f grados", target - turretAngle);
    }
  }
}
