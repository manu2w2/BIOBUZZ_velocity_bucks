package org.firstinspires.ftc.teamcode.opmodes.pruebas;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.OdometryAimConfig;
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
  private boolean compensated, turretInverted, podXReversed, podYReversed;
  private long previousLoop;

  @Override
  public void init() {
    telemetry.setMsTransmissionInterval(100);
    red = new MovingShotAim(true);
    blue = new MovingShotAim(false);
    ticksPerTurn = TurretConfig.ticksPerTurn();
    leadSec = MovingShotAim.measuredLeadSeconds();
    compensated = TurretConfig.compensateMotion;
    turretInverted = TurretConfig.inverted;
    podXReversed = OdometryAimConfig.reverseX;
    podYReversed = OdometryAimConfig.reverseY;
    try {
      turret = hardwareMap.tryGet(DcMotor.class, TurretConfig.motorName);
      if (turret != null) {
        zeroTicks = turret.getCurrentPosition();
        boolean reversed = turret.getDirection() == DcMotor.Direction.REVERSE;
        // Muestra el signo que usaría TeleOp sin modificar la dirección del motor.
        tickSign = reversed == turretInverted ? 1 : -1;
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
    telemetry.addData("Inversion en INIT", "Torreta %s / pod X %s / pod Y %s",
        turretInverted ? "SI" : "NO", podXReversed ? "SI" : "NO", podYReversed ? "SI" : "NO");
    telemetry.addLine("A mano: adelante = pod X sube. Izquierda = pod Y sube. Sin girar.");
    telemetry.addLine("Si baja, cambia reverseX o reverseY en Panels y vuelve a INIT.");
    telemetry.addLine("Girar a la izquierda = rumbo sube. Torreta a la izquierda = angulo sube.");
    if (previousLoop != 0) {
      telemetry.addData("Ciclo (ms)", "%.1f", (now - previousLoop) * 1e-6);
    }
    previousLoop = now;
    double turretAngle = showTurret();
    telemetry.addData("Modo de aim", !compensated ? "Nominal"
        : Double.isFinite(leadSec) ? "Compensado" : "Bloqueado: faltan tiempos de salida o vuelo");
    if (Double.isFinite(leadSec)) telemetry.addData("Demora + vuelo", "%.3f s", leadSec);
    Sample pose = readPinpoint();
    if (pose != null) {
      telemetry.addData("Pedro X / Y / rumbo", "%.2f / %.2f pulg / %.1f grados",
          pose.x, pose.y, pose.heading);
      double speed = Math.hypot(pose.vx, pose.vy);
      telemetry.addData("vX / vY / giro", "%.2f / %.2f pulg/s / %.1f grados/s",
          pose.vx, pose.vy, pose.turnRate);
      telemetry.addData("Velocidad del chasis", "%.2f / %.2f pulg/s; giro %.1f / %.1f grados/s",
          speed, TurretConfig.maxSpeedIps, Math.abs(pose.turnRate), TurretConfig.maxTurnDps);
      telemetry.addData("Limite para disparar",
          speed > TurretConfig.maxSpeedIps || Math.abs(pose.turnRate) > TurretConfig.maxTurnDps
              ? "Excedido. La torreta sigue apuntando" : "Chasis dentro del limite");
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
      if (pose != null) telemetry.addData("Cuentas pod X / pod Y", "%+d / %+d",
          pinpoint.encoderX(), pinpoint.encoderY());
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
    if (aim.side() != null) {
      telemetry.addData(alliance + " CELL / distancia", "%s / %.1f pulg",
          aim.side(), aim.distanceToCellInches(pose.x, pose.y));
    }
    double heading = pose.heading + TurretConfig.zeroHeadingDeg;
    // Calcula primero la referencia estática para comparar el ángulo con y sin compensación.
    Solution nominal = aim.solve(pose.x, pose.y, heading, 0, 0, 0);
    if (nominal == null) {
      telemetry.addData(alliance, aim.side() == null ? "Esperando salir del margen" : "Sin angulo valido");
      return;
    }
    telemetry.addData(alliance + " angulo nominal", "%.1f grados", nominal.angle);
    Solution lead = Double.isFinite(leadSec)
        ? aim.solve(pose.x, pose.y, heading, pose.vx, pose.vy, leadSec) : null;
    if (lead != null) {
      telemetry.addData(alliance + " compensado", "%+.1f grados (cambio %+.1f) | X %.1f / Y %.1f pulg",
          lead.angle, AngleUnit.normalizeDegrees(lead.angle - nominal.angle), lead.x, lead.y);
    }
    if (compensated && lead == null) return;
    double target = compensated ? lead.angle : nominal.angle;
    boolean reachable = target >= TurretConfig.minAngleDegrees && target <= TurretConfig.maxAngleDegrees;
    telemetry.addData(alliance + " recorrido", reachable ? "Dentro del recorrido"
        : "Fuera del recorrido: gira el chasis");
    if (Double.isFinite(turretAngle)) {
      telemetry.addData(alliance + " error", "%+.1f grados (banda +/-%.1f)",
          target - turretAngle, TurretConfig.toleranceDegrees);
    }
  }
}
