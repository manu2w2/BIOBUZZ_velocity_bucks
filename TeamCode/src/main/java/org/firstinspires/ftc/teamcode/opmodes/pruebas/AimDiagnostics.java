package org.firstinspires.ftc.teamcode.opmodes.pruebas;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.OdometryAimConfig;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.TurretConfig;
import org.firstinspires.ftc.teamcode.control.MovingShotAim;
import org.firstinspires.ftc.teamcode.control.MovingShotAim.Solution;
import org.firstinspires.ftc.teamcode.opmodes.TelemetryTable;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem.Sample;

/** Muestra el apuntado de ambas alianzas leyendo Pinpoint y el encoder, con los actuadores en reposo. */
@TeleOp(name = "Diagnostico de apuntado (solo telemetria)", group = "Pruebas")
public final class AimDiagnostics extends OpMode {
  private TelemetryTable table;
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
    table = new TelemetryTable(telemetry);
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
    table.row("Medida", "Valor");
    Sample pose = readPinpoint();
    if (pose != null) {
      table.row("Pedro X / Y / rumbo", "%.2f / %.2f in / %.1f deg",
          pose.x, pose.y, pose.heading);
      table.cellHeader();
      showCell("Roja", red, pose);
      showCell("Azul", blue, pose);
    }

    table.row("Apuntado", "Valor");
    double turretAngle = showTurret();
    table.row("Modo de aim", !compensated ? "Nominal"
        : Double.isFinite(leadSec) ? "Compensado" : "Bloqueado: faltan tiempos de salida o vuelo");
    if (Double.isFinite(leadSec)) table.row("Demora + vuelo", "%.3f s", leadSec);
    if (pose != null) {
      double speed = Math.hypot(pose.vx, pose.vy);
      table.row("vX / vY / giro", "%.2f / %.2f pulg/s / %.1f grados/s",
          pose.vx, pose.vy, pose.turnRate);
      table.row("Velocidad del chasis", "%.2f / %.2f pulg/s; giro %.1f / %.1f grados/s",
          speed, TurretConfig.maxSpeedIps, Math.abs(pose.turnRate), TurretConfig.maxTurnDps);
      table.row("Limite de estabilidad",
          speed > TurretConfig.maxSpeedIps || Math.abs(pose.turnRate) > TurretConfig.maxTurnDps
              ? "Excedido. La torreta sigue apuntando" : "Chasis dentro del limite");
      showAim("Roja", red, pose, turretAngle);
      showAim("Azul", blue, pose, turretAngle);
    }
    table.row("Inversion en INIT", "Torreta %s / pod X %s / pod Y %s",
        turretInverted ? "SI" : "NO", podXReversed ? "SI" : "NO", podYReversed ? "SI" : "NO");
    if (previousLoop != 0) table.row("Ciclo (ms)", "%.1f", (now - previousLoop) * 1e-6);
    previousLoop = now;
    telemetry.addLine("Adelante: X sube. Izquierda: Y sube.");
    telemetry.addLine("Giro a la izquierda: rumbo y angulo suben.");
    telemetry.update();
  }

  private Sample readPinpoint() {
    if (pinpoint == null) {
      table.row("Pinpoint", "Revisar Hardware Map y configuracion");
      return null;
    }
    table.row("Offset pods X/Y (mm)", "%+.3f / %+.3f", pinpoint.xPodOffsetMm(), pinpoint.yPodOffsetMm());
    long started = System.nanoTime();
    try {
      Sample pose = pinpoint.readSample();
      table.row("Pinpoint", pose != null ? "Pose lista" : "Sin pose valida");
      table.row("Estado del sensor", pinpoint.status());
      if (pose != null) table.row("Cuentas pod X / pod Y", "%+d / %+d",
          pinpoint.encoderX(), pinpoint.encoderY());
      table.row("Lectura Pinpoint (ms)", "%.1f", (System.nanoTime() - started) * 1e-6);
      return pose;
    } catch (RuntimeException unavailable) {
      table.row("Pinpoint", "Error de lectura");
      return null;
    }
  }

  private double showTurret() {
    if (turret == null || !Double.isFinite(ticksPerTurn) || ticksPerTurn <= 0) {
      table.row("Torreta", "Revisar motor y relacion de engranes");
      return Double.NaN;
    }
    try {
      int ticks = turret.getCurrentPosition();
      double angle = tickSign * (ticks - (double) zeroTicks) * 360 / ticksPerTurn;
      table.row("Encoder / cero (tick)", "%d / %d", ticks, zeroTicks);
      table.row("Angulo de torreta", "%.1f grados", angle);
      return angle;
    } catch (RuntimeException unavailable) {
      table.row("Torreta", "Error de lectura del encoder");
      return Double.NaN;
    }
  }

  private void showCell(String alliance, MovingShotAim aim, Sample pose) {
    if (aim.validConfig()) aim.selectSide(pose.y);
    table.cell(alliance, aim.side(), aim.cellX(), aim.cellY(),
        aim.distanceToCellInches(pose.x, pose.y, pose.heading));
  }

  private void showAim(String alliance, MovingShotAim aim, Sample pose, double turretAngle) {
    if (!aim.validConfig()) {
      table.row(alliance, "Configuracion de CELL invalida");
      return;
    }
    double zero = TurretConfig.zeroHeadingDeg;
    // Calcula primero la referencia estática para comparar el ángulo con y sin compensación.
    Solution nominal = aim.solve(pose.x, pose.y, pose.heading, zero, 0, 0, 0);
    if (nominal == null) {
      table.row(alliance, aim.side() == null ? "Esperando salir del margen" : "Sin angulo valido");
      return;
    }
    table.row(alliance + " angulo nominal", "%.1f grados", nominal.angle);
    Solution lead = Double.isFinite(leadSec)
        ? aim.solve(pose.x, pose.y, pose.heading, zero, pose.vx, pose.vy, leadSec) : null;
    if (lead != null) {
      table.row(alliance + " compensado", "%+.1f grados (cambio %+.1f) | X %.1f / Y %.1f pulg",
          lead.angle, AngleUnit.normalizeDegrees(lead.angle - nominal.angle), lead.x, lead.y);
    }
    if (compensated && lead == null) return;
    double target = compensated ? lead.angle : nominal.angle;
    boolean reachable = target >= TurretConfig.minAngleDegrees && target <= TurretConfig.maxAngleDegrees;
    table.row(alliance + " recorrido", reachable ? "Dentro del recorrido"
        : "Fuera del recorrido: gira el chasis");
    if (Double.isFinite(turretAngle)) {
      table.row(alliance + " error", "%+.1f grados (banda +/-%.1f)",
          target - turretAngle, TurretConfig.toleranceDegrees);
    }
  }
}
