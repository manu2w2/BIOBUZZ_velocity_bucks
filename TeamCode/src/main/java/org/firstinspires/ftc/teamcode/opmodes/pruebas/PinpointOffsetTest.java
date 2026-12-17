package org.firstinspires.ftc.teamcode.opmodes.pruebas;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.opmodes.TelemetryTable;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem.Sample;

@TeleOp(name = "Medir offsets de Pinpoint", group = "Pruebas")
public final class PinpointOffsetTest extends OpMode {
  private static final double MIN_TURN_DEGREES = 150;
  private TelemetryTable table;
  private PinpointSubsystem pinpoint;
  private boolean poseReady;
  private Sample baseline;
  private Estimate result;
  private String instruction = "Pulsa A con el robot quieto sobre la marca";

  @Override
  public void init() {
    table = new TelemetryTable(telemetry);
    telemetry.setMsTransmissionInterval(100);
    try {
      pinpoint = new PinpointSubsystem(hardwareMap);
    } catch (RuntimeException unavailable) {
      table.row("Pinpoint", "Revisar Hardware Map y configuracion");
    }
    telemetry.update();
  }

  @Override
  public void init_loop() {
    if (pinpoint == null) return;
    poseReady = readSample() != null;
    table.row("Pinpoint", poseReady ? "Pose lista. Pulsa START" : "Espera la pose con el chasis quieto");
    telemetry.update();
  }

  @Override
  public void start() {
    if (pinpoint != null) pinpoint.finishInitialization();
    gamepad1.aWasPressed();
    gamepad1.bWasPressed();
  }

  @Override
  public void loop() {
    if (pinpoint == null || !poseReady) {
      table.row("Pinpoint", "Reinicia el OpMode y espera Pose lista en INIT");
      telemetry.update();
      return;
    }

    boolean begin = gamepad1.aWasPressed();
    boolean end = gamepad1.bWasPressed();
    Sample current = readSample();
    if (current == null) {
      baseline = null;
      instruction = "Sin pose valida. Cuando vuelva, pulsa A para repetir";
    } else {
      table.row("Pose X/Y (in), rumbo", "%.2f / %.2f / %+.1f", current.x, current.y, current.heading);
      if (begin != end) capture(current, begin);
      if (baseline != null) {
        double turn = AngleUnit.normalizeDegrees(current.heading - baseline.heading);
        table.row("Giro desde A (grados)", "%+.1f", turn);
      }
    }
    table.row("Prueba", instruction);
    table.row("Offsets con INIT (mm)", "X %+.2f / Y %+.2f",
        pinpoint.xPodOffsetMm(), pinpoint.yPodOffsetMm());
    if (result != null) {
      table.row("Offsets medidos (mm)", "X %+.2f / Y %+.2f", result.xMm, result.yMm);
      table.row("Giro / deriva (in)", "%+.1f grados / %.2f in", result.turnDegrees, result.driftInches);
    }
    telemetry.update();
  }

  private Sample readSample() {
    try {
      return pinpoint.readSample();
    } catch (RuntimeException unavailable) {
      return null;
    }
  }

  private void capture(Sample current, boolean begin) {
    if (Math.hypot(current.vx, current.vy) > 1 || Math.abs(current.turnRate) > 5) {
      instruction = "Deja el robot quieto y vuelve a pulsar el boton";
      return;
    }
    if (begin) {
      baseline = current;
      result = null;
      instruction = "Gira ~180 grados sobre el centro del chasis. Detente y pulsa B";
    } else if (baseline != null) {
      result = estimate(baseline, current, pinpoint.xPodOffsetMm(), pinpoint.yPodOffsetMm());
      if (result == null) {
        instruction = "Falta giro. Acercate a media vuelta y pulsa B";
      } else {
        baseline = null;
        instruction = "Medicion lista. Anota el resultado y repite en el otro sentido";
      }
    }
  }

  static Estimate estimate(Sample start, Sample end, double configuredXmm, double configuredYmm) {
    double turn = AngleUnit.normalizeDegrees(end.heading - start.heading);
    if (Math.abs(turn) < MIN_TURN_DEGREES) return null;

    double dx = end.x - start.x;
    double dy = end.y - start.y;
    double heading = Math.toRadians(start.heading);
    double forward = Math.cos(heading) * dx + Math.sin(heading) * dy;
    double left = -Math.sin(heading) * dx + Math.cos(heading) * dy;

    // Para un pivote fijo, la deriva es (R(giro) - I) por el error de posición del punto de seguimiento.
    double sin = Math.sin(Math.toRadians(turn));
    double oneMinusCos = 1 - Math.cos(Math.toRadians(turn));
    double determinant = oneMinusCos * oneMinusCos + sin * sin;
    double forwardError = (-oneMinusCos * forward + sin * left) / determinant;
    double leftError = (-sin * forward - oneMinusCos * left) / determinant;

    // Pinpoint mide el offset X hacia la izquierda y el offset Y hacia adelante.
    return new Estimate(configuredXmm + DistanceUnit.MM.fromInches(leftError),
        configuredYmm + DistanceUnit.MM.fromInches(forwardError), turn, Math.hypot(dx, dy));
  }

  static final class Estimate {
    final double xMm, yMm, turnDegrees, driftInches;

    Estimate(double xMm, double yMm, double turnDegrees, double driftInches) {
      this.xMm = xMm;
      this.yMm = yMm;
      this.turnDegrees = turnDegrees;
      this.driftInches = driftInches;
    }
  }
}
