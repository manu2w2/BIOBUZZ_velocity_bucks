package org.firstinspires.ftc.teamcode.opmodes.pruebas;

import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.control.ShooterCharacterization;
import org.firstinspires.ftc.teamcode.control.ShooterStepMetrics;
import org.firstinspires.ftc.teamcode.opmodes.ShooterPanels;
import org.firstinspires.ftc.teamcode.opmodes.ShooterTrace;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/** Pruebas de banco para revisar el encoder, caracterizar el flywheel y medir sus escalones de velocidad. */
@TeleOp(name = "Shooter Tuning", group = "Pruebas")
public class ShooterTuning extends OpMode {
  private static final double REST_SPEED_TICKS_PER_SECOND = 7.0 / 3;
  private static final double STEADY_SPEED_CHANGE_TICKS_PER_SECOND = 14.0 / 3;
  private ShooterSubsystem shooter;
  private final ShooterPanels panels = new ShooterPanels();
  private final ShooterTrace trace = new ShooterTrace();
  private ShooterCharacterization fit;
  private boolean fitPending;
  private ShooterStepMetrics step;
  private boolean previousX, previousA, running;
  private int mode, index, startTicks, encoderDelta;
  private double center, band, stepStart, lastVelocity, lastD;
  private int crossings, noisyD;
  private double previousError;
  private String status = "Selecciona testMode en Panels y mantén X";
  private String previousSummary = "", summary = "", advice = "";
  private double previousCenter = Double.NaN, previousBand;
  private final double[] errors = new double[3];
  private double runS, runV, runP, runD;

  @Override public void init() {
    shooter = new ShooterSubsystem(hardwareMap);
    telemetry.addLine("Sin pelotas. Panels: 0 encoder, 1 medir kS/kV, 2 probar velocidad.");
    telemetry.update();
  }

  @Override public void start() {
    previousX = gamepad1.x;
    previousA = gamepad1.a;
    if (ShooterConfig.recordTrace) {
      trace.start(AppUtil.ROBOT_DATA_DIR, System.nanoTime() * 1e-9);
    }
  }

  @Override public void loop() {
    loop(System.nanoTime() * 1e-9);
  }

  void loop(double now) {
    int selectedMode = ShooterConfig.testMode;
    boolean x = gamepad1.x, a = gamepad1.a;
    if (fitPending && selectedMode != 1) {
      fitPending = false;
      fit = null;
      status = "Propuesta descartada al cambiar de modo";
    }
    if (!x && running) finish("Cancelado");
    if (!running) {
      shooter.testVolts(0);
      // Aplica una propuesta solo con confirmación del piloto y con la rueda en reposo.
      if (a && !previousA && !x && selectedMode == 1 && fitPending
          && shooter.validReading()
          && Math.abs(shooter.getVelocityTicksPerSecond()) < REST_SPEED_TICKS_PER_SECOND) {
        ShooterConfig.kS = fit.kS;
        ShooterConfig.kV = fit.kV;
        fitPending = false;
        status = "kS y kV aplicados";
      }
      if (x && !previousX) begin(now, selectedMode);
    }
    if (running) {
      if (mode != selectedMode) finish("Modo cambiado; suelta X");
      else if (mode == 2) runStep(now);
      else characterize(now);
    }
    previousA = a;
    previousX = x;
    trace.sample(now, shooter, false);
    TelemetryManager panel = panels.begin(now, shooter);
    if (panel != null) {
      panel.addData("Modo 0 encoder / 1 FF / 2 escalones", ShooterConfig.testMode);
      panel.addData("Estado", status);
      panel.addData("Cambio_encoder_ticks", encoderDelta);
      panel.addData("Activas", gainLabel());
      if (fit != null) {
        panel.addData("Arranque V", fit.breakaway);
        panel.addData("Puntos velocidad/voltaje", fit.points());
        panel.addData("kS sugerido V", fit.kS);
        panel.addData("kV sugerido V/(tick/s)", fit.kV);
        panel.addData("Error RMS V", fit.rmse);
      }
      panel.addData("Ensayo", summary);
      panel.addData("Anterior comparable", center == previousCenter && band == previousBand ? previousSummary : "");
      panel.addData("Guia", advice);
      if (!trace.status().isEmpty()) panel.addData("CSV", trace.status());
      panel.update();
      telemetry.addData("Estado", status);
      double velocity = shooter.getVelocityTicksPerSecond();
      telemetry.addData("Velocidad (ticks/s)", "%.1f", velocity);
      telemetry.addData("Velocidad estimada (RPM)", "%.0f", ShooterPanels.estimateRpm(velocity));
      telemetry.update();
    }
  }

  private void begin(double now, int selectedMode) {
    mode = selectedMode;
    fitPending = false;
    fit = null;
    center = ShooterConfig.testTargetTicksPerSecond;
    band = ShooterConfig.settlingBandPercent;
    double limit = Math.min(ShooterConfig.maxTestVolts, shooter.batteryVolts());
    if (!shooter.validReading()
        || Math.abs(shooter.getVelocityTicksPerSecond()) >= REST_SPEED_TICKS_PER_SECOND) {
      status = "Espera reposo y comprueba encoder/voltaje";
      return;
    }
    boolean validSteps = center > 0 && center * 1.2 <= RobotConstants.SHOOTER_FREE_SPEED_TICKS_PER_SECOND
        && band > 0 && band < 100;
    if (mode < 0 || mode > 2 || (mode == 2 ? !validSteps : !(limit >= 0.2))) {
      status = "Revisar modo, limite, objetivo o banda";
      return;
    }
    try {
      startTicks = shooter.getEncoderPosition();
    } catch (RuntimeException unavailable) {
      status = "Encoder invalido";
      return;
    }
    encoderDelta = 0;
    running = true;
    if (mode == 2) {
      previousSummary = completedSummary;
      previousCenter = completedCenter;
      previousBand = completedBand;
      index = 0;
      runS = ShooterConfig.kS;
      runV = ShooterConfig.kV;
      runP = ShooterConfig.kP;
      runD = ShooterConfig.kD;
      summary = gainLabel() + String.format(Locale.ROOT, " Hub inicial %.2f V", shooter.batteryVolts());
      advice = "Mide primero con las ganancias actuales; compara un cambio por ensayo";
      startStep(now);
    } else {
      fit = new ShooterCharacterization(now, limit, startTicks, mode == 0);
      advice = "Sin pelotas; mantener X durante la medicion";
      shooter.testVolts(fit.requested);
    }
  }

  private void characterize(double now) {
    // La lectura corresponde al voltaje aplicado durante el ciclo anterior.
    shooter.sampleForTest();
    if (!shooter.validReading()) {
      finish(shooter.fault());
      return;
    }
    try {
      int ticks = shooter.getEncoderPosition();
      encoderDelta = ticks - startTicks;
      fit.sample(now, shooter.getVelocityTicksPerSecond(), ticks, shooter.appliedVolts());
    } catch (RuntimeException unavailable) {
      finish("Encoder invalido");
      return;
    }
    status = fit.status;
    if (fit.done) {
      fitPending = mode == 1 && Double.isFinite(fit.kS) && Double.isFinite(fit.kV);
      finish(status);
    } else shooter.applyTestVolts(fit.requested);
  }

  private void startStep(double now) {
    // Ensaya al 80 %, 100 % y 120 % del objetivo central con las mismas ganancias.
    long velocity = Math.round(center * (0.8 + index * 0.2));
    lastVelocity = shooter.getVelocityTicksPerSecond();
    step = new ShooterStepMetrics(now, velocity, band, lastVelocity, atPowerLimit());
    stepStart = now;
    shooter.setTargetTicksPerSecond(velocity);
    previousError = velocity - lastVelocity;
    lastD = 0;
    crossings = noisyD = 0;
    status = "Escalon " + (index + 1) + "/3";
  }

  private void runStep(double now) {
    // Un cambio de ganancias durante el ensayo invalida la comparación entre escalones.
    if (runS != ShooterConfig.kS || runV != ShooterConfig.kV
        || runP != ShooterConfig.kP || runD != ShooterConfig.kD) {
      finish("Ganancias cambiadas; suelta X para repetir");
      return;
    }
    shooter.update();
    if (!shooter.validReading()) {
      finish(shooter.fault());
      return;
    }
    double velocity = shooter.getVelocityTicksPerSecond(), error = step.target - velocity;
    double d = shooter.controller().dVolts;
    if (Math.abs(error) > step.target * band / 100) {
      if (error * previousError < 0) crossings++;
      previousError = error;
    }
    if (Math.abs(velocity - lastVelocity) < STEADY_SPEED_CHANGE_TICKS_PER_SECOND
        && Math.abs(d - lastD) > 0.15) noisyD++;
    lastD = d;
    lastVelocity = velocity;
    step.sample(now, velocity, atPowerLimit());
    if (now - stepStart < 4) return;
    errors[index] = step.error();
    String hint = "";
    if (step.saturated > 1 && step.error() > step.target * band / 100)
      hint = "Al limite: revisar bateria, friccion, transmision y velocidad alcanzable";
    else if (noisyD >= 4) hint = "D ruidoso: reducir D y revisar encoder";
    else if (crossings >= 3) hint = "Oscilacion: reducir P; comparar D si persiste el pico";
    else if (Double.isNaN(step.settled) && step.saturated < 0.5)
      hint = "Con FF correcto y voltaje disponible, comparar un aumento pequeno de P";
    if (!hint.isEmpty()) advice = hint;
    summary += " | " + step.summary() + " " + hint;
    if (++index < 3) {
      startStep(now);
      return;
    }
    if (runP == 0 && runD == 0) {
      if (Math.abs(errors[2] - errors[0]) > 0.03 * center) advice = "Error cambia con la velocidad: revisar pendiente kV";
      else if (Math.abs(errors[1]) > 0.03 * center) advice = "Desfase similar: revisar kS y puntos bajos";
    }
    summary += String.format(Locale.ROOT, " | Hub final %.2f V", shooter.batteryVolts());
    finish("Ensayo completo");
    // Conserva el ensayo completo para compararlo con el siguiente bajo las mismas condiciones.
    completedSummary = summary;
    completedCenter = center;
    completedBand = band;
  }

  private String completedSummary = "";
  private double completedCenter, completedBand;

  private boolean atPowerLimit() {
    return shooter.getOutputPower() >= RobotConstants.SHOOTER_MAX_POWER;
  }

  private void finish(String reason) {
    shooter.stop();
    running = false;
    status = reason;
  }

  private String gainLabel() {
    return String.format(Locale.ROOT, "kS %.4g V, kV %.5g y P %.5g V/(tick/s), D %.5g V/(tick/s²)",
        ShooterConfig.kS, ShooterConfig.kV,
        ShooterConfig.kP, ShooterConfig.kD);
  }

  @Override public void stop() {
    try {
      if (shooter != null) shooter.stop();
    } finally {
      trace.stop();
    }
  }
}
