package org.firstinspires.ftc.teamcode.opmodes.pruebas;

import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.constants.ShooterConfig;
import org.firstinspires.ftc.teamcode.control.ShooterCharacterization;
import org.firstinspires.ftc.teamcode.control.ShooterStepMetrics;
import org.firstinspires.ftc.teamcode.opmodes.ShooterPanels;
import org.firstinspires.ftc.teamcode.opmodes.ShooterTrace;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

@TeleOp(name = "Shooter Tuning", group = "Pruebas")
public class ShooterTuning extends OpMode {
  private ShooterSubsystem shooter;
  private final ShooterPanels panels = new ShooterPanels();
  private final ShooterTrace trace = new ShooterTrace();
  private ShooterCharacterization fit;
  private boolean fitPending;
  private ShooterStepMetrics step;
  private boolean previousX, previousA, running;
  private int mode, index, startTicks, encoderDelta;
  private double center, band, stepStart, lastRpm, lastD;
  private int crossings, noisyD;
  private double previousError;
  private String status = "Selecciona testMode en Panels y mantén X";
  private String previousSummary = "", summary = "", advice = "";
  private double previousCenter = Double.NaN, previousBand;
  private final double[] errors = new double[3];
  private double runS, runV, runP, runD;

  @Override public void init() {
    shooter = new ShooterSubsystem(hardwareMap);
    telemetry.addLine("Sin pelotas. Panels: 0 encoder, 1 medir kS/kV, 2 probar RPM.");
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
      if (a && !previousA && !x && selectedMode == 1 && fitPending
          && shooter.validReading() && Math.abs(shooter.getVelocityRpm()) < 5) {
        ShooterConfig.kSVolts = fit.kS;
        ShooterConfig.kVVoltsPerTickPerSecond = fit.kV;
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
        panel.addData("Puntos RPM/V", fit.points());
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
      telemetry.addData("RPM", shooter.getVelocityRpm());
      telemetry.update();
    }
  }

  private void begin(double now, int selectedMode) {
    mode = selectedMode;
    fitPending = false;
    fit = null;
    center = ShooterConfig.testTargetRpm;
    band = ShooterConfig.settlingBandPercent;
    double limit = Math.min(ShooterConfig.maxTestVolts, shooter.batteryVolts());
    if (!shooter.validReading() || Math.abs(shooter.getVelocityRpm()) >= 5) {
      status = "Espera reposo y comprueba encoder/voltaje";
      return;
    }
    boolean validSteps = center > 0 && center * 1.2 <= RobotConstants.SHOOTER_FREE_SPEED_RPM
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
      runS = ShooterConfig.kSVolts;
      runV = ShooterConfig.kVVoltsPerTickPerSecond;
      runP = ShooterConfig.kPVoltsPerTickPerSecond;
      runD = ShooterConfig.kDVoltsPerTickPerSecondSquared;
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
    shooter.sampleForTest();
    if (!shooter.validReading()) {
      finish(shooter.fault());
      return;
    }
    try {
      int ticks = shooter.getEncoderPosition();
      encoderDelta = ticks - startTicks;
      fit.sample(now, shooter.getVelocityRpm(), ticks, shooter.appliedVolts());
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
    double rpm = center * (0.8 + index * 0.2);
    lastRpm = shooter.getVelocityRpm();
    step = new ShooterStepMetrics(now, rpm, band, lastRpm, atPowerLimit());
    stepStart = now;
    shooter.setTargetRpm(rpm);
    previousError = rpm - lastRpm;
    lastD = 0;
    crossings = noisyD = 0;
    status = "Escalon " + (index + 1) + "/3";
  }

  private void runStep(double now) {
    if (runS != ShooterConfig.kSVolts || runV != ShooterConfig.kVVoltsPerTickPerSecond
        || runP != ShooterConfig.kPVoltsPerTickPerSecond || runD != ShooterConfig.kDVoltsPerTickPerSecondSquared) {
      finish("Ganancias cambiadas; suelta X para repetir");
      return;
    }
    shooter.update();
    if (!shooter.validReading()) {
      finish(shooter.fault());
      return;
    }
    double rpm = shooter.getVelocityRpm(), error = step.target - rpm;
    double d = shooter.controller().derivativeVolts;
    if (Math.abs(error) > step.target * band / 100) {
      if (error * previousError < 0) crossings++;
      previousError = error;
    }
    if (Math.abs(rpm - lastRpm) < 10 && Math.abs(d - lastD) > 0.15) noisyD++;
    lastD = d;
    lastRpm = rpm;
    step.sample(now, rpm, atPowerLimit());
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
      if (Math.abs(errors[2] - errors[0]) > 0.03 * center) advice = "Error cambia con RPM: revisar pendiente kV";
      else if (Math.abs(errors[1]) > 0.03 * center) advice = "Desfase similar: revisar kS y puntos bajos";
    }
    summary += String.format(Locale.ROOT, " | Hub final %.2f V", shooter.batteryVolts());
    finish("Ensayo completo");
    // Keep the preceding run visible alongside this one until the next run begins.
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
        ShooterConfig.kSVolts, ShooterConfig.kVVoltsPerTickPerSecond,
        ShooterConfig.kPVoltsPerTickPerSecond, ShooterConfig.kDVoltsPerTickPerSecondSquared);
  }

  @Override public void stop() {
    try {
      if (shooter != null) shooter.stop();
    } finally {
      trace.stop();
    }
  }
}
