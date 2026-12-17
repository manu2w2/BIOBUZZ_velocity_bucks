package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import org.firstinspires.ftc.teamcode.control.ShooterVelocityController;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/** Canales de velocidad y voltaje compartidos por TeleOp y Shooter Tuning. */
public final class ShooterPanels {
  private static final int UPDATE_INTERVAL_MS = 10;
  private double next;
  private double minVelocity = Double.POSITIVE_INFINITY;
  private double maxVelocity = Double.NEGATIVE_INFINITY;

  public static double estimateRpm(double ticksPerSecond) {
    return ShooterVelocityController.toRpm(ticksPerSecond);
  }

  public TelemetryManager begin(double now, ShooterSubsystem shooter) {
    double velocity = shooter.getVelocityTicksPerSecond();
    if (shooter.validReading()) {
      minVelocity = Math.min(minVelocity, velocity);
      maxVelocity = Math.max(maxVelocity, velocity);
    }
    // Conserva los extremos entre publicaciones para que una caída corta siga apareciendo en Panels.
    if (now < next) return null;
    next = now + UPDATE_INTERVAL_MS / 1000.0;
    TelemetryManager panel = PanelsTelemetry.INSTANCE.getTelemetry();
    panel.setUpdateInterval(UPDATE_INTERVAL_MS);
    ShooterVelocityController controller = shooter.controller();
    panel.addData("Objetivo_ticks_s", shooter.getTargetTicksPerSecond());
    panel.addData("Rueda_ticks_s", velocity);
    panel.addData("Objetivo_RPM", shooter.getTargetRpm());
    panel.addData("Rueda_RPM", estimateRpm(velocity));
    panel.addData("Min_intervalo_ticks_s", minVelocity);
    panel.addData("Max_intervalo_ticks_s", maxVelocity);
    minVelocity = Double.POSITIVE_INFINITY;
    maxVelocity = Double.NEGATIVE_INFINITY;
    panel.addData("Error_ticks_s", shooter.getTargetTicksPerSecond() - velocity);
    panel.addData("Error_RPM", shooter.getTargetRpm() - estimateRpm(velocity));
    panel.addData("Hub_V", shooter.batteryVolts());
    panel.addData("FF_V", controller.ffVolts);
    panel.addData("P_V", controller.pVolts);
    panel.addData("D_V", controller.dVolts);
    panel.addData("Aplicados_V", shooter.appliedVolts());
    panel.addData("Potencia", shooter.getOutputPower());
    if (!shooter.fault().isEmpty()) panel.addData("Sensor", shooter.fault());
    return panel;
  }
}
