package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import org.firstinspires.ftc.teamcode.control.ShooterVelocityController;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

public final class ShooterPanels {
  private static final int UPDATE_INTERVAL_MS = 10;
  private double next;
  private double minRpm = Double.POSITIVE_INFINITY;
  private double maxRpm = Double.NEGATIVE_INFINITY;
  public TelemetryManager begin(double now, ShooterSubsystem shooter) {
    double rpm = shooter.getVelocityRpm();
    if (shooter.validReading()) {
      minRpm = Math.min(minRpm, rpm);
      maxRpm = Math.max(maxRpm, rpm);
    }
    if (now < next) return null;
    next = now + UPDATE_INTERVAL_MS / 1000.0;
    TelemetryManager panel = PanelsTelemetry.INSTANCE.getTelemetry();
    panel.setUpdateInterval(UPDATE_INTERVAL_MS);
    ShooterVelocityController controller = shooter.controller();
    panel.addData("Objetivo_RPM", shooter.getTargetRpm());
    panel.addData("Rueda_RPM", rpm);
    panel.addData("Min_intervalo_RPM", minRpm);
    panel.addData("Max_intervalo_RPM", maxRpm);
    minRpm = Double.POSITIVE_INFINITY;
    maxRpm = Double.NEGATIVE_INFINITY;
    panel.addData("Error_RPM", shooter.getTargetRpm() - shooter.getVelocityRpm());
    panel.addData("Hub_V", shooter.batteryVolts());
    panel.addData("FF_V", controller.feedforwardVolts);
    panel.addData("P_V", controller.proportionalVolts);
    panel.addData("D_V", controller.derivativeVolts);
    panel.addData("Aplicados_V", shooter.appliedVolts());
    panel.addData("Potencia", shooter.getOutputPower());
    if (!shooter.fault().isEmpty()) panel.addData("Sensor", shooter.fault());
    return panel;
  }
}
