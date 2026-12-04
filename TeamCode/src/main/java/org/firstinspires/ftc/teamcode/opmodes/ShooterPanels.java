package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.control.ShooterVelocityController;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

public final class ShooterPanels {
  private static final int UPDATE_INTERVAL_MS = 10;
  private double next;
  private double minVelocity = Double.POSITIVE_INFINITY;
  private double maxVelocity = Double.NEGATIVE_INFINITY;

  public static double estimateRpm(double ticksPerSecond) {
    return ticksPerSecond * 60 / RobotConstants.SHOOTER_TICKS_PER_REVOLUTION;
  }

  public TelemetryManager begin(double now, ShooterSubsystem shooter) {
    double velocity = shooter.getVelocityTicksPerSecond();
    if (shooter.validReading()) {
      minVelocity = Math.min(minVelocity, velocity);
      maxVelocity = Math.max(maxVelocity, velocity);
    }
    if (now < next) return null;
    next = now + UPDATE_INTERVAL_MS / 1000.0;
    TelemetryManager panel = PanelsTelemetry.INSTANCE.getTelemetry();
    panel.setUpdateInterval(UPDATE_INTERVAL_MS);
    ShooterVelocityController controller = shooter.controller();
    panel.addData("Objetivo_ticks_s", shooter.getTargetTicksPerSecond());
    panel.addData("Rueda_ticks_s", velocity);
    panel.addData("Rueda_RPM_estimadas", estimateRpm(velocity));
    panel.addData("Min_intervalo_ticks_s", minVelocity);
    panel.addData("Max_intervalo_ticks_s", maxVelocity);
    minVelocity = Double.POSITIVE_INFINITY;
    maxVelocity = Double.NEGATIVE_INFINITY;
    panel.addData("Error_ticks_s", shooter.getTargetTicksPerSecond() - velocity);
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
