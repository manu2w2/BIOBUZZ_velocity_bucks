package org.firstinspires.ftc.teamcode.opmodes;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import org.firstinspires.ftc.teamcode.commands.TurretAimCommand;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.control.MovingShotAim.Solution;
import org.firstinspires.ftc.teamcode.control.ShooterVelocityController;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem.Sample;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/** Registro de taller que sincroniza velocidad, alimentación, apuntado y tiempos de ciclo en un CSV. */
public final class ShooterTrace {
  private BufferedWriter writer;
  private double start;
  private double previousWriteMs = Double.NaN;
  private String status = "";

  public void start(File directory, double now) {
    if (!ShooterConfig.recordTrace) return;
    start = now;
    String fileName = "shooter-" + System.currentTimeMillis() + ".csv";
    try {
      writer = new BufferedWriter(new FileWriter(new File(directory, fileName)), 65536);
      writer.write("seconds,target_ticks_per_second,measured_ticks_per_second,hub_v,ff_v,p_v,d_v,applied_v,power,valid,"
          + "feed_request,target_rpm,measured_rpm,gate_open,intake_power,transfer_power,feed_state,"
          + "loop_ms,control_ms,feed_ms,"
          + "assist_enabled,aim_ready,side_changed,cell,pivot_x_in,pivot_y_in,heading_deg,vx_ips,vy_ips,"
          + "turn_dps,virtual_x_in,virtual_y_in,turret_deg,target_deg,pinpoint_ms,aim_ms,"
          + "prev_panels_ms,prev_ds_ms,prev_csv_ms\n");
      status = fileName;
    } catch (IOException | SecurityException unavailable) {
      stop();
      status = "CSV no disponible";
    }
  }

  public void sample(double now, ShooterSubsystem shooter, boolean feedRequested) {
    sample(now, shooter, feedRequested, false, 0, 0, "TUNING",
        Double.NaN, Double.NaN, Double.NaN, false, false, null, Double.NaN, Double.NaN);
  }

  public void sample(double now, ShooterSubsystem shooter, boolean feedRequested, boolean gateOpen,
      double intakePower, double transferPower, String feedState,
      double loopMs, double controlMs, double feedMs, boolean assistEnabled, boolean aimReady,
      TurretAimCommand aim, double panelsMs, double dsMs) {
    if (writer == null) return;
    long started = System.nanoTime();
    ShooterVelocityController control = shooter.controller();
    try {
      writer.write((now - start) + "," + shooter.getTargetTicksPerSecond() + "," + shooter.getVelocityTicksPerSecond()
          + "," + shooter.batteryVolts() + "," + control.ffVolts + ","
          + control.pVolts + "," + control.dVolts + "," + shooter.appliedVolts()
          + "," + shooter.getOutputPower() + "," + shooter.validReading() + "," + feedRequested
          + "," + shooter.getTargetRpm() + "," + shooter.getVelocityRpm()
          + "," + gateOpen + "," + intakePower + "," + transferPower + "," + feedState
          + "," + loopMs + "," + controlMs + "," + feedMs
          + "," + assistEnabled + "," + aimReady + aimColumns(aim)
          + "," + panelsMs + "," + dsMs + "," + previousWriteMs + "\n");
      // El costo de escribir esta fila queda disponible para registrarlo en la siguiente.
      previousWriteMs = (System.nanoTime() - started) * 1e-6;
    } catch (IOException unavailable) {
      stop();
      status = "CSV incompleto";
    }
  }

  /** Deja vacíos los datos de apuntado que falten para conservar la posición de cada columna. */
  private static String aimColumns(TurretAimCommand aim) {
    Sample pose = aim == null ? null : aim.sample();
    Solution target = aim == null ? null : aim.solution();
    String cell = aim == null || aim.side() == null ? "" : aim.side().name();
    return "," + (aim != null && aim.sideChanged()) + "," + cell
        + "," + (pose == null ? ",,,,," : pose.x + "," + pose.y + "," + pose.heading + ","
            + pose.vx + "," + pose.vy + "," + pose.turnRate)
        + "," + (target == null ? "," : target.x + "," + target.y)
        + "," + (aim == null ? "" : aim.angle())
        + "," + (target == null ? "" : target.angle)
        + "," + (aim == null ? "," : aim.pinpointMs() + "," + aim.aimMs());
  }

  public String status() {
    return status;
  }

  public void stop() {
    if (writer == null) return;
    try {
      writer.close();
    } catch (IOException unavailable) {
      status = "CSV incompleto";
    } finally {
      writer = null;
    }
  }
}
