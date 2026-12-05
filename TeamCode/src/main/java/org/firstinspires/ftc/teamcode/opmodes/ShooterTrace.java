package org.firstinspires.ftc.teamcode.opmodes;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.control.ShooterVelocityController;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/** Optional per-loop CSV. Panels and the controller keep working if the file is unavailable. */
public final class ShooterTrace {
  private BufferedWriter writer;
  private double start;
  private String status = "";

  public void start(File directory, double now) {
    if (!ShooterConfig.recordTrace) return;
    start = now;
    String fileName = "shooter-" + System.currentTimeMillis() + ".csv";
    try {
      writer = new BufferedWriter(new FileWriter(new File(directory, fileName)), 65536);
      writer.write("seconds,target_ticks_per_second,measured_ticks_per_second,hub_v,ff_v,p_v,d_v,"
          + "applied_v,power,valid,feed_request\n");
      status = fileName;
    } catch (IOException | SecurityException unavailable) {
      stop();
      status = "CSV no disponible";
    }
  }

  public void sample(double now, ShooterSubsystem shooter, boolean feedRequested) {
    if (writer == null) return;
    ShooterVelocityController control = shooter.controller();
    try {
      writer.write((now - start) + "," + shooter.getTargetTicksPerSecond()
          + "," + shooter.getVelocityTicksPerSecond()
          + "," + shooter.batteryVolts() + "," + control.feedforwardVolts + ","
          + control.proportionalVolts + "," + control.derivativeVolts + "," + shooter.appliedVolts()
          + "," + shooter.getOutputPower() + "," + shooter.validReading() + "," + feedRequested + "\n");
    } catch (IOException unavailable) {
      stop();
      status = "CSV incompleto";
    }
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
