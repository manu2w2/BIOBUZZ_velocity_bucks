package org.firstinspires.ftc.teamcode.opmodes;

import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.control.MovingShotAim.Side;

/** Filas monoespaciadas para Driver Station. */
public final class TelemetryTable {
  private static final String CELL_ROW = "%-16s | %6s | %6s | %7s";
  private final Telemetry telemetry;

  public TelemetryTable(Telemetry telemetry) {
    this.telemetry = telemetry;
    telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
  }

  public void row(String label, Object value) {
    telemetry.addLine(String.format(Locale.US, "%-22s | %s", label, value));
  }

  public void row(String label, String format, Object... values) {
    row(label, String.format(Locale.US, format, values));
  }

  public void cellHeader() {
    telemetry.addLine(String.format(Locale.US, CELL_ROW, "CELL", "X (in)", "Y (in)", "Dist in"));
  }

  public void cell(String alliance, Side side, double x, double y, double distance) {
    String label = side == null ? alliance : alliance + " " + side;
    telemetry.addLine(String.format(Locale.US, CELL_ROW, label, inches(x), inches(y), inches(distance)));
  }

  private static String inches(double value) {
    return Double.isFinite(value) ? String.format(Locale.US, "%.2f", value) : "--";
  }
}
