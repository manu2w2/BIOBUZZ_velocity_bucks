package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;

/** Aplica dos posiciones calibradas, por ejemplo reposo y apertura del tope de disparo. */
public class TwoPositionServoSubsystem extends SubsystemBase {
  private final String hardwareName;
  private final Servo servo;
  private final double restPosition;
  private final double activePosition;
  private final boolean calibrated;
  private double lastPosition = Double.NaN;

  public TwoPositionServoSubsystem(HardwareMap hardwareMap, String hardwareName,
      double restPosition, double activePosition) {
    this.hardwareName = hardwareName;
    this.restPosition = restPosition;
    this.activePosition = activePosition;
    calibrated = isValidPosition(restPosition) && isValidPosition(activePosition)
        && restPosition != activePosition;
    // El coordinador puede bloquear la alimentación si falta el servo o sus posiciones no son válidas.
    servo = calibrated ? hardwareMap.tryGet(Servo.class, hardwareName) : null;
  }

  private static boolean isValidPosition(double position) {
    return position >= 0 && position <= 1;
  }

  public void setActive(boolean active) {
    double position = active ? activePosition : restPosition;
    if (servo != null && position != lastPosition) {
      servo.setPosition(position);
      lastPosition = position;
    }
  }

  public void stop() {
    if (Double.isFinite(lastPosition)) setActive(false);
  }

  public boolean available() {
    return servo != null;
  }

  public String getStatus() {
    if (!calibrated) return "Sin calibrar";
    if (servo == null) return "Falta " + hardwareName;
    if (Double.isNaN(lastPosition)) return "Esperando START";
    return lastPosition == activePosition ? "Activo" : "Reposo";
  }
}
