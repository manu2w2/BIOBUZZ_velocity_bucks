package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;

public class TopeSubsystem extends SubsystemBase {
  private final Servo servo;
  private final double restPosition;
  private final double activePosition;
  private final boolean calibrated;
  private double lastPosition = Double.NaN;

  public TopeSubsystem(HardwareMap hardwareMap, double restPosition, double activePosition) {
    this.restPosition = restPosition;
    this.activePosition = activePosition;
    calibrated = isValidPosition(restPosition) && isValidPosition(activePosition)
        && restPosition != activePosition;
    servo = calibrated ? hardwareMap.tryGet(Servo.class, RobotConstants.TOPE_SERVO) : null;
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

  public String getStatus() {
    if (!calibrated) return "Sin calibrar";
    if (servo == null) return "Falta " + RobotConstants.TOPE_SERVO;
    if (Double.isNaN(lastPosition)) return "Esperando START";
    return lastPosition == activePosition ? "Activo" : "Reposo";
  }
}
