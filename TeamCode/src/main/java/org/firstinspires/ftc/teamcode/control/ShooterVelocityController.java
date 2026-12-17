package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;

public class ShooterVelocityController {
  private double lastSpeed = Double.NaN;
  private double filteredAccel;
  public double ffVolts, pVolts, dVolts;

  public static double toRpm(double ticksPerSecond) {
    return ticksPerSecond * 60 / RobotConstants.SHOOTER_TICKS_PER_REVOLUTION;
  }

  public static double toTicksPerSecond(double rpm) {
    return rpm * RobotConstants.SHOOTER_TICKS_PER_REVOLUTION / 60;
  }

  /** Calcula el voltaje de control a partir de velocidades en ticks/s y un intervalo en segundos. */
  public double calculateVolts(double target, double speed, double dt) {
    if (target <= 0 || !Double.isFinite(target) || !Double.isFinite(speed)) {
      reset();
      return 0;
    }
    // Filtra ruido del encoder y descarta el término derivativo al arrancar o tras un ciclo largo.
    if (Double.isFinite(lastSpeed) && dt > 0 && dt <= 0.25) {
      double accel = (speed - lastSpeed) / dt;
      double alpha = dt / (RobotConstants.SHOOTER_D_FILTER_SEC + dt);
      filteredAccel += alpha * (accel - filteredAccel);
    } else {
      filteredAccel = 0;
    }
    lastSpeed = speed;

    // FF estima el esfuerzo para la consigna, P corrige el error y D amortigua la aceleración medida.
    double error = target - speed;
    pVolts = ShooterConfig.kP * error;
    dVolts = -ShooterConfig.kD * filteredAccel;
    return calculateFeedforwardVolts(target) + pVolts + dVolts;
  }

  public double calculateFeedforwardVolts(double target) {
    ffVolts = ShooterConfig.kS + ShooterConfig.kV * target;
    return ffVolts;
  }

  public void reset() {
    lastSpeed = Double.NaN;
    filteredAccel = 0;
    ffVolts = 0;
    pVolts = 0;
    dVolts = 0;
  }
}
