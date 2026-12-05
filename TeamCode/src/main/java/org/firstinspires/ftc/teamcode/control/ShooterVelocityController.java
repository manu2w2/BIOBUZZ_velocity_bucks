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

  /** Takes speeds in ticks/s and dt in seconds. */
  public double calculateVolts(double target, double speed, double dt) {
    if (target <= 0 || !Double.isFinite(target) || !Double.isFinite(speed)) {
      reset();
      return 0;
    }
    if (Double.isFinite(lastSpeed) && dt > 0 && dt <= 0.25) {
      double accel = (speed - lastSpeed) / dt;
      double alpha = dt / (RobotConstants.SHOOTER_D_FILTER_SEC + dt);
      filteredAccel += alpha * (accel - filteredAccel);
    } else {
      filteredAccel = 0;
    }
    lastSpeed = speed;

    double error = target - speed;
    ffVolts = ShooterConfig.kS + ShooterConfig.kV * target;
    pVolts = ShooterConfig.kP * error;
    dVolts = -ShooterConfig.kD * filteredAccel;
    return ffVolts + pVolts + dVolts;
  }

  public void reset() {
    lastSpeed = Double.NaN;
    filteredAccel = 0;
    ffVolts = 0;
    pVolts = 0;
    dVolts = 0;
  }
}
