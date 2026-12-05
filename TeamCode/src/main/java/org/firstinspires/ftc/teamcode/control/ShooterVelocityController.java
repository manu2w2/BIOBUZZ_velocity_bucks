package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;

public class ShooterVelocityController {
  private double previous = Double.NaN;
  private double acceleration;
  public double feedforwardVolts, proportionalVolts, derivativeVolts;

  public double calculateVolts(double target, double measured, double dt) {
    if (target <= 0 || !Double.isFinite(target) || !Double.isFinite(measured)) {
      reset();
      return 0;
    }
    if (Double.isFinite(previous) && dt > 0 && dt <= 0.25) {
      double alpha = dt / (RobotConstants.SHOOTER_DERIVATIVE_FILTER_SECONDS + dt);
      acceleration += alpha * ((measured - previous) / dt - acceleration);
    } else {
      acceleration = 0;
    }
    previous = measured;
    feedforwardVolts = ShooterConfig.kSVolts + ShooterConfig.kVVoltsPerTickPerSecond * target;
    proportionalVolts = ShooterConfig.kPVoltsPerTickPerSecond * (target - measured);
    derivativeVolts = -ShooterConfig.kDVoltsPerTickPerSecondSquared * acceleration;
    return feedforwardVolts + proportionalVolts + derivativeVolts;
  }

  public void reset() {
    previous = Double.NaN;
    acceleration = feedforwardVolts = proportionalVolts = derivativeVolts = 0;
  }
}
