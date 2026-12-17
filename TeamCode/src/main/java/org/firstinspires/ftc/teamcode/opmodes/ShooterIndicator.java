package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/** Indicador goBILDA 3118-0808-0002 con el rango PWM estándar del hub. */
final class ShooterIndicator {
  private static final double RED = 0.280;
  private static final double YELLOW = 0.388;
  private static final double BLUE = 0.611;
  private static final double PURPLE = 0.700;

  private Servo light;
  private double lastPosition = Double.NaN;

  ShooterIndicator(Servo light) {
    this.light = light;
    showStopped();
  }

  void update(ShooterSubsystem shooter, boolean gateOpen) {
    if (gateOpen) show(PURPLE);
    else if (shooter.isStandby() && shooter.validReading()) show(YELLOW);
    else if (!shooter.isActive()) showStopped();
    else show(atTarget(shooter) ? BLUE : YELLOW);
  }

  void showStopped() {
    show(RED);
  }

  boolean available() {
    return light != null;
  }

  private static boolean atTarget(ShooterSubsystem shooter) {
    if (!shooter.validReading()) return false;
    int target = shooter.getTargetTicksPerSecond();
    double band = ShooterConfig.settlingBandPercent;
    return target > 0 && band > 0 && band < 100
        && Math.abs(shooter.getVelocityTicksPerSecond() - target) <= target * band / 100;
  }

  private void show(double position) {
    if (light == null || position == lastPosition) return;
    try {
      light.setPosition(position);
      lastPosition = position;
    } catch (RuntimeException unavailable) {
      // El indicador es opcional. Un fallo del puerto no debe interrumpir TeleOp.
      light = null;
    }
  }
}
