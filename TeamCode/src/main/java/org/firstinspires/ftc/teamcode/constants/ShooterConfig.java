package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;
import dev.frozenmilk.sinister.loading.Pinned;

// Panels and Sloth-loaded OpModes must share the same static fields.
@Pinned
@Configurable
public final class ShooterConfig {
  private ShooterConfig() {}

  public static volatile double kSVolts = 0.2;
  public static volatile double kVVoltsPerTickPerSecond = 0.0052;
  public static volatile double kPVoltsPerTickPerSecond = 0.03;
  public static volatile double kDVoltsPerTickPerSecondSquared = 0.005;
  public static volatile double maxTestVolts = 10;
  public static volatile double testTargetTicksPerSecond = 1166.6666666666667;
  public static volatile double SHOOTER_TARGET_TICKS_PER_SECOND = 1166.6666666666667;
  public static volatile double settlingBandPercent = 3;
  // 0 = encoder, 1 = characterization, 2 = three closed-loop steps.
  public static volatile int testMode = 0;
  public static volatile boolean recordTrace = false;
}
