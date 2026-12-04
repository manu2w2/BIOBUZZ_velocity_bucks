package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;
import dev.frozenmilk.sinister.loading.Pinned;

@Pinned
@Configurable
public final class PollenServoConfig {
  private PollenServoConfig() {}

  // Set both calibrated positions in [0, 1] before INIT to enable the servo.
  public static volatile double upPosition = -1.0;
  public static volatile double downPosition = -1.0;
}
