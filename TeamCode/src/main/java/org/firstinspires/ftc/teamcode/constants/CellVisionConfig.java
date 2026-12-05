package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;
import dev.frozenmilk.sinister.loading.Pinned;

@Pinned
@Configurable
public final class CellVisionConfig {
  private CellVisionConfig() {}

  public static volatile String cameraName = "limelight";
  public static volatile int pipeline = 0;
  public static volatile double upperCellImageRollDegrees = 0;
  public static volatile double txOffsetDegrees = 0;
  // Camera-positive tx points right; positive turret degrees follow the encoder.
  public static volatile boolean invertTx = true;
}
