package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;
import dev.frozenmilk.sinister.loading.Pinned;
import java.util.Arrays;

// Panels and Sloth-loaded OpModes must share the same static fields.
@Pinned
public final class PanelsConfig {
  private PanelsConfig() {}

  @Pinned
  @Configurable
  public static final class ShooterConfig {
    private ShooterConfig() {}

    public static volatile double kSVolts = 0.21;
    public static volatile double kVVoltsPerTickPerSecond = 0.0053;
    public static volatile double kPVoltsPerTickPerSecond = 0.02;
    public static volatile double kDVoltsPerTickPerSecondSquared = 0.005;
    public static volatile double maxTestVolts = 10;
    public static volatile double testTargetTicksPerSecond = 1166.6666666666667;
    public static volatile double SHOOTER_TARGET_TICKS_PER_SECOND = 1160;
    public static volatile double settlingBandPercent = 3;
    // 0 = encoder, 1 = characterization, 2 = three closed-loop steps.
    public static volatile int testMode = 0;
    public static volatile boolean recordTrace = false;
  }

  /** Initial values must be verified on the actual robot before calibration. */
  @Pinned
  @Configurable
  public static final class TurretConfig {
    private TurretConfig() { }

    public static boolean inverted = false;
    public static double motorTicksPerRevolution = 28.0;
    public static double gearboxRatio3 = 2.89;
    public static double gearboxRatio4 = 3.61;
    public static double motorGearTeeth = 47.0;
    public static double turretGearTeeth = 100.0;

    // Provisional 180-degree total travel; verify cable clearance before motion.
    public static double minAngleDegrees = -90.0;
    public static double maxAngleDegrees = 90.0;
    public static double positionKp = 0.01; // power per degree; initial estimate
    public static double toleranceDegrees = 2.0;
    public static double maxPower = 0.15;
  }

  @Pinned
  @Configurable
  public static final class CellVisionConfig {
    private CellVisionConfig() {}

    public static volatile int pipeline = 0;
    public static volatile double upperCellImageRollDegrees = 0;
    public static volatile double txOffsetDegrees = 0;
    // Camera-positive tx points right; positive turret degrees follow the encoder.
    public static volatile boolean invertTx = true;
  }

  /** Field coordinates are inches; heading and turret mounting angles are CCW degrees. */
  @Pinned
  @Configurable
  public static final class OdometryAimConfig {
    private OdometryAimConfig() { }
    // Set true only after measuring every value and testing the coordinate convention.
    public static boolean measuredConfigurationConfirmed = false;
    public static double xPodOffsetMm = -37.450;
    public static double yPodOffsetMm = -174.705;
    public static boolean reverseX = false;
    public static boolean reverseY = false;
    public static double initialXInches = 0;
    public static double initialYInches = 0;
    public static double initialHeadingDegrees = 0;
    public static double turretForwardInches = 0;
    public static double turretLeftInches = 0;
    public static double turretZeroDegrees = 0;
    // Robot position on the selected field axis chooses the CELL target.
    public static boolean splitOnX = true;
    public static double splitCoordinateInches = 0;
    public static boolean rightOnGreaterSide = true;
    public static double redLeftX = 58;
    public static double redLeftY = 58;
    public static double redRightX = 58;
    public static double redRightY = 84;
    public static double blueLeftX = 84;
    public static double blueLeftY = 58;
    public static double blueRightX = 84;
    public static double blueRightY = 84;

    public static boolean valid() {
      if (!measuredConfigurationConfirmed) {
        return false;
      }
      for (double value : numericValues()) if (!Double.isFinite(value)) return false;
      return (redLeftX != redRightX || redLeftY != redRightY)
          && (blueLeftX != blueRightX || blueLeftY != blueRightY);
    }

    /** Snapshot used to stop tracking if field calibration changes during an OpMode. */
    public static String signature() {
      return RobotConstants.PINPOINT_ODOMETRY + ":" + reverseX + ":" + reverseY + ":" + splitOnX + ":" + rightOnGreaterSide
          + Arrays.toString(numericValues());
    }

    private static double[] numericValues() {
      return new double[] {xPodOffsetMm, yPodOffsetMm, initialXInches, initialYInches,
          initialHeadingDegrees, turretForwardInches, turretLeftInches, turretZeroDegrees,
          splitCoordinateInches, redLeftX, redLeftY, redRightX, redRightY,
          blueLeftX, blueLeftY, blueRightX, blueRightY};
    }
  }

  @Pinned
  @Configurable
  public static final class PollenServoConfig {
    private PollenServoConfig() {}

    // Set both calibrated positions in [0, 1] before INIT to enable the servo.
    public static volatile double upPosition = -1.0;
    public static volatile double downPosition = -1.0;
  }
}
