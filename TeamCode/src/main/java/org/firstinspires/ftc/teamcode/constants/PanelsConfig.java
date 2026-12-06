package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;
import dev.frozenmilk.sinister.loading.Pinned;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

// Panels and Sloth-loaded OpModes must share the same static fields.
@Pinned
public final class PanelsConfig {
  private PanelsConfig() {}

  @Pinned
  @Configurable
  public static final class ShooterConfig {
    private ShooterConfig() {}

    public static volatile double kS = 0.21;   // V
    public static volatile double kV = 0.0053; // V/(tick/s)
    public static volatile double kP = 0.02;   // V/(tick/s)
    public static volatile double kD = 0.005;  // V/(tick/s²)
    public static volatile double maxTestVolts = 10;
    public static volatile double testTargetTicksPerSecond = 1166.6666666666667;
    public static volatile double SHOOTER_TARGET_TICKS_PER_SECOND = 1160;
    public static volatile double settlingBandPercent = 3;
    // 0 = encoder, 1 = characterization, 2 = three closed-loop steps.
    public static volatile int testMode = 0;
    public static volatile boolean recordTrace = false;
    public static volatile boolean benchPanels = false;

    public static volatile double feedReadyBandPercent = 3.0;
    public static volatile double feedPauseBandPercent = 6.0;
    public static volatile double feedStableSeconds = 0.20;
    public static volatile double topeOpenSeconds = 0.40;
    public static volatile double topeCloseSeconds = 0.40;
    public static volatile double feedIntakePower = RobotConstants.INTAKE_FEED_POWER;
    public static volatile double feedTransferPower = RobotConstants.TRANSFER_FEED_POWER;
    public static volatile boolean pauseFeedForRecovery = false;
  }

  /** Initial values must be verified on the actual robot before calibration. */
  @Pinned
  @Configurable
  public static final class TurretConfig {
    private TurretConfig() {}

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

    // Set from field and bench measurements before INIT.
    public static boolean aimEnabled = false;
    public static boolean compensateMotion = true;
    public static double zeroHeadingDeg = 0;
    public static double maxSpeedIps = 12;
    public static double maxTurnDps = 25;
    public static double aimStableSec = 0.15;
    public static double maxPoseGapSec = 0.15;
    public static double feedDelaySec = -1;
    public static double flightTimeSec = -1;

    public static double ticksPerTurn() {
      return motorTicksPerRevolution * gearboxRatio3 * gearboxRatio4 * turretGearTeeth / motorGearTeeth;
    }
  }

  /** The Pinpoint tracking point is the center of the turret pivot hole. */
  @Pinned
  @Configurable
  public static final class OdometryAimConfig {
    private OdometryAimConfig() {}

    public static final DistanceUnit FIELD_UNIT = DistanceUnit.INCH;
    public static final GoBildaOdometryPods POD_TYPE = GoBildaOdometryPods.goBILDA_4_BAR_POD;
    public static double xPodOffsetMm = -37.450;
    public static double yPodOffsetMm = -174.705;
    public static boolean reverseX = false;
    public static boolean reverseY = false;
    public static double initialXInches = 72;
    public static double initialYInches = 72;
    public static double initialHeadingDegrees = 0;

    // Pedro field coordinates in inches, with (0, 0) at the audience-left corner.
    public static double redPublicX = 59.26;
    public static double redPublicY = 55.48;
    public static double redScoringX = 59.26;
    public static double redScoringY = 88.52;
    public static double bluePublicX = 84.76;
    public static double bluePublicY = 55.48;
    public static double blueScoringX = 84.76;
    public static double blueScoringY = 88.52;
    public static final double CELL_HEIGHT_IN = 58.26;
    public static double sideBoundaryY = 72;
    public static double sideMarginIn = 2;

    public static Pose2D initialPose() {
      if (!Double.isFinite(initialXInches) || !Double.isFinite(initialYInches)
          || !Double.isFinite(initialHeadingDegrees)) {
        throw new IllegalArgumentException("Pose inicial de Pinpoint invalida");
      }
      return new Pose2D(FIELD_UNIT, initialXInches, initialYInches, AngleUnit.DEGREES,
          initialHeadingDegrees);
    }

    public static EncoderDirection xPodDirection() {
      return reverseX ? EncoderDirection.REVERSED : EncoderDirection.FORWARD;
    }

    public static EncoderDirection yPodDirection() {
      return reverseY ? EncoderDirection.REVERSED : EncoderDirection.FORWARD;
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
