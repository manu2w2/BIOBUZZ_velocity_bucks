package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.OdometryAimConfig;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;

public class PinpointSubsystem extends SubsystemBase {
  /** Position and velocity in the field frame set during INIT. */
  public static final class Sample {
    public final double x, y, heading, vx, vy, turnRate;

    public Sample(double x, double y, double heading, double vx, double vy, double turnRate) {
      this.x = x;
      this.y = y;
      this.heading = heading;
      this.vx = vx;
      this.vy = vy;
      this.turnRate = turnRate;
    }
  }

  private final GoBildaPinpointDriver pinpoint;
  private final Pose2D initialPose;
  private boolean poseInitialized;
  private boolean initializationClosed;

  public PinpointSubsystem(HardwareMap hardwareMap) {
    if (!Double.isFinite(OdometryAimConfig.xPodOffsetMm)
        || !Double.isFinite(OdometryAimConfig.yPodOffsetMm)
        || !Double.isFinite(OdometryAimConfig.initialXInches)
        || !Double.isFinite(OdometryAimConfig.initialYInches)
        || !Double.isFinite(OdometryAimConfig.initialHeadingDegrees)) {
      throw new IllegalArgumentException("Configuracion de Pinpoint invalida");
    }
    initialPose = new Pose2D(DistanceUnit.INCH, OdometryAimConfig.initialXInches,
        OdometryAimConfig.initialYInches, AngleUnit.DEGREES, OdometryAimConfig.initialHeadingDegrees);
    pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, RobotConstants.PINPOINT_ODOMETRY);
    pinpoint.setOffsets(OdometryAimConfig.xPodOffsetMm, OdometryAimConfig.yPodOffsetMm, DistanceUnit.MM);
    pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
    pinpoint.setEncoderDirections(
        OdometryAimConfig.reverseX ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD,
        OdometryAimConfig.reverseY ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD);
    // Robot must stay still during IMU calibration; initial field pose is applied once READY.
    pinpoint.resetPosAndIMU();
  }

  public void finishInitialization() {
    initializationClosed = true;
  }

  public GoBildaPinpointDriver.DeviceStatus status() {
    return pinpoint.getDeviceStatus();
  }

  /** Reads the pose and cached velocities from the same bulk update. */
  public Sample readSample() {
    Pose2D pose = readPose();
    if (pose == null) return null;
    double vx = pinpoint.getVelX(DistanceUnit.INCH);
    double vy = pinpoint.getVelY(DistanceUnit.INCH);
    double turnRate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
    if (!Double.isFinite(vx) || !Double.isFinite(vy) || !Double.isFinite(turnRate)) return null;
    return new Sample(pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH),
        pose.getHeading(AngleUnit.DEGREES), vx, vy, turnRate);
  }

  /** Returns null if the sensor does not have a valid initialized pose. */
  public Pose2D readPose() {
    pinpoint.update();
    if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
      return null;
    }
    if (!poseInitialized) {
      if (initializationClosed) {
        return null;
      }
      pinpoint.setPosition(initialPose);
      poseInitialized = true;
      // Require a subsequent hardware read after setting pose.
      return null;
    }
    Pose2D pose = pinpoint.getPosition();
    if (pose == null || !Double.isFinite(pose.getX(DistanceUnit.INCH))
        || !Double.isFinite(pose.getY(DistanceUnit.INCH))
        || !Double.isFinite(pose.getHeading(AngleUnit.DEGREES))) return null;
    return pose;
  }
}
