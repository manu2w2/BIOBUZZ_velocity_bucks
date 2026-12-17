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
  /** Posición y velocidad en el marco de campo establecido durante INIT. */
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
  private final double xPodOffsetMm;
  private final double yPodOffsetMm;
  private boolean poseInitialized;
  private boolean initializationClosed;

  public PinpointSubsystem(HardwareMap hardwareMap) {
    xPodOffsetMm = OdometryAimConfig.xPodOffsetMm;
    yPodOffsetMm = OdometryAimConfig.yPodOffsetMm;
    if (!Double.isFinite(xPodOffsetMm) || !Double.isFinite(yPodOffsetMm)) {
      throw new IllegalArgumentException("Configuracion de Pinpoint invalida");
    }
    initialPose = OdometryAimConfig.initialPose();
    pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, RobotConstants.PINPOINT_ODOMETRY);
    pinpoint.setOffsets(xPodOffsetMm, yPodOffsetMm, DistanceUnit.MM);
    pinpoint.setEncoderResolution(OdometryAimConfig.POD_TYPE);
    pinpoint.setEncoderDirections(OdometryAimConfig.xPodDirection(), OdometryAimConfig.yPodDirection());
    // Mantener el robot inmóvil durante la calibración de la IMU hasta que el sensor esté READY.
    pinpoint.resetPosAndIMU();
  }

  /** Cierra la ventana de calibración al arrancar para evitar reubicar el robot en movimiento. */
  public void finishInitialization() {
    initializationClosed = true;
  }

  public GoBildaPinpointDriver.DeviceStatus status() {
    return pinpoint.getDeviceStatus();
  }

  public int encoderX() { return pinpoint.getEncoderX(); }
  public int encoderY() { return pinpoint.getEncoderY(); }
  public double xPodOffsetMm() { return xPodOffsetMm; }
  public double yPodOffsetMm() { return yPodOffsetMm; }

  /** Lee pose y velocidades de una sola actualización del sensor. */
  public Sample readSample() {
    Pose2D pose = readPose();
    if (pose == null) return null;
    double vx = pinpoint.getVelX(OdometryAimConfig.FIELD_UNIT);
    double vy = pinpoint.getVelY(OdometryAimConfig.FIELD_UNIT);
    double turnRate = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
    if (!Double.isFinite(vx) || !Double.isFinite(vy) || !Double.isFinite(turnRate)) return null;
    return new Sample(pose.getX(OdometryAimConfig.FIELD_UNIT), pose.getY(OdometryAimConfig.FIELD_UNIT),
        pose.getHeading(AngleUnit.DEGREES), vx, vy, turnRate);
  }

  /** Aplica la pose de salida una vez y omite lecturas sin una pose inicial válida. */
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
      // Espera la siguiente lectura del hardware para usar la pose que se acaba de aplicar.
      return null;
    }
    Pose2D pose = pinpoint.getPosition();
    if (pose == null || !Double.isFinite(pose.getX(OdometryAimConfig.FIELD_UNIT))
        || !Double.isFinite(pose.getY(OdometryAimConfig.FIELD_UNIT))
        || !Double.isFinite(pose.getHeading(AngleUnit.DEGREES))) return null;
    return pose;
  }
}
