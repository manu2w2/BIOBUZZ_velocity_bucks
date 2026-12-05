package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.CellVisionConfig;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;

public final class LimelightCellVision {
  private static final long MAX_FRAME_AGE_MS = 150;
  private static final double MAX_UPPER_ROLL_ERROR_DEGREES = 35;

  public static final class Observation {
    public final double frame;
    public final int firstTagId;
    public final double txDegrees;

    private Observation(double frame, int firstTagId, double txDegrees) {
      this.frame = frame;
      this.firstTagId = firstTagId;
      this.txDegrees = txDegrees;
    }
  }

  private final Limelight3A camera;
  private final int pipeline = CellVisionConfig.pipeline;
  private final int firstAllianceTag;
  private double lastFrame = Double.NaN;
  private long lastFrameNanos;
  private Observation observation;

  public LimelightCellVision(HardwareMap hardwareMap, boolean redAlliance) {
    this(hardwareMap.get(Limelight3A.class, RobotConstants.LIMELIGHT_CAMERA), redAlliance);
  }

  LimelightCellVision(Limelight3A camera, boolean redAlliance) {
    this.camera = camera;
    firstAllianceTag = redAlliance ? 30 : 38;
  }

  public void start() {
    camera.setPollRateHz(30);
    if (pipeline < 0 || pipeline > 9 || !camera.pipelineSwitch(pipeline)) {
      throw new IllegalStateException("No se pudo seleccionar el pipeline AprilTag");
    }
    camera.start();
  }

  public Observation read(long nowNanos) {
    LLResult result = camera.getLatestResult();
    if (result == null || !result.isValid() || result.getPipelineIndex() != pipeline) {
      return observation = null;
    }
    double frame = result.getTimestamp();
    long ageMs = result.getStaleness();
    if (!Double.isFinite(frame) || frame <= 0 || ageMs < 0 || ageMs > MAX_FRAME_AGE_MS) {
      return observation = null;
    }
    if (frame == lastFrame) {
      if (nowNanos - lastFrameNanos > MAX_FRAME_AGE_MS * 1_000_000L) observation = null;
      return observation;
    }
    boolean restarted = frame < lastFrame;
    lastFrame = frame;
    lastFrameNanos = nowNanos;
    return observation = restarted ? null : selectCell(result.getFiducialResults(), frame);
  }

  private Observation selectCell(List<FiducialResult> tags, double frame) {
    double upperRoll = CellVisionConfig.upperCellImageRollDegrees;
    if (tags == null || !Double.isFinite(upperRoll)) return null;
    int chosenGroup = -1;
    int lowerGroups = 0;
    int count = 0;
    double sumTx = 0;
    for (FiducialResult tag : tags) {
      int index = tag.getFiducialId() - firstAllianceTag;
      if (index < 0 || index >= 8) continue;
      double tx = tag.getTargetXDegrees();
      Pose3D pose = tag.getTargetPoseCameraSpace();
      if (!Double.isFinite(tx) || pose == null) continue;

      // In Limelight camera space, yaw describes rotation around the viewing axis.
      double roll = pose.getOrientation().getYaw(AngleUnit.DEGREES);
      if (!Double.isFinite(roll)) continue;
      int group = index / 4;
      double error = Math.abs(Math.IEEEremainder(roll - upperRoll, 360.0));
      if (error >= 180 - MAX_UPPER_ROLL_ERROR_DEGREES) lowerGroups |= 1 << group;
      if (error > MAX_UPPER_ROLL_ERROR_DEGREES) continue;
      if (chosenGroup >= 0 && chosenGroup != group) return null;

      chosenGroup = group;
      sumTx += tx;
      count++;
    }
    if (count == 0 || (lowerGroups & (1 << chosenGroup)) != 0) return null;
    return new Observation(frame, firstAllianceTag + 4 * chosenGroup, sumTx / count);
  }

  public void stop() {
    camera.stop();
  }
}
