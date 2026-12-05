package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.*;
import static org.mockito.Mockito.*;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import java.util.Arrays;
import java.util.concurrent.atomic.AtomicBoolean;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.commands.LimelightAimCommand;
import org.junit.Test;

public class LimelightCellVisionTest {
  private final Limelight3A camera = mock(Limelight3A.class);
  private final LLResult frame = mock(LLResult.class);

  @Test public void followsOnlyTheUpperCellOfTheSelectedAlliance() {
    show(tag(34, 8, 0), tag(35, 4, 0), tag(30, -15, 180), tag(42, -10, 0));

    LimelightCellVision.Observation red = new LimelightCellVision(camera, true).read(0);
    assertEquals(34, red.firstTagId);
    assertEquals(6, red.txDegrees, 0);

    LimelightCellVision.Observation blue = new LimelightCellVision(camera, false).read(0);
    assertEquals(42, blue.firstTagId);
    assertEquals(-10, blue.txDegrees, 0);
  }

  @Test public void rejectsAmbiguousOrExpiredResults() {
    show(tag(30, -5, 0), tag(34, 5, 0));
    assertNull(new LimelightCellVision(camera, true).read(0));

    show(tag(30, -5, 180));
    assertNull(new LimelightCellVision(camera, true).read(0));

    show(tag(30, -5, 0));
    LimelightCellVision vision = new LimelightCellVision(camera, true);
    assertNotNull(vision.read(0));
    assertNull(vision.read(151_000_000L));

    when(frame.getStaleness()).thenReturn(151L);
    assertNull(new LimelightCellVision(camera, true).read(0));
  }

  @Test public void tracksAutomaticallyAfterFreshCenterPressAndBrakesOnLoss() {
    show(tag(30, 8, 0));
    TurretSubsystem turret = mock(TurretSubsystem.class);
    when(turret.confirmCenter()).thenReturn(true);
    when(turret.setRelativeTargetDegrees(-8)).thenReturn(true);
    AtomicBoolean center = new AtomicBoolean(true);
    LimelightAimCommand command = new LimelightAimCommand(turret,
        new LimelightCellVision(camera, true), center::get, () -> false);
    command.initialize();
    command.execute();
    verify(turret, never()).confirmCenter();
    verify(turret, never()).update();

    center.set(false);
    command.execute();
    center.set(true);
    command.execute();
    verify(turret).confirmCenter();
    verify(turret).setRelativeTargetDegrees(-8);
    verify(turret).update();

    when(turret.isCalibrated()).thenReturn(true);
    command.execute();
    verify(turret, times(1)).setRelativeTargetDegrees(-8);
    clearInvocations(turret);
    when(camera.getLatestResult()).thenReturn(null);
    command.execute();
    verify(turret).stop();
    verify(turret, never()).update();
  }

  private void show(FiducialResult... tags) {
    when(camera.getLatestResult()).thenReturn(frame);
    when(frame.getTimestamp()).thenReturn(1.0);
    when(frame.isValid()).thenReturn(true);
    when(frame.getFiducialResults()).thenReturn(Arrays.asList(tags));
  }

  private static FiducialResult tag(int id, double tx, double imageRoll) {
    FiducialResult tag = mock(FiducialResult.class);
    Pose3D pose = mock(Pose3D.class);
    YawPitchRollAngles orientation = mock(YawPitchRollAngles.class);
    when(tag.getFiducialId()).thenReturn(id);
    when(tag.getTargetXDegrees()).thenReturn(tx);
    when(tag.getTargetPoseCameraSpace()).thenReturn(pose);
    when(pose.getOrientation()).thenReturn(orientation);
    when(orientation.getYaw(AngleUnit.DEGREES)).thenReturn(imageRoll);
    return tag;
  }
}
