package org.firstinspires.ftc.teamcode.pedroPathing;

import static org.junit.Assert.assertEquals;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.OdometryAimConfig;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;
import org.junit.Test;
import org.mockito.ArgumentCaptor;

public class SharedFieldFrameTest {
  @Test public void teleOpAndPedroSetTheSamePhysicalPoseAndPodSetup() {
    double oldX = OdometryAimConfig.initialXInches;
    double oldY = OdometryAimConfig.initialYInches;
    double oldHeading = OdometryAimConfig.initialHeadingDegrees;
    boolean oldReverse = OdometryAimConfig.reverseX;
    try {
      OdometryAimConfig.initialXInches = 24;
      OdometryAimConfig.initialYInches = 36;
      OdometryAimConfig.initialHeadingDegrees = 90;
      OdometryAimConfig.reverseX = true;
      HardwareMap hardware = mock(HardwareMap.class);
      GoBildaPinpointDriver driver = mock(GoBildaPinpointDriver.class);
      when(hardware.get(GoBildaPinpointDriver.class, RobotConstants.PINPOINT_ODOMETRY)).thenReturn(driver);
      when(driver.getDeviceStatus()).thenReturn(DeviceStatus.READY);

      new PinpointSubsystem(hardware).readPose();
      new PinpointLocalizer(hardware, Constants.localizerConfig()).setPose(Constants.initialPose());

      ArgumentCaptor<Pose2D> poses = ArgumentCaptor.forClass(Pose2D.class);
      verify(driver, times(2)).setPosition(poses.capture());
      for (Pose2D pose : poses.getAllValues()) {
        assertEquals(24, pose.getX(DistanceUnit.INCH), 1e-9);
        assertEquals(36, pose.getY(DistanceUnit.INCH), 1e-9);
        assertEquals(90, pose.getHeading(AngleUnit.DEGREES), 1e-9);
      }
      verify(driver, times(2)).setOffsets(OdometryAimConfig.xPodOffsetMm,
          OdometryAimConfig.yPodOffsetMm, DistanceUnit.MM);
      verify(driver, times(2)).setEncoderResolution(OdometryAimConfig.POD_TYPE);
      verify(driver, times(2)).setEncoderDirections(OdometryAimConfig.xPodDirection(),
          OdometryAimConfig.yPodDirection());
    } finally {
      OdometryAimConfig.initialXInches = oldX;
      OdometryAimConfig.initialYInches = oldY;
      OdometryAimConfig.initialHeadingDegrees = oldHeading;
      OdometryAimConfig.reverseX = oldReverse;
    }
  }
}
