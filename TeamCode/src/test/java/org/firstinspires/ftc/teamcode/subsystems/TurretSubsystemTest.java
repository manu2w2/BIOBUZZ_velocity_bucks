package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.doubleThat;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.mockConstruction;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.TurretConfig;
import org.junit.Test;
import org.mockito.MockedConstruction;

public class TurretSubsystemTest {
  @Test public void storesTheCurrentEncoderCountAsZeroWithoutDrivingTheMotor() {
    DcMotor hardware = mock(DcMotor.class);
    String originalMotorName = TurretConfig.motorName;
    TurretConfig.motorName = "turretCalibrationMotor";
    try (MockedConstruction<MotorEx> motors = mockConstruction(MotorEx.class,
        (motor, context) -> {
          assertEquals("turretCalibrationMotor", context.arguments().get(1));
          motor.motor = hardware;
        })) {
      TurretSubsystem turret = new TurretSubsystem(mock(HardwareMap.class));
      MotorEx motor = motors.constructed().get(0);
      when(motor.getCurrentPosition()).thenReturn(318);
      assertTrue(turret.confirmCenter());
      assertTrue(turret.sampleAngle());
      assertEquals(0, turret.getCurrentDegrees(), 0);
      when(motor.getCurrentPosition()).thenReturn(319);
      assertTrue(turret.sampleAngle());
      assertTrue(turret.getCurrentDegrees() > 0);
      verify(motor, never()).set(doubleThat(power -> power != 0));
    } finally {
      TurretConfig.motorName = originalMotorName;
    }
  }

  @Test public void continuesCorrectingInsideTheFiringTolerance() {
    DcMotor hardware = mock(DcMotor.class);
    try (MockedConstruction<MotorEx> motors = mockConstruction(MotorEx.class,
        (motor, context) -> motor.motor = hardware)) {
      TurretSubsystem turret = new TurretSubsystem(mock(HardwareMap.class));
      MotorEx motor = motors.constructed().get(0);
      assertTrue(turret.confirmCenter());
      assertTrue(turret.sampleAngle());
      assertTrue(turret.setTargetDegrees(0.75));
      assertTrue(turret.update());
      assertTrue(turret.getOutput() > 0);
      verify(motor).set(doubleThat(power -> power > 0));
      assertTrue(turret.setTargetDegrees(0.1));
      assertTrue(turret.update());
      assertEquals(0, turret.getOutput(), 0);
    }
  }
}
