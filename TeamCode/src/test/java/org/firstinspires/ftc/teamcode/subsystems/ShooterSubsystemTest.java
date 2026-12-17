package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.mockConstruction;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import java.util.Collections;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.junit.Test;
import org.mockito.MockedConstruction;

public class ShooterSubsystemTest {
  @Test public void teleOpUsesOnlyFeedforwardInStandbyAndReturnsToItAfterShooting() {
    HardwareMap hardwareMap = mock(HardwareMap.class);
    VoltageSensor battery = mock(VoltageSensor.class);
    when(hardwareMap.getAll(VoltageSensor.class)).thenReturn(Collections.singletonList(battery));
    when(battery.getVoltage()).thenReturn(12.0);
    AtomicBoolean toggle = new AtomicBoolean();
    AtomicBoolean fire = new AtomicBoolean();
    double standbyVolts = ShooterConfig.kS + ShooterConfig.kV * 500;
    try (MockedConstruction<MotorEx> motors = mockConstruction(MotorEx.class,
        (motor, context) -> motor.motor = mock(DcMotor.class))) {
      ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
      MotorEx motor = motors.constructed().get(0);
      verify(motor).setInverted(false);
      Command command = shooter.teleOpCommand(toggle::get, fire::get, () -> Double.NaN);
      command.initialize();
      assertEquals(0, shooter.getOutputPower(), 0);

      when(motor.getVelocity()).thenReturn(300.0);
      command.execute();
      assertTrue(shooter.isStandby());
      assertFalse(shooter.isActive());
      assertEquals(standbyVolts, shooter.appliedVolts(), 1e-9);

      when(motor.getVelocity()).thenReturn(600.0);
      command.execute();
      assertEquals(standbyVolts, shooter.appliedVolts(), 1e-9);

      fire.set(true);
      command.execute();
      assertTrue(shooter.isActive());
      assertFalse(shooter.isStandby());
      assertTrue(shooter.controller().pVolts > 0);

      fire.set(false);
      command.execute();
      assertTrue(shooter.isStandby());
      assertFalse(shooter.isActive());
      assertEquals(0, shooter.controller().pVolts, 0);
      assertEquals(0, shooter.controller().dVolts, 0);
      assertEquals(standbyVolts, shooter.appliedVolts(), 1e-9);

      toggle.set(true);
      command.execute();
      assertTrue(shooter.isActive());
      toggle.set(false);
      command.execute();
      assertTrue(shooter.isActive());
      toggle.set(true);
      command.execute();
      assertTrue(shooter.isStandby());

      when(motor.getVelocity()).thenReturn(Double.NaN, 500.0);
      command.execute();
      assertFalse(shooter.validReading());
      assertEquals(0, shooter.getOutputPower(), 0);
      command.execute();
      assertEquals(standbyVolts, shooter.appliedVolts(), 1e-9);

      command.end(true);
      assertFalse(shooter.isStandby());
      assertEquals(0, shooter.getOutputPower(), 0);
    }
  }

  @Test public void roundsVelocityAndTargetBeforeCalculatingMotorOutput() {
    HardwareMap hardwareMap = mock(HardwareMap.class);
    VoltageSensor battery = mock(VoltageSensor.class);
    when(hardwareMap.getAll(VoltageSensor.class)).thenReturn(Collections.singletonList(battery));
    when(battery.getVoltage()).thenReturn(12.0);
    try (MockedConstruction<MotorEx> motors = mockConstruction(MotorEx.class,
        (motor, context) -> motor.motor = mock(DcMotor.class))) {
      ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
      MotorEx motor = motors.constructed().get(0);
      when(motor.getVelocity()).thenReturn(1159.49, Double.NaN);
      shooter.setTargetTicksPerSecond(1160.75);
      shooter.update();

      assertTrue(shooter.validReading());
      assertEquals(1161, shooter.getTargetTicksPerSecond());
      assertEquals(1159.0, shooter.getVelocityTicksPerSecond(), 0.0);
      assertEquals(2 * ShooterConfig.kP, shooter.controller().pVolts, 1e-9);

      shooter.update();
      assertFalse(shooter.validReading());
      assertEquals(0.0, shooter.getOutputPower(), 0.0);
    }
  }

  @Test public void followsDistanceCurveAndFallsBackToManualTarget() {
    HardwareMap hardwareMap = mock(HardwareMap.class);
    DoubleSupplier distance = mock(DoubleSupplier.class);
    when(distance.getAsDouble()).thenReturn(60.0, 105.96184, 170.6111249000001,
        171.0, 180.0, Double.NaN, -1.0);
    int previousTarget = ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND;
    try (MockedConstruction<MotorEx> motors = mockConstruction(MotorEx.class,
        (motor, context) -> motor.motor = mock(DcMotor.class))) {
      ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
      Command command = shooter.teleOpCommand(() -> false, () -> true, distance);
      command.initialize();

      ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND = 1100;
      command.execute();
      assertEquals(1261, shooter.getTargetTicksPerSecond());
      command.execute();
      assertEquals(1500, shooter.getTargetTicksPerSecond());
      command.execute();
      assertEquals(2170, shooter.getTargetTicksPerSecond());
      command.execute();
      assertEquals(1100, shooter.getTargetTicksPerSecond());

      ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND = 1200;
      command.execute();
      assertEquals(1200, shooter.getTargetTicksPerSecond());

      ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND = 1300;
      command.execute();
      assertEquals(1300, shooter.getTargetTicksPerSecond());

      ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND = 0;
      command.execute();
      assertEquals(1300, shooter.getTargetTicksPerSecond());

      command.end(false);
      assertFalse(shooter.isActive());
    } finally {
      ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND = previousTarget;
    }
  }

  @Test public void usesLiveDistanceCurveSettingsAndCanDisableTheCurve() {
    HardwareMap hardwareMap = mock(HardwareMap.class);
    AtomicBoolean distanceRead = new AtomicBoolean();
    DoubleSupplier distance = () -> {
      distanceRead.set(true);
      return 60.0;
    };
    boolean previousEnabled = ShooterConfig.useDistanceCurve;
    double previousQuadratic = ShooterConfig.distanceCurveQuadratic;
    double previousLinear = ShooterConfig.distanceCurveLinear;
    double previousConstant = ShooterConfig.distanceCurveConstant;
    int previousTarget = ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND;
    try (MockedConstruction<MotorEx> motors = mockConstruction(MotorEx.class,
        (motor, context) -> motor.motor = mock(DcMotor.class))) {
      ShooterSubsystem shooter = new ShooterSubsystem(hardwareMap);
      Command command = shooter.teleOpCommand(() -> false, () -> true, distance);
      command.initialize();

      ShooterConfig.useDistanceCurve = false;
      ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND = 1100;
      command.execute();
      assertEquals(1100, shooter.getTargetTicksPerSecond());
      assertFalse(distanceRead.get());

      ShooterConfig.distanceCurveQuadratic = -0.0001;
      ShooterConfig.distanceCurveLinear = 0.4;
      ShooterConfig.distanceCurveConstant = -240;
      ShooterConfig.useDistanceCurve = true;
      command.execute();
      assertTrue(distanceRead.get());
      assertEquals(1000, shooter.getTargetTicksPerSecond());

      ShooterConfig.distanceCurveQuadratic = 0;
      command.execute();
      assertEquals(750, shooter.getTargetTicksPerSecond());

      ShooterConfig.distanceCurveQuadratic = -0.001;
      command.execute();
      assertEquals(1100, shooter.getTargetTicksPerSecond());

      ShooterConfig.distanceCurveQuadratic = -0.0001;
      ShooterConfig.useDistanceCurve = false;
      ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND = 1200;
      distanceRead.set(false);
      command.execute();
      assertEquals(1200, shooter.getTargetTicksPerSecond());
      assertFalse(distanceRead.get());
      command.end(false);
    } finally {
      ShooterConfig.useDistanceCurve = previousEnabled;
      ShooterConfig.distanceCurveQuadratic = previousQuadratic;
      ShooterConfig.distanceCurveLinear = previousLinear;
      ShooterConfig.distanceCurveConstant = previousConstant;
      ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND = previousTarget;
    }
  }
}
