package org.firstinspires.ftc.teamcode.commands;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.times;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import org.firstinspires.ftc.teamcode.constants.PanelsConfig.TurretConfig;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem.Sample;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class TurretAimCommandTest {
  private final TurretSubsystem turret = mock(TurretSubsystem.class);
  private final PinpointSubsystem pinpoint = mock(PinpointSubsystem.class);
  private final boolean oldCompensation = TurretConfig.compensateMotion;
  private final double oldFeed = TurretConfig.feedDelaySec;
  private final double oldFlight = TurretConfig.flightTimeSec;
  private TurretAimCommand command;
  private double now;

  @Before public void setup() {
    TurretConfig.compensateMotion = false;
    when(turret.sampleAngle()).thenReturn(true);
    when(turret.setTargetDegrees(anyDouble())).thenReturn(true);
    when(turret.update()).thenReturn(true);
    start();
  }

  @After public void restoreConfig() {
    TurretConfig.compensateMotion = oldCompensation;
    TurretConfig.feedDelaySec = oldFeed;
    TurretConfig.flightTimeSec = oldFlight;
  }

  @Test public void waitsForStableAimAndInvalidatesItOnCellSwitch() {
    tick(0, sample(-8, 0));
    tick(.10, sample(-8, 0));
    assertFalse(command.ready());
    tick(.20, sample(-8, 0));
    assertTrue(command.ready());
    tick(.30, sample(8, 0));
    assertTrue(command.sideChanged());
    assertFalse(command.ready());
    tick(.40, sample(8, 0));
    assertFalse(command.sideChanged());
    tick(.50, sample(8, 0));
    assertTrue(command.ready());
    verify(pinpoint, times(6)).readSample();
    clearInvocations(turret);
    command.end(true);
    assertFalse(command.ready());
    verify(turret).stop();
  }

  @Test public void invalidPoseTooMuchSpeedAndLoopGapStopTheTurret() {
    tick(0, sample(-8, 0));
    tick(.10, sample(-8, 0));
    tick(.20, sample(-8, 0));
    assertTrue(command.ready());
    clearInvocations(turret);
    tick(.30, null);
    assertFalse(command.ready());
    verify(turret).stop();
    tick(.40, sample(-8, 100));
    tick(.65, sample(-8, 0));
    verify(turret, times(3)).stop();
    verify(turret, never()).update();
  }

  @Test public void rejectsAnUnreachableAngleWithoutDrivingTheMotor() {
    when(turret.setTargetDegrees(anyDouble())).thenReturn(false);
    clearInvocations(turret);
    tick(0, sample(-8, 0));
    assertFalse(command.ready());
    verify(turret).stop();
    verify(turret, never()).update();
  }

  @Test public void compensationRequiresMeasuredTimes() {
    TurretConfig.compensateMotion = true;
    start();
    tick(0, sample(-8, 0));
    assertFalse(command.ready());
    verify(turret, never()).update();
  }

  @Test public void usesBothMeasuredTimesToCommandTheLeadAngle() {
    TurretConfig.compensateMotion = true;
    TurretConfig.feedDelaySec = .20;
    TurretConfig.flightTimeSec = .30;
    start();
    tick(0, new Sample(-50, -16.52, 0, 0, 10, 0));

    double expected = Math.toDegrees(Math.atan2(-5, 37.26));
    assertEquals(-21.52, command.solution().y, 1e-9);
    assertEquals(expected, command.solution().angle, 1e-9);
    verify(turret).setTargetDegrees(command.solution().angle);
  }

  private void start() {
    command = new TurretAimCommand(turret, pinpoint, true, () -> now);
    command.initialize();
  }

  private void tick(double time, Sample sample) {
    now = time;
    when(pinpoint.readSample()).thenReturn(sample);
    command.execute();
  }

  private static Sample sample(double y, double vx) {
    return new Sample(-50, y, 0, vx, 0, 0);
  }
}
