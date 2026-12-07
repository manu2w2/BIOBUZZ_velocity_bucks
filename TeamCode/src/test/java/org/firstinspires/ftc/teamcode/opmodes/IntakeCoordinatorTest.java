package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.Mockito.atLeastOnce;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TwoPositionServoSubsystem;
import org.junit.Test;

public class IntakeCoordinatorTest {
  @Test public void stableRpmAndAimOpenTheGateAndAimLossPausesBothMotors() {
    IntakeSubsystem intake = mock(IntakeSubsystem.class);
    TransferSubsystem transfer = mock(TransferSubsystem.class);
    TwoPositionServoSubsystem gate = mock(TwoPositionServoSubsystem.class);
    ShooterSubsystem shooter = mock(ShooterSubsystem.class);
    when(gate.available()).thenReturn(true);
    when(shooter.isActive()).thenReturn(true);
    when(shooter.validReading()).thenReturn(true);
    when(shooter.getVelocityTicksPerSecond()).thenReturn(1160.0);
    when(shooter.getTargetTicksPerSecond()).thenReturn(1160.0);
    IntakeCoordinator coordinator = new IntakeCoordinator(intake, transfer, gate);
    coordinator.start(0, false);

    for (double now : new double[]{.10, .20, .30, .41}) {
      coordinator.update(now, false, false, true, false, shooter);
      assertFalse(coordinator.gateOpen());
    }
    coordinator.update(.50, false, false, true, true, shooter);
    assertTrue(coordinator.gateOpen());
    coordinator.update(.61, false, false, true, true, shooter);
    verify(transfer, never()).feed(anyDouble());
    coordinator.update(.71, false, false, true, true, shooter);
    verify(intake).feed(ShooterConfig.feedIntakePower);
    verify(transfer).feed(ShooterConfig.feedTransferPower);

    clearInvocations(intake, transfer, gate);
    coordinator.update(.80, false, false, true, false, shooter);
    assertFalse(coordinator.gateOpen());
    verify(intake, atLeastOnce()).stop();
    verify(transfer, atLeastOnce()).stop();
    verify(gate).setActive(false);
    for (double now : new double[]{.91, 1.02, 1.13, 1.19}) {
      coordinator.update(now, false, false, true, true, shooter);
      assertFalse(coordinator.gateOpen());
    }
    verify(transfer, never()).feed(anyDouble());
    coordinator.update(1.21, false, false, true, true, shooter);
    assertTrue(coordinator.gateOpen());
    coordinator.update(1.32, false, false, true, true, shooter);
    verify(transfer, never()).feed(anyDouble());
    coordinator.update(1.43, false, false, true, true, shooter);
    verify(transfer).feed(ShooterConfig.feedTransferPower);
  }

  @Test public void retriesOpeningAfterAimReturnsAndTheGateHasFinishedClosing() {
    IntakeSubsystem intake = mock(IntakeSubsystem.class);
    TransferSubsystem transfer = mock(TransferSubsystem.class);
    TwoPositionServoSubsystem gate = mock(TwoPositionServoSubsystem.class);
    ShooterSubsystem shooter = mock(ShooterSubsystem.class);
    when(gate.available()).thenReturn(true);
    when(shooter.isActive()).thenReturn(true);
    when(shooter.validReading()).thenReturn(true);
    when(shooter.getVelocityTicksPerSecond()).thenReturn(1114.0);
    when(shooter.getTargetTicksPerSecond()).thenReturn(1160.0);
    IntakeCoordinator coordinator = new IntakeCoordinator(intake, transfer, gate);
    coordinator.start(0, false);

    for (double now : new double[]{.10, .20, .30, .41}) {
      coordinator.update(now, false, false, true, true, shooter);
    }
    assertTrue(coordinator.gateOpen());
    coordinator.update(.48, false, false, true, false, shooter);
    assertFalse(coordinator.gateOpen());
    verify(transfer, never()).feed(anyDouble());

    for (double now : new double[]{.58, .68, .78, .87}) {
      coordinator.update(now, false, false, true, true, shooter);
      assertFalse(coordinator.gateOpen());
    }
    coordinator.update(.90, false, false, true, true, shooter);
    assertTrue(coordinator.gateOpen());
    coordinator.update(1.01, false, false, true, true, shooter);
    verify(transfer, never()).feed(anyDouble());
    coordinator.update(1.12, false, false, true, true, shooter);
    verify(transfer).feed(ShooterConfig.feedTransferPower);
  }
}
