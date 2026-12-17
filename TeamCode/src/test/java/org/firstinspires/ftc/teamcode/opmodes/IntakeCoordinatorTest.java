package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;
import static org.mockito.ArgumentMatchers.anyDouble;
import static org.mockito.Mockito.clearInvocations;
import static org.mockito.Mockito.inOrder;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.never;
import static org.mockito.Mockito.verify;
import static org.mockito.Mockito.when;

import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TwoPositionServoSubsystem;
import org.junit.Before;
import org.junit.Test;
import org.mockito.InOrder;

public class IntakeCoordinatorTest {
  private final IntakeSubsystem intake = mock(IntakeSubsystem.class);
  private final TransferSubsystem transfer = mock(TransferSubsystem.class);
  private final TwoPositionServoSubsystem gate = mock(TwoPositionServoSubsystem.class);
  private final ShooterSubsystem shooter = mock(ShooterSubsystem.class);
  private final IntakeCoordinator coordinator = new IntakeCoordinator(intake, transfer, gate);

  @Before public void start() {
    when(gate.available()).thenReturn(true);
    when(shooter.isActive()).thenReturn(true);
    when(shooter.validReading()).thenReturn(true);
    coordinator.start(0, false);
  }

  @Test public void waitsForTheConfiguredOpeningTimeEvenWithTheWheelBelowTarget() {
    when(shooter.getVelocityTicksPerSecond()).thenReturn(0.0);
    when(shooter.getTargetTicksPerSecond()).thenReturn(1160);

    double previous = ShooterConfig.topeOpenSeconds;
    try {
      ShooterConfig.topeOpenSeconds = .35;
      coordinator.update(.01, false, false, true, shooter);
      assertTrue(coordinator.gateOpen());
      verify(gate).setActive(true);
      coordinator.update(.35, false, false, true, shooter);
      verify(intake, never()).feed(anyDouble());
      verify(transfer, never()).feed(anyDouble());

      coordinator.update(.37, false, false, true, shooter);
      verify(intake).feed(ShooterConfig.feedIntakePower);
      verify(transfer).feed(ShooterConfig.feedTransferPower);
    } finally {
      ShooterConfig.topeOpenSeconds = previous;
    }
  }

  @Test public void stopsActiveCollectionBeforeOpeningAndRestoresItAfterClosing() {
    coordinator.update(.50, true, false, false, shooter);
    verify(intake).intake();
    verify(transfer).collect();
    clearInvocations(intake, transfer, gate);

    coordinator.update(.60, false, false, true, shooter);
    InOrder order = inOrder(transfer, intake, gate);
    order.verify(transfer).stop();
    order.verify(intake).stop();
    order.verify(gate).setActive(true);
    coordinator.update(.79, false, false, true, shooter);
    verify(intake, never()).intake();
    verify(transfer, never()).collect();
    verify(intake, never()).feed(anyDouble());
    verify(transfer, never()).feed(anyDouble());

    coordinator.update(.81, false, false, true, shooter);
    verify(intake).feed(ShooterConfig.feedIntakePower);
    verify(transfer).feed(ShooterConfig.feedTransferPower);
    coordinator.update(.90, false, false, false, shooter);
    verify(gate).setActive(false);
    coordinator.update(1.29, false, false, false, shooter);
    verify(transfer, never()).collect();
    coordinator.update(1.31, false, false, false, shooter);
    verify(intake).intake();
    verify(transfer).collect();
  }

  @Test public void reverseStopsFeedingAndWaitsForTheGateToClose() {
    coordinator.update(.50, false, false, true, shooter);
    coordinator.update(.71, false, false, true, shooter);
    clearInvocations(gate, intake, transfer);

    coordinator.update(.80, false, true, true, shooter);
    assertFalse(coordinator.gateOpen());
    InOrder order = inOrder(transfer, intake, gate);
    order.verify(transfer).stop();
    order.verify(intake).stop();
    order.verify(gate).setActive(false);
    verify(transfer, never()).outtake();
    coordinator.update(1.21, false, true, true, shooter);
    verify(intake).outtake();
    verify(transfer).outtake();

    coordinator.update(1.22, false, false, true, shooter);
    assertTrue(coordinator.gateOpen());
    verify(transfer, never()).feed(anyDouble());
    coordinator.update(1.43, false, false, true, shooter);
    verify(transfer).feed(ShooterConfig.feedTransferPower);
  }

  @Test public void invalidShooterReadingStopsFeedingAndReleaseKeepsTheGateClosed() {
    coordinator.update(.50, false, false, true, shooter);
    clearInvocations(transfer);

    when(shooter.validReading()).thenReturn(false);
    coordinator.update(.60, false, false, true, shooter);
    assertFalse(coordinator.gateOpen());
    verify(transfer, never()).feed(anyDouble());

    when(shooter.validReading()).thenReturn(true);
    coordinator.update(.70, false, false, false, shooter);
    assertFalse(coordinator.gateOpen());
    coordinator.update(.71, false, false, true, shooter);
    assertTrue(coordinator.gateOpen());
    coordinator.update(.85, false, false, true, shooter);
    verify(transfer, never()).feed(anyDouble());
    coordinator.update(.92, false, false, true, shooter);
    verify(transfer).feed(ShooterConfig.feedTransferPower);
  }
}
