package org.firstinspires.ftc.teamcode.control;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.control.BurstFeed.State;
import org.junit.Test;

public class BurstFeedTest {
  private final BurstFeed feed = new BurstFeed();

  @Test public void waitsForUpperAndLowerRpmAndRechecksAfterOpening() {
    assertEquals(State.WAITING, tick(0, 2650));
    assertEquals(State.WAITING, tick(.08, 2350));
    assertEquals(State.WAITING, tick(.16, 2500));
    tick(.24, 2500);
    tick(.32, 2500);
    assertEquals(State.OPENING, tick(.40, 2500));
    tick(.50, 2650);
    tick(.60, 2650);
    tick(.70, 2650);
    assertEquals(State.OPENING, tick(.81, 2650));
    tick(.90, 2500);
    tick(1.00, 2500);
    assertEquals(State.FEEDING, tick(1.11, 2500));
  }

  @Test public void openingAndFeedingKeepTheGateOpenForTheWholeBurst() {
    startFeeding();
    assertTrue(feed.gateOpen());
    assertEquals(State.FEEDING, tick(.75, 2275));
    assertEquals(State.IDLE, feed.update(.82, false, false, true, true, 2450, 2500, true));
    assertFalse(feed.gateOpen());
  }

  @Test public void optionalPauseResumesOnlyAfterSettlingWithoutCyclingGate() {
    boolean old = ShooterConfig.pauseFeedForRecovery;
    ShooterConfig.pauseFeedForRecovery = true;
    try {
      startFeeding();
      assertEquals(State.RECOVERING, tick(.75, 2200));
      assertTrue(feed.gateOpen());
      assertEquals(State.RECOVERING, tick(.82, 2350));
      assertEquals(State.RECOVERING, tick(.90, 2500));
      tick(1.00, 2500);
      assertEquals(State.FEEDING, tick(1.11, 2500));
      assertTrue(feed.gateOpen());
    } finally {
      ShooterConfig.pauseFeedForRecovery = old;
    }
  }

  @Test public void invalidShooterReadingClosesGateAndResumesAfterStableRpm() {
    startFeeding();
    assertEquals(State.WAITING, feed.update(.75, true, false, true, false, 2500, 2500, true));
    assertFalse(feed.gateOpen());
    assertEquals(State.WAITING, tick(.82, 2500));
    assertEquals(State.WAITING, tick(.93, 2500));
    assertEquals(State.OPENING, tick(1.04, 2500));
  }

  @Test public void waitsForGateToFinishClosingEvenAtTargetRpm() {
    feed.update(0, true, false, false, true, 2500, 2500, true);
    feed.update(.10, true, false, false, true, 2500, 2500, true);
    assertEquals(State.WAITING, feed.update(.21, true, false, false, true, 2500, 2500, true));
    assertFalse(feed.gateOpen());
    assertEquals(State.OPENING, tick(.30, 2500));
  }

  @Test public void reversalAndStaleSamplesCloseGateWithoutReleasingTheTrigger() {
    startFeeding();
    assertEquals(State.WAITING, tick(1.0, 2500));
    assertEquals(State.IDLE, feed.update(1.1, true, true, true, true, 2500, 2500, true));
    assertFalse(feed.gateOpen());
    assertEquals(State.WAITING, tick(1.2, 2500));
    assertEquals(State.WAITING, tick(1.31, 2500));
    assertEquals(State.OPENING, tick(1.42, 2500));
  }

  @Test public void losingAimWhileFeedingClosesGateAndRetriesWithTriggerHeld() {
    startFeeding();
    assertEquals(State.WAITING, feed.update(.75, true, false, false, true, 2500, 2500, true));
    assertFalse(feed.gateOpen());
    assertEquals(State.OPENING, tick(.82, 2500));
    assertEquals(State.OPENING, tick(.93, 2500));
    assertEquals(State.FEEDING, tick(1.04, 2500));
  }

  @Test public void losingAimBeforeFeedingClosesTheGateAndRetriesWithTriggerHeld() {
    // Un error de 4 % caía fuera de la banda anterior.
    tick(0, 2400);
    tick(.10, 2400);
    assertEquals(State.OPENING, tick(.21, 2400));
    assertEquals(State.WAITING, feed.update(.31, true, false, false, true, 2400, 2500, true));
    assertFalse(feed.gateOpen());
    assertEquals(State.OPENING, tick(.42, 2400));
    assertEquals(State.OPENING, tick(.53, 2400));
    assertEquals(State.FEEDING, tick(.64, 2400));
  }

  private State tick(double time, double rpm) {
    return feed.update(time, true, false, true, true, rpm, 2500, true);
  }

  private void startFeeding() {
    tick(0, 2500);
    tick(.10, 2500);
    assertEquals(State.OPENING, tick(.21, 2500));
    tick(.31, 2500);
    assertEquals(State.OPENING, tick(.40, 2500));
    assertEquals(State.FEEDING, tick(.42, 2500));
    tick(.54, 2500);
    tick(.65, 2500);
  }
}
