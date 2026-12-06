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
    assertEquals(State.WAITING, tick(0, 2600));
    assertEquals(State.WAITING, tick(.08, 2400));
    assertEquals(State.WAITING, tick(.16, 2500));
    tick(.24, 2500);
    tick(.32, 2500);
    assertEquals(State.OPENING, tick(.40, 2500));
    tick(.50, 2600);
    tick(.60, 2600);
    tick(.70, 2600);
    assertEquals(State.OPENING, tick(.81, 2600));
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
      assertEquals(State.RECOVERING, tick(.82, 2380));
      assertEquals(State.RECOVERING, tick(.90, 2500));
      tick(1.00, 2500);
      assertEquals(State.FEEDING, tick(1.11, 2500));
      assertTrue(feed.gateOpen());
    } finally {
      ShooterConfig.pauseFeedForRecovery = old;
    }
  }

  @Test public void invalidShooterReadingLatchesUntilTriggerRelease() {
    startFeeding();
    assertEquals(State.REARM, feed.update(.75, true, false, true, false, 2500, 2500, true));
    assertFalse(feed.gateOpen());
    assertEquals(State.REARM, tick(.82, 2500));
    assertEquals(State.IDLE, feed.update(.90, false, false, true, true, 2500, 2500, true));
    assertEquals(State.WAITING, tick(.97, 2500));
    tick(1.07, 2500);
    assertEquals(State.OPENING, tick(1.18, 2500));
  }

  @Test public void waitsForGateToFinishClosingEvenAtTargetRpm() {
    feed.update(0, true, false, false, true, 2500, 2500, true);
    feed.update(.10, true, false, false, true, 2500, 2500, true);
    assertEquals(State.WAITING, feed.update(.21, true, false, false, true, 2500, 2500, true));
    assertFalse(feed.gateOpen());
    assertEquals(State.OPENING, tick(.30, 2500));
  }

  @Test public void reversalAndStaleSamplesEachRequireRearm() {
    startFeeding();
    assertEquals(State.REARM, tick(1.0, 2500));
    feed.update(1.1, false, false, true, true, 2500, 2500, true);
    assertEquals(State.REARM, feed.update(1.2, true, true, true, true, 2500, 2500, true));
    assertFalse(feed.gateOpen());
  }

  @Test public void switchingCellWhileWaitingRequiresANewTriggerRequest() {
    assertEquals(State.WAITING, tick(0, 2500));
    feed.requireRelease();
    assertEquals(State.REARM, tick(.10, 2500));
    assertEquals(State.REARM, tick(.21, 2500));
    assertEquals(State.IDLE, feed.update(.30, false, false, true, true, 2500, 2500, true));
    assertEquals(State.OPENING, tick(.40, 2500));
  }

  @Test public void losingAimWithTheGateOpenClosesItAndRequiresRelease() {
    startFeeding();
    assertEquals(State.REARM, feed.update(.75, true, false, false, true, 2500, 2500, true));
    assertFalse(feed.gateOpen());
    assertEquals(State.REARM, tick(.82, 2500));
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
