package org.firstinspires.ftc.teamcode.opmodes;

import static org.mockito.Mockito.inOrder;
import static org.mockito.Mockito.mock;
import static org.mockito.Mockito.when;

import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.junit.Test;
import org.mockito.InOrder;

public class ShooterIndicatorTest {
  @Test public void showsShooterSpeedAndPrioritizesTheOpenGate() {
    Servo light = mock(Servo.class);
    ShooterSubsystem shooter = mock(ShooterSubsystem.class);
    ShooterIndicator indicator = new ShooterIndicator(light);
    InOrder positions = inOrder(light);
    positions.verify(light).setPosition(.280);

    when(shooter.isActive()).thenReturn(true);
    when(shooter.getTargetTicksPerSecond()).thenReturn(1160);
    when(shooter.getVelocityTicksPerSecond()).thenReturn(1150.0);
    indicator.update(shooter, false);
    positions.verify(light).setPosition(.388);

    when(shooter.validReading()).thenReturn(true);
    indicator.update(shooter, false);
    positions.verify(light).setPosition(.611);

    when(shooter.getVelocityTicksPerSecond()).thenReturn(900.0);
    indicator.update(shooter, true);
    positions.verify(light).setPosition(.700);
    indicator.update(shooter, false);
    positions.verify(light).setPosition(.388);

    when(shooter.isActive()).thenReturn(false);
    indicator.update(shooter, false);
    positions.verify(light).setPosition(.280);
    indicator.update(shooter, false);
    positions.verifyNoMoreInteractions();
  }
}
