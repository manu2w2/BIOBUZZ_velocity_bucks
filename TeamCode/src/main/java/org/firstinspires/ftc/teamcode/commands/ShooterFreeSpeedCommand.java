package org.firstinspires.ftc.teamcode.commands;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/** Estima la velocidad libre a partir de las cuentas del encoder tras dejar acelerar la rueda. */
public class ShooterFreeSpeedCommand extends CommandBase {
  private static final double SPIN_UP_SECONDS = 3.0;
  private static final double SAMPLE_SECONDS = 2.0;

  private final ShooterSubsystem shooter;
  private final BooleanSupplier testButton;
  private final ElapsedTime timer = new ElapsedTime();
  private boolean wasPressed;
  private boolean running;
  private double sampleStartSeconds;
  private int sampleStartTicks;
  private double freeSpeedTicksPerSecond = Double.NaN;
  private String status = "Mantén X para iniciar";

  public ShooterFreeSpeedCommand(ShooterSubsystem shooter, BooleanSupplier testButton) {
    this.shooter = shooter;
    this.testButton = testButton;
    addRequirements(shooter);
  }

  @Override
  public void initialize() {
    shooter.stop();
    wasPressed = testButton.getAsBoolean();
  }

  @Override
  public void execute() {
    boolean pressed = testButton.getAsBoolean();
    if (pressed && !wasPressed) {
      freeSpeedTicksPerSecond = Double.NaN;
      sampleStartSeconds = -1;
      shooter.runAtMaxPowerForTest();
      timer.reset();
      running = true;
      status = "Acelerando";
    } else if (!pressed && running) {
      stopTest("Prueba cancelada");
    }
    wasPressed = pressed;

    shooter.update();
    if (running && !shooter.validReading()) stopTest(shooter.fault());
    if (running) {
      double elapsed = timer.seconds();
      // Mide solo el tramo posterior a la aceleración inicial para evitar subestimar la velocidad libre.
      if (sampleStartSeconds < 0 && elapsed >= SPIN_UP_SECONDS) {
        sampleStartTicks = shooter.getEncoderPosition();
        sampleStartSeconds = timer.seconds();
        status = "Midiendo";
      } else if (sampleStartSeconds >= 0 && elapsed - sampleStartSeconds >= SAMPLE_SECONDS) {
        int ticks = shooter.getEncoderPosition() - sampleStartTicks;
        double seconds = timer.seconds() - sampleStartSeconds;
        if (ticks == 0) {
          stopTest("El encoder no registró movimiento");
        } else {
          freeSpeedTicksPerSecond = Math.abs((double) ticks) / seconds;
          stopTest("Medición completa");
        }
      }
    }
  }

  private void stopTest(String status) {
    shooter.stop();
    running = false;
    this.status = status;
  }

  @Override
  public void end(boolean interrupted) {
    stopTest("Prueba detenida");
  }

  public double getFreeSpeedTicksPerSecond() {
    return freeSpeedTicksPerSecond;
  }

  public String getStatus() {
    return status;
  }
}
