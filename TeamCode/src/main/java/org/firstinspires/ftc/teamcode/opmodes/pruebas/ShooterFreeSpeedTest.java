package org.firstinspires.ftc.teamcode.opmodes.pruebas;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import org.firstinspires.ftc.teamcode.commands.ShooterFreeSpeedCommand;
import org.firstinspires.ftc.teamcode.opmodes.ShooterPanels;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/** Ejecuta y muestra la prueba de velocidad libre mientras el piloto sostiene X. */
@TeleOp(name = "Shooter Free Speed", group = "Pruebas")
public class ShooterFreeSpeedTest extends CommandOpMode {
  private ShooterSubsystem shooter;
  private ShooterFreeSpeedCommand testCommand;

  @Override
  public void initialize() {
    reset();
    shooter = new ShooterSubsystem(hardwareMap);
    GamepadEx driver = new GamepadEx(gamepad1);
    testCommand = new ShooterFreeSpeedCommand(shooter,
        () -> driver.getButton(GamepadKeys.Button.X));
    telemetry.addLine("Sin piezas. Pulsa START y mantÃ©n X en el mando 1.");
    telemetry.update();
  }

  @Override
  public void preRun() {
    schedule(testCommand);
  }

  @Override
  public void run() {
    super.run();
    telemetry.addData("Estado", testCommand.getStatus());
    telemetry.addData("Potencia", "%.0f %%", shooter.getOutputPower() * 100);
    double velocity = shooter.getVelocityTicksPerSecond();
    telemetry.addData("Velocidad (ticks/s)", "%.1f", velocity);
    telemetry.addData("Velocidad estimada (RPM)", "%.0f", ShooterPanels.estimateRpm(velocity));
    double freeSpeedTicksPerSecond = testCommand.getFreeSpeedTicksPerSecond();
    if (Double.isFinite(freeSpeedTicksPerSecond)) {
      telemetry.addData("Velocidad libre (ticks/s)", "%.1f", freeSpeedTicksPerSecond);
      telemetry.addData("Velocidad libre estimada (RPM)", "%.0f",
          ShooterPanels.estimateRpm(freeSpeedTicksPerSecond));
    }
    telemetry.update();
  }

  @Override
  public void end() {
    try {
      CommandScheduler.getInstance().cancelAll();
    } finally {
      shooter.stop();
    }
  }
}
