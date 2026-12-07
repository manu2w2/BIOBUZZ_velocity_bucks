package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import java.util.List;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.control.ShooterVelocityController;

/** Lee el encoder, regula la velocidad del flywheel y convierte el voltaje pedido en potencia del motor. */
public class ShooterSubsystem extends SubsystemBase {
  private final MotorEx motor;
  private final ShooterVelocityController controller = new ShooterVelocityController();
  private final List<VoltageSensor> voltageSensors;
  private double batteryVolts, ticksPerSecond;
  private boolean valid;
  private String fault = "";
  private double targetRpm;
  private double measuredRpm;
  private double outputPower;
  private long lastUpdateNanos;
  private long lowSpeedSince;
  private boolean motionFault;

  public ShooterSubsystem(HardwareMap hardwareMap) {
    voltageSensors = hardwareMap.getAll(VoltageSensor.class);
    motor = new MotorEx(hardwareMap, RobotConstants.SHOOTER_MOTOR);
    motor.motor.setPower(0);
    motor.setInverted(true);
    motor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
    // El controlador de Java manda potencia directa y sigue leyendo el encoder para cerrar el lazo.
    motor.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    motor.setRunMode(Motor.RunMode.RawPower);
  }

  /** RB alterna el arranque manual. El gatillo también mantiene el objetivo mientras se solicita disparo. */
  public Command teleOpCommand(BooleanSupplier toggleButton, BooleanSupplier fireRequested) {
    return new CommandBase() {
      private boolean toggleWasPressed;
      private boolean manualEnabled;

      @Override
      public void initialize() {
        toggleWasPressed = toggleButton.getAsBoolean();
        manualEnabled = false;
        stop();
      }

      @Override
      public void execute() {
        boolean pressed = toggleButton.getAsBoolean();
        if (pressed && !toggleWasPressed) {
          manualEnabled = !manualEnabled;
        }
        toggleWasPressed = pressed;
        if (manualEnabled || fireRequested.getAsBoolean()) {
          double rpm = ShooterVelocityController.toRpm(ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND);
          // Un ajuste válido de Panels reemplaza el objetivo en vivo. Conserva el anterior si es inválido.
          if (rpm != getTargetRpm() && Double.isFinite(rpm)
              && rpm > 0 && rpm <= RobotConstants.SHOOTER_FREE_SPEED_RPM) {
            setTargetRpm(rpm);
          }
          if (isActive()) update();
        } else if (isActive()) {
          stop();
        }
      }

      @Override
      public void end(boolean interrupted) {
        stop();
      }
    }.addRequirements(this);
  }

  public void setTargetTicksPerSecond(double speed) {
    setTargetRpm(ShooterVelocityController.toRpm(speed));
  }

  public void setTargetRpm(double rpm) {
    if (!Double.isFinite(rpm) || rpm < 0 || rpm > RobotConstants.SHOOTER_FREE_SPEED_RPM) {
      throw new IllegalArgumentException("Invalid shooter target RPM");
    }
    if (rpm == 0) {
      stop();
      return;
    }
    targetRpm = rpm;
    controller.reset();
    lastUpdateNanos = 0;
  }

  /** Ejecuta un ciclo de control con lecturas nuevas del encoder y del voltaje del Hub. */
  public void update() {
    if (motionFault) return;
    if (!sample()) {
      lowSpeedSince = 0;
      disableOutput();
      return;
    }
    if (targetRpm <= 0) return;
    long now = System.nanoTime();
    double dt = lastUpdateNanos == 0 ? 0 : (now - lastUpdateNanos) * 1e-9;
    lastUpdateNanos = now;
    // Bloquea la salida si el motor recibe potencia pero el encoder apenas registra avance durante 1.5 s.
    if (outputPower >= 0.40 && measuredRpm < 0.10 * targetRpm) {
      if (lowSpeedSince == 0) lowSpeedSince = now;
      if (now - lowSpeedSince >= 1_500_000_000L) {
        motionFault = true;
        valid = false;
        fault = measuredRpm < -0.10 * targetRpm
            ? "Giro del shooter negativo: revisar sentido y apagar para rearmar"
            : "Sin avance del shooter: apagar para rearmar";
        disableOutput();
        return;
      }
    } else {
      lowSpeedSince = 0;
    }
    double target = ShooterVelocityController.toTicksPerSecond(targetRpm);
    double volts = controller.calculateVolts(target, ticksPerSecond, dt);
    applyVolts(volts);
  }

  private boolean sample() {
    batteryVolts = Double.NaN;
    ticksPerSecond = Double.NaN;
    try {
      ticksPerSecond = motor.getVelocity();
      for (VoltageSensor sensor : voltageSensors) {
        double volts = sensor.getVoltage();
        if (volts > 0 && Double.isFinite(volts)) {
          batteryVolts = volts;
          break;
        }
      }
    } catch (RuntimeException unavailable) {
      batteryVolts = Double.NaN;
    }
    measuredRpm = ShooterVelocityController.toRpm(ticksPerSecond);
    valid = Double.isFinite(batteryVolts) && Double.isFinite(measuredRpm);
    fault = !Double.isFinite(measuredRpm) ? "Encoder invalido"
        : !Double.isFinite(batteryVolts) ? "Voltaje del Hub invalido" : "";
    return valid;
  }

  private void applyVolts(double volts) {
    if (!Double.isFinite(volts)) {
      valid = false;
      fault = "Ganancias invalidas";
      disableOutput();
      return;
    }
    // Compensa cambios del voltaje de batería y limita la salida al avance permitido.
    double power = volts / batteryVolts;
    outputPower = Math.max(0, Math.min(RobotConstants.SHOOTER_MAX_POWER, power));
    motor.set(outputPower);
  }

  private void disableOutput() {
    controller.reset();
    lastUpdateNanos = 0;
    outputPower = 0;
    motor.set(0);
  }

  /** Aplica voltaje de prueba en lazo abierto, con el objetivo de velocidad en cero. */
  public void testVolts(double volts) {
    targetRpm = 0;
    if (sample()) applyVolts(volts);
    else disableOutput();
  }

  public void sampleForTest() {
    if (!sample()) disableOutput();
  }

  public void applyTestVolts(double volts) {
    if (valid && targetRpm == 0) applyVolts(volts);
  }

  public double appliedVolts() {
    return outputPower == 0 ? 0 : outputPower * batteryVolts;
  }

  public double batteryVolts() { return batteryVolts; }
  public boolean validReading() { return valid; }
  public String fault() { return fault; }
  public ShooterVelocityController controller() { return controller; }

  public boolean isActive() {
    return targetRpm > 0;
  }

  public double getTargetRpm() {
    return targetRpm;
  }
  public double getTargetTicksPerSecond() {
    return ShooterVelocityController.toTicksPerSecond(targetRpm);
  }

  public double getVelocityTicksPerSecond() {
    return ticksPerSecond;
  }

  public double getVelocityRpm() {
    return measuredRpm;
  }
  public double getOutputPower() {
    return outputPower;
  }

  /** Modo de banco para estimar la velocidad libre con potencia máxima. */
  public void runAtMaxPowerForTest() {
    if (!sample()) {
      stop();
      return;
    }
    targetRpm = 0;
    outputPower = RobotConstants.SHOOTER_MAX_POWER;
    motor.set(outputPower);
  }

  public void setPower(double power) {
    outputPower = power;
    motor.set(outputPower);
  }

  public void outtake(){
    outputPower = RobotConstants.SHOOTER_REVERSE_POWER;
    motor.set(outputPower);
  }

  public int getEncoderPosition() {
    return motor.motor.getCurrentPosition();
  }

  public void stop() {
    targetRpm = 0;
    outputPower = 0;
    lastUpdateNanos = 0;
    lowSpeedSince = 0;
    motionFault = false;
    controller.reset();
    // Actualiza también la potencia que MotorEx guarda para el siguiente arranque.
    motor.set(0);
  }
}
