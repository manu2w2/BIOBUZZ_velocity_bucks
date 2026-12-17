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
import java.util.function.DoubleSupplier;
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
  private int targetTicksPerSecond;
  private boolean standby;
  private double outputPower;
  private long lastUpdateNanos;
  private long lowSpeedSince;
  private boolean motionFault;

  public ShooterSubsystem(HardwareMap hardwareMap) {
    voltageSensors = hardwareMap.getAll(VoltageSensor.class);
    motor = new MotorEx(hardwareMap, RobotConstants.SHOOTER_MOTOR);
    motor.motor.setPower(0);
    motor.setInverted(false);
    motor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
    // El controlador de Java manda potencia directa y sigue leyendo el encoder para cerrar el lazo.
    motor.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    motor.setRunMode(Motor.RunMode.RawPower);
  }

  /** Mantiene el giro en espera y usa la consigna de disparo con RB o el gatillo. */
  public Command teleOpCommand(BooleanSupplier toggleButton, BooleanSupplier fireRequested,
      DoubleSupplier distanceToHiveInches) {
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
          updateTeleOpTarget(distanceToHiveInches);
        } else if (isActive()) {
          targetTicksPerSecond = 0;
          controller.reset();
          lastUpdateNanos = 0;
        }
        standby = !isActive();
        update();
      }

      @Override
      public void end(boolean interrupted) {
        stop();
      }
    }.addRequirements(this);
  }

  private void updateTeleOpTarget(DoubleSupplier distanceToHiveInches) {
    double distanceInches = ShooterConfig.useDistanceCurve
        ? distanceToHiveInches.getAsDouble() : Double.NaN;
    if (Double.isFinite(distanceInches) && distanceInches >= 0) {
      long speed = Math.round(targetTicksPerSecondForDistance(distanceInches));
      if (validTeleOpTarget(speed)) {
        // El término D mide la aceleración de la rueda y conserva su historial al variar la consigna.
        targetTicksPerSecond = (int) speed;
        return;
      }
    }
    int manualSpeed = ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND;
    if (manualSpeed != targetTicksPerSecond && validTeleOpTarget(manualSpeed)) {
      setTargetTicksPerSecond(manualSpeed);
    }
  }

  private static boolean validTeleOpTarget(double speed) {
    return speed >= 1 && speed <= RobotConstants.SHOOTER_FREE_SPEED_TICKS_PER_SECOND;
  }

  private static double targetTicksPerSecondForDistance(double distanceInches) {
    double quadratic = ShooterConfig.distanceCurveQuadratic;
    double linear = ShooterConfig.distanceCurveLinear;
    double constant = ShooterConfig.distanceCurveConstant - distanceInches;
    double discriminant = linear * linear - 4 * quadratic * constant;
    // Invierte la rama creciente. Esta forma también admite a = 0 con b positivo.
    double root = Math.sqrt(discriminant);
    if (linear < 0 && quadratic != 0) {
      return (root - linear) / (2 * quadratic);
    }
    return -2 * constant / (linear + root);
  }

  public void setTargetTicksPerSecond(double speed) {
    if (!Double.isFinite(speed) || speed < 0 || speed > RobotConstants.SHOOTER_FREE_SPEED_TICKS_PER_SECOND) {
      throw new IllegalArgumentException("Invalid shooter target ticks/s");
    }
    int target = (int) Math.round(speed);
    if (target == 0) {
      stop();
      return;
    }
    targetTicksPerSecond = target;
    standby = false;
    controller.reset();
    lastUpdateNanos = 0;
  }

  public void setTargetRpm(double rpm) {
    setTargetTicksPerSecond(ShooterVelocityController.toTicksPerSecond(rpm));
  }

  /** Ejecuta un ciclo de control con lecturas nuevas del encoder y del voltaje del Hub. */
  public void update() {
    if (motionFault) return;
    if (!sample()) {
      lowSpeedSince = 0;
      disableOutput();
      return;
    }
    if (!isActive() && !standby) return;
    int target = standby ? RobotConstants.SHOOTER_STANDBY_TICKS_PER_SECOND : targetTicksPerSecond;
    long now = System.nanoTime();
    double dt = lastUpdateNanos == 0 ? 0 : (now - lastUpdateNanos) * 1e-9;
    lastUpdateNanos = now;
    // La potencia de espera es baja, pero también se corta si la rueda se atasca.
    boolean motorPowered = standby ? outputPower > 0 : outputPower >= 0.40;
    if (motorPowered && ticksPerSecond < 0.10 * target) {
      if (lowSpeedSince == 0) lowSpeedSince = now;
      if (now - lowSpeedSince >= 1_500_000_000L) {
        motionFault = true;
        valid = false;
        fault = ticksPerSecond < -0.10 * target
            ? "Giro del shooter negativo: revisar sentido y reiniciar OpMode"
            : "Sin avance del shooter: revisar mecanismo y reiniciar OpMode";
        disableOutput();
        return;
      }
    } else {
      lowSpeedSince = 0;
    }
    double volts = standby ? controller.calculateFeedforwardVolts(target)
        : controller.calculateVolts(target, ticksPerSecond, dt);
    applyVolts(volts);
  }

  private boolean sample() {
    batteryVolts = Double.NaN;
    ticksPerSecond = Double.NaN;
    try {
      double measuredSpeed = motor.getVelocity();
      if (Double.isFinite(measuredSpeed)) ticksPerSecond = Math.round(measuredSpeed);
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
    valid = Double.isFinite(batteryVolts) && Double.isFinite(ticksPerSecond);
    fault = !Double.isFinite(ticksPerSecond) ? "Encoder invalido"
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
    targetTicksPerSecond = 0;
    if (sample()) applyVolts(volts);
    else disableOutput();
  }

  public void sampleForTest() {
    if (!sample()) disableOutput();
  }

  public void applyTestVolts(double volts) {
    if (valid && !isActive()) applyVolts(volts);
  }

  public double appliedVolts() {
    return outputPower == 0 ? 0 : outputPower * batteryVolts;
  }

  public double batteryVolts() { return batteryVolts; }
  public boolean validReading() { return valid; }
  public String fault() { return fault; }
  public ShooterVelocityController controller() { return controller; }

  /** Indica que hay una consigna de disparo. */
  public boolean isActive() {
    return targetTicksPerSecond > 0;
  }

  public boolean isStandby() { return standby; }

  public double getTargetRpm() {
    return ShooterVelocityController.toRpm(targetTicksPerSecond);
  }
  public int getTargetTicksPerSecond() {
    return targetTicksPerSecond;
  }

  public double getVelocityTicksPerSecond() {
    return ticksPerSecond;
  }

  public double getVelocityRpm() {
    return ShooterVelocityController.toRpm(ticksPerSecond);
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
    targetTicksPerSecond = 0;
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
    targetTicksPerSecond = 0;
    standby = false;
    outputPower = 0;
    lastUpdateNanos = 0;
    lowSpeedSince = 0;
    motionFault = false;
    controller.reset();
    // Actualiza también la potencia que MotorEx guarda para el siguiente arranque.
    motor.set(0);
  }
}
