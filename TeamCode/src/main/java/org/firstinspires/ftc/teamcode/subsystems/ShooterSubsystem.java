package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import java.util.List;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.control.ShooterVelocityController;

public class ShooterSubsystem extends SubsystemBase {
  private final MotorEx motor;
  private final ShooterVelocityController controller = new ShooterVelocityController();
  private final List<VoltageSensor> voltageSensors;
  private double batteryVolts, ticksPerSecond;
  private boolean valid;
  private String fault = "";
  private double targetTicksPerSecond;
  private double outputPower;
  private long lastUpdateNanos;

  public ShooterSubsystem(HardwareMap hardwareMap) {
    voltageSensors = hardwareMap.getAll(VoltageSensor.class);
    motor = new MotorEx(hardwareMap, RobotConstants.SHOOTER_MOTOR);
    motor.motor.setPower(0);
    motor.setInverted(true);
    motor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
    // The software controller owns the output; encoder readings remain available.
    motor.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    motor.setRunMode(Motor.RunMode.RawPower);
  }

  public void setTargetTicksPerSecond(double ticksPerSecond) {
    if (!Double.isFinite(ticksPerSecond) || ticksPerSecond < 0
        || ticksPerSecond > RobotConstants.SHOOTER_FREE_SPEED_TICKS_PER_SECOND) {
      throw new IllegalArgumentException("Invalid shooter target (ticks/s)");
    }
    if (ticksPerSecond == 0) {
      stop();
      return;
    }
    targetTicksPerSecond = ticksPerSecond;
    controller.reset();
    lastUpdateNanos = 0;
  }

  /** Called while the shooter command owns the subsystem. */
  public void update() {
    if (!sample()) {
      disableOutput();
      return;
    }
    if (targetTicksPerSecond <= 0) return;
    long now = System.nanoTime();
    double dt = (now - lastUpdateNanos) * 1e-9;
    lastUpdateNanos = now;
    applyVolts(controller.calculateVolts(targetTicksPerSecond, ticksPerSecond, dt));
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
    outputPower = Math.max(0, Math.min(RobotConstants.SHOOTER_MAX_POWER, volts / batteryVolts));
    motor.set(outputPower);
  }

  private void disableOutput() {
    controller.reset();
    lastUpdateNanos = 0;
    outputPower = 0;
    motor.set(0);
  }

  public void testVolts(double volts) {
    targetTicksPerSecond = 0;
    if (sample()) applyVolts(volts);
    else disableOutput();
  }

  public void sampleForTest() {
    if (!sample()) disableOutput();
  }

  public void applyTestVolts(double volts) {
    if (valid && targetTicksPerSecond == 0) applyVolts(volts);
  }

  public double appliedVolts() {
    return outputPower == 0 ? 0 : outputPower * batteryVolts;
  }

  public double batteryVolts() { return batteryVolts; }
  public boolean validReading() { return valid; }
  public String fault() { return fault; }
  public ShooterVelocityController controller() { return controller; }

  public boolean isActive() {
    return targetTicksPerSecond > 0;
  }

  public double getTargetTicksPerSecond() {
    return targetTicksPerSecond;
  }
  public double getVelocityTicksPerSecond() {
    return ticksPerSecond;
  }
  public double getOutputPower() {
    return outputPower;
  }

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
    outputPower = 0;
    lastUpdateNanos = 0;
    controller.reset();
    // Use set(0) to keep MotorEx's cached power consistent for the next start.
    motor.set(0);
  }
}
