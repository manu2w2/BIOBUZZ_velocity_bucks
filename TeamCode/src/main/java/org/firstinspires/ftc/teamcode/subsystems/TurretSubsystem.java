package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PController;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.TurretConfig;

/** Control de posición con encoder relativo al centro físico de la torreta. */
public class TurretSubsystem extends SubsystemBase {
  private final MotorEx motor;
  private final PController controller = new PController(0);
  private boolean calibrated;
  private boolean hasTarget;
  private int centerTicks;
  private double ticksPerTurn;
  private double minAngle;
  private double maxAngle;
  private double targetDegrees;
  private double currentDegrees;
  private double output;
  private boolean inverted;

  public TurretSubsystem(HardwareMap hardwareMap) {
    motor = new MotorEx(hardwareMap, TurretConfig.motorName);
    motor.motor.setPower(0);
    motor.setInverted(TurretConfig.inverted);
    motor.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    motor.setRunMode(Motor.RunMode.RawPower);
    motor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
  }

  /** Con la torreta detenida y centrada a mano, guarda su posición actual como 0°. */
  public boolean confirmCenter() {
    stop();
    calibrated = false;
    double ticks = TurretConfig.ticksPerTurn();
    if (!validGeometry(ticks)) {
      return false;
    }
    motor.setInverted(TurretConfig.inverted);
    centerTicks = motor.getCurrentPosition();
    ticksPerTurn = ticks;
    minAngle = TurretConfig.minAngleDegrees;
    maxAngle = TurretConfig.maxAngleDegrees;
    inverted = TurretConfig.inverted;
    calibrated = true;
    currentDegrees = 0;
    targetDegrees = 0;
    return true;
  }

  /** Acepta un ángulo en grados dentro del recorrido calibrado. */
  public boolean setTargetDegrees(double angle) {
    if (!isCalibrationValid() || !Double.isFinite(angle) || angle < minAngle || angle > maxAngle) {
      stop();
      return false;
    }
    targetDegrees = angle;
    hasTarget = true;
    return true;
  }

  public boolean sampleAngle() {
    if (!isCalibrationValid()) return false;
    currentDegrees = (motor.getCurrentPosition() - (double) centerTicks) * 360.0 / ticksPerTurn;
    return true;
  }

  /** Usa la misma muestra del encoder que utilizó el comando de apuntado. */
  public boolean update() {
    return update(TurretConfig.maxPower);
  }

  public boolean update(double powerLimit) {
    if (!isCalibrationValid() || !validControl() || !hasTarget
        || !Double.isFinite(powerLimit) || powerLimit <= 0) {
      stop();
      return false;
    }
    controller.setP(TurretConfig.positionKp);
    controller.setSetPoint(targetDegrees);
    output = controller.calculate(currentDegrees);
    double limit = Math.min(powerLimit, TurretConfig.maxPower);
    output = Math.max(-limit, Math.min(limit, output));
    // Corta dentro de la tolerancia. En un extremo solo permite regresar al recorrido.
    if (Math.abs(targetDegrees - currentDegrees) <= TurretConfig.toleranceDegrees
        || (currentDegrees <= minAngle && output < 0)
        || (currentDegrees >= maxAngle && output > 0)) output = 0;
    motor.set(output);
    return currentDegrees >= minAngle && currentDegrees <= maxAngle
        && Math.abs(targetDegrees - currentDegrees) <= TurretConfig.toleranceDegrees;
  }

  public void stop() {
    hasTarget = false;
    output = 0;
    controller.reset();
    motor.set(0);
  }

  public boolean isCalibrated() {
    return isCalibrationValid();
  }
  public double getCurrentDegrees() {
    return currentDegrees;
  }
  public double getTargetDegrees() {
    return targetDegrees;
  }
  public double getOutput() {
    return output;
  }

  /** Un cambio en la geometría o el sentido exige volver a capturar el centro. */
  private boolean isCalibrationValid() {
    double configuredTicks = TurretConfig.ticksPerTurn();
    if (calibrated && (!validGeometry(configuredTicks) || configuredTicks != ticksPerTurn
        || minAngle != TurretConfig.minAngleDegrees || maxAngle != TurretConfig.maxAngleDegrees
        || inverted != TurretConfig.inverted)) {
      calibrated = false;
    }
    return calibrated;
  }

  private boolean validGeometry(double ticks) {
    return Double.isFinite(ticks) && ticks > 0
        && Double.isFinite(TurretConfig.motorTicksPerRevolution) && TurretConfig.motorTicksPerRevolution > 0
        && Double.isFinite(TurretConfig.gearboxRatio3) && TurretConfig.gearboxRatio3 > 0
        && Double.isFinite(TurretConfig.gearboxRatio4) && TurretConfig.gearboxRatio4 > 0
        && Double.isFinite(TurretConfig.motorGearTeeth) && TurretConfig.motorGearTeeth > 0
        && Double.isFinite(TurretConfig.turretGearTeeth) && TurretConfig.turretGearTeeth > 0
        && Double.isFinite(TurretConfig.minAngleDegrees) && TurretConfig.minAngleDegrees < 0
        && Double.isFinite(TurretConfig.maxAngleDegrees) && TurretConfig.maxAngleDegrees > 0;
  }

  private boolean validControl() {
    return Double.isFinite(TurretConfig.positionKp) && TurretConfig.positionKp > 0
        && Double.isFinite(TurretConfig.toleranceDegrees) && TurretConfig.toleranceDegrees >= 0
        && Double.isFinite(TurretConfig.maxPower) && TurretConfig.maxPower > 0
        && TurretConfig.maxPower <= 1;
  }
}
