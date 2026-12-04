package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.telemetry.TelemetryManager;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.commands.DriveCommand;
import org.firstinspires.ftc.teamcode.commands.IntakeCommand;
import org.firstinspires.ftc.teamcode.commands.ShooterCommand;
import org.firstinspires.ftc.teamcode.commands.TopeCommand;
import org.firstinspires.ftc.teamcode.commands.TurretAimCommand;
import org.firstinspires.ftc.teamcode.constants.OdometryAimConfig;
import org.firstinspires.ftc.teamcode.constants.PollenServoConfig;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.constants.ShooterConfig;
import org.firstinspires.ftc.teamcode.control.ShooterRecovery;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TwoPositionServoSubsystem;

public abstract class TeleOpMain extends CommandOpMode {
  private static final String[] SHOT_ROWS = {
      "Ultimo (caida / recuperacion / saturacion)",
      "Penultimo (caida / recuperacion / saturacion)",
      "Antepenultimo (caida / recuperacion / saturacion)"
  };
  private final ShooterPanels shooterPanels = new ShooterPanels();
  private final ShooterTrace shooterTrace = new ShooterTrace();
  private final ShooterRecovery shot = new ShooterRecovery();
  private TeleOpControls controls;
  private IntakeCommand intakeCommand;
  private DriveSubsystem driveSubsystem;
  private IntakeSubsystem intakeSubsystem;
  private ShooterSubsystem shooterSubsystem;
  private TransferSubsystem transferSubsystem;
  private TwoPositionServoSubsystem topeSubsystem;
  private TwoPositionServoSubsystem pollenServo;
  private TurretSubsystem turretSubsystem;
  private PinpointSubsystem pinpointSubsystem;
  private TurretAimCommand turretCommand;
  private String turretStatus = "Configurar odometria y objetivos; reiniciar OpMode";
  private boolean pollenServoLowered;

  protected abstract boolean isRedAlliance();

  @Override
  public void initialize() {
    reset();
    controls = new TeleOpControls(gamepad1, gamepad2);
    initializeSubsystems();
    initializeTurretAndPinpoint();
    configureCommands();
    telemetry.addData("Alianza", isRedAlliance() ? "Roja" : "Azul");
    showInitializationStatus();
  }

  private void initializeSubsystems() {
    driveSubsystem = new DriveSubsystem(hardwareMap);
    // Register the shooter before the intake and tope so they see its updated target.
    shooterSubsystem = new ShooterSubsystem(hardwareMap);
    intakeSubsystem = new IntakeSubsystem(hardwareMap);
    transferSubsystem = new TransferSubsystem(hardwareMap);
    topeSubsystem = new TwoPositionServoSubsystem(hardwareMap, RobotConstants.TOPE_SERVO,
        RobotConstants.TOPE_REST_POSITION, RobotConstants.TOPE_ACTIVE_POSITION);
    pollenServo = new TwoPositionServoSubsystem(hardwareMap, RobotConstants.POLLEN_SERVO,
        PollenServoConfig.upPosition, PollenServoConfig.downPosition);
  }

  private void initializeTurretAndPinpoint() {
    try {
      turretSubsystem = new TurretSubsystem(hardwareMap);
      if (!OdometryAimConfig.valid()) return;

      pinpointSubsystem = new PinpointSubsystem(hardwareMap);
      turretCommand = new TurretAimCommand(turretSubsystem, pinpointSubsystem,
          controls::confirmTurretCenterPressed,
          controls::toggleTrackingPressed, controls::toggleTurretPausePressed, isRedAlliance());
      turretSubsystem.setDefaultCommand(turretCommand);
      turretStatus = "Mantener robot quieto; confirmar centro con Y";
    } catch (RuntimeException e) {
      if (turretSubsystem != null) turretSubsystem.stop();
      turretStatus = "No se pudo inicializar torreta/Pinpoint: revisar hardware";
    }
  }

  @Override
  public void initialize_loop() {
    if (pinpointSubsystem != null) {
      try {
        telemetry.addData("Pinpoint", pinpointSubsystem.readPose() == null
            ? "Calibrando: mantener robot inmovil" : "Pose inicial lista");
      } catch (RuntimeException e) {
        telemetry.addData("Pinpoint", "Error de lectura; seguimiento deshabilitado");
      }
    }
    showInitializationStatus();
  }

  private void showInitializationStatus() {
    telemetry.addData("Torreta", turretStatus);
    telemetry.addData("Tope", topeSubsystem.getStatus());
    telemetry.addData("Servo de polen (Y mando 1)", pollenServo.getStatus());
    telemetry.addData("Shooter configurado (ticks/s)", ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND);
    telemetry.update();
  }

  @Override
  public void preRun() {
    controls.start();
    pollenServoLowered = false;
    pollenServo.setActive(false);
    if (ShooterConfig.recordTrace) {
      shooterTrace.start(AppUtil.ROBOT_DATA_DIR, System.nanoTime() * 1e-9);
    }
    if (pinpointSubsystem != null) pinpointSubsystem.finishInitialization();
  }

  private void configureCommands() {
    driveSubsystem.setDefaultCommand(new DriveCommand(driveSubsystem,
        controls::strafe, controls::forward, controls::turn));
    shooterSubsystem.setDefaultCommand(new ShooterCommand(shooterSubsystem,
        controls::toggleShooterPressed, controls::fireRequested));
    intakeCommand = new IntakeCommand(intakeSubsystem, transferSubsystem,
        controls::toggleIntakePressed, controls::reverseIntakeHeld, this::canFire);
    intakeSubsystem.setDefaultCommand(intakeCommand);
    topeSubsystem.setDefaultCommand(new TopeCommand(topeSubsystem, this::canFire));
  }

  private boolean canFire() {
    return controls.fireRequested() && shooterSubsystem.isActive() && shooterSubsystem.validReading();
  }

  @Override
  public void run() {
    controls.sampleFireTrigger();
    super.run();
    if (controls.togglePollenServoPressed()) {
      pollenServoLowered = !pollenServoLowered;
      pollenServo.setActive(pollenServoLowered);
    }
    recordShot();
    showRunningStatus();
  }

  private void recordShot() {
    double now = System.nanoTime() * 1e-9;
    boolean request = controls.fireRequested();
    shooterTrace.sample(now, shooterSubsystem, request);
    double velocity = shooterSubsystem.validReading()
        ? shooterSubsystem.getVelocityTicksPerSecond() : Double.NaN;
    shot.sample(now, request, velocity, shooterSubsystem.getTargetTicksPerSecond(),
        ShooterConfig.settlingBandPercent,
        shooterSubsystem.getOutputPower() >= RobotConstants.SHOOTER_MAX_POWER);
    TelemetryManager panel = shooterPanels.begin(now, shooterSubsystem);
    if (panel == null) return;
    panel.addData("Configurado_TeleOp_ticks_s", ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND);
    panel.addData("Solicitud_alimentacion", request ? 1 : 0);
    panel.addData("Velocidad_previa_ticks_s", shot.before);
    panel.addData("Velocidad_minima_ticks_s", shot.minimum);
    panel.addData("Caida_ticks_s", shot.drop);
    panel.addData("Recuperacion_s", shot.recovery);
    panel.addData("Limite durante intervalo", shot.reachedLimit);
    for (int age = SHOT_ROWS.length - 1; age >= 0; age--) {
      String summary = shot.summary(age);
      if (summary != null) panel.addData(SHOT_ROWS[age], summary);
    }
    if (!shooterTrace.status().isEmpty()) panel.addData("CSV", shooterTrace.status());
    panel.update();
  }

  private void showRunningStatus() {
    telemetry.addData("Alianza", isRedAlliance() ? "Roja" : "Azul");
    telemetry.addData("Torreta", turretCommand == null ? turretStatus : turretCommand.getStatus());
    if (turretCommand != null) {
      telemetry.addData("Pinpoint X / Y / rumbo", "%.1f / %.1f pulg / %.1f grados",
          turretCommand.getPoseX(), turretCommand.getPoseY(), turretCommand.getPoseHeading());
    }
    if (turretSubsystem != null) {
      telemetry.addData("Torreta actual / objetivo", "%.1f / %.1f grados",
          turretSubsystem.getCurrentDegrees(), turretSubsystem.getTargetDegrees());
      telemetry.addData("Torreta potencia", turretSubsystem.getOutput());
    }
    telemetry.addData("Shooter configurado (ticks/s)", ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND);
    telemetry.addData("Shooter objetivo (ticks/s)", shooterSubsystem.getTargetTicksPerSecond());
    double velocity = shooterSubsystem.getVelocityTicksPerSecond();
    telemetry.addData("Shooter velocidad (ticks/s)", "%.1f", velocity);
    telemetry.addData("Shooter velocidad estimada (RPM)", "%.0f", ShooterPanels.estimateRpm(velocity));
    if (!shooterSubsystem.fault().isEmpty()) telemetry.addData("Shooter sensor", shooterSubsystem.fault());
    telemetry.addData("Shooter potencia", shooterSubsystem.getOutputPower());
    telemetry.addData("Intake / Transfer", intakeCommand.getStatus());
    telemetry.addData("Tope", topeSubsystem.getStatus());
    telemetry.addData("Servo de polen (Y mando 1)", pollenServo.available()
        ? (pollenServoLowered ? "Abajo" : "Arriba") : pollenServo.getStatus());
    telemetry.addData("Potencia maxima chasis", RobotConstants.DRIVE_MAX_POWER);
    telemetry.update();
  }

  @Override
  public void end() {
    stopAll(
        () -> CommandScheduler.getInstance().cancelAll(),
        transferSubsystem == null ? null : transferSubsystem::stop,
        shooterSubsystem == null ? null : shooterSubsystem::stop,
        topeSubsystem == null ? null : topeSubsystem::stop,
        pollenServo == null ? null : pollenServo::stop,
        turretSubsystem == null ? null : turretSubsystem::stop,
        intakeSubsystem == null ? null : intakeSubsystem::stop,
        driveSubsystem == null ? null : driveSubsystem::stop,
        shooterTrace::stop);
  }

  private static void stopAll(Runnable... actions) {
    // Attempt every stop and propagate the last failure, as in nested finally blocks.
    Throwable lastFailure = null;
    for (Runnable action : actions) {
      if (action == null) continue;
      try {
        action.run();
      } catch (RuntimeException | Error failure) {
        lastFailure = failure;
      }
    }
    if (lastFailure instanceof RuntimeException) throw (RuntimeException) lastFailure;
    if (lastFailure instanceof Error) throw (Error) lastFailure;
  }
}
