package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.telemetry.TelemetryManager;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.commands.TurretAimCommand;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.OdometryAimConfig;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.PollenServoConfig;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.ShooterConfig;
import org.firstinspires.ftc.teamcode.constants.PanelsConfig.TurretConfig;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.control.ShooterRecovery;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PinpointSubsystem.Sample;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TwoPositionServoSubsystem;

public abstract class TeleOpMain extends CommandOpMode {
  private static final double TELEMETRY_INTERVAL_SECONDS = 0.10;
  private static final String[] SHOT_ROWS = {
      "Ultimo (caida / recuperacion / saturacion)",
      "Penultimo (caida / recuperacion / saturacion)",
      "Antepenultimo (caida / recuperacion / saturacion)"
  };
  private final ShooterPanels shooterPanels = new ShooterPanels();
  private final ShooterTrace shooterTrace = new ShooterTrace();
  private final ShooterRecovery shot = new ShooterRecovery();
  private final LoopTiming loopTiming = new LoopTiming();
  private TeleOpControls controls;
  private IntakeCoordinator intake;
  private DriveSubsystem driveSubsystem;
  private IntakeSubsystem intakeSubsystem;
  private ShooterSubsystem shooterSubsystem;
  private TransferSubsystem transferSubsystem;
  private TwoPositionServoSubsystem topeSubsystem;
  private TwoPositionServoSubsystem pollenServo;
  private TurretSubsystem turretSubsystem;
  private PinpointSubsystem pinpointSubsystem;
  private TurretAimCommand turretAim;
  private boolean assistEnabled;
  private String turretStatus;
  private double previousLoop = Double.NaN;
  private double nextTelemetry;
  private double panelsMs = Double.NaN;
  private double dsMs = Double.NaN;
  private boolean burstStarted;
  private boolean benchPanels;
  private boolean pollenServoLowered;

  protected abstract boolean isRedAlliance();

  @Override
  public void initialize() {
    reset();
    telemetry.setMsTransmissionInterval((int) (TELEMETRY_INTERVAL_SECONDS * 1000));
    controls = new TeleOpControls(gamepad1);
    initializeSubsystems();
    initializeTurretAndPinpoint();
    configureCommands();
    telemetry.addData("Alianza", isRedAlliance() ? "Roja" : "Azul");
    showInitializationStatus();
  }

  private void initializeSubsystems() {
    driveSubsystem = new DriveSubsystem(hardwareMap);
    shooterSubsystem = new ShooterSubsystem(hardwareMap);
    intakeSubsystem = new IntakeSubsystem(hardwareMap);
    transferSubsystem = new TransferSubsystem(hardwareMap);
    topeSubsystem = new TwoPositionServoSubsystem(hardwareMap, RobotConstants.TOPE_SERVO,
        RobotConstants.TOPE_REST_POSITION, RobotConstants.TOPE_ACTIVE_POSITION);
    pollenServo = new TwoPositionServoSubsystem(hardwareMap, RobotConstants.POLLEN_SERVO,
        PollenServoConfig.upPosition, PollenServoConfig.downPosition);
  }

  /** Toma el cero de la torreta y prepara Pinpoint antes de habilitar la asistencia. */
  private void initializeTurretAndPinpoint() {
    assistEnabled = TurretConfig.aimEnabled;
    try {
      turretSubsystem = new TurretSubsystem(hardwareMap);
      turretStatus = turretSubsystem.confirmCenter()
          ? "Cero guardado en INIT" : "Configuracion de torreta invalida";
    } catch (RuntimeException unavailable) {
      turretStatus = "Error al inicializar el cero de la torreta";
    }
    try {
      pinpointSubsystem = new PinpointSubsystem(hardwareMap);
    } catch (RuntimeException missingPinpoint) {
      pinpointSubsystem = null;
    }
    if (assistEnabled && pinpointSubsystem != null && turretSubsystem != null
        && turretSubsystem.isCalibrated()) {
      turretAim = new TurretAimCommand(turretSubsystem, pinpointSubsystem, isRedAlliance());
      turretSubsystem.setDefaultCommand(turretAim);
    }
  }

  @Override
  public void initialize_loop() {
    if (pinpointSubsystem != null) {
      try {
        telemetry.addData("Pinpoint", pinpointSubsystem.readPose() == null
            ? "Esperando pose (" + pinpointSubsystem.status() + "). Mantener chasis quieto"
            : "Pose inicial lista");
      } catch (RuntimeException e) {
        telemetry.addData("Pinpoint", "Error de lectura");
      }
    }
    showInitializationStatus();
  }

  private void showInitializationStatus() {
    telemetry.addData("Torreta", turretStatus);
    if (pinpointSubsystem == null) telemetry.addData("Pinpoint", "Revisar Hardware Map y configuracion");
    telemetry.addData("Inversion al iniciar", "Torreta %s / pod X %s / pod Y %s",
        TurretConfig.inverted ? "SI" : "NO", OdometryAimConfig.reverseX ? "SI" : "NO",
        OdometryAimConfig.reverseY ? "SI" : "NO");
    telemetry.addData("Apuntado", !assistEnabled ? "Manual con chasis"
        : turretAim != null ? "Asistencia habilitada" : "Asistencia bloqueada");
    telemetry.addData("Tope", topeSubsystem.getStatus());
    telemetry.addData("Servo de polen (Y mando 1)", pollenServo.getStatus());
    telemetry.addData("Shooter configurado (ticks/s)", ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND);
    telemetry.update();
  }

  @Override
  public void preRun() {
    controls.start();
    double now = seconds();
    intake.start(now, controls.toggleIntakePressed());
    pollenServoLowered = false;
    pollenServo.setActive(false);
    benchPanels = ShooterConfig.benchPanels;
    if (ShooterConfig.recordTrace) {
      shooterTrace.start(AppUtil.ROBOT_DATA_DIR, now);
    }
    if (pinpointSubsystem != null) pinpointSubsystem.finishInitialization();
  }

  private void configureCommands() {
    driveSubsystem.setDefaultCommand(driveSubsystem.driveRobotCentricCommand(
        controls::strafe, controls::forward, controls::turn));
    shooterSubsystem.setDefaultCommand(shooterSubsystem.teleOpCommand(
        controls::toggleShooterPressed, controls::fireRequested));
    intake = new IntakeCoordinator(intakeSubsystem, transferSubsystem, topeSubsystem);
  }

  @Override
  public void run() {
    double started = seconds();
    double loopMs = (started - previousLoop) * 1000;
    previousLoop = started;
    loopTiming.sample(loopMs);
    boolean aimReady;
    double feedMs;
    try {
      controls.sampleFireTrigger();
      // Primero actualiza shooter y apuntado. Después decide si se puede abrir el tope o alimentar.
      super.run();
      aimReady = !assistEnabled || turretAim != null && turretAim.ready();
      double feedStart = seconds();
      intake.update(feedStart, controls.toggleIntakePressed(), controls.reverseIntakeHeld(),
          controls.fireRequested(), aimReady, shooterSubsystem);
      feedMs = (seconds() - feedStart) * 1000;
      if (controls.togglePollenServoPressed()) {
        pollenServoLowered = !pollenServoLowered;
        pollenServo.setActive(pollenServoLowered);
      }
    } catch (RuntimeException | Error failure) {
      try {
        stopAll(transferSubsystem::stop, intakeSubsystem::stop, topeSubsystem::stop,
            pollenServo::stop,
            shooterSubsystem::stop, turretSubsystem == null ? null : turretSubsystem::stop);
      } catch (RuntimeException | Error stopFailure) {
        if (stopFailure != failure) failure.addSuppressed(stopFailure);
      }
      throw failure;
    }
    double now = seconds();
    recordShot(now, loopMs, (now - started) * 1000, feedMs, aimReady);
    dsMs = 0;
    if (now >= nextTelemetry) {
      nextTelemetry = now + TELEMETRY_INTERVAL_SECONDS;
      double dsStart = seconds();
      if (turretAim == null && benchPanels && pinpointSubsystem != null) showPinpointPose();
      showRunningStatus();
      dsMs = (seconds() - dsStart) * 1000;
    }
  }

  private void recordShot(double now, double loopMs, double controlMs, double feedMs, boolean aimReady) {
    boolean request = controls.fireRequested();
    shooterTrace.sample(now, shooterSubsystem, request, intake.gateOpen(), intake.intakePower(),
        intake.transferPower(), intake.status(), loopMs, controlMs, feedMs, assistEnabled,
        aimReady, turretAim, panelsMs, dsMs);
    panelsMs = 0;
    if (!benchPanels) return;
    double panelsStart = seconds();
    // Mide desde la primera orden de avance del transfer y conserva la misma ráfaga en las pausas de RPM.
    burstStarted = intake.gateOpen() && (intake.transferPower() != 0 || burstStarted);
    double speed = shooterSubsystem.validReading() ? shooterSubsystem.getVelocityTicksPerSecond() : Double.NaN;
    shot.sample(now, burstStarted, speed, shooterSubsystem.getTargetTicksPerSecond(),
        ShooterConfig.settlingBandPercent,
        shooterSubsystem.getOutputPower() >= RobotConstants.SHOOTER_MAX_POWER);
    TelemetryManager panel = shooterPanels.begin(now, shooterSubsystem);
    if (panel == null) {
      panelsMs = (seconds() - panelsStart) * 1000;
      return;
    }
    panel.addData("Configurado_TeleOp_ticks_s", ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND);
    panel.addData("Solicitud_alimentacion", request ? 1 : 0);
    panel.addData("Ticks_s_previos", shot.before);
    panel.addData("Ticks_s_minimos", shot.minimum);
    panel.addData("Caida_ticks_s", shot.drop);
    panel.addData("Recuperacion_s", shot.recovery);
    panel.addData("Limite durante intervalo", shot.reachedLimit);
    for (int age = SHOT_ROWS.length - 1; age >= 0; age--) {
      String summary = shot.summary(age);
      if (summary != null) panel.addData(SHOT_ROWS[age], summary);
    }
    if (!shooterTrace.status().isEmpty()) panel.addData("CSV", shooterTrace.status());
    panel.update();
    panelsMs = (seconds() - panelsStart) * 1000;
  }

  private void showRunningStatus() {
    telemetry.addData("Alianza", isRedAlliance() ? "Roja" : "Azul");
    telemetry.addData("Disparo", intake.status());
    telemetry.addData("Gatillo izquierdo", "%.0f%% / %s",
        100 * controls.fireTriggerPosition(), controls.fireStatus());
    showAimStatus();
    if (shooterSubsystem.isActive() && shooterSubsystem.validReading()) {
      telemetry.addData("Shooter RPM actual / meta", "%.0f / %.0f (%+.1f%%, banda +/-%.1f%%)",
          shooterSubsystem.getVelocityRpm(), shooterSubsystem.getTargetRpm(),
          100 * (shooterSubsystem.getVelocityRpm() / shooterSubsystem.getTargetRpm() - 1),
          ShooterConfig.feedReadyBandPercent);
    } else {
      telemetry.addData("Shooter", shooterSubsystem.isActive() ? "Lectura invalida"
          : controls.fireRequested() ? "Sin consigna: revisar SHOOTER_TARGET_TICKS_PER_SECOND" : "Apagado");
    }
    if (!shooterSubsystem.fault().isEmpty()) telemetry.addData("Shooter sensor", shooterSubsystem.fault());
    telemetry.addData("Tope", topeSubsystem.available()
        ? (intake.gateOpen() ? "Orden de apertura" : "Orden de cierre") : topeSubsystem.getStatus());
    telemetry.addData("Potencia shooter / intake / transfer", "%.2f / %+.2f / %+.2f",
        shooterSubsystem.getOutputPower(), intake.intakePower(), intake.transferPower());
    telemetry.addData("Servo de polen (Y mando 1)", pollenServo.available()
        ? (pollenServoLowered ? "Abajo" : "Arriba") : pollenServo.getStatus());
    telemetry.addData("Ciclo p50 / p95 / p99 / max", "%.0f / %.0f / %.0f / %.1f ms",
        loopTiming.percentile(0.50), loopTiming.percentile(0.95),
        loopTiming.percentile(0.99), loopTiming.maximum());
    telemetry.update();
  }

  private void showAimStatus() {
    if (turretAim == null) {
      telemetry.addData("Apuntado", assistEnabled ? "Asistencia bloqueada" : "Manual con chasis");
      if (assistEnabled) telemetry.addData("Bloqueo de apuntado",
          pinpointSubsystem == null ? "Pinpoint no disponible: revisar Hardware Map" : turretStatus);
      return;
    }
    telemetry.addData("Apuntado", turretAim.status());
    if (turretAim.side() == null) {
      telemetry.addData("CELL objetivo", "Esperando seleccion");
    } else {
      double distance = turretAim.distanceToCellInches();
      String alliance = isRedAlliance() ? "Roja" : "Azul";
      if (Double.isFinite(distance)) {
        telemetry.addData("CELL objetivo / distancia", "%s %s / %.1f pulg",
            alliance, turretAim.side(), distance);
      } else {
        telemetry.addData("CELL objetivo / distancia", "%s %s / sin pose", alliance, turretAim.side());
      }
    }
    if (turretAim.solution() != null) {
      double target = turretAim.solution().angle;
      telemetry.addData("Torreta actual / meta", "%+.1f / %+.1f grados",
          turretAim.angle(), target);
      telemetry.addData("Error / potencia torreta", "%+.1f grados (banda +/-%.1f) / %+.2f",
          target - turretAim.angle(), TurretConfig.toleranceDegrees, turretSubsystem.getOutput());
    }
    Sample sample = turretAim.sample();
    if (sample != null) {
      telemetry.addData("Chasis / maximo para disparar", "%.1f / %.1f pulg/s | %+.1f / %.1f grados/s",
          Math.hypot(sample.vx, sample.vy), turretAim.maxSpeed(), sample.turnRate, turretAim.maxTurn());
    }
    if (benchPanels && sample != null) {
      telemetry.addData("Pinpoint X / Y / rumbo", "%.1f / %.1f pulg / %.1f grados",
          sample.x, sample.y, sample.heading);
      telemetry.addData("Pinpoint vX / vY", "%.1f / %.1f pulg/s", sample.vx, sample.vy);
      telemetry.addData("Lectura Pinpoint", "%.1f ms", turretAim.pinpointMs());
    }
  }

  private void showPinpointPose() {
    try {
      Pose2D pose = pinpointSubsystem.readPose();
      if (pose != null) {
        telemetry.addData("Pinpoint X / Y / rumbo", "%.1f / %.1f pulg / %.1f grados",
            pose.getX(DistanceUnit.INCH), pose.getY(DistanceUnit.INCH),
            pose.getHeading(AngleUnit.DEGREES));
      } else {
        telemetry.addData("Pinpoint", "Pose no disponible");
      }
    } catch (RuntimeException unavailable) {
      telemetry.addData("Pinpoint", "Error de lectura");
    }
  }

  private static double seconds() {
    return System.nanoTime() * 1e-9;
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
    // Intenta detener todos los mecanismos aunque alguno falle y propaga el último error al finalizar.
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
