# TeleOp, hardware y dependencias

Controles revisados el 6 de diciembre de 2026. Los OpModes comparten comandos y subsistemas. `RobotConstants` conserva nombres y potencias base. `PanelsConfig` agrupa los ajustes de taller por subsistema.

## Dónde hacer un cambio

| Cambio | Archivo o paquete |
| --- | --- |
| Botón, eje o mando de los TeleOp Rojo y Azul | `opmodes/TeleOpControls.java` |
| Prioridad entre alimentar, invertir y recoger | `opmodes/IntakeCoordinator.java` |
| Dirección, modo o escritura de un actuador | Clase del mecanismo en `subsystems` |
| Nombre de hardware, potencia o calibración | `constants/RobotConstants.java` y `constants/PanelsConfig.java` |
| Fórmula de velocidad y lógica de ráfagas | `control` |
| Prueba seleccionable en la Driver Station | `opmodes/pruebas/ServoTest.java` y `ShooterFreeSpeedTest.java` |

**Recorrido del gatillo izquierdo del mando 2.** `TeleOpControls` toma una lectura por ciclo con umbral de 50 %. Con el shooter activo y con lecturas válidas, el coordinador manda abrir el tope y espera `topeOpenSeconds` antes de mover intake y transfer. Cada reapertura vuelve a iniciar la espera. La asistencia de apuntado sigue operando en paralelo.

## Chasis y controles

Seleccionar **SolversLib: TeleOp Rojo** o **SolversLib: TeleOp Azul**. Gamepad 1: stick izquierdo Y avanza/retrocede, stick izquierdo X desplaza lateralmente y stick derecho X gira. `GamepadEx` ya invierte Y; no invertirlo nuevamente. El comando requiere el chasis y lo detiene al finalizar o ser interrumpido; al terminar el OpMode se cancelan los comandos y se vuelve a detener el chasis.

| Ubicación | Nombre en configuración | Orden en `MecanumDrive` |
| --- | --- | --- |
| Delantero izquierdo | `front_left` | 1 |
| Delantero derecho | `front_right` | 2 |
| Trasero izquierdo | `back_left` | 3 |
| Trasero derecho | `back_right` | 4 |

Estos nombres reflejan el código, no una inspección física. Los cuatro motores usan `setInverted(true)`, `RUN_WITHOUT_ENCODER` y `RawPower`. `MecanumDrive` aplica la inversión de la salida derecha. La potencia máxima configurada en `DRIVE_MAX_POWER` es 0.90. Verificar cableado, montaje y sentido antes de cambiarla.

### Intake, transfer, shooter y tope

| Mando 2 | Acción |
| --- | --- |
| Bumper izquierdo | Alterna la recogida con ambos motores a magnitud 0.90. Las pulsaciones durante reversa o una solicitud de disparo se ignoran. |
| Bumper derecho | Alterna entre la espera y la consigna de disparo. |
| Gatillo izquierdo sostenido | Solicita la consigna de disparo y una ráfaga a partir del 50 %. Un gatillo sostenido en START se arma al soltarlo. |
| B sostenida | Cancela el avance, manda cierre del tope e invierte ambos motores a 0.90 tras el tiempo de cierre. Si LT sigue sostenido al soltar B, se reanuda la alimentación. |
| Y | Alterna la posición del servo de polen. |

LT solicita apertura y alimentación aunque las RPM estén lejos de la meta o la torreta aún esté corrigiendo. El tope debe estar disponible y las potencias de alimentación deben ser válidas. Los ajustes de Panels `feedIntakePower` y `feedTransferPower` empiezan en 0.75 y 0.81, respectivamente. Si el shooter pierde una lectura válida, el tope cierra y ambos motores paran. Si la lectura se recupera con LT sostenido, la alimentación se reanuda.

Al soltar el gatillo, el coordinador entra en reposo, manda cerrar el tope y espera el tiempo de cierre antes de retomar la recogida o permitir la reversa. STOP corta la potencia de los motores y manda cerrar el tope. Una pieza ya enganchada en las ruedas flexibles puede seguir avanzando por inercia. El encoder mide la rueda del shooter y el conteo de piezas se verifica por observación en taller.

El tope usa `servo1`. Los valores de `TOPE_REST_POSITION` y `TOPE_ACTIVE_POSITION` son 0.50 y 0.20. Comprueba las posiciones con **Prueba de Servo** y mide cuánto tarda en recorrerlas. Los tiempos configurables en Panels son `topeOpenSeconds` (0.20 s) y `topeCloseSeconds` (0.40 s).

El shooter está configurado para un REV HD Hex con encoder, 28 cuentas por vuelta de la rueda y transmisión 1:1. Configurar `shooterMotor` con el tipo y reducción correctos en el Robot Controller. Ambos TeleOp calculan la consigna de disparo con la distancia a la CELL. La consigna de respaldo de Panels empieza en 1160 ticks/s (aproximadamente 2486 RPM). El límite configurado de objetivo es 4650 RPM. La velocidad alcanzable debe medirse en el robot. La rueda sigue girando por inercia al cortar potencia (`FLOAT`).

Desde START y entre ráfagas, la rueda gira en espera con una referencia de 500 ticks/s. Aplica solo `kS + kV × 500` (2.86 V con las ganancias iniciales). El encoder aporta telemetría y detección de fallos. Comprueba la velocidad real en Driver Station con la rueda despejada y sin piezas.

Para el disparo, el tuner y los dos TeleOp comparten FF + PD con compensación por voltaje. El objetivo y la medición se redondean a ticks/s enteros. Las RPM son una conversión para telemetría. El controlador calcula `kS + kV × objetivo + kP × error − kD × aceleración medida filtrada` en voltios. Divide por el voltaje del Hub y limita la salida a `SHOOTER_MAX_POWER`. Si la velocidad permanece por debajo del 10 % de la referencia durante 1.5 s, se corta la salida cuando hay potencia en espera o al menos 40 % en modo de disparo. Si se activa esa protección, revisa el mecanismo antes de reiniciar el OpMode.

Coloca la torreta en su centro físico antes de INIT. Ambos TeleOp guardan esa posición del encoder como 0° al inicializar, con el motor detenido. El shooter en esa posición apunta nominalmente a 180° respecto al chasis. En el mando 1, RB suma 2,5° y LB resta 2,5° por pulsación al objetivo asistido. El ajuste acumulado empieza en 0° en cada TeleOp y se muestra en Driver Station. La configuración inicial habilita `TurretConfig.aimEnabled` y deja apagada la compensación de movimiento. Con `aimEnabled=false`, el piloto apunta con el chasis. [Guía de puesta a punto](TORRETA_INVESTIGACION.md)

Los tres ejemplos de Pedro y `chasis_mecanum` están deshabilitados. Este último usaba inversión izquierda y otra implementación; no debe reactivarse sin reconciliarlo y probarlo. El paquete `pedroPathing`, dependencias y AutoTune permanecen; las herramientas de ajuste pueden mover el robot y requieren configuración y pruebas específicas. El TeleOp principal no crea ni actualiza un `Follower`.

## Ajuste del shooter con Panels

Activa `PanelsConfig.ShooterConfig.benchPanels` antes de START solo en taller si quieres gráficas en TeleOp. En partido, usa Driver Station para telemetría y mantén desactivados Panels y Dashboard según [BIOBUZZ R704](https://ftc-resources.firstinspires.org/ftc/game/manual#page=138).

Durante **INIT**, la fila **Panels** de la Driver Station indica si TeleOp va a publicar al pulsar **START**. Si cambias `benchPanels` después de **START**, pulsa **STOP**, vuelve a **INIT** y confirma **Habilitado para START**. Si sigue sin aparecer telemetría, inicia **Shooter Tuning** sin pulsar **X** y busca `Rueda_RPM` en **Telemetry**. Ese OpMode publica aunque `benchPanels` esté desactivado.

Importa una vez el [preset Shooter Tuning](panels/shooter-tuning.json). En el selector de presets de Panels, pulsa **Import**, pega el contenido completo del JSON en **JSON Preset** y pulsa **Create**. Panels agrega el preset a los existentes, lo selecciona y recuerda el diseño al volver a abrir la misma dirección en ese perfil del navegador.

El preset coloca dos widgets **Graph** a la izquierda, **Configurables** arriba a la derecha y **Telemetry** debajo. En Configurables, busca el grupo del shooter en `PanelsConfig`. Cuando empiece a llegar la telemetría, selecciona `Objetivo_RPM` y `Rueda_RPM` en la gráfica superior. En la inferior, selecciona `FF_V`, `P_V`, `D_V` y `Aplicados_V`. En la versión instalada de Panels, Graph conserva la selección de series mientras el widget está abierto. Vuelve a marcarlas después de recargar.

En **TeleOp Rojo** y **TeleOp Azul**, ajusta la curva desde **Configurables → PanelsConfig.ShooterConfig**. La ecuación de Desmos es `d = ax² + bx + c`, con distancia `d` en pulgadas y velocidad `x` en ticks/s. Los campos `distanceCurveQuadratic`, `distanceCurveLinear` y `distanceCurveConstant` corresponden a `a`, `b` y `c`. Los cambios se aplican en vivo.

Pon `useDistanceCurve` en `false` para usar la consigna fija `SHOOTER_TARGET_TICKS_PER_SECOND`. El shooter también usa esa consigna si falta la distancia o la curva queda fuera del rango admitido. Se aceptan enteros de 1 a 2170 ticks/s. Si la consigna fija es inválida mientras gira, se conserva el último objetivo válido. Panels muestra la consigna aplicada en `Objetivo_ticks_s` y `Objetivo_RPM`, y la velocidad medida en `Rueda_RPM`.

Para comprobar el valor de respaldo con el shooter apagado, revisa **Shooter (ticks/s)** en la Driver Station desde **INIT**. Durante la ejecución, Panels publica el respaldo en `Configurado_TeleOp_ticks_s`.

Selecciona **Shooter Tuning** en el grupo **Pruebas**, con la rueda despejada y sin pelotas. Selecciona `PanelsConfig.ShooterConfig.testMode` en **Configurables**. Si quieres el CSV, activa `recordTrace` antes de **START**. Después de **START**, con la rueda en reposo, pulsa y mantén **X** en el mando 1. Soltar **X** cancela el ensayo. **STOP** corta la potencia y cierra el CSV. La rueda puede seguir girando por inercia.

| Modo | Qué medir | Cómo interpretar el resultado |
| --- | --- | --- |
| 0 — Encoder | Cambio de ticks, RPM con signo y voltaje de arranque. | Comprueba que los ticks aumentan y las RPM son positivas durante el giro hacia delante. Confirma físicamente las 28 cuentas por vuelta de rueda. |
| 1 — FF | Cinco niveles hasta `maxTestVolts` (10 V de inicio), puntos estables y error RMS en V. | Anota las ganancias activas. Con un ajuste válido, suelta **X**, espera a que la rueda esté por debajo de 5 RPM en valor absoluto y pulsa **A**. `Estado` confirma la aplicación. Cambiar de modo o iniciar otro ensayo descarta la propuesta pendiente. |
| 2 — Escalones | Tres objetivos al 80, 100 y 120 % de `testTargetTicksPerSecond`, durante 4 s cada uno. Con 2500 RPM se prueban 2000, 2500 y 3000 RPM. | Registra primero una referencia con las ganancias actuales. Cambia una sola ganancia entre pasadas y conserva el objetivo central y la banda. Este modo usa el controlador de TeleOp. Su objetivo de prueba es independiente de `SHOOTER_TARGET_TICKS_PER_SECOND`. |

En Panels, `kS` está en V, `kV` y `kP` en V/(tick/s), y `kD` en V/(tick/s²). Los cambios en Panels y las sugerencias aplicadas con A se usan en ejecución. Copia los valores elegidos a `PanelsConfig.java` para incorporarlos al APK.

Las señales `Min_intervalo_ticks_s` y `Max_intervalo_ticks_s` conservan los extremos medidos entre publicaciones. El intervalo solicitado es de 10 ms (hasta 100 Hz), sujeto a la duración del ciclo del OpMode.

En **Ensayo**, `t90` mide los segundos hasta recorrer el 90 % del cambio desde la velocidad medida al inicio del escalón. De 2000 a 2500 RPM, el umbral es 2450 RPM. «Sin medir» indica que no había cambio inicial o que no se alcanzó el umbral. Compara también el error promedio de los últimos 0,5 s, el sobreimpulso, el tiempo de estabilización (banda inicial de ±3 % durante 250 ms) y los segundos a potencia máxima. El ensayo completo incluye el voltaje del Hub al inicio y al final. **Anterior comparable** conserva el último ensayo completo con el que se inició la comparación y se muestra si coincide el objetivo central y la banda. Si activaste el CSV, Panels muestra el nombre del archivo en la carpeta de datos del Robot Controller.

En TeleOp, mantén el shooter activado con el bumper derecho después de soltar el gatillo. Compara arranques sin pelotas, una pelota con la rueda estable y tandas de hasta cuatro. Separa el pico anterior a la primera pelota de las caídas durante la tanda. `Solicitud_alimentacion` y `feed_request` registran la solicitud del piloto. `gate_open`, `intake_power`, `transfer_power` y `feed_state` registran las órdenes de salida. Compara con vídeo de taller u observación en el receptor para confirmar cuándo salieron y si se agruparon.

Panels muestra las tres últimas ráfagas que llegaron a mover el transfer. La caída es la mayor diferencia de pico a valle de esa ráfaga. La recuperación va desde el valle hasta la primera entrada en banda que se mantiene durante 0.25 s. La saturación se acumula desde el primer avance hasta que termina la observación.

Para validar las filas, identifica el primer avance en `transfer_power` y coteja `seconds`, `target_rpm`, `measured_rpm`, `valid` y `power`. Compara `hub_v` entre ensayos. El CSV también registra la CELL, el blanco virtual, la pose, la velocidad y la estabilidad del apuntado. `loop_ms` mide el intervalo entre vueltas y `control_ms` el tiempo hasta aplicar salidas. `pinpoint_ms`, `aim_ms` y `feed_ms` miden lectura, control de torreta y coordinación de alimentación. `prev_panels_ms`, `prev_ds_ms` y `prev_csv_ms` registran el costo de presentación y escritura de la vuelta anterior. Driver Station publica p50, p95, p99 y máximo del intervalo de vuelta.

**Shooter Free Speed** sigue disponible en **Pruebas**. Usa potencia máxima en lazo abierto y calcula la velocidad con el cambio de ticks.

## Dependencias y compatibilidad

| Componente | Versión | Decisión |
| --- | --- | --- |
| FTC SDK | 12.0.0 | Conservar: [versión oficial BIOBUZZ](https://github.com/FIRST-Tech-Challenge/FtcRobotController/releases/tag/v12.0). Mantener Driver Station compatible. |
| SolversLib core, adaptador Pedro y módulo Photon | 0.3.6 | Conservar como conjunto del [quickstart oficial](https://github.com/FTC-23511/SolversLib-Quickstart/blob/master/TeamCode/build.gradle); la documentación de versiones consultada no permite afirmar que sea la última publicada. Photon es el módulo de SolversLib, no una dependencia independiente de PhotonFTC; no se activa explícitamente en TeleOp. |
| Pedro revhub / AutoTune tuning | 3.0.2 / 1.0.3 | Actualizados juntos según el [quickstart oficial de Pedro](https://github.com/Pedro-Pathing/Quickstart/blob/master/build.dependencies.gradle). Compilan los ejemplos y herramientas; el ajuste y funcionamiento en hardware siguen sin probarse. |
| FTC Dashboard | 0.5.1 | Versión declarada en el árbol de trabajo. El tuner usa Panels. |
| Panels fullpanels | 1.0.12 | Versión declarada en el proyecto. El tuner usa Configurables, Telemetry y Graph. |
| Gradle / AGP | 9.1.0 / 8.13.2 | Conservar la pareja de FTC SDK 12. Una migración de AGP/Gradle debe evaluarse junto con el SDK, no como actualización aislada. |
| Java | fuente y destino 8; JDK de compilación 21 | El JDK que ejecuta Gradle es distinto del nivel de lenguaje. [AGP 8.13 requiere JDK 17](https://developer.android.com/build/releases/gradle-plugin); conservar Java 8 del SDK. El JDK 21 emite advertencias de obsolescencia para source/target 8. |

El árbol Gradle resuelve dependencias transitivas (incluida Kotlin); construir no garantiza compatibilidad de ejecución con Control Hub, Dashboard, Panels o localizadores. Las migraciones mayores, cambios de API y ajustes de localización se deben tratar por separado y verificar con sus herramientas y hardware.

## Verificación física pendiente

Para verificar el chasis, levantar las ruedas, usar potencia limitada y mantener STOP accesible. Confirmar los cuatro nombres y posiciones, probar avance, desplazamiento y giro, y verificar que las cuatro ruedas se detienen al soltar los sticks y al pulsar STOP. Corregir cableado o configuración si el sentido no coincide antes de probar en el suelo.

Con el mecanismo despejado, sin piezas y bajo supervisión, accionar `intakeMotor` y `transferMotor` por separado a baja potencia. Confirmar que cada nombre corresponde a su motor físico y corregir la configuración del Robot Controller si están cruzados. Confirmar el mismo sentido en recogida y alimentación y el sentido opuesto al sostener B. Medir las posiciones del tope antes de probar el gatillo y mantener despejada la salida hasta que el shooter deje de girar. Verificar el freno y el signo de la torreta con **Prueba de centro de torreta** antes de habilitar la asistencia.

## Compilación

Con un JDK compatible y el SDK Android instalado, ejecuta `gradlew.bat :TeamCode:compileDebugJavaWithJavac :TeamCode:testDebugUnitTest :TeamCode:assembleDebug`. Las pruebas unitarias de Shooter Tuning verifican las métricas de los escalones, el manejo de la propuesta de ganancias y la comparación de ensayos con entradas simuladas. `assembleDebug` genera el APK. La calibración y la respuesta de la rueda bajo carga se verifican en el robot.
