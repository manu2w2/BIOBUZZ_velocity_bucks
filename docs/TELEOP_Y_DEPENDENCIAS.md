# TeleOp, hardware y dependencias

Controles revisados el 6 de diciembre de 2026. Los OpModes comparten comandos y subsistemas. `RobotConstants` conserva nombres y potencias base. `PanelsConfig` agrupa los ajustes de taller por subsistema.

## Dónde hacer un cambio

| Cambio | Archivo o paquete |
| --- | --- |
| Botón, eje o mando de los TeleOp Rojo y Azul | `opmodes/TeleOpControls.java` |
| Prioridad entre alimentar, invertir y recoger | `opmodes/IntakeCoordinator.java` y `control/BurstFeed.java` |
| Dirección, modo o escritura de un actuador | Clase del mecanismo en `subsystems` |
| Nombre de hardware, potencia o calibración | `constants/RobotConstants.java` y `constants/PanelsConfig.java` |
| Fórmula de velocidad y lógica de ráfagas | `control` |
| Prueba seleccionable en la Driver Station | `opmodes/pruebas/ServoTest.java` y `ShooterFreeSpeedTest.java` |

**Recorrido del gatillo izquierdo.** `TeleOpControls` toma una lectura por ciclo con umbral de 50 %. El coordinador de entrada usa la velocidad del shooter de esa misma vuelta. Primero espera RPM estables dentro de la banda, abre el tope y vuelve a verificar la rueda antes de mover intake y transfer.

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

| Mando 1 | Acción |
| --- | --- |
| Bumper izquierdo | Alterna la recogida con ambos motores a magnitud 0.90. Las pulsaciones durante reversa o una solicitud de disparo se ignoran. |
| Bumper derecho | Alterna el encendido manual del shooter. |
| Gatillo izquierdo sostenido | Solicita una ráfaga a partir del 50 %. El gatillo arranca el shooter y mantiene la solicitud hasta que se suelta. Un gatillo sostenido en START se arma al soltarlo. |
| B sostenida | Cancela el avance, manda cierre del tope e invierte ambos motores a 0.90 tras el tiempo de cierre. Soltar el gatillo y volver a presionar para iniciar otra ráfaga. |

| Estado de disparo | Qué hace el coordinador |
| --- | --- |
| `WAITING` | Mantiene cerrado el tope mientras espera velocidad estable, shooter activo con lecturas válidas, servo disponible, potencias válidas y fin de cualquier cierre anterior. Si la asistencia está activa, también espera permiso de apuntado. |
| `OPENING` | Manda la apertura y mantiene parados intake y transfer durante `topeOpenSeconds`. Aun después de ese tiempo, espera a que el shooter esté estable antes de alimentar. |
| `FEEDING` | Mueve intake y transfer a sus potencias de alimentación. Ambas empiezan en 0.50. |
| `RECOVERING` | Si se habilitó la pausa y el error de velocidad rebasa su banda, detiene ambos motores con el tope abierto. Reanuda al recuperar la estabilidad. |

El tope cierra si cambia la CELL, se pierde el permiso de apuntado o una lectura válida, se activa la reversa o pasan más de 0.15 s entre muestras. Con LT sostenido, vuelve a abrir cuando las condiciones se recuperan y termina el recorrido de cierre. Al soltar LT se cancela la solicitud.

Al soltar el gatillo, el coordinador entra en reposo, manda cerrar el tope y espera el tiempo de cierre antes de retomar la recogida o permitir la reversa. STOP corta la potencia de los motores y manda cerrar el tope. Una pieza ya enganchada en las ruedas flexibles puede seguir avanzando por inercia. El encoder mide la rueda del shooter y el conteo de piezas se verifica por observación en taller.

El tope usa `servo1`. Los valores de `TOPE_REST_POSITION` y `TOPE_ACTIVE_POSITION` son 0.50 y 0.20. Comprueba las posiciones con **Prueba de Servo** y mide cuánto tarda en recorrerlas. `topeOpenSeconds` y `topeCloseSeconds` dan 0.20 s para abrir y 0.40 s para cerrar.

La banda inicial es ±5 % durante 0.20 s. `pauseFeedForRecovery` está apagado al inicio. Activarlo en taller permite pausar intake y transfer cuando el error supera ±6 % y retomar al recuperar la banda de inicio. Para comparar una tanda continua con una tanda con pausas, usa el mismo objetivo y batería.

El shooter está configurado para un REV HD Hex con encoder, 28 cuentas por vuelta de la rueda y transmisión 1:1. Configurar `shooterMotor` con el tipo y reducción correctos en el Robot Controller. El objetivo inicial de ambos TeleOp es `PanelsConfig.ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND` (1160 ticks/s, aproximadamente 2486 RPM). El límite configurado de objetivo es 4650 RPM. La velocidad alcanzable debe medirse en el robot. La rueda sigue girando por inercia al cortar potencia (`FLOAT`).

El tuner y los dos TeleOp comparten FF + PD con compensación por voltaje. El objetivo, la medición y el error se muestran en ticks/s y RPM estimadas. El controlador trabaja en ticks/s y calcula `kS + kV × objetivo + kP × error − kD × aceleración medida filtrada` en voltios. Divide por el voltaje del Hub y limita la salida a `SHOOTER_MAX_POWER`. Si la potencia aplicada se mantiene al menos al 40 % y la velocidad cae por debajo del 10 % del objetivo durante 1.5 s, el controlador corta la salida. Para rearmarlo, apaga el giro manual si está activo y suelta el gatillo antes de volver a solicitar el disparo.

Coloca la torreta en su centro físico antes de INIT. Ambos TeleOp guardan esa posición del encoder como 0° al inicializar, con el motor detenido. La configuración inicial habilita `TurretConfig.aimEnabled` y deja apagada la compensación de movimiento. Durante el TeleOp, Pinpoint y la torreta deben validar la solución antes de abrir el tope. Con `aimEnabled=false`, el piloto apunta con el chasis. [Guía de puesta a punto](TORRETA_INVESTIGACION.md)

Los tres ejemplos de Pedro y `chasis_mecanum` están deshabilitados. Este último usaba inversión izquierda y otra implementación; no debe reactivarse sin reconciliarlo y probarlo. El paquete `pedroPathing`, dependencias y AutoTune permanecen; las herramientas de ajuste pueden mover el robot y requieren configuración y pruebas específicas. El TeleOp principal no crea ni actualiza un `Follower`.

## Ajuste del shooter con Panels

Activa `PanelsConfig.ShooterConfig.benchPanels` antes de START solo en taller si quieres gráficas en TeleOp. En partido, usa Driver Station para telemetría y mantén desactivados Panels y Dashboard según [BIOBUZZ R704](https://ftc-resources.firstinspires.org/ftc/game/manual#page=138).

Importa una vez el [preset Shooter Tuning](panels/shooter-tuning.json). En el selector de presets de Panels, pulsa **Import**, pega el contenido completo del JSON en **JSON Preset** y pulsa **Create**. Panels agrega el preset a los existentes, lo selecciona y recuerda el diseño al volver a abrir la misma dirección en ese perfil del navegador.

El preset coloca dos widgets **Graph** a la izquierda, **Configurables** arriba a la derecha y **Telemetry** debajo. En Configurables, busca el grupo del shooter en `PanelsConfig`. Cuando empiece a llegar la telemetría, selecciona `Objetivo_RPM` y `Rueda_RPM` en la gráfica superior. En la inferior, selecciona `FF_V`, `P_V`, `D_V` y `Aplicados_V`. En la versión instalada de Panels, Graph conserva la selección de series mientras el widget está abierto. Vuelve a marcarlas después de recargar.

En **TeleOp Rojo** y **TeleOp Azul**, aplica `PanelsConfig.ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND` desde **Configurables**. El shooter activo toma el nuevo objetivo en el siguiente ciclo y Panels lo muestra en `Objetivo_RPM`. `Rueda_RPM` muestra la velocidad medida. Se aceptan valores mayores que 0 y de hasta 4650 RPM. Si el valor es inválido mientras gira, se conserva el último objetivo válido.

Para comprobar que el valor de Panels llega al TeleOp con el shooter apagado, revisa **Shooter configurado (ticks/s)** en la Driver Station desde **INIT**. Durante la ejecución, Panels muestra esa misma lectura en `Configurado_TeleOp_ticks_s` junto con `Objetivo_RPM`, que es lo que recibe el controlador.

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

Panels muestra las tres últimas ráfagas que llegaron a mover el transfer. La caída es la mayor diferencia de pico a valle de esa ráfaga. La recuperación va desde el valle hasta la primera entrada en banda que se mantiene durante 0.25 s. La saturación se acumula desde el primer avance hasta que termina la observación. Las pausas normales de RPM con el tope abierto forman parte de una sola ráfaga.

Para validar las filas, identifica el primer avance en `transfer_power` y coteja `seconds`, `target_rpm`, `measured_rpm`, `valid` y `power`. Compara `hub_v` entre ensayos. El CSV también registra la CELL, el blanco virtual, la pose, la velocidad y el permiso de apuntado. `loop_ms` mide el intervalo entre vueltas y `control_ms` el tiempo hasta aplicar salidas. `pinpoint_ms`, `aim_ms` y `feed_ms` miden lectura, control de torreta y coordinación de alimentación. `prev_panels_ms`, `prev_ds_ms` y `prev_csv_ms` registran el costo de presentación y escritura de la vuelta anterior. Driver Station publica p50, p95, p99 y máximo del intervalo de vuelta.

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
