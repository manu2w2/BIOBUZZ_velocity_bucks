# TeleOp, hardware y dependencias

Controles revisados el 26 de noviembre de 2026. Orden de desarrollo: chasis y parada → intake → torreta → shooter → coordinación. Arquitectura: OpModes → comandos → subsistemas → hardware; los nombres y potencias están en `RobotConstants`.

## Dónde hacer un cambio

| Cambio | Archivo o paquete |
| --- | --- |
| Botón, eje o mando de los TeleOp Rojo y Azul | `opmodes/TeleOpControls.java` |
| Prioridad entre alimentar, invertir y recoger | `commands/IntakeCommand.java` |
| Dirección, modo o escritura de un actuador | Clase del mecanismo en `subsystems` |
| Nombre de hardware, potencia o calibración | `constants/RobotConstants.java` y `constants/PanelsConfig.java` |
| Fórmula de velocidad o geometría de apuntado | `control` |
| Prueba seleccionable en la Driver Station | `opmodes/pruebas/ServoTest.java` y `ShooterFreeSpeedTest.java` |

**Recorrido del gatillo izquierdo.** `TeleOpControls` toma una lectura por ciclo, con umbral del 50 %. `ShooterCommand` ejecuta primero y solicita el objetivo en ticks/s. Cuando el objetivo se acepta, `TopeCommand` abre el tope e `IntakeCommand` llama a ambos métodos `feed()` salvo que X esté sostenida. Esto ocurre en el mismo ciclo, aunque la rueda todavía esté acelerando.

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
| Bumper izquierdo | Alterna la recogida con ambos motores a magnitud 0.90. Las pulsaciones durante reversa se ignoran. |
| Bumper derecho | Alterna el encendido manual del shooter. |
| Gatillo izquierdo sostenido | Solicita encender el shooter. Con objetivo aceptado, abre el tope y alimenta a magnitud 0.60. Al soltar, cierra el tope, termina la alimentación y el shooter sigue encendido solo si el toggle manual está activo. Un gatillo sostenido en START se habilita al soltarlo. |
| B sostenida | Invierte ambos motores a magnitud 0.90. Al soltar, recupera el modo que corresponda. |
| A | Alterna la pausa de la torreta. En pausa, el motor aplica `BRAKE` a potencia cero. Al salir, retoma el seguimiento si la Limelight detecta una CELL válida. |

La prioridad es reversa, alimentación, recogida y parada, en ese orden. B actúa sobre los motores y el tope sigue el gatillo. Si el objetivo, el voltaje o la lectura del encoder son inválidos, el tope queda cerrado y se suspende la alimentación. Con lecturas válidas, el gatillo vuelve a habilitarla. `INTAKE_FORWARD_SIGN` y `TRANSFER_FORWARD_SIGN` definen los sentidos de avance. **STOP** detiene ambos motores. Intake y transfer usan `RUN_WITHOUT_ENCODER` y `BRAKE`.

El tope usa `servo1`. Medir reposo y apertura con **Prueba de Servo** y configurar `TOPE_REST_POSITION` y `TOPE_ACTIVE_POSITION`. El TeleOp omite las órdenes al servo hasta que ambas posiciones sean válidas y distintas.

El shooter está configurado para un REV HD Hex con encoder, 28 cuentas por vuelta de la rueda y transmisión 1:1. Configurar `shooterMotor` con el tipo y reducción correctos en el Robot Controller. El objetivo inicial de ambos TeleOp es `PanelsConfig.ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND` (1160 ticks/s). La estimación inicial de `kV` usa 1866.67 ticks/s a 12 V. El límite configurado de objetivo es 2170 ticks/s. La velocidad alcanzable debe medirse en el robot. La rueda sigue girando por inercia al cortar potencia (`FLOAT`).

El tuner y los dos TeleOp comparten FF + PD con compensación por voltaje. El objetivo, la velocidad medida y el error usan ticks/s. La telemetría también muestra las RPM estimadas de la rueda con 28 ticks por vuelta. El controlador calcula `kS + kV × objetivo + P × error − D × aceleración medida filtrada` en voltios. Divide por el voltaje del Hub y limita la salida a `SHOOTER_MAX_POWER`.

La torreta usa un motor HD Hex con encoder, transmisión aproximada 22.20:1 y límites provisionales de ±90°. Antes de **INIT**, apunta físicamente la torreta hacia el frente del robot, del lado del intake. INIT registra esa posición del encoder como 0° y los límites de giro se miden desde ahí. Después de **START**, la torreta sigue automáticamente la CELL superior de la alianza seleccionada por el TeleOp. Frena si la detección desaparece, vence o resulta ambigua, y retoma al recuperar una detección válida. Los grupos oficiales son 30–33 y 34–37 en rojo, y 38–41 y 42–45 en azul. [Manual BIOBUZZ, §9.9](https://ftc-resources.firstinspires.org/ftc/game/manual-09#page=14).

Montar la Limelight en la parte que gira con la torreta. Configurar `limelight` en el Robot Controller y un pipeline AprilTag 3D de la familia 36h11 con tamaño de 82.55 mm. En el grupo de visión de `PanelsConfig`, seleccionar el pipeline antes de INIT y calibrar `upperCellImageRollDegrees`, `invertTx` y `txOffsetDegrees` en taller.

Los tres ejemplos de Pedro y `chasis_mecanum` están deshabilitados. Este último usaba inversión izquierda y otra implementación; no debe reactivarse sin reconciliarlo y probarlo. El paquete `pedroPathing`, dependencias y AutoTune permanecen; las herramientas de ajuste pueden mover el robot y requieren configuración y pruebas específicas. El TeleOp principal no crea ni actualiza un `Follower`.

## Ajuste del shooter con Panels

Importa una vez el [preset Shooter Tuning](panels/shooter-tuning.json). En el selector de presets de Panels, pulsa **Import**, pega el contenido completo del JSON en **JSON Preset** y pulsa **Create**. Panels agrega el preset a los existentes, lo selecciona y recuerda el diseño al volver a abrir la misma dirección en ese perfil del navegador.

El preset coloca dos widgets **Graph** a la izquierda, **Configurables** arriba a la derecha y **Telemetry** debajo. En Configurables, busca el grupo del shooter en `PanelsConfig`. Cuando empiece a llegar la telemetría, selecciona `Objetivo_ticks_s` y `Rueda_ticks_s` en la gráfica superior. En la inferior, selecciona `FF_V`, `P_V`, `D_V` y `Aplicados_V`. En la versión instalada de Panels, Graph conserva la selección de series mientras el widget está abierto. Vuelve a marcarlas después de recargar.

En **TeleOp Rojo** y **TeleOp Azul**, aplica `PanelsConfig.ShooterConfig.SHOOTER_TARGET_TICKS_PER_SECOND` desde **Configurables**. El shooter activo toma el nuevo objetivo en el siguiente ciclo y Panels lo muestra en `Objetivo_ticks_s`. `Rueda_ticks_s` muestra la velocidad medida. Se aceptan valores mayores que 0 y de hasta 2170 ticks/s. Si el valor es inválido mientras gira, se conserva el último objetivo válido.

Para comprobar que el valor de Panels llega al TeleOp con el shooter apagado, revisa **Shooter configurado (ticks/s)** en la Driver Station desde **INIT**. Durante la ejecución, Panels muestra esa misma lectura en `Configurado_TeleOp_ticks_s` junto con `Objetivo_ticks_s`, que es lo que recibe el controlador.

Selecciona **Shooter Tuning** en el grupo **Pruebas**, con la rueda despejada y sin pelotas. Selecciona `PanelsConfig.ShooterConfig.testMode` en **Configurables**. Si quieres el CSV, activa `recordTrace` antes de **START**. Después de **START**, con la rueda en reposo, pulsa y mantén **X** en el mando 1. Soltar **X** cancela el ensayo. **STOP** corta la potencia y cierra el CSV. La rueda puede seguir girando por inercia.

| Modo | Qué medir | Cómo interpretar el resultado |
| --- | --- | --- |
| 0 — Encoder | Cambio de ticks, velocidad con signo en ticks/s y voltaje de arranque. | Comprueba que los ticks aumentan y la velocidad es positiva durante el giro hacia delante. Confirma físicamente las 28 cuentas por vuelta de rueda. |
| 1 — FF | Cinco niveles hasta `maxTestVolts` (10 V de inicio), puntos estables y error RMS en V. | Anota las ganancias activas. Con un ajuste válido, suelta **X**, espera a que la rueda esté por debajo de aproximadamente 2.33 ticks/s en valor absoluto y pulsa **A**. `Estado` confirma la aplicación. Cambiar de modo o iniciar otro ensayo descarta la propuesta pendiente. |
| 2 — Escalones | Tres objetivos al 80, 100 y 120 % de `testTargetTicksPerSecond`, durante 4 s cada uno. Con el objetivo inicial se prueban aproximadamente 933.33, 1166.67 y 1400 ticks/s. | Registra primero una referencia con las ganancias actuales. Cambia una sola ganancia entre pasadas y conserva el objetivo central y la banda. Este modo usa el controlador de TeleOp. Su objetivo de prueba es independiente de `SHOOTER_TARGET_TICKS_PER_SECOND`. |

`kSVolts` está en V. `kVVoltsPerTickPerSecond` y `kPVoltsPerTickPerSecond` usan V/(tick/s), y `kDVoltsPerTickPerSecondSquared` usa V/(tick/s²). Los cambios en Panels y las sugerencias aplicadas con A se usan en ejecución. Copia los valores elegidos a `PanelsConfig.java` para incorporarlos al APK.

Las señales `Min_intervalo_ticks_s` y `Max_intervalo_ticks_s` conservan los extremos medidos entre publicaciones. El intervalo solicitado es de 10 ms (hasta 100 Hz), sujeto a la duración del ciclo del OpMode.

En **Ensayo**, `t90` mide los segundos hasta recorrer el 90 % del cambio desde la velocidad medida al inicio del escalón. De 1000 a 1200 ticks/s, el umbral es 1180 ticks/s. «Sin medir» indica que no había cambio inicial o que no se alcanzó el umbral. Compara también el error promedio de los últimos 0,5 s, el sobreimpulso, el tiempo de estabilización (banda inicial de ±3 % durante 250 ms) y los segundos a potencia máxima. El ensayo completo incluye el voltaje del Hub al inicio y al final. **Anterior comparable** conserva el último ensayo completo con el que se inició la comparación y se muestra si coincide el objetivo central y la banda. Si activaste el CSV, Panels muestra el nombre del archivo en la carpeta de datos del Robot Controller.

En TeleOp, mantén el shooter activado con el bumper derecho después de soltar el gatillo. Usa el mismo objetivo y la misma banda en los tres ensayos. Espera a que la rueda alcance el objetivo antes de cada pulsación y comprueba en el robot que salió exactamente una pelota. `Solicitud_alimentacion` y `feed_request` registran la orden del piloto.

Panels muestra los tres últimos ensayos numerados, incluso con el CSV desactivado. La caída (ticks/s) es la mayor diferencia de pico a valle durante la pulsación. La recuperación (s) va desde ese valle hasta la primera entrada en banda que se mantiene durante 0,25 s. La saturación (s) acumula el tiempo durante el que la potencia estuvo al máximo, desde la pulsación hasta que se suelta el gatillo y se confirma la recuperación. Si se suelta sin caída o empieza otro ensayo antes de recuperar, la medición termina ahí y la recuperación figura como «sin confirmar». Una lectura inválida o el apagado del shooter también cierran la medición.

Para validar las tres filas, identifica cada pulsación en un CSV del robot y coteja `seconds`, `target_ticks_per_second`, `measured_ticks_per_second`, `valid` y `power`. Cada valor de potencia se aplica hasta la muestra siguiente. Compara también `hub_v` entre ensayos. Usa mediciones reales para decidir cualquier ajuste de ganancias. Las trazas simuladas solo verifican la aritmética.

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

Con el mecanismo despejado, sin piezas y bajo supervisión, accionar `intakeMotor` y `transferMotor` por separado a baja potencia. Confirmar que cada nombre corresponde a su motor físico y corregir la configuración del Robot Controller si están cruzados. Confirmar el mismo sentido en recogida y alimentación y el sentido opuesto al sostener B. Medir las posiciones del tope antes de probar el gatillo y mantener despejada la salida hasta que el shooter deje de girar. Para comprobar el freno, alinear la torreta hacia el intake antes de INIT, despejar el recorrido y pausar el apuntado fuera de 0°. La potencia debe bajar a cero sin que el motor ordene un regreso al centro.

## Compilación

Con un JDK compatible y el SDK Android instalado, ejecuta `gradlew.bat :TeamCode:compileDebugJavaWithJavac :TeamCode:testDebugUnitTest :TeamCode:assembleDebug`. Las pruebas unitarias de Shooter Tuning verifican las métricas de los escalones, el manejo de la propuesta de ganancias y la comparación de ensayos con entradas simuladas. `assembleDebug` genera el APK. La calibración y la respuesta de la rueda bajo carga se verifican en el robot.
