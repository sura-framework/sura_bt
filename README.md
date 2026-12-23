# sura_bt

`bt_runner` ejecuta el árbol configurado a 10 Hz. Carga el árbol de seguridad
elegido para `robot_namespace` desde `sura_safety` y, si se activa la misión,
los árboles de teleoperación y autonomía de este paquete.

```bash
ros2 run sura_bt bt_runner --ros-args -r __ns:=/bluerov -p robot_namespace:=bluerov
```

Cada robot tiene su propio runner, `/<robot_namespace>/sura_bt_runner`, y
`sura_bringup` lo lanza así. El modo flota, un solo runner para varios robots,
sigue disponible lanzándolo a mano, sin namespace:

```bash
ros2 run sura_bt bt_runner --ros-args -p robot_namespace:="bluerov,blueboat"
```

En ese modo sus topics y servicios quedan en `/sura_bt_runner/...`.

Sin `robot_namespace`, espera a descubrir robots en `/diagnostics_agg`.

## Selección de árboles

El runner lee `bt` en `config/bringup_description.yaml` del paquete
`<robot_namespace>_description`:

```yaml
bt:
  safety: true
  safety_tree: trees/bluerov_safety_branch.xml
  mission: false
```

`safety_tree` es el XML de seguridad relativo al paquete `sura_safety` (también
acepta una ruta absoluta). Si se omite, se usa
`trees/<robot_namespace>_safety_branch.xml`. Cada robot puede elegir su propio
XML; el archivo debe definir un árbol con ID `SafetyBranch`.

`safety: true` carga el árbol de `sura_safety`. `mission: true` carga además
teleoperación y autonomía. Con `mission: false` solo se ejecuta seguridad: no
se generan perfiles de misión ni se ofrece la recarga del árbol autónomo. Una
alerta `SafetyErrorAsk` se resuelve con los servicios habituales
`/<robot_namespace>/sura_bt_runner/resume_safety_ask` y `/<robot_namespace>/sura_bt_runner/abort_safety_ask`, sin
recargar una misión. También se admite `safety: false, mission: true` para
lanzar únicamente teleoperación y autonomía. Ambos valores en `false` son un
error. Si falta `bt`, ambos quedan en `true` para conservar el arranque anterior.
Con varios robots, todos deben configurar la misma selección.

# TakePhoto

`TakePhoto` guarda una imagen PNG y entrega su ruta absoluta en `image_path`.
La captura no inicia ningún modelo de análisis.

```xml
<TakePhoto robot_namespace="blueboat" topic="/blueboat/camera/image"
           image_path="{photo_path}"/>
```

# DetectSeafloorAnomalies

`DetectSeafloorAnomalies` acumula los barridos de
`/<robot_namespace>/sensors/multibeam/points` de un robot de superficie en un
mapa interno de celdas XY en `world_ned`. Compara la altura media de cada celda
con las celdas próximas y agrupa las que difieren al menos
`height_threshold` metros. Publica un `geometry_msgs/PointStamped` por cada
grupo nuevo en `/<robot_namespace>/actions/seafloor_anomalies`, con marco
`world_ned`. Sin anomalías no publica nada. Permanece en `RUNNING` hasta que
el árbol la detenga; si no llegan barridos transformables durante
`scan_timeout`, devuelve `FAILURE`. El mapa no se publica y se descarta al
detener la hoja.

```xml
<DetectSeafloorAnomalies robot_namespace="blueboat" height_threshold="0.5"
                         min_cluster_points="3" map_resolution="0.25"
                         neighborhood_radius="1.0" max_map_cells="10000"
                         scan_timeout="3.0"/>
```

Los topics de entrada y salida se pueden ajustar con `points_topic` y
`output_topic`, relativos al espacio de nombres del robot. El multibeam
publica sus puntos en `blueboat/multibeam_link`; esta hoja necesita la
transformación a `world_ned` para emitir coordenadas útiles en el mapa.
`map_resolution` determina el tamaño de cada celda en metros;
`neighborhood_radius` determina el entorno que se compara;
`min_cluster_points` exige ese número de celdas contiguas anómalas;
`max_map_cells` limita la memoria y expulsa las celdas menos recientes.
En una `Sequence`, esta hoja mantiene la secuencia en `RUNNING`; para mapear
mientras avanza la misión, colócala en una rama paralela que pueda detenerla.

# AvoidObstacle

`AvoidObstacle` es una hoja de misión independiente del árbol de seguridad.
Cuando `Navigation/FrontObstacle` indica `Front obstacle critically close`, solicita
`BODY_VELOCITY` y desplaza lateralmente al robot submarino hasta que el diagnóstico
llega a `OK`. Si el frente ya está en `OK`, termina sin mover el robot. Requiere
que el perfil confirme el eje `sway`. Un diagnóstico ausente, obsoleto o inválido
produce un fallo y detiene la maniobra.

```xml
<AvoidObstacle robot_namespace="bluegros" side="right" lateral_speed="0.2"
               message="{avoid_message}"/>
```

`side` admite `left` y `right` (predeterminado). El robot se desliza sin ordenar
avance ni giro hasta que el diagnóstico indique que el frente está despejado.
Si la hoja se interrumpe o el diagnóstico deja de ser válido, publica velocidad
cero; la intención de control caduca en el arbitrador. `SafetyErrorAsk` no cambia:
si ha pausado la misión, el operador debe resolverla y reanudarla antes de que
la misión ejecute `AvoidObstacle`.

# OrbitPointAction

`OrbitPointAction` ejecuta una vuelta alrededor de un punto con un robot submarino.
Configura y activa `/<robot_namespace>/orbit_point_lifecycle_action_node`, envía la acción a
`/<robot_namespace>/actions/orbit_point` y cancela el objetivo si el árbol se detiene.
El servidor selecciona el modo de control, libera la intención y se desactiva al terminar.
Necesita un robot submarino con control de velocidad lateral y el servidor `OrbitPoint`
lanzado mediante `sura_actions`.

```xml
<OrbitPointAction robot_namespace="cirtesub" center_x="2.0" center_y="1.0"
                  center_z="-1.5" radius="2.0" message="{orbit_message}"/>
```

Para ejecutar la órbita editada en RViz, usa
`<OrbitPointAction robot_namespace="cirtesub" use_planned_orbit="true"/>`.
El puerto `timeout` es el límite de espera del BT (310 s por defecto); el tiempo
máximo del servidor se configura en `sura_actions/config/orbit_point.yaml`.

# Mission robot profiles

When `bt_runner` starts, it writes `tools/mission_generator/generated/mission_robot_profiles.json` for the
robots selected by `robot_namespace` or discovered from diagnostics. The JSON contains
robot name, sensor names, non-thruster actuator names, non-broadcaster controllers,
family and `available_axes`. Axes are derived from the body-force allocation matrix
and each thruster's calibrated force range. Axes below 10% of the strongest axis in
the same force/torque group, or below 1 N / 0.1 Nm, are omitted. Set the ROS parameter
`available_axis_relative_threshold` to change the relative cutoff.

Each profile also has `sensor_topics`, keyed by sensor name. Values are lists
because a sensor such as the DVL can publish several outputs. `bt_runner` reads
these from the active `ros2_control` parameters file selected in
`bringup_description.yaml` and uses `imu.raw_imu_topic` there when the IMU
broadcaster relies on a default name. An empty list means no output topic is
confirmed. The existing `sensors` list remains available to older consumers.

Camera names and image topics are configured in
`tools/mission_generator/robot_cameras.json`. The Mission Generator overlays those
lists onto the active robot profiles, so the configuration is stable even when
`bt_runner` regenerates its profile file. For example:

```json
"cameras": [
  {"name": "down camera", "topic": "/bluerov/image/down"}
]
```

Use the actual image topic published by the robot. The Mission Generator reads
this list when choosing a camera for `TakePhoto`. `bt_runner` also preserves
camera lists edited directly in the generated profile, but entries in the fixed
camera file take precedence. The `front_camera` and `right_camera` entries are
currently disabled in `bluerov_description/config/bringup_description.yaml`;
enable them there before requesting captures from those cameras.
The ZED image topic in the fixed file follows the older ZED ROS 2 wrapper
convention and is inferred from the point-cloud namespace used in this workspace.
Confirm it against `ros2 topic list` on the robot if the ZED wrapper version differs.

## Safety decision workflow

`SafetyErrorAsk` pauses the autonomous BT subtree and publishes a transient-local
JSON event on `/<robot_namespace>/sura_bt_runner/safety_ask`. The event contains the robot/diagnostic
source, diagnostic detail, mission XML path, configured robot profile path and
completed action checkpoint keys and a checkpointed tree snapshot.
`SafetyAskCoordinator` owns the ROS event, pause handshake and reload guards;
`bt_runner` only ticks the tree and asks the coordinator to validate a reload.
The safety subtree remains active while the autonomous mission waits.

Groot's existing Mission Assistant chat starts
`tools/mission_generator/safety_dialogue.py` when it receives the event. The
agent reads the active XML and robot profiles, extracts completed actions from
the checkpointed snapshot, and combines them with the diagnostic and conversation
history. It asks the operator for a solution tailored to the
remaining mission; the operator replies in the same chat. It can show a photo
from a discovered camera topic of that robot, request missing parameters, or confirm that the
mission should end. There are no separate safety action buttons. The chat's
**Borrar historial** button clears visible messages and both conversation memories;
a pending safety incident remains paused with its mission context intact.

After the operator confirms a supported continuation, the agent generates a
complete revised `AutonomousBranch`. Required inputs are checked before the
file is written. `bt_runner` refuses a safety reload if the XML is unchanged or
if any completed checkpoint has moved or changed. If the reload fails, the
agent restores the previous XML and leaves the mission paused. After a
successful reload, the agent calls `/<robot_namespace>/sura_bt_runner/resume_safety_ask`; an
explicitly confirmed termination calls `/<robot_namespace>/sura_bt_runner/abort_safety_ask`.
An interrupted action starts again after resume; completed checkpointed actions
are skipped. The checkpoint set is in memory and is lost when bt_runner restarts.

`src/sura_bt/scripts/safety_ask_bridge.py` handles only local ROS event, camera
and service operations. Without `--robot` it uses the runner that is running; with
several robots, `status`, `resume` and `abort` need `--robot <robot_namespace>`. The mission agent uses the existing Gemini configuration
in `tools/mission_generator/.env`; the XML, profiles, diagnostic and dialogue
are sent to the selected Gemini model. Camera images are displayed locally in
Groot and are not sent to the model. If Gemini, ROS or the camera is unavailable,
the mission remains paused and the chat shows the error.

Mission Assistant receives `/<robot_namespace>/sura_bt_runner/mission_status`, a transient-local
JSON snapshot with mission state and recent node transitions. It announces
mission starts, periodic progress, pauses, resumes and outcomes in the chat.
The blackboard uses one `mission_control` state: `idle`, `running`, `pause`,
`ask`, `complete`, or `failed`. `pause` suspends autonomous actions until the
safety condition clears; `ask` waits for an operator decision. Both action
failures and safety aborts use `failed`; the snapshot's `failure` or `safety`
field explains the cause. The JSON `state` field uses the same six values.
Routine action events stay out of the chat; progress and the final message
summarize meaningful movements in plain language.
When an action reports a reason for failure, `mission_status.message` and
`mission_status.event.message` provide one concise explanation naming the
failed step and its cause. The runner keeps the action's own detail in
`mission_status.failure.reason` and the most recent ROS error log produced by
that action in `mission_status.failure.terminal_error`. It does not publish a
separate action-failed chat event before the final failure. The chat can use
these fields to explain the outcome in one natural sentence instead of
repeating status updates. `TakePhoto` reports a missing camera topic, an image
timeout, or a file save error this way.
Critical safety diagnostics are published separately in `mission_status.safety`;
the chat identifies these as automatic safety stops rather than operator
cancellations.
Read-only questions about mission context, sensors and ROS topics use the same
chat without changing XML or resolving a pending safety decision. Topic samples
are bounded before display; an ambiguous sensor prompts a choice of output.
# Interlock automático por diagnóstico

`DiagnosticControllerInterlock` recibe `robot_namespace`, `diagnostic`, `reason` y
`controllers`. Debe ejecutarse tanto durante el fallo como durante la recuperación,
por ejemplo antes del `Fallback` de seguridad. Bloquea con ERROR, STALE o diagnóstico ausente por defecto
(`expected_state="ERROR_OR_STALE"`). Al recuperarse, libera
solo su `reason`. Envía una petición inicial, reafirma un bloqueo activo como máximo una vez
por segundo y envía la liberación al recuperarse; una petición fallida se
registra en el log y se reintenta en el siguiente tick.
La hoja devuelve FAILURE si el servicio falla. El runner ejecuta la gestión
interna de interlocks sin detener la evaluación del árbol de respuesta.

Esta hoja no consulta el estado de controladores. La reafirmación periódica
restablece el bloqueo si se reinicia el arbitrador.


## Prioridad de safety

El árbol visible tiene un `ReactiveFallback` ordenado por peligro y ramas
`SafetySequence`, con la condición y el comportamiento directamente como hijos.
`SafetySequence` es reactiva: revisa la condición en cada ciclo y, si falla una
acción, conserva la rama en RUNNING y reintenta el ciclo siguiente. No declara
éxito ni permite ejecutar un caso menos prioritario por haber fallado su respuesta.
Los errores de las acciones siguen apareciendo en sus estados y en el log.

La política de misión puede configurarse en `SafetyConfiguration`. En BlueBoat,
el `ReactiveFallback` contiene directamente las respuestas. `SafetyCriticalError`
marca la misión como fallida. En modo flota, `SafetyWarning` y `SafetyOk` devuelven
el estado de ese robot a `running` cuando desaparece el fallo crítico; en modo
individual mantienen el fallo de misión. Cada rama usa `ReactiveSequence`:
comprueba el fallo, desactiva los controladores
con `OncePerFault` y después entra en `ControllersInterlock`. El interlock
solo se activa al llegar a su hoja, permanece en RUNNING y se libera cuando
la rama se detiene por recuperación o por un fallo de mayor prioridad.
`OncePerFault` devuelve RUNNING tras un fallo de servicio y reintenta hasta
obtener SUCCESS; después no repite la desactivación hasta que el diagnóstico
vuelve a OK. Las ramas posteriores no se ejecutan mientras una anterior siga
activa.

`expected_state="ERROR|STALE"` permite ordenar cada caso por peligro real. Un diagnóstico
ausente se atiende con la misma rama STALE.
`SafetyOk` es la salida por defecto cuando todos los diagnósticos
configurados están en OK.

`SafetySequence` comprueba la condición y recorre las respuestas en cada ciclo
mientras persista el fallo. Las respuestas sin decorador se ejecutan en cada
ciclo. Para ejecutar una acción una vez por episodio, se coloca `OncePerFault`
sobre esa acción. En la rama de batería, `SurfaceAction` y `DeactivateSystem`
tienen cada una su propio decorador: si falla la desactivación, se reintenta
sin repetir la subida. Ambas se rearman después de que el diagnóstico vuelva
a `OK`.

En BlueROV, `Sensors/LeakSensors` activa el interlock interno `leak` para todos
los controladores conmutables. Se desactivan una vez por episodio y el árbitro
rechaza nuevas activaciones mientras exista ese bloqueo. La opción
`release_only_on_ok="true"` conserva el bloqueo ante STALE, ausencia de datos o
WARN después del error y lo libera al recibir OK, sin activar controladores.
El bloqueo protege las peticiones que pasan por el arbitrador; una llamada
directa al servicio de controller_manager no pasa por esa protección.

## Referencia breve de hojas de control y safety

| Nodo | Puertos necesarios | Puertos opcionales | Resultado |
| --- | --- | --- | --- |
| `ActivateControllers` | `robot_namespace`, `controllers` | Ninguno | Activa la pila solicitada; `SUCCESS` solo si responde el servicio. |
| `DeactivateControllers` | `robot_namespace`, `controllers` | `cooldown_sec`, `once`, `incident_diagnostic` | Desactiva los controladores elegidos o `all`; acepta que ya estén inactivos. |
| `DeactivateSystem` | `robot_namespace`, `system` | `cooldown_sec` | Desactiva un componente de hardware. |
| `SetControllerInterlock` | `robot_namespace`, `enabled`, `reason` | `controllers` (obligatorio al activar) | Cambia manualmente un bloqueo identificado por `reason`. |
| `ControllersInterlock` | `robot_namespace`, `reason`, `controllers` | Ninguno | Mantiene el bloqueo en RUNNING hasta que la rama se detiene. |
| `DiagnosticControllerInterlock` | `robot_namespace`, `diagnostic`, `reason`, `controllers` | `expected_state`, `release_only_on_ok` | Mantiene el bloqueo; `RUNNING` mientras está activo, `SUCCESS` tras liberarlo, `FAILURE` si falla el servicio. |
| `OncePerFault` (decorador) | `diagnostic` y una hoja hija | Ninguno | Reintenta en `RUNNING` hasta `SUCCESS` una vez por episodio; se rearma tras `OK`. |

Después de la petición de desactivación, `DeactivateControllers` consulta
`list_controllers` y devuelve SUCCESS solo si todos los controladores solicitados
aparecen en estado `inactive`. Los broadcasters no forman parte de
`controllers="all"` ni de esta comprobación. Si falta alguno o no puede
comprobar su estado, devuelve FAILURE.

`expected_state` en el interlock admite `ERROR`, `STALE`, `WARNING`
y `ERROR_OR_STALE` (predeterminado). Un diagnóstico ausente equivale a
`STALE`. Los interlocks activos se reafirman como máximo una vez por segundo.
`OncePerFault` debe colocarse bajo una condición: por sí solo no decide si
hay un fallo. `SafetySequence` y `SafetyMaintenance` son nodos de control
que coordinan estas hojas; no realizan llamadas a servicios.
