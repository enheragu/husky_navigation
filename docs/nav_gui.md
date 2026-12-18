# nav_gui: navigation web GUI ("Navegación")

One page, in Spanish, to follow and command the Husky's navigation stack from a laptop, tablet or phone over the robot's
WiFi (Husky5G): the map, one action card with the next step, tap-to-go (snapped to the driven paths), routes with
stops, buildings, entrances and marked points, STOP, relocalization, robot.launch modes and a debug panel. It is for
operation, not deep debugging (that stays rosbag + RViz). Port **5053** (`http://<robot>:5053/`; the cameras GUIs use
5051 / 5052, the web manager 5050). It shares the look and JS core of the cameras GUI (`multispectral_acquire_gui`):
Flask + Flask-SocketIO (`async_mode='threading'`), `theme.css` / `ui-core.js` / the Socket.IO 4.0.1 client copied from
it, dark theme by default, a demo back end without ROS and headless-Chrome smoke tests.

Status: tested on the PC with the demo back end (unit and smoke tests, both views at phone and desktop size, a touch
tablet sideways and upright) and against
the closed-loop simulation with the real stack. Not yet run on the robot.

## Safety design (read first)

The GUI is **not** a safety device: its WiFi link fluctuates. Missions continue when the browser disconnects, and the
page resynchronizes its whole state when it reconnects. The safety devices are the joystick and the hardware e-stop:

| control (DS4 via ds4drv, left hand) | effect | how it continues |
|---|---|---|
| **L2 held** (dead-man, `/joy_teleop/joy` axis 2 <= -0.5) | autonomy may move (gate `deadman_axis`) | |
| **R2 held** (second dead-man, gate `deadman_fast_axis`; robot.launch sets it) | the same, up to `max_speed`; L2 then drives at `slow_speed` at most, and with both held, slow | |
| L2 (or R2) released | the gate outputs zero at the next /joy message (no wait); the route is **HELD** (stays active, no stall or re-route) | press L2 again: it continues by itself |
| controller silent (off, battery, Bluetooth drop, ds4drv or joy_node dead) | no fresh /joy for 0.5 s = released | as above, once /joy is back and L2 is pressed |
| **L1 + left stick** (the Husky teleop enable + drive) | twist_mux gives the joystick priority 10 > autonomy 1; the route **PAUSES** | a **fresh** L2 press after the takeover ended (release L2, press it again), or «Reanudar»; keeping L2 held while releasing L1 does **not** restart it |
| **STOP** (big red button in the map's bottom-left corner, always on screen, in every browser, also without the control; `Esc` on a laptop with nothing open, see [Keyboard](#keyboard-phone-language); optional joystick STOP button) | the velocity gate latches: zero at once, the route **PAUSES**; the joystick still works (it is NOT twist_mux's `e_stop` lock, priority 255, which would lock the joystick too) | only «Reanudar» (GUI) or the optional joystick resume button held 1 s; L2 never releases it; new routes are refused while it is latched |
| «Pausa» (GUI) | the route pauses | «Reanudar» (or the joystick resume button) |
| hardware e-stop (mushroom, «seta») | motors off; the GUI shows it (`/status` e_stop: red «SETA» chip, card «Seta de emergencia pulsada») | turn the mushroom to release it |

Every resume after a pause or takeover continues from the nearest route point **ahead** of the progress (never back to
where it stopped). If the operator drove the robot more than 2 m off the route, a connector is
planned to that point and spliced in; when there is no way back, the route stays paused with that message. The
dead-man, STOP latch and arming live in the velocity gate, HELD / PAUSED and the rejoin in the route manager:
[nav_bringup.md](nav_bringup.md) (sections "Route manager" and "Velocity gate").

### Joystick mapping (measured, to verify on the robot)

`/joy_teleop/joy` in the 2026-11-30 bags (night and day shadow recordings, 1.6 h): frame `/dev/input/ps4`, **15
buttons, 6 axes**, the triggers' axes rest at +1.0. That is ds4drv's `xpad_wireless` emulation layout (Linux joydev
order):

| index | buttons | axes |
|---|---|---|
| 0 / 1 / 2 / 3 | ✕ / ○ / □ / △ | left stick X (angular) / left stick Y (linear, +1 forward) / **L2** (+1 released, -1 pressed) / right stick X |
| 4 / 5 | **L1** (teleop enable, held 87-91 % of the drives) / **R1** (turbo, 81 %) | right stick Y / **R2** |
| 6 / 7 / 8 | share / options / PS | |
| 9 / 10 | L3 / R3 | |
| 11 / 12 / 13 / 14 | d-pad left / right / up / down | |

Evidence: buttons 4 and 5 match the Husky teleop config (enable 4, turbo 5); axis 1 is at +1.0 for most of the drive
(stick fully forward); axes 2 and 5 rest at +1.0 (triggers); axis 2 was touched lightly (day min 0.38, night 0.0: never
beyond the -0.5 threshold), axis 5 never moved; the single press of button 13 in the night bag fits the d-pad. Design:
dead-man = L2 (`robot.launch` default `deadman_axis:=2`, `deadman_axis_threshold:=-0.5`: more than 3/4 of the travel),
so the whole safety control is on the left hand (L2 = go, L1 + stick = take over) and the right hand stays free for the
phone. Optional, off by default until verified: `stop_button:=14` (d-pad down latches STOP), `resume_button:=13` (d-pad
up held 1 s = release STOP / resume).

Verify on the robot (robot still): `rostopic echo /joy_teleop/joy` and press, one at a time, L2 (axes[2] goes from 1.0
to -1.0), R2 (axes[5]), L1 (buttons[4]), d-pad down / up (buttons[14] / [13]); if the layout differs, pass the indices
to robot.launch (`deadman_axis:=N` or `deadman_button:=N`). The GUI shows the trigger held live: in
the strip over the card, in both views («L2 · máx. 0.30»), and in «Detalles» («R2 pulsado (rápido)»).

**Message rate (fresh-message rule)**: with the state unchanged, the robot's joy_node republishes every **0.050 s**
(20 Hz autorepeat; median 0.045-0.050 s, max 0.060 s, no gap > 0.1 s in 180 000 messages); while things change,
messages come at ~200 Hz. The gate counts the dead-man as held only if the last message is fresh (arrival and header
stamp within `deadman_timeout_s` 0.5 s: 8x the measured worst gap) and shows it pressed. Releasing L2 is itself a
message: the stop comes within one control cycle (50 ms gate + the next joy message), not after 0.5 s; the timeout only
covers a silent or lost controller. The robot's joy_node autorepeat must stay on (20 Hz measured, set by
husky_control's teleop config; [husky_manager_integration.md](husky_manager_integration.md), «Joystick», asks to keep
`autorepeat_rate` explicit there).

**Known limit, to measure in the runbook test**: joy_node autorepeat republishes the *last* state of the input device.
If the controller vanishes but ds4drv keeps the virtual device and its last state (for example, the Bluetooth link not
yet declared dead), /joy keeps saying "L2 held" until ds4drv notices (it then removes the device or resets it to
neutral, and the stop comes 0.5 s or one message later). How long that takes on the robot (switch the controller off,
walk out of range) is measured in the runbook test with the wheels in the air before any armed run; if it exceeds
~1 s, shorten the Bluetooth link supervision timeout of the pad (husky_manager_integration.md, «Joystick»).

## The page

The page is built around **one action card** that always says what to do next, with one big button; everything else
is folded away. In a normal state the operator sees the status line, the map with its toolbar, STOP, «⚑ Incidencia»,
the strip with the speed, the card and the folded sections.

### Views: «Operación» and «Avanzado»

Two views, switched in the header on a desktop and at the foot of the side panel on a phone, remembered per browser
(`localStorage.navView`; default «Operación» on a phone or touch screen, «Avanzado» on a desktop):

- **«Operación»**: what the field operator needs: the status line, the map following the robot, STOP, «⚑ Incidencia»,
  the toolbar («📍 Ir a» / «🏠 Volver al lab» / «✚ Marcar» / search), the strip, the card and the sections «Rutas y
  puntos» (load, go) and «Robot» (relocalize). Routes use driven paths only and the configured speed.
- **«Avanzado»** adds the developer's tools: «Arranque» (robot.launch modes and «Parar todo»), arming and the control in
  «Robot», «Relocalización global», «Detalles», «Depuración», the analysis layers, saving routes, guide routes,
  «permitir caminos no recorridos» and the speed limit, «+ parada», the simulation tools, the map version in the
  subtitle and the footer.

Hidden controls are only hidden (CSS class `adv-only`): the server and its rules are the same in both views.

### Status line (header)

`● Localizado · EN SECO · 🔋 25.6 V`, always visible:

- localization: «Localizado», «Explorando» (outside the map, position still good), «Localización degradada», «Fuera del
  mapa» (outside and too uncertain: stopped), «Localización perdida», «Sin localización»;
- the velocity gate: «ARMADO» (red: the autonomy reaches the robot), «EN SECO» (disarmed, dry run on
  `/nav/cmd_vel_dryrun`), «SIN AUTONOMÍA» (no gate running);
- the Husky's battery in volts, not in % (see [Husky status](#husky-status)) and a red «SETA» chip while the hardware e-stop is
  pressed;
- the control chip: «Tienes el control», «Solo vista: X manda» or «Nadie tiene el control» (in «Operación» only when
  this browser is view-only, and on a phone or a touch screen in both views);
- the connection only when it is lost (red «Sin conexión» chip and a banner);
- stale data: the server emits a heartbeat `hb` every 1 s; 3 s without any message from the server (12 s before the
  first heartbeat arrives), or a dropped socket, turns the status chips and the card gray and shows «Sin datos · N s».

The subtitle shows «· mapa vXXXX» in «Avanzado». On a phone (and a touch tablet upright) the chips are compacted to one
line (title hidden), and the view switch and the theme go to the foot of the side panel; on a phone held sideways the
chips stay in the header without the logo and title.

### Strip over the card

`Velocidad 0.28 m/s (R2 · máx. 0.30) | Quedan 91 m (~5 min) | GNSS RTK fijo (± 2 cm) | Mapa Grabando (1.24 km)`, in both
views and in every state, so that whoever walks behind the robot needs to open nothing (`model.vitals()`, in each `live`
message; everything comes from topics the GUI already read):

| cell | content | source |
|---|---|---|
| «Velocidad» | real speed; below, the trigger held and the limit now | `/odometry/wheel_fixed`, `/nav/cmd_gate/state` (`limit`, `deadman`) |
| «Quedan» | meters left and time at the limit now: length / (max(limit, 0.3 m/s) x 0.85) | `/nav/route_manager/status` |
| «GNSS» | «RTK fijo», «RTK flotante», «Sin RTK», «Sin señal» and the declared error. NavSatFix gives RTK fixed and float the same status: below 0.1 m of sigma it is fixed, the limit that tells apart the 3112 RTK fixes of the 2026-12-16 outing | `/gnss/fix` |
| «Mapa» | whether the map session is being recorded, and its length (not the cameras: their state does not reach this GUI) | `/map_session_logger/status` |
| line below, only when something lowers the limit | «Máx. 0.30 m/s: persona u obstáculo a 1.1 m». Also: the slow trigger, something in front, a door, a narrow passage, ground never driven, localization degraded, «límite de la ruta» | gate `reason`; route manager `front_clearance_m`, `unexpected_obstacle_m`, `narrow`, `door`, `current_ground` |

The route manager does not say which of its rules sets the limit: the line names the one or two that apply, the most specific
first.

### Explanations and boxes

**Every control explains itself.** All the Spanish texts of the controls are in ONE table, `static/js/strings_es.js`
(`help` per control, `act` = label + help of the card's buttons, `off` = why something is not available, `ask` =
confirmations, `info` = the ⓘ texts). The explanation of a control is one or two short sentences (the tests refuse more than
160 characters), always in the same box and never in a native tooltip:

- **mouse**: after resting 0.6 s on the control (or on reaching it with Tab). The box appears beside the control, or beside
  the whole menu or panel it belongs to, inside the window and never over STOP; it goes when the pointer leaves, on a
  click, a key or a scroll, and when its control disappears;
- **finger**: a long press (550 ms; it does not act). It stays until its ✕ or the next tap outside it, which on the
  map only closes it;
- **ⓘ** (groups of the side panel): a longer text, which stays beside its button until it is closed or the button is
  scrolled out of view.

STOP is the exception: held down with a finger it is a STOP, not its explanation. A control that does not apply now is grayed
(`aria-disabled`) but still tappable: it says why instead of acting («Ya está así.», «El STOP está activo:
pulsa «Reanudar» antes de armar.», «Solo vista: … tiene el control»).

**«?»** opens the joystick help (what each trigger does, with the gate's speeds; L1 + stick; STOP; controller off) and the
keys. It is drawn over the map below the toolbar, never over STOP, «⚑ Incidencia» or the card. The same rule holds for
the «Capas» panel and the toolbar's menus (they scroll instead), and the line under the toolbar (what to tap now) and the
edit banner start below the toolbar however many rows it takes (`placeBoxes`); while a point is marked on a desktop, the
banner alone says the step.

**One rule closes whatever is open** (the «?» box, an ⓘ, a menu, «Capas»): its button again, its «✕», a click or tap anywhere else (which
still does what it does, except on the map, where it only closes) and `Esc`, which then is not a STOP (`nav.js`, `BOXES` and `closeBoxes`).

### Map and layers («Capas»)

Leaflet 1.9.4 (vendored). **Where the robot can go dominates**: the map version's confidence map (`web/conf/` tiles of
the navgrid the routes are planned on), from green (driven, and the same ground around it) through yellow (seen, never
driven: used only with «permitir caminos vistos pero no recorridos») to red (doubtful: not used); nothing where the robot
does not go. A map version without that layer shows its path graph instead (driven edges solid green, inferred ones
dotted amber). OSM ways are thin solid gray (steps thin magenta), context only, dimmed while picking. Texts say «zona
conocida» and «caminos no recorridos», never «grafo». In «Avanzado» on a desktop, hovering an edge shows a tooltip.

Always drawn, no checkbox: the limits of the campus (red line, `web/perimeter.geojson`, when the map has it), the robot arrow (color = localization) with its 2σ circle, the active route (blue, the done
part gray; a finished route stays grayed and dashed), the route preview (violet dashed), the live obstacles near
the robot (magenta: only obstacles the static map does not explain, the route manager's rule
`route_core.explained_by_static`) and the active route's marks: narrow stretches (amber dashed) and doors (cyan rings,
dashed for glass doors; tooltip) from the route GeoJSON's `narrow_m` / `doors`. In orange: the detour being driven
around an obstacle (solid; `detour_latlon`, up to where it rejoins the route) or a long re-route waiting for the
operator (dashed; `long_reroute.path_latlon`). In white: the controller's local plan. From zoom 20 on, the robot's body at
its real size. The map zooms in to level 24; the tiles end at level 19 (20 for the photo) and are enlarged from there.

**«Capas»** (one button, top right; preferences in `localStorage.navLayers3`):

- **«Fondo»**: ONE of «Mapa del robot» (the map version's tiles), «Foto aérea (PNOA)», «OSM» (online OSM tiles, only
  when the GUI runs with `osm_online`) or «Ninguno». With any background but «Ninguno», the offline OSM layer
  (`osm.geojson`: footways and buildings) is drawn on top.
- **«Por dónde puede ir»** (on by default): the confidence map described above. Turning it off only clears the drawing;
  destinations still snap to it and routes still follow it.
- **«Caminos supuestos desde el aire»** (when the map version has the layer `air`), in blue: paths of the whole campus known only
  from above (aerial photo, aerial LiDAR, OSM). Over the confirmed map it shows only where that one has no way; alone, all
  of them, to compare. Routes use them only when the route manager runs with `planner: air`, and with the permission for
  ground not driven.
- **«Puntos marcados»**: one toggle; in «Avanzado» also per-kind filters («Laboratorio», «Entradas», «Puertas»,
  «Obstáculos», «Otros puntos»).
- **«LiDAR (alrededor del robot)»** (off by default): what the live layer's near zone holds now within 5 m of the robot
  (`/nav/live_traversability/near`, [nav_bringup.md](nav_bringup.md#live-traversability-layer-live_traversability_node-live_layerpy)),
  as a 10 x 10 m image of 5 cm pixels, each coloured by the height of the lowest point there: below 0.3 m, 0.3-0.6,
  0.6-0.9, above 0.9 m (what the robot would meet first: a box under a table shows as the box), each point grown by a
  pixel with a dark rim (at the closest zoom a pixel is half a screen pixel: a single wall would fade into the map). It
  includes the low objects seen while approaching that the sensor no longer sees beside the robot. The server subscribes to the topic and
  sends the image (2 Hz, ~3 kB) only while some page shows the layer (Socket.IO `lidar` {on}).
- **«Análisis (Avanzado)»**, «Avanzado» only: «Transitabilidad», «Cobertura de OSM» (OSM walkable ways colored
  driven / inferred / not driven, from `driven_cover` / `graph_cover`), «Ocupación local (completa)» (the whole live
  grid), «Rastro recorrido» (on by default), «Cubierto / interior» (`products/cover.geojson`), «Entradas de OSM»,
  «Rutas guía» (on by default).
- **«Leyenda»**: lists exactly what is drawn (with the traversability classes when that layer is on).

**Drawing a route** («Ir a ▾ → ✏️ Dibujar la ruta»): paint a line on the map with the mouse or a finger, in one or more
strokes. The line (yellow) is a guide, not the route: the planner fits it to usable ground, keeps its order and goes
round what is in the way ([nav_bringup.md](nav_bringup.md#route-manager-route_manager_node-grid_routerpy-route_corepy-missionpy));
the route is the purple line, and the pieces of the drawing away from usable ground are drawn in red (the card says how
many metres). Each stroke continues from the end of the line (the yellow dot); a stroke begun more than 40 px (60 px with a
finger) away from it is joined to it by a straight dashed segment, which the card points out («Deshacer trazo» removes it).
While drawing, the map moves with two fingers or the right mouse button, and the wheel zooms. Card while drawing:
«ENVIAR RUTA», «Listo» (stop drawing, keep the route), «Deshacer trazo», «Borrar el dibujo» (and keep drawing); before
the first stroke, «Cancelar». After «Listo»: «Seguir dibujando», **«Editar como paradas»** and «Descartar ruta».
«Editar como paradas» turns the fitted route (not the raw strokes) into stops: its corners (Douglas-Peucker, 3 m; at most
15 stops, the tolerance grows) and its end. From there it is a route with stops like any other (drag, insert on the line,
remove, save); re-planned through them it moved at most 0.8-3.6 m from the fitted route on five test drawings of 52-357 m
(measured 2026-12-18). «Deshacer» goes back to the drawing. When the permission for ground not driven would help, the card
offers it. Leaving drawing: «Listo», «Cancelar» / «Descartar ruta», «Ir a» pressed again, or `Esc`.

**PNOA aerial photo**: IGN WMS `https://www.ign.es/wms-inspire/pnoa-ma`, layer `OI.OrthoimageCoverage`, CC BY 4.0,
attribution «PNOA cedido por © Instituto Geográfico Nacional de España». The GUI serves an offline cache
`<map_root>/cache/pnoa/<z>/<x>/<y>.jpg` + `meta.json` at `/basemap/pnoa/{z}/{x}/{y}.jpg`; without a cache the browser
asks the WMS itself (needs internet on the phone or laptop). Fetch or refresh it on a PC with internet (one request at
a time, at least 1.2 s apart, generic client name, resumable: existing tiles are skipped; `basemap.py`). It covers what the map
version has and the limits of the campus. When the map has `web/perimeter.geojson`, the page shows the photo only inside the
limits, and outside them the outlines of the cadastre (`web/parcels.geojson`):

```bash
python3 -m nav_gui.basemap fetch --map-root <map_root> [--version <version>] [--pad-m 60] [--zmin 16] [--zmax 20] [--rate-s 1.2]
```

The campus (map bounds + 60 m, z16-20) is 1268 tiles, 15.8 MB, ~30 min. `deploy/push_to_robot.sh --map` copies the whole
`<map_root>/cache/` to the robot, the PNOA cache included.

**Follow the robot**: «⌖ Seguir robot» (bottom right), on by default in «Operación» (zoom 18.5 on the first pose). A
pan, zoom, search or preview pauses it; it comes back after 8 s unless the operator is in the middle of a step
(picking, preview, point form, open popup). A new preview fits the whole route once.

### Action card

The card comes from the live state (`model.card()` on the server), unless the operator is in the middle of a step and
the state is not urgent. While the operator prepares something else during a route, a one-line strip keeps the route's
state and «Pausa» on screen. An urgent card that hides the operator's step says so («Tenías a medias: «X»…») and keeps
that step's way out («Descartar el punto» and, with a name, «Guardar el punto»; «Descartar la ruta preparada»; «Dejar de
dibujar»; «Dejar de elegir destino»); the step comes back when the urgent card goes. «Nuevo destino» pressed in an urgent
card (narrow place) lets the picking take the card while that card stays the same. «⚑ Incidencia» is never in a card (it is always on screen). A view-only browser also gets
«Tomar el control». Long texts are clamped to two lines on a phone (upright or sideways), with «Más…».

| state | card | main button (others) |
|---|---|---|
| STOP latched (urgent) | «STOP activado»: L2 does not release it | «Reanudar» (confirm) (Cancelar ruta) |
| e_stop lock (urgent) | «Bloqueo e_stop activo» | |
| hardware e-stop or lockout (`/status`), route running (urgent) | «Seta de emergencia pulsada» / «Bloqueo del controlador (lockout)»: motors unpowered, the route does not advance; turn the mushroom | «Pausa» (Cancelar ruta) |
| the same with no route (not urgent: routes can be prepared) | «Seta de emergencia pulsada» | |
| localization LOST / OUT_OF_MAP (urgent) | «Localización perdida» / «Fuera del mapa»: stopped, continues by itself when it is back | «Relocalizar» = map tool (Relocalización global, Cancelar ruta) |
| navigation not running (not urgent since 2026-12-18: a point can be marked meanwhile) | «Navegación no arrancada» | «Arrancar navegación» (confirm; only with mode control) |
| no localization data (urgent) | «Sin datos de localización» | (Relocalización global) |
| joystick in use (urgent) | «El mando tiene el control» | (Cancelar ruta) |
| dead-man released, route HELD (urgent) | «Mantén pulsado L2»; with two speeds «Mantén pulsado L2 o R2»: «L2 = despacio (0,3 m/s) · R2 = rápido (0,7 m/s)» with the gate's values | (Pausa, Cancelar ruta) |
| other gate hold | «Retenida: <reason>», for example «Retenida: capa de obstáculos sin datos» | (Cancelar ruta) |
| paused after a takeover, by «Pausa» or off the route | «Pausada: usaste el mando» / «Ruta en pausa» / «Robot fuera de la ruta» | «Reanudar» (confirm) (Cancelar ruta) |
| blocked or no progress | «Bloqueado a N m: busco otra ruta en N s» / «Sin avance: busco otra ruta en N s» (countdown to the re-route, mission `reroute_in_s`) | (Pausa, Cancelar ruta) |
| stuck or no alternative **< 5 m from the goal** (the route manager's `reroute_min_remaining_m`, code `near_goal`) | «A N m del destino: ¿terminar aquí?» | «Terminar aquí» (`/api/finish` = cancel, logged as finished there) («Aceptar rodeo (N m)» when one waits, Pausa, Cancelar ruta) |
| something on the destination itself, no re-route (code `goal_blocked`) | «Algo ocupa el destino (a N m)» | «Terminar aquí» (Pausa, Cancelar ruta) |
| blocked, no re-route left (`blocked_no_alternative: wait`) | «Sin alternativa: toma el mando o cancela» / «Sin alternativa: el único camino al destino está bloqueado» (code `dest_blocked`): pass it with the joystick and press L2 again, pick another destination, or cancel; continues by itself if it clears | (Nuevo destino, Pausa, Cancelar ruta) |
| blocked, the re-route found is much longer than what was left (> max(3 x remaining, remaining + 150 m); `no_alternative: long_reroute`) | «Rodeo muy largo (N m): ¿aceptar?» (urgent): the robot waits stopped, the re-route is drawn; accept it, pass with the joystick and press L2 again, or cancel; continues on the old route if it clears | «Aceptar rodeo» (Pausa, Cancelar ruta) |
| stopped before a narrow place (`no_alternative: narrow_place`, urgent) | «Paso estrecho de N m a N m: crúzalo con el mando», the words of the preview: pass it with the joystick and press L2 again | «Terminar aquí» < 5 m from the goal (Nuevo destino, Pausa, Cancelar ruta) |
| turning in place to the final heading | «Orientándose al rumbo final» | «Pausa» (Cancelar ruta) |
| parking at the end of the route / leaving the spot first (mission PARKING / LEAVING) | «Aparcando en «X»» / «Saliendo del aparcamiento de «X»»: turns in front of the gap and backs in slowly; the joystick ends it | «Pausa» (Cancelar ruta) |
| ended parked / not parked | «Ruta completada y aparcado» / «Ruta completada sin aparcar» + why («algo en medio de la maniobra», «localización poco precisa para el hueco» …): finish with the joystick | |
| narrow-passage mode (route manager `narrow`) | «Modo estrecho» (+ «: parado» / «: rodeando dentro del paso»): along the center of the gap, slowly, no detours out of it; side clearance as «holgura N m a cada lado» or «muy justo: el robot apenas cabe» | «Pausa» (Cancelar ruta) |
| narrow passage blocked (`block_narrow`) | «Modo estrecho: paso bloqueado a N m»: waits for it to clear, then another route; else the joystick or cancel | (Pausa, Cancelar ruta) |
| stopped before a door (DOOR_WAIT) | «Esperando la puerta «X»»: distance, automatic / manual / glass, seconds waited; glass: the LiDAR may not see it | (Puerta abierta: cruzar, Pausa, Cancelar ruta) |
| door not open after 30 s, or a glass door that is not automatic (urgent) | «La puerta «X» no se abre» / «Puerta «X»: confírmame que está abierta»: open it or check it and confirm (or release L2 and press it again) | «Puerta abierta: cruzar» (confirm) (Pausa, Cancelar ruta) |
| crossing a door (DOOR_CROSSING) | «Cruzando la puerta «X»»: slowly and straight, no detours | «Pausa» (Cancelar ruta) |
| waiting for localization | «Esperando localización para empezar» / «Parado: esperando localización» | (Pausa, Cancelar ruta) |
| following or detour | «En marcha» / «Rodeando un obstáculo»: progress bar; lines for dry run and the next door (and its width warning). Speed, limit, its reason and what is left: the strip | «Pausa» (Cancelar ruta) |
| armed and following but still for >= 3 s | «Parado: obstáculo delante» / «Parado: no avanza» (amber) | «Pausa» (Cancelar ruta) |
| following in dry run | the same + an «EN SECO» line | «Pausa» («Armar (pausa y sigue)», Cancelar ruta) |
| done | «Ruta completada» (+ «Rumbo final no aplicado: no hay sitio para girar en el sitio.» when the turn was skipped); stopped within 1.5 m of the end (code `goal_reached_near`): «Ruta completada (cerca del destino)» | |
| failed or refused | «Ruta fallida: <reason>» / «Ruta rechazada: <reason>», and plainly what to do | «Reintentar» (the same route re-planned from where the robot is, as a preview) (Nuevo destino) |
| canceled | «Ruta cancelada» | |
| idle | «Listo»: «Toca el mapa donde quieras ir (mejor sobre la zona verde) o busca un edificio.» (+ battery line) | |
| (operator) picking | «Toca el destino en el mapa» / «Ruta con paradas: toca las paradas en orden» | (Ruta con paradas or Deshacer, Cancelar) |
| (operator) drawing, before the first stroke / with a line | «Dibuja la ruta sobre el mapa» (how to move the map) / «Ruta dibujada» (as a preview) | (Cancelar) / «ENVIAR RUTA» (Listo, Deshacer trazo, Borrar el dibujo) |
| (operator) preview | «Ruta a X» / «Ruta con N paradas» / «Ruta guardada «X»»: «136 m · ~4 min con R2, ~9 min con L2 · todo por zona conocida» (one time with one speed; or «incluye N m por caminos no recorridos»); why this destination, adjusted points, «Hay una ruta en marcha: enviar esta la sustituye.», «Al llegar gira en el sitio hacia la flecha, si hay sitio.», doors and narrow stretches with their widths; the **stop list** (below) | armed: «ENVIAR RUTA»; disarmed: «ARMAR Y ENVIAR» (red, one confirmation) and «Enviar en seco» (Cambiar destino, + parada, Deshacer, Guardar, Descartar ruta) |
| (operator) a place chosen while a multi-stop route is being built | «¿Añadir «X» a la ruta o ir solo ahí?» | «Añadir como parada» («Ir solo aquí (sustituye la ruta)», Cancelar) |
| (operator) relocalizing | «Relocalizar: toca dónde está el robot» → «Ahora toca hacia dónde mira el robot» → «Posición y rumbo marcados» | «Enviar pose» (Sin rumbo, Cancelar) |
| (operator) marking or editing a point | «Nuevo: <kind>» / «Editar «X»»: name, kind, door type and glass, building, door width (+ warning) | «Guardar punto» (Borrar, Cancelar) |
| (operator, simulation only) putting the robot elsewhere | «Recolocar el robot (simulación): toca dónde ponerlo» → heading | «Recolocar» (Sin rumbo, Cancelar) |

In the simulation, «Avanzado» also offers «Recolocar robot aquí (simulación)» in the failed, no-alternative, blocked
and no-progress cards. With a critical battery (red), the idle card says «Batería crítica: carga el robot antes de
salir» and a running route «Batería crítica (V): vuelve al laboratorio.»; both cards then offer «Volver al lab». Speeds
below 0.03 m/s show 0.00.

### Destinations and routes

**Destinations never fail silently.** Every point (tap, stop, building entrance, marked point) is snapped by the
server to the usable ground with the planner's own rule (the router's `snap`: known ground only, or also the ground seen
but never driven with the option; connected to the driven ground). The map shows
the snapped point (colored circle on it, thin dashed connector from the tap, distance label from 3 m):

- up to `max_snap_m` (15 m, the route manager's own limit): silently;
- up to `snap_max_m` (100 m, launch arg): adjusted and flagged in the card («Parada 2: la marcaste a 61 m de la
  zona conocida; se ajusta al punto más cercano»), so the operator sends it or drags the marker;
- farther: refused, naming the point («… demasiado lejos. Ponla más cerca de la zona verde…»);
- outside the limits of the campus (the red line): refused, even next to known ground («… está fuera del límite de la
  universidad…»). The autonomy does not leave them; by joystick the robot can, and it has to come back in to plan again.

The robot is checked too («El robot está a 23 m de la zona conocida (máx. 15 m): acércalo con el mando (L1
+ stick) o relocalízalo si su posición en el mapa está mal.»), also when it is near but would have to cross ground the map
does not let it drive («… en medio hay suelo por donde el mapa no deja pasar…»). The route manager receives the snapped points; its own
errors also name the point (structured `routing.RouteError` code and point, mission feedback `code` / `error`). On a
desktop, hovering while picking previews the snapped point (`/api/snap`).

**Toolbar**:

- **«📍 Ir a»** = one destination (pressed again, it leaves picking or drawing); its «▾» menu: «📍 Un destino», «〰 Ruta
  con paradas» (each tap adds a numbered, draggable stop in order, the preview updates after each), «✏️ Dibujar la ruta»
  (above), «🏢 Edificio o punto…» (the search box, in the toolbar, with the cursor in it), «⭐ Ruta guardada ▸» (the saved
  routes open right there, under it, with their length; choosing one loads it as «Cargar» does; «No hay rutas guardadas
  todavía» when there are none; «Ver o borrar en «Rutas y puntos»…»). The menus scroll before they would cover STOP or
  «⚑ Incidencia».
- **Tap in idle = destination**: a tap on the map with nothing in progress starts a one-destination preview (not when
  it opens or closes a popup). A tap during a one-destination preview does not move it: «Cambiar destino» or drag the
  marker.
- **Search** («Ir a edificio…», «🔍»): OSM building names (accent-insensitive) and the marked points.
- **«🏠 Volver al lab»** («Lab» on a phone): plans to the marked point of kind `home` with «El último tramo es un pasillo
  estrecho: irá despacio y se parará si hay algo en medio.»; without one, a toast says so. In the kinematic simulation
  the narrow-passage mode drives the ~51 m corridor (0.21 m/s) but stops 3-5 m before the parking spot (the map's
  columns there are within the footprint + 8 cm) and cannot leave the parked pose (walls within ~1 cm): the last meters
  are for the joystick; see [nav_bringup.md](nav_bringup.md).
- **«✚ Marcar ▾»**: «🚪 Puerta», «⚠ Obstáculo», «📍 Punto» (see [Marked points](#marked-points-pois-stored-with-the-map)).

**Buildings** («Ir a este edificio» in a building's popup, or the search): the destination is the building's entrance
when there is one (a marked `entrada` of that building first, then an OSM entrance node, main first, emergency and exit
entrances skipped; the card says «Destino: entrada marcada «X»» / «Destino: entrada principal (OSM)» / «Destino:
entrada (OSM)»). Otherwise it is the nearest point of the known ground to the building outline: within 40 m «Destino:
junto al edificio (a N m).»; from 40 m to `snap_max_m` the title says «Lo más cerca posible: a N m de
X»; farther, the building is refused. The entrance itself is snapped like any point.

**Route editing**: the card lists the stops (number, label, «ajustada N m»; ↑ ↓ to reorder, drag on a desktop, ✕ to
remove; a tap selects one and shows it); right click or long press on a stop marker removes it; `Supr` removes the
selected (else the last) stop. Every edit is undoable: «Deshacer» or `Ctrl+Z` (50 steps: add, remove, move, reorder,
replace, clear). Choosing a marked point, a building or «Volver al lab» while a multi-stop route is being built asks
«¿Añadir «X» a la ruta o ir solo ahí?» (also undoable). When an option changes the route, the previous preview stays
drawn gray with a comparison line in the card.

**Final heading** (desktop only): a ↻ handle beside the destination; drag it to where the robot must face on arrival (✕
in the stop list removes it). It travels as `final_yaw_deg` in the route GeoJSON; at the goal the route manager turns in
place to it when the footprint swept by the turn is free in the live layer and the static map, else it skips it and
says so ([nav_bringup.md](nav_bringup.md), mission ALIGNING). Saved routes carry no final heading.

**Route options** («Rutas y puntos», «Avanzado»): «Permitir caminos no recorridos» (ground seen but never driven) and «Velocidad
máx.» («la configurada», 0.2, 0.3, 0.4, 0.5 m/s; sent as the goal's `max_speed`). «Operación» always sends driven paths only
and the configured speed.

**Saved routes** (`<routes_dir>/<name>.json`, format `nav_gui_route/1`): the stops (lat/lon, as snapped), the planned
line (lat/lon), the map version, length and `allow_inferred`. Loading re-plans the stops from where the robot is, on
any map version. It is then like any other plan: its stops are dragged, added («Editar paradas»: a tap on the map adds one at the
end, a tap on the drawn line puts it in between) and removed, and «Guardar» with the same name replaces the file. While a
route runs, «Cambiar la ruta» loads the stops that are left to edit them; the robot goes on with the old one until the new
one is sent. A file without stops falls back to its line, map-matched by the route manager. Edge ids are not
stored: they cannot hold partial edges (a stop inside an edge would read as a full traversal); older files with
`edge_ids` still load by their stops. Saving («Guardar» in the preview) is «Avanzado» only; the list in the folded
section offers «Cargar» and «🗑» in both views.

### Sending and arming

The gate's rule «never arm while a route is driven» holds. Disarmed, the preview's main button is «ARMAR Y ENVIAR» (one
confirmation explaining it) with «Enviar en seco» beside it. While a dry-run route runs, arming («Armar (pausa y
sigue)» in the card, or «Robot») takes one confirmation; then the server pauses the route, arms (retrying every 0.25 s
while the gate still sees the route driven, up to 4 s) and resumes it, all in one request (`/api/arm_and`); if arming
fails, the route goes on in dry run as it was. Sending asks for confirmation only for long routes (> 500 m) or routes
over ground not driven yet.

The server keeps the last route sent (request, the page's description of it, who and when; Socket.IO event `lastgo`),
so «Reintentar» works after a reload and in any browser.

### Control ownership

One browser has the control (send, pause / resume / cancel, arm, modes, relocalize, marked points, saved and guide
routes); the others are view-only (header chip «Solo vista: X manda»; their controls say why; they can still preview
and press **STOP**) until «Tomar el control» (header chip, card or «Robot»), which tells the previous one «X tomó el
control: ahora solo ves». A free lease is taken by the first command. The browser keeps a random token in
`localStorage` (header `X-Nav-Client`, Socket.IO auth), so reloads and reconnections keep the control. It is freed
after 10 min without activity (commands, or taps and keys, pinged every 30 s) or 60 s without any page of that browser
connected. REST calls without the header (scripts, tests) are not subject to it. It coordinates people; it is not
security (no authentication).

### Husky status

`/status` (husky_msgs/HuskyStatus at 1 Hz from husky_base, read as raw bytes: husky_msgs is not needed). Battery in the
header in volts, «🔋 25.6 V»: low (amber) when the MCU's charge estimate is < 30 % or the voltage < 24.0 V; critical (red,
blinking; see the card lines above) when < 20 % or < 23.2 V. Sources: Clearpath husky_base `husky_diagnostics.cpp`
(LOWPOWER_WARN 0.3, LOWPOWER_ERROR 0.2; its UNDERVOLT_WARN 19 V / ERROR 18 V are the MCU's protection, far too late for
the way back) and 24 V lead-acid resting-voltage tables (12.0 V per block ≈ 25-30 %, 11.6 V ≈ empty; under load it
sags a few tenths, so the limits are conservative). Measured on 2026-11-30: 27.1 V (100 %) at the start, 26.2 V after
30 min of driving, 25.2 V (61 %) at the end of the night outing. The percentage is not shown to the operator because it does
not measure the charge: it follows the voltage and is already 100 % at 26 V (2026-12-04: 213 Wh taken out of 480, and still
100 %), so the warnings may come late. «Detalles» gives it as not reliable, with the energy taken since the GUI started
(volts x the three currents). The hardware e-stop is a red «SETA» chip and a card.
«Detalles → Husky» lists battery, e-stop / lockout, driver and motor temperatures (warning 50 / 65 °C,
critical 60 / 80 °C, husky_base), currents and the faults (lockout, current limit = critical; timeout, ROS pause, no
battery = warning). Thresholds: `husky.py`.

### Folded sections

State remembered per browser (`localStorage.navSections`). Anything that matters now is in the card even when its
section is folded.

- **«Rutas y puntos»**: saved routes, and marked points with go / edit / delete; in «Avanzado» also the route options and
  the guide routes.
- **«Robot»**: «🎯 Relocalizar en el mapa»; in «Avanzado» also «Relocalización global», the simulation tools, arming («En seco o
  armado») and the control («Quién manda»); ⓘ per group.
- **«Detalles»** («Avanzado»): a table with the speeds (ordered, real, limit of the configured one), the map loaded and the
  localization (σ xy / yaw, map distance, registrations ok / failed, last lock with its score, last prior, a 60 s σ xy
  sparkline), chips for the trigger, the joystick and the gate («limitador: …», its reason taken from the route's state),
  every "why" reason, and «Husky».
- **«Arranque»** («Avanzado»): «Modo actual» and the modes «Grabar mapa» / «Localizar» / «Navegar», with «Parar todo» apart.
  Their confirmations warn when a route is running, and the section is always folded when the page loads.
- **«Depuración»** («Avanzado»): FAST-LIO, map session, host CPU, disks, traffic, «CPU por nodo», «Copiar
  diagnóstico», «Descargar» and the raw event log («Eventos», English ROS event lines).

### Guide routes

«Rutas guía (para conducir tú)» (called reference routes in the code and files): lines drawn to drive BY HAND with the
joystick, for example through paths not mapped yet while recording; the robot never follows them (they are never sent
to the planner). GeoJSON lines (lat/lon) in `<map_root>/annotations/reference_routes/*.geojson` (next to the marked
points, shared by all versions, at most 2 MB each; `deploy/push_to_robot.sh` copies new and newer files both ways) or
uploaded from the browser («Subir GeoJSON…»). Each can be shown or hidden (remembered per browser), zoomed to or
removed; drawn dashed with direction arrows every ~25 m and numbered legs (features with `kind: leg` when present, else
every line; Points as labeled dots). Managed in «Avanzado».

### Simulation tools

Only when the GUI runs with `sim:=true`: «Recolocar robot aquí (simulación)» («Robot», and in some cards, see above)
puts the simulated robot where you tap (then its heading) through the simulator's `/sim/command`
`{"teleport": [x, y, yaw]}` (`/api/sim/teleport`), so a tester recovers without restarting the simulation.

### Keyboard, phone, language

- **Keyboard** (desktop): `Esc` closes whatever is open over the page (the boxes above, a popup of the map), then leaves
  the step on the map (marking a point: discarded, asking first when it has unsaved changes, and «Cancelar» there keeps it
  and is no STOP; choosing a destination or stops, drawing: out, a route already previewed stays; relocalizing), then a
  text field; with nothing of that it is STOP, whatever has the focus. After closing something while a route runs, the page
  says «Pulsa Esc otra vez para el STOP». An explanation under the mouse does not count as open. `Ctrl+Z` = undo a route
  edit; `Supr` = remove the selected or last stop.
- **Mouse**: the left button drags the map (draws, while drawing); the right button always moves the map and opens no
  menu; it marks nothing (2026-12-18; points only from «✚ Marcar ▾»).
- **Phone** (<= 760 px) **and a touch tablet held upright** (up to 1100 px wide): map on top (at least 54 % of the
  height), the panel as a bottom sheet starting with the card (primary button visible without scrolling: on a phone it
  comes right under the card's title, before its lines, stops and other buttons; a point's form stays before
  «Guardar»), STOP in the map's corner (never over another control), 44 px touch targets, toasts at the top; the zoom
  buttons and the edit banner are hidden.
- **Touch screen held sideways** (tablet, or a phone wider than 760 px; 2026-12-18): the desktop layout, map left and
  the side panel with the card right (the card never covers the map; its main button right under its title, as on a
  phone), with every tap target of 44 px (zoom buttons included), the search box behind 🔍 so the toolbar keeps one
  row, the «Capas» panel below the toolbar's rows and the menus clear of STOP, «⚑ Incidencia», «Seguir robot», the
  scale and the map credits; map popups open clear of the toolbar (on any touch screen). A phone sideways also hides
  the logo and the zoom buttons, shows «Lab» and clamps long card texts behind «Más…». Chosen by CSS media queries on
  `(pointer: coarse)` (a finger as the main pointer) and the orientation, so a laptop with a mouse keeps the desktop
  layout, even with a touch screen.
  Measured in headless Chrome with touch emulation at 1180x820, 1024x768, 1366x1024, 1280x720, 960x540, 820x1180,
  768x1024 and 844x390; not yet on a real tablet.
- **Spanish only** for the operator: the card and the "why" list come from codes (`model.card()`, `explain()`, mission
  `code` / `stuck` / `error`, gate reasons); command results are worded in Spanish by `app.wording()`, with the stack's
  own (English) service message kept as `detail` (API log, «Depuración»).

### Marked points (POIs): stored with the map

Entrances, doors (for example automatic glass doors), the lab and anything else are marked from the GUI («✚ Marcar ▾»;
not with the right button or a long press on the map since 2026-12-18) and **remembered in the map for everyone**:
`<map_root>/annotations/pois.json` (`umh_map_builder/annotations.py`, format `umh_annotations/1`, atomic writes,
shared by all map versions; launch arg `annotations_dir`). Each point: stable `id` (`lab_arvc`, `p_<time>_<hex>`),
`name`, `kind`, `lat` / `lon`, `map_version`, `x` / `y` (that version's map frame), optional `yaw_deg`, **`anchors`** =
the nearest keyframe of each session of that version's trajectories (`<version>/trajectories/<session>.tum`, up to 3,
within 60 m: `session`, `stamp`, `dx` / `dy` in the keyframe's frame, `kf_yaw_deg`, `dist_m`), `building` {`osm_id`,
`name`}, `note`, `created` / `created_by` / `edited` / `edited_by` (UTC, client address), `deleted` (tombstone).

| `kind` | form label | effect |
|---|---|---|
| `entrada` | «Entrada» | a building's entrance: preferred destination for that building |
| `puerta` | «Puerta» | a door: the route manager stops ~1.2 m before it, waits for it to open and crosses slowly and perpendicular ([nav_bringup.md](nav_bringup.md)) |
| `obstaculo` | «Obstáculo» | drawn in red for everyone; the planner does not use it |
| `home` | «Laboratorio» | the lab's parking spot: where «Volver al lab» goes; with its heading (`yaw_deg`) the route manager parks there and leaves it by itself ([nav_bringup.md](nav_bringup.md), Parking) |
| `aparcamiento` | «Aparcamiento» | another parking spot (`yaw_deg` needed; marking it from the GUI is not there yet). Editing a parking spot from the form keeps its heading |
| `punto` | «Punto» | any other place |

**Doors**: `lat` / `lon` = the doorway center; `ends` [[lat, lon], [lat, lon]] = its two sides, `width_m`,
`heading_deg` = direction of the doorway line (ENU degrees, E = 0, N = 90; crossing = ±90°), `door` = `auto` (sliding /
automatic) | `manual`, `glass: true` for a glazed door (the LiDAR sees glass badly; drawn with a light-blue ring and a
dashed doorway). A door is two taps, one per side of the doorway: «Puerta: toca un lado del hueco (A)» → «Ahora toca el
otro lado del hueco (B)»; center, width and heading come from A and B (handles labeled A / B, draggable; «Rehacer
lados»; further taps on the map are ignored with a hint); the map zooms to at least 20; a door cannot be saved without
its two sides. A door narrower than the robot + 0.2 m (0.87 m; `~robot_width_m` 0.67) is flagged in the form, the
popup and the list («Puerta de 0.72 m: más estrecha que el robot (0.67 m) + 0.2 m. ¿Has marcado bien los lados? …»).

**On the map**: small SVG icons per kind (automatic door = sliding panels, manual door = hinged leaf, entrance = arrow
into a doorway, lab = house, point = pin, obstacle = red), name on hover. Marked points are shown at
every zoom; below zoom 19 those closer than 30 px are grouped in a dashed numbered box (tap: zoom in to its points). The
lab is never grouped. OSM entrances are shown from zoom 18. Popup buttons: «Ir aquí», «Editar»,
«Borrar» (in «Operación» «Borrar» only for obstacles); the list in the folded section offers «Ir», «Editar» and «🗑»
in both views.

**Editing** is an explicit mode: a banner over the map «✎ Editando: «X» · sin guardar — …» (or «✚ Nuevo: <kind>»)
with «Guardar» / «Cancelar», the saved position as a dashed orange ring, the edited marker pulsing. Leaving with
unsaved changes (another tool, another point, `Esc`) asks ««X» tiene cambios sin guardar. ¿Descartarlos? Aceptar: se
descartan. Cancelar: sigues editándolo.»; without changes, `Esc` cancels at once.

**Across map versions**: the GUI reads only the shared `<map_root>/annotations/pois.json` and places each point on its
own map version at display time: a point marked on another version is re-projected through its keyframe anchors
(`annotations.reproject`: follows rigid shifts and local deformation; lat/lon fallback when those sessions are not in
the version) and drawn with a dashed yellow outline («Marcado en el mapa vXXXX …» in «Avanzado»). Every map build
also writes a copy re-projected onto the new version ([umh_map_builder.md](umh_map_builder.md#annotations-marked-points)),
which the GUI does not read. The file is created with the lab: «Laboratorio ARVC» (`home`, the parking spot: both
2026-11-30 sessions start and end within 3-11 cm of lat 38.2761516, lon -0.6891473, heading ~13°),
editable and deletable.

**Robot and PC**: the robot GUI writes the robot's `<map_root>/annotations`; `deploy/push_to_robot.sh` (every push with
a map, or `--annotations` alone) merges the two copies by id, the newest `edited` winning (tombstones included; clocks
within minutes), with the last merge run on the robot (a point marked there meanwhile is kept) and the result copied
back to the PC master (`pois.json.bak` = the previous one). A map push never copies `annotations/`, so newer robot-side
points are never overwritten. Saving or deleting points, routes and guide routes emits the Socket.IO event `sync` and
every open page reloads that list.

### Debug log and diagnostics

Every `/api/*` command (POST / DELETE; not the state polls, the page or the tiles) is appended as one JSON line to
**`<log_dir>/nav_gui_api.jsonl`**: `t`, `ts`, `client`, `method`, `endpoint`, `body` (route GeoJSON reduced to its
size), `response` (`success`, `message`, `code`, `point`, `detail`, lengths, snapped points, robot check, notes; never
the geometry), `status`, `ms`. Rotated at 2 MB (`.1` to `.3`). Browser errors (`window.onerror`, unhandled rejections,
failed requests) are POSTed to `/api/client_log` and logged the same way (a line in the event log at most every 10 s).
`log_dir`: robot default `/home/administrator/nav_ws/logs` (launch arg `log_dir`), simulation `<out dir>`
(`sim_run.sh`), demo `--log-dir` (default `nav_gui_logs` next to the routes folder).

«Copiar diagnóstico» («Depuración») copies (or offers to download, for example on plain-http phones) the state
snapshot, recent events, the last 60 API log lines and the page's own state (card, preview, client errors) from
`/api/diagnostics`.

**«⚑ Incidencia»** (always on screen above STOP; any browser, no control needed): one tap saves at once and the toast offers «Añadir nota» for 10 s (`/api/incident_note` {id, note}). The same
snapshot goes to `<log_dir>/incident_<YYYYmmdd_HHMMSS>.json`, then to the black box ([nav_blackbox.md](nav_blackbox.md)):
with a note, a std_msgs/String on `/blackbox/mark` (a manual incident whose summary carries the note; param
`~incident_mark_topic`); without one (or with nobody listening), its service `/blackbox/save_incident`
(std_srvs/Trigger; param `~incident_service`). When neither is there it is still a success (`code: partial`,
«Incidencia guardada (estado de la GUI; el grabador de datos del robot no está arrancado)»), with the GUI file saved.

## Architecture

```
browser ── HTTP: page, /static (vendored JS/CSS, 1 h cache), /map/<version>/... (products/web: tiles, GeoJSON gzipped;
   │             immutable per version build), /basemap/pnoa/..., /api/* (REST, JSON {success, message (Spanish), [code], ...})
   └─ Socket.IO (threading; websocket or long polling; ping 5 s / timeout 5 s; emitted only while a browser is connected)
nav_gui_node (rospy) = app.py (Flask app, Emitter, command wording, API log, control checks, arm orchestration) +
   ros_backend.py (topics, services, action, TF, the route manager's planner) + model.py (state, "why", card, payloads) +
   goals.py (destinations snapped to the usable ground) + pois.py (marked points, umh_map_builder.annotations) + control.py
   (control ownership) + husky.py (/status) + refroutes.py (guide routes) + apilog.py + livemap.py (occupancy PNG)
   + routes_store.py + modes.py (robot.launch) + health.py (CPU, disks) + basemap.py (PNOA cache)
```

| file (`nav_gui/`) | |
|---|---|
| `nodes/nav_gui_node` | entry point: ROS back end, or `--dummy` (demo without ROS); uses the system Flask, else the overlay's `pydeps_gui` ([deployment.md](deployment.md)) |
| `src/nav_gui/app.py` | Flask + Socket.IO app, map files, REST, Spanish wording of the command results, API log hooks, `Emitter` (diffing, rates, traffic counter) |
| `src/nav_gui/model.py` | `NavModel` (inputs -> payloads), `explain()` (the why list), `card()` (the action card of the live state), `vitals()` (the strip over it), trail, event log, `clean()` (JSON-safe) |
| `src/nav_gui/goals.py` | `Destinations`: points snapped with the planner's own rule (`grid_router.load_router(...).snap`), campus limits, adjusted / refused / robot checks, Spanish notes |
| `src/nav_gui/pois.py` | marked points on `<map_root>/annotations/pois.json` (anchors, re-projection, lab seeds, tombstones, door type / glass / width check) |
| `src/nav_gui/control.py` | `ControlLease`: which browser has the control (token, take / release / activity, timeout and grace) |
| `src/nav_gui/husky.py` | husky_msgs/HuskyStatus parse / serialize (no husky_msgs needed), levels and thresholds, `HuskyStatusMsg` (minimal genpy class for the simulator) |
| `src/nav_gui/refroutes.py` | guide routes `<annotations>/reference_routes/*.geojson` (validate, list, legs / length, save, remove) |
| `src/nav_gui/apilog.py` | the API debug log (JSON lines, rotation, recent lines for diagnostics) |
| `src/nav_gui/livemap.py` | live grid (odom) -> north-up map window PNG (`~occ_window_m` 24), unexpected obstacles = `route_core.explained_by_static` (the route manager's rule) |
| `src/nav_gui/routes_store.py` | saved routes (JSON files: stops + line) and their request (stops re-planned from the robot) |
| `src/nav_gui/basemap.py` | PNOA aerial photo: tile maths, the offline cache `<map_root>/cache/pnoa/` (fetch CLI), what the page is told |
| `src/nav_gui/modes.py` | robot.launch start / stop: `process` (no sudo), `systemd` (proposal), `none` |
| `src/nav_gui/health.py` | CPU per ROS node (also used by `lidar_localization/tools/cpu_monitor.py`), disks |
| `src/nav_gui/ros_backend.py`, `dummy_backend.py` | back ends (the demo scripts takeovers, the trigger held, localization, GNSS, navigation off, robot position) |
| `templates/index.html`, `static/js/nav.js`, `static/css/nav.css` | the page (ES5, no build step) |
| `static/js/strings_es.js` | **every Spanish text of the controls** (help, labels, why unavailable, confirmations, ⓘ): review and edit them here |
| `static/css/theme.css`, `static/js/ui-core.js`, `static/js/socket.io.min.js`, `static/arvc_logo.png` | copies from `multispectral_acquire_gui` (husky_backport f3c9650; keep in sync by hand; not edited here) |
| `static/vendor/leaflet-1.9.4/` | Leaflet 1.9.4 (BSD-2-Clause, `LICENSE`; leaflet.js sha256 db49d009…, unpkg) |
| `launch/nav_gui.launch` | robot launch (arguments in [Run it](#run-it)) |
| `test/test_core.py` | unit tests (model and cards, destinations, marked points, doors, API log, livemap, routes, guide routes, modes, health, Husky status, control lease) |
| `test/smoke_test_gui.py`, `test/headless_chrome.py` | smoke tests (demo in-process with real-use browser checks; simulation); headless Chrome driver copied from the cameras GUI (local change: start-up wait, no leaked Chrome) |

**Map files**: the GUI serves one map version's `<version>/products/web/` (built by `umh_map_build.py products`, or
alone with `products --web-only`; contents in [traversability_and_paths.md](traversability_and_paths.md), outputs
table): XYZ tiles z16-19 (palette PNG, unknown transparent; zooming out keeps the highest-priority class in each pixel
so obstacles survive), `path_graph.geojson`, `osm.geojson` (buildings with their goal on the nearest known ground,
footways with how much of them the robot knows, `entrance` nodes with the building whose outline is within 3 m) and
`meta.json`. Tiles are served as immutable, GeoJSON gzipped from memory, `meta.json` uncached, and a missing tile as an
empty PNG. A version without `products/web` shows a warning and no background. OSM is display and goal picking only:
routes always come from the confidence map (`products/navgrid`), or from the path graph in a version without it.

**Map version**: the GUI shows ONE map version (launch arg `map_version`, default `LATEST`; subtitle and «Detalles» in
«Avanzado»). To use another, restart the GUI with `map_version:=<version>` (and the navigation
with the same version). A mismatch with the route manager's version is reported in the event log («El gestor de rutas
usa el mapa X (GUI: Y)»). No switching at run time.

**ROS interfaces used** (all exist in the stack; the GUI never publishes velocities or `/e_stop`):

| | |
|---|---|
| subscribed | `/localization/status`, `/localization/pose` (σ; also the pose when there is no TF), `/localization/events`, TF `map -> base_link` (4 Hz polling) and `map -> <grid frame>`, `/gnss/fix` (its quality; the pose in `mode:=record`), `/nav/route_manager/status` (with `code`, `error`, `stuck`), `route_geojson`, `events`, `/nav/cmd_gate/state`, `/nav/live_traversability/grid`, `/nav/live_traversability/near` (only while a page shows «LiDAR»; param `~near_topic`), `/joy_teleop/joy`, `/joy_teleop/cmd_vel`, `/odometry/wheel_fixed`, `/odometry/fastlio` (FAST-LIO rate), `/map_session_logger/status`, `/status` (husky_msgs/HuskyStatus, subscribed as `rospy.AnyMsg` and parsed by `husky.py`; param `~husky_status_topic`); param `/nav/route_manager/routing` (the same snapping and usability rules) |
| services / action | `/nav/route_manager/plan_route`, `door_confirm`, `accept_reroute`, `pause`, `resume`, `follow_route` (action; an immediate refusal is reported back; cancel = an empty GoalID on its cancel topic, which also cancels a goal of an earlier GUI; a final heading goes as the route GeoJSON's `final_yaw_deg`, the speed option as the goal's `max_speed`); `/nav/cmd_gate/set_stop`, `set_armed` (SetBool); `/localization/relocalize`; `/blackbox/save_incident` (when running) |
| published | `/initialpose` (relocalization prior, σ 3 m / 20°: params `~prior_sigma_m`, `~prior_sigma_yaw_deg`), `/blackbox/mark` (incident with a note); simulation only (`sim:=true`): `/sim/command` `{"teleport": ...}` |

**REST** (`/api/...`; JSON in and out). Commands that need the control answer `code: not_owner` to a browser that only
watches («Solo vista: X tiene el control. Pulsa «Tomar el control» para mandar (el STOP funciona siempre).»); `stop`
never does.

| endpoint | method, body | needs the control |
|---|---|---|
| `state` | GET: full snapshot | |
| `snap` | POST {lat, lon} or {points}, allow_inferred, hover | |
| `plan` | POST: preview (same body as `go`) | |
| `go` | POST {waypoints: [[lat, lon]...] (+ labels, kinds) or route_geojson or edge_ids + map_version, allow_inferred, max_speed, final_yaw_deg}: snapped and checked first; the answer has `points`, `robot`, `notes`, `request` = what is sent | yes |
| `pause`, `cancel` | POST | yes |
| `resume`, `release` | POST: releases a latched STOP, else resumes a paused route («Reanudar») | yes |
| `finish` | POST: «Terminar aquí» = cancel, logged as finished there | yes |
| `stop` | POST: latch STOP | never |
| `arm` | POST {armed} | yes |
| `arm_and` | POST {then: resume \| go \| none, request}: pause, arm, resume or send, in one request | yes |
| `relocalize` | POST {lat, lon, yaw_deg} or {} (global) | yes |
| `mode` | GET; POST {mode} or {action: stop} | yes (POST) |
| `routes`, `routes/<name>` | GET list / one with its request; POST save; DELETE | yes (POST, DELETE) |
| `pois`, `pois/<id>` | GET as placed on this version; POST save or edit by id; DELETE = tombstone | yes (POST, DELETE) |
| `refroutes`, `refroutes/<name>` | GET list / one; POST {name, geojson}; DELETE | yes (POST, DELETE) |
| `door_confirm` | POST: the door the robot waits for is open | yes |
| `accept_reroute` | POST: take the long re-route the route waits for | yes |
| `sim/teleport` | POST {lat, lon, yaw_deg}; simulation only | yes |
| `incident` | POST {note, card}: «⚑ Incidencia» | |
| `incident_note` | POST {id, note} | |
| `control` | GET state; POST {action: take \| release \| ping} | |
| `diagnostics` | GET | |
| `client_log` | POST: browser errors | |

**Socket.IO events** (server to browser; an emitter loop at 4 Hz sends only changes, only while a browser is
connected): `full` (on every (re)connection), `live` (with the card; at most 2 Hz while something changes, keepalive
5 s), `route`, `trail`, `event`, `occ` (1 Hz), `health` (every 5 s), `mode` (on change), `control` and `control_lost`,
`hb` (1 s heartbeat for the page's stale watchdog), `lastgo` (the last route sent, for «Reintentar» in any browser),
`sync` {what: pois \| routes \| refs} (reload that list), `lidar` (2 Hz, only to the pages that sent `lidar`
{on: true}: the «LiDAR» layer, `livemap.lidar_payload`).

**Modes and arming.** On the robot (`nav_gui.service`, `mode_control:=systemd`) the GUI uses the services of the web
manager: «Localizar» = `slam`, «Navegar» = `slam` + `autonomy`, «Parar todo» stops both; going back from «Navegar» to
«Localizar» stops only the autonomy, so the robot stays localized. «Grabar mapa» is not offered: the SLAM always records
its map session. It needs husky_manager's sudo rules. Started by hand, the GUI runs `robot.launch` itself
(`mode_control:=process`, the default; no sudo: its own child in a new session, log `<mode_log_dir>/robot_launch_<mode>_<time>.log`; stop = SIGINT to its process group so
the map session closes cleanly, then SIGTERM / SIGKILL after 25 s). A robot.launch started in a terminal is detected
(from /proc) and shown, and can be stopped if it runs as the same user. `none` disables mode control. In every case
the autonomy gets `allow_arm:=true` (the unit, or the launch arg `nav_args`) but never `armed:=true`: it starts disarmed (dry run,
`/nav/cmd_vel_dryrun`), and «Armar» switches the gate's output at run time, refused unless a dead-man is configured,
the STOP is released and no route is being driven.

## Run it

**Robot**: `nav_gui.service` starts it at boot; `http://<robot>:5053/` (Husky5G or the lab network), or the «Navigation
GUI» button of the web manager. By hand, with the service stopped:

```bash
husky_nav_setup && roslaunch nav_gui nav_gui.launch
```

| launch arg | default | |
|---|---|---|
| `flask_host`, `flask_port` | `::`, 5053 | dual stack (IPv4 + IPv6) |
| `map_root`, `map_version` | `/home/administrator/maps/umh`, `LATEST` | the map shown and snapped to |
| `routes_dir` | `/home/administrator/nav_routes` | saved routes |
| `annotations_dir` | `""` = `<map_root>/annotations` | marked points and guide routes |
| `log_dir` | `/home/administrator/nav_ws/logs` | API log, incidents |
| `snap_max_m` | 100.0 | farthest adjusted destination |
| `mode_control` | `process` | `process` \| `systemd` \| `none` |
| `mode_log_dir` | `/home/administrator/nav_ws/logs` | robot.launch logs (`process`) |
| `nav_args` | `allow_arm:=true` | extra robot.launch args for `mode:=nav` |
| `osm_online` | `true` | offer the online OSM background |
| `deadman_label` / `deadman_fast_label` | `L2` / `R2` | the names of the dead-men in the texts (the second one only when the gate has it) |
| `sim` | `false` | simulation tools |

The node respawns and runs with `OMP_NUM_THREADS=1`. It needs nothing else running (it shows what is there and can
start the SLAM and the autonomy). By hand, start it in a `tmux` or `screen` (it must outlive the ssh session); a
robot.launch it starts is in its own session and survives a GUI restart.

**Network access.** The GUI listens dual-stack, so besides the WiFi or LAN IP it is reachable over the Husarnet VPN by
host name (IPv6 only, names in `/etc/hosts`). On a host without IPv6 (the Husky boots with `ipv6.disable=1`) it
listens on IPv4 only (`0.0.0.0`) and logs a warning. No authentication (same as the cameras GUI): only expose it on
private networks.

**PC, closed-loop simulation with the real stack** (RoboStack env + the catkin workspace; private master, not 11311):

```bash
NAV_GUI_PORT=5153 [ROS_PORT=11451] [MAP_ROOT=<map_root>] [MAP_VERSION=<version>] \
  nav_bringup/tools/sim_run.sh interactive <out dir>                                       # http://localhost:5153/
# NAV_GUI_PORT also starts the GUI (mode_control:=none sim:=true osm_online:=false, routes in <out dir>/routes);
# MAP_ROOT defaults to $NAV_MAP_ROOT
# disarmed + allow_arm + dead-man L2 (held by the simulator); arm in the GUI, tap a goal, «ENVIAR RUTA»
# API log: <out dir>/nav_gui_api.jsonl; marked points: <map_root>/annotations (ANNOTATIONS_DIR=<dir> for a scratch copy)
# simulated events: rostopic pub -1 /sim/command std_msgs/String '{data: "{\"person\": [40.4, -31.2]}"}'
#   {"loc": "LOST", "duration": 10} | {"deadman": false} | {"joystick": 3.0} | {"clear_people": true}
kill $(cat <out dir>/sim_run.pid)                                                          # stop (SIGTERM)
```

**PC, a recorded run (real localization display)**: a shadow-run bag (`shadow_out.bag` from `nav_bringup`'s
`tools/shadow_eval.sh`: localization, route manager, gate, live grid, joystick; no /tf, so the pose comes from
`/localization/pose` and the occupancy layer stays empty):

```bash
roscore -p 11461 &  export ROS_MASTER_URI=http://localhost:11461; rosparam set use_sim_time true
roslaunch nav_gui nav_gui.launch flask_port:=5163 mode_control:=none map_root:=<map_root> \
  map_version:=<version> routes_dir:=<scratch>/routes log_dir:=<scratch> annotations_dir:=<scratch>/annotations &
rosbag play --clock -r 2 <shadow_out.bag>
```

**Demo without ROS** (any Python with Flask, numpy, scipy, Pillow, yaml; `PYTHONPATH` = the repo's `nav_gui/src
nav_bringup/src umh_map_builder/src map_session_logger/src`):

```bash
python3 nav_gui/nodes/nav_gui_node --dummy --map-root <map_root> [--map-version LATEST] [--host ::] [--port 5153] \
  --routes <scratch>/routes --annotations <scratch>/annotations --log-dir <scratch>
```

`NAV_GUI_MAP_ROOT` and `NAV_GUI_ROUTES` set the defaults of `--map-root` and `--routes`.

**Tests** (the Chrome tests need `TMPDIR` short and on a local disk, for example `TMPDIR=/tmp/t`: Chrome's profile and
socket paths go there):

```bash
python -m unittest discover -s nav_gui/test -p 'test_*.py'        # 40 unit tests (py3.8 and py3.12)
python nav_gui/test/smoke_test_gui.py Demo                          # 24 smoke tests, demo back end + real use in Chrome
NAV_GUI_SIM=http://127.0.0.1:5153 GUI_SMOKE_SHOTS=<dir> python nav_gui/test/smoke_test_gui.py Sim   # 10, against sim_run.sh
python -m unittest discover -s umh_map_builder/test -p 'test_annotations.py'     # marked points (annotations)
```

The demo smoke tests drive both views at phone and desktop size, and a touch tablet sideways and upright: help texts present for every visible control in
several states, layers, door A-B marking, obstacle, «⚑ Incidencia» + note, «Volver al lab», «Terminar aquí», the stale
watchdog, sync between browsers, route editing, arming, control, Husky status, point edit mode, guide routes, failed
route, narrow passages and doors, and STOP never overlapping another control (bounding boxes).

## Measurements

Closed-loop simulation on a PC:

- **Traffic of one browser while driving**: 5.9 kB/s (the `live` event with the card and the Husky's status, ~1.5 kB at
  up to 2 Hz while something changes; `occ` PNG 120 x 120 palette, ~0.17 kB at 1 Hz in the simulation, estimated
  2-5 kB with a real live layer; `trail`, `health`); less with the robot still (`live` only on changes, keepalive 5 s).
  The «LiDAR» layer adds ~6-7 kB/s while shown (2.9-3.6 kB per image on the near zones of the lab bags of
  2026-12-16, 20 000-37 000 points; 8 ms of CPU per image).
  Several browsers each get the same broadcast. Target < 50 kB/s: met by ~8x.
- **One-time per browser**: page + JS/CSS ~0.4 MB (logo 125 kB, Leaflet 150 kB, cached 1 h), the map tiles of the
  viewed zooms (~1.1 MB for the whole campus, cached for good), the graph and OSM GeoJSON (sent gzipped, tens of kB).
- **CPU of the GUI back end**: 0.026 cores with no browser, 0.038 with one; RSS 119-130 MB (the path graph for
  snapping, the keyframes for the anchors, the static-map mask for the unexpected-obstacle rule). Robot estimate x1.5-2.

## Open issues

- **Not run on the robot**: WiFi behavior (the Socket.IO client falls back to long polling if websockets fail), the
  phone in sunlight, the real joystick layout (verify above), the dead-man stop latency when the controller is
  switched off or out of range (runbook test), long press, ⓘ and the bottom sheet on real phones (iOS Safari:
  `100dvh`; only headless Chrome so far), two operators with the control lease over the
  robot's WiFi.
- **To verify on the robot**: the HuskyStatus fields and thresholds (battery under load, the e-stop flag and the 5.7 V
  driver voltage with the mushroom pressed), the final turn in place with the real TEB (`TebAlign`; validated only in
  the kinematic simulation: 160° → 92° for a 90° target).
- **Narrow-passage mode and doors** are validated only in the kinematic simulation; how close to the parking spot
  «Volver al lab» gets waits for a robot test. A glass door that is not automatic always needs the operator («Puerta
  abierta: cruzar» or a fresh L2 press).
- **Tablet and phone with a finger** (2026-12-18): their layouts are measured only in headless Chrome with touch
  emulation, not on a real tablet; a phone sideways (390 px tall) leaves a short map, the menus scroll there.
- **Esc** is STOP with nothing open and no step under way on the map; otherwise it closes or leaves that first (2026-12-17:
  a «?» box closed with Esc latched a STOP, and after ticking a box or using a list Esc did nothing at all; 2026-12-18: Esc
  while marking a point latched a STOP and left the point there).
- **Camera thumbnail** not available: the cameras GUI (`multispectral_acquire_gui`) only exposes continuous MJPEG
  streams (`/stream/<name>`, up to 800x600 at the camera rate), no single-frame snapshot endpoint; a
  `/snapshot/<name>` (last JPEG) there would make a cheap thumbnail possible.
- **Keep-out zones** (polygons drawn in the GUI, enforced by the planner and the global costmap) are not implemented.
- **Marked points across machines**: merging robot and PC copies relies on the clocks (newest edit wins).
- **OSM entrances**: only 8 `entrance` nodes in the campus (all `yes`, 5 matched to Altabix / La Galia); most buildings
  fall back to the nearest driven path point: mark the real entrances in the GUI. Refresh OSM with
  `tools/osm_overpass.py --refresh` and `products --web-only`.
- **Occupancy layer bandwidth with the real live layer**: measured in the simulation (simple discs); with vegetation
  edges the PNG is larger (estimate 2-5 kB at 1 Hz), still far below the budget; measure on the robot.
- **No authentication** (as the cameras GUI): anyone on the robot's network can send routes, arm or mark points (the
  control lease only coordinates browsers; a script without the header is not subject to it). The dead-man keeps a
  person in the loop for motion; restrict the network if needed.
- **Mode control `process`**: robot.launch started by the GUI runs as the GUI's user; under the proposed
  `nav_gui.service`, `KillMode=process` keeps it alive across GUI restarts (otherwise systemd would kill it).
