/**
 * Navigation GUI front end ("Navegación"). Leaflet map with the map version's web products (UMH tiles, path graph,
 * offline OSM, entrances), the live robot state from Socket.IO (live / route / trail / occ / health / event / mode; a
 * full snapshot on every (re)connection) and the commands as REST calls (/api/...). docs/nav_gui.md.
 *
 * One action card always says what to do next: the live state's card (model.card() on the server: STOP, localization,
 * dead-man, joystick, route progress ...) or, unless that one is urgent, the operator's own step (picking a
 * destination, the route preview, relocalizing, marking a point). Destinations are snapped to the path graph by the
 * server (/api/plan, /api/snap: the route planner's own rule); the page only draws what it answers.
 *
 * v3 (2026-12-02): every control explains itself from one Spanish strings table (strings_es.js: tooltip on a desktop,
 * long press / ⓘ on a phone; an unavailable control says why when tapped); route edits are undoable (Ctrl+Z) and the
 * stops are listed in the card (reorder, remove); a place chosen while a multi-stop route is being built asks «Añadir
 * como parada» / «Ir solo aquí»; «Armar y enviar» (and arming with a dry-run route running: pause → arm → resume, one
 * confirmation, server side /api/arm_and); a final heading handle on the destination; marked points by kind (layers,
 * zoom-dependent, grouped when zoomed out, SVG icons, doors automatic / manual / glass with a width check); the
 * Husky's battery / e-stop; one browser has the control (X-Nav-Client token in localStorage), STOP always works.
 *
 * v4 (2026-12-03, UX review): two views, remembered per browser — «Operación» (driving and watching; the default on a
 * phone / touch screen) and «Avanzado» (developer: analysis layers, modes, details, debugging, route and point
 * management); one «Capas» control (ONE background: robot map / PNOA aerial photo / OSM / none; «Caminos del robot»;
 * «Puntos»; analysis layers only in Avanzado; a legend of what is on the map); essentials always drawn (robot, routes,
 * obstacles near the robot); a tap in idle chooses the destination and a single-destination preview leaves the
 * picking mode («Cambiar destino»); «Volver al lab», «Marcar» (a door by two taps A / B, an obstacle, a point), «Seguir
 * robot» (on by default in Operación, back after 8 s) and «⚑ Incidencia» always on screen; a stale-data watchdog (grey
 * after 3 s without data); the last route sent, marked points and routes synchronised between browsers.
 */
(function () {
    'use strict';
    var CFG = window.NAV_CONFIG || {};
    var WEB = CFG.web || null;
    var VER = CFG.map_version || '';
    var DL = CFG.deadman_label || 'L2';
    var ES = window.NAV_ES || { help: {}, act: {}, off: {}, ask: {}, info: {}, modes: {}, kinds: {} };
    var ROBOT_W = CFG.robot_width_m || 0.67;
    var $ = function (id) { return document.getElementById(id); };
    function T(tpl, o) { return String(tpl || '').replace(/\{(\w+)\}/g, function (m, k) { return o && o[k] !== undefined ? o[k] : m; }); }
    var TOKEN = (function () {
        var t = null;
        try { t = localStorage.getItem('navClientToken'); } catch (e) { }
        if (!t) {
            t = Array.prototype.map.call((window.crypto && crypto.getRandomValues) ? crypto.getRandomValues(new Uint8Array(12)) : [Date.now() % 256, Math.random() * 256 | 0],
                                         function (b) { return ('0' + (b & 255).toString(16)).slice(-2); }).join('');
            try { localStorage.setItem('navClientToken', t); } catch (e) { }
        }
        return t;
    })();
    var LABEL = (function () {
        var ua = navigator.userAgent || '';
        if (/iPad|Tablet/.test(ua)) return 'tableta';
        if (/Android|iPhone|Mobile/.test(ua)) return 'móvil';
        return 'ordenador';
    })();
    var PHONE = (function () {      // a phone or touch screen: «Operación» by default, the phone layout
        try { return window.matchMedia('(max-width: 760px)').matches || window.matchMedia('(pointer: coarse)').matches; } catch (e) { return window.innerWidth <= 760; }
    })();

    var S = {
        ui: null, pick: null, plan: null, planSeq: 0, reloc: null, poi: null, saveOpen: false,
        live: null, mode: null, follow: false, routeLL: [], routeCum: [], stop: false, armed: null, firstPose: true, rx: [],
        buildings: [], entrances: [], pois: [], routes: [], card: null, cardSig: '', actSig: '', lastLiveKey: null,
        clientErrors: [], hoverT: null, hoverBusy: false,
        hist: [], choose: null, selStop: null, ctl: { owner: null, mine: false, free: true }, husky: null, pingT: 0,
        pressT: null, pressFired: false,
        view: null, lay: null, lastRx: Date.now(), hb: false, stale: false, followWanted: false, followT: null, lastGo: null,
        mstate: undefined, prevRes: null, popT: 0, clickSkipT: 0, comp: null, occRaw: null, locHist: [], cardKey: null
    };
    // «Operación» (driving and watching) or «Avanzado» (developer), per browser
    S.view = lsGet('navView', null);
    if (S.view !== 'op' && S.view !== 'adv') S.view = PHONE ? 'op' : 'adv';
    function adv() { return S.view === 'adv'; }
    var map, L_ = {}, robot = {};

    // ── Utilities ─────────────────────────────────────────────────────
    function toast(msg, type, ms, act) {     // act: {label, fn}: a button in the toast (e.g. «Añadir nota»)
        var c = $('toast-container'), t = document.createElement('div');
        t.className = 'toast ' + (type || 'info');
        var sp = document.createElement('span');
        sp.textContent = msg;
        t.appendChild(sp);
        if (act) {
            var b = document.createElement('button');
            b.type = 'button'; b.className = 'btn btn-s toast-act'; b.textContent = act.label;
            b.addEventListener('click', function () { t.remove(); act.fn(); });
            t.appendChild(b);
            t.classList.add('has-act');
        }
        c.appendChild(t);
        setTimeout(function () { t.style.opacity = '0'; setTimeout(function () { t.remove(); }, 300); }, ms || 4000);
    }
    function setLevel(el, level, text, title) {
        if (!el) return;
        el.setAttribute('data-level', level || 'unknown');
        if (text !== undefined && el.textContent !== text) el.textContent = text;
        if (title !== undefined) el.title = title;
    }
    function fmt(v, n, unit) { return (v === null || v === undefined || isNaN(v)) ? '—' : Number(v).toFixed(n) + (unit || ''); }
    function esc(s) { return String(s === undefined || s === null ? '' : s).replace(/[&<>"']/g, function (c) { return { '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]; }); }
    function norm(s) { return String(s || '').normalize('NFD').replace(/[̀-ͯ]/g, '').toLowerCase(); }
    function clock(t) { return new Date(t * 1000).toLocaleTimeString([], { hour12: false }); }
    function clone(o) { return JSON.parse(JSON.stringify(o)); }
    function mmss(s) { s = Math.max(0, Math.round(s || 0)); return s < 60 ? '~' + s + ' s' : '~' + Math.round(s / 60) + ' min'; }
    function lsGet(k, d) { try { var v = localStorage.getItem(k); return v === null ? d : JSON.parse(v); } catch (e) { return d; } }
    function lsSet(k, v) { try { localStorage.setItem(k, JSON.stringify(v)); } catch (e) { } }
    function distM(a, b) {     // metres between [lat, lon] pairs (local equirectangular, campus scale)
        var k = Math.cos(a[0] * Math.PI / 180);
        var dx = (b[1] - a[1]) * 111320 * k, dy = (b[0] - a[0]) * 110540;
        return Math.sqrt(dx * dx + dy * dy);
    }
    function headingDeg(a, b) {  // ENU degrees (E = 0, N = 90) from a to b
        var k = Math.cos(a[0] * Math.PI / 180);
        return Math.atan2((b[0] - a[0]) * 110540, (b[1] - a[1]) * 111320 * k) * 180 / Math.PI;
    }

    // Browser errors and failed requests go to the server's API log (at most 20 per page load)
    function reportClient(kind, message, extra) {
        var rec = { kind: kind, message: String(message).slice(0, 500), url: location.href, ua: navigator.userAgent, t: Date.now() };
        if (extra) for (var k in extra) rec[k] = extra[k];
        S.clientErrors.push(rec);
        if (S.clientErrors.length > 20) return;
        try { fetch('/api/client_log', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(rec) }).catch(function () { }); } catch (e) { }
    }
    window.addEventListener('error', function (e) {
        reportClient('error', e.message || 'error', { source: e.filename, line: e.lineno, col: e.colno, stack: e.error && e.error.stack ? String(e.error.stack).slice(0, 1500) : '' });
    });
    window.addEventListener('unhandledrejection', function (e) { reportClient('unhandledrejection', e.reason && (e.reason.stack || e.reason.message) || String(e.reason)); });

    function api(path, body, method) {
        return fetch(path, { method: method || (body === undefined ? 'GET' : 'POST'), cache: 'no-store',
                             headers: { 'Content-Type': 'application/json', 'X-Nav-Client': TOKEN, 'X-Nav-Label': encodeURIComponent(LABEL) },
                             body: body === undefined ? undefined : JSON.stringify(body) })
            .then(function (r) {
                if (!r.ok) { reportClient('http', path + ' -> HTTP ' + r.status); return { success: false, message: 'La GUI del robot respondió con error ' + r.status }; }
                return r.json();
            })
            .then(function (j) {
                if (j && j.code === 'not_owner') { S.ctl = { owner: j.owner, mine: false, free: false }; applyControl(S.ctl); }
                return j;
            })
            .catch(function (e) {
                reportClient('fetch', path + ': ' + (e && e.message));
                return { success: false, message: 'Sin respuesta de la GUI del robot' };
            });
    }
    function say(r) {
        toast(r.message || (r.success ? 'Hecho' : 'No se pudo'), r.success ? 'success' : 'error', r.success ? 4000 : 7000);
        return r;
    }
    function command(path, body) { S.cmdT = Date.now(); return api(path, body || {}).then(say); }
    // «⚑ Incidencia» (always on screen; any browser may save one): saved at once, a note can be added afterwards
    function saveIncident() {
        S.cmdT = Date.now();
        api('/api/incident', { card: S.card ? { key: S.card.key, title: S.card.title } : null }).then(function (r) {
            var ok = !!r.success;
            toast(r.message || (ok ? 'Incidencia guardada' : 'No se pudo guardar la incidencia'), ok ? 'success' : 'error', 10000,
                  { label: 'Añadir nota', fn: function () { incidentNote(r.id); } });
        });
    }
    function incidentNote(id) {
        var note = window.prompt(ES.ask.incident, '');
        if (!note) return;
        if (id) api('/api/incident_note', { id: id, note: note }).then(say);
        else api('/api/incident', { note: note, card: S.card ? { key: S.card.key, title: S.card.title } : null }).then(say);
    }

    // ── Self-explanatory controls (strings_es.js) ─────────────────────
    function actHelp(a) { var x = ES.act[a]; return x ? x[1] : ''; }
    function helpOf(el) {
        if (!el || !el.getAttribute) return '';
        var k = el.getAttribute('data-help'), t = k ? ES.help[k] : '';
        if (!t && el.getAttribute('data-action')) t = actHelp(el.getAttribute('data-action'));
        if (!t && el.getAttribute('data-info')) t = ES.help.info;
        var why = el.getAttribute('aria-disabled') === 'true' ? el.getAttribute('data-why') : '';
        return (t || '') + (why ? '\nAhora no: ' + why : '');
    }
    function applyHelp(root) {
        (root || document).querySelectorAll('[data-help], [data-action], [data-info]').forEach(function (el) {
            var t = helpOf(el);
            if (t && el.title !== t) el.title = t;
        });
    }
    // An unavailable control stays tappable: it says why instead of acting (a disabled button would be silent)
    function setAvail(el, ok, why) {
        if (!el) return;
        el.classList.toggle('is-off', !ok);
        if (ok) { el.removeAttribute('aria-disabled'); el.removeAttribute('data-why'); }
        else { el.setAttribute('aria-disabled', 'true'); el.setAttribute('data-why', why || ''); }
        var t = helpOf(el);
        if (t) el.title = t;
    }
    function bubble(el, text) {
        var b = $('help-bubble');
        if (!text) { b.hidden = true; return; }
        b.textContent = text;
        b.hidden = false;
        var r = el.getBoundingClientRect(), w = Math.min(320, window.innerWidth - 16);
        b.style.maxWidth = w + 'px';
        var left = Math.max(8, Math.min(window.innerWidth - w - 8, r.left + r.width / 2 - w / 2));
        b.style.left = left + 'px';
        var below = r.bottom + 8, h = b.offsetHeight;
        b.style.top = (below + h < window.innerHeight - 8 ? below : Math.max(8, r.top - h - 8)) + 'px';
        clearTimeout(S.bubbleT);
        S.bubbleT = setTimeout(function () { b.hidden = true; }, Math.max(5000, text.length * 70));
    }
    function initHelp() {
        applyHelp(document);
        // long press (touch / pen) on any control with help: show it, and swallow the click that follows
        document.addEventListener('pointerdown', function (e) {
            if (e.pointerType === 'mouse') return;
            var el = e.target.closest ? e.target.closest('[data-help], [data-action], [data-info], .leaflet-control a') : null;
            if (!el) return;
            S.pressFired = false;
            clearTimeout(S.pressT);
            S.pressT = setTimeout(function () { S.pressFired = true; bubble(el, helpOf(el) || el.title); }, 550);
        }, true);
        ['pointerup', 'pointercancel', 'pointermove'].forEach(function (ev) {
            document.addEventListener(ev, function (e) { if (ev !== 'pointermove' || Math.abs(e.movementX || 0) + Math.abs(e.movementY || 0) > 6) clearTimeout(S.pressT); }, true);
        });
        document.addEventListener('click', function (e) {
            if (S.pressFired) { S.pressFired = false; e.preventDefault(); e.stopPropagation(); return; }
            var off = e.target.closest ? e.target.closest('[aria-disabled="true"]') : null;
            if (off) { e.preventDefault(); e.stopPropagation(); toast(off.getAttribute('data-why') || 'No disponible ahora', 'info', 5000); return; }
            var inf = e.target.closest ? e.target.closest('[data-info]') : null;
            if (inf) {
                e.preventDefault(); e.stopPropagation();
                bubble(inf, T(ES.info[inf.getAttribute('data-info')], { min: Math.round((CFG.control_timeout_s || 600) / 60) }));
            }
        }, true);
        document.addEventListener('contextmenu', function (e) {      // no browser menu after a long press on a control
            if (e.target.closest && e.target.closest('button, [data-help], [data-action]')) e.preventDefault();
        });
    }

    // ── Map ───────────────────────────────────────────────────────────
    var LEVEL_COLOR = { ok: '#3fb950', info: '#79c0ff', warn: '#d29922', bad: '#f85149', unknown: '#8b949e' };
    var SNAP_COLOR = { ok: '#3fb950', adjusted: '#d29922', far: '#f85149' };
    var LOC_LEVEL = { OK: 'ok', DEGRADED: 'warn', OUT_OF_MAP: 'bad', LOST: 'bad' };
    var LOC_TEXT = { OK: 'Localizado', DEGRADED: 'Localización degradada', OUT_OF_MAP: 'Fuera del mapa', LOST: 'Localización perdida' };
    var MISSION_ES = { IDLE: 'sin ruta', WAIT_LOCALIZATION: 'esperando localización', FOLLOWING: 'siguiendo la ruta', DETOUR: 'rodeando un obstáculo',
        BLOCKED: 'bloqueada', PAUSED: 'en pausa', OVERRIDE: 'mando en uso', STOPPED_LOCALIZATION: 'parada por la localización', HELD: 'retenida',
        SUCCEEDED: 'completada', FAILED: 'fallida', CANCELED: 'cancelada', REFUSED: 'rechazada' };
    var GATE_ES = { ok: 'libre', route_limit: 'límite de ruta', degraded: 'loc. degradada', stop_latched: 'STOP',
        e_stop: 'e_stop', joystick: 'mando', deadman_released: 'dead-man suelto', localization_stale: 'loc. sin datos',
        obstacle_layer_stale: 'capa obst. sin datos', route_manager_stale: 'gestor sin datos', cmd_timeout: 'sin órdenes',
        route_manager_inactive: 'sin ruta activa', localization_lost: 'loc. perdida', localization_out_of_map: 'fuera del mapa', init: 'arrancando' };
    var KIND_ES = ES.kinds;
    var KIND_ICON = { entrada: '🚪', puerta: '🚪', punto: '📍', home: '🏠', estrecho: '↔', obstaculo: '⚠' };      // text contexts (search list)
    // map icons (small SVG, stroke = currentColor): one per kind; doors automatic (sliding) / manual (hinged)
    var SVG = {
        auto: '<rect x="3" y="5" width="7.5" height="14" rx="1"/><rect x="13.5" y="5" width="7.5" height="14" rx="1"/><path d="M8 12H4.5m1.5-2-2 2 2 2M16 12h3.5m-1.5-2 2 2-2 2"/>',
        manual: '<path d="M6 20V4h9v16"/><circle cx="12.6" cy="12.3" r="1" fill="currentColor"/><path d="M15 4a8 8 0 0 1 5 7.4" stroke-dasharray="2 2"/><path d="M3 20h18"/>',
        entrada: '<path d="M11 4h9v16h-9"/><path d="M3 12h11m-3.5-3.5L14 12l-3.5 3.5"/>',
        home: '<path d="M4 11.5 12 4.5l8 7"/><path d="M6 10v10h12V10"/><path d="M10 20v-5h4v5"/>',
        punto: '<path d="M12 21s-6.5-6.6-6.5-11.2a6.5 6.5 0 0 1 13 0C18.5 14.4 12 21 12 21z"/><circle cx="12" cy="9.8" r="2.3"/>',
        estrecho: '<path d="M4 4v16M20 4v16"/><path d="M7 12h10m-7.5-2.5L7 12l2.5 2.5m5-5L17 12l-2.5 2.5"/>',
        obstaculo: '<path d="M12 3.5 21.5 20h-19z"/><path d="M12 9.5v5"/><circle cx="12" cy="17.2" r=".9" fill="currentColor"/>'
    };
    function kindSvg(p) {
        var k = p.kind === 'puerta' ? (p.door === 'manual' ? 'manual' : 'auto') : p.kind;
        return '<svg viewBox="0 0 24 24" aria-hidden="true">' + (SVG[k] || SVG.punto) + '</svg>';
    }
    // the group (layer filter in «Capas» → Avanzado) a marked point belongs to, and the zoom it shows from: what people
    // marked never disappears when zooming out (it is grouped, renderMarks); only the OSM entrances do
    var POI_GROUPS = [['lab', 0], ['entrada', 0], ['puerta', 0], ['obstaculo', 0], ['estrecho', 0], ['punto', 0], ['osm', 18]];
    function poiGroup(p) {
        if (p.kind === 'home') return 'lab';
        return ['entrada', 'puerta', 'obstaculo', 'estrecho'].indexOf(p.kind) >= 0 ? p.kind : 'punto';
    }
    function groupOn(g) {         // «Puntos» on, and (Avanzado) that kind's filter; OSM entrances: an Avanzado layer
        if (g === 'osm') return adv() && !!S.lay.adv.osment;
        return !!S.lay.points && (!adv() || S.lay.kinds[g] !== false);
    }

    function robotIcon(color) {
        return L.divIcon({ className: 'robot-icon', iconSize: [34, 34], iconAnchor: [17, 17],
            html: '<svg viewBox="0 0 34 34"><path d="M17 2 L29 30 L17 23 L5 30 Z" fill="' + color +
                  '" stroke="#fff" stroke-width="2" stroke-linejoin="round"/></svg>' });
    }

    function initMap() {
        map = L.map('map', { zoomControl: false, maxZoom: 22, minZoom: 14, zoomSnap: 0.5 });
        L.control.zoom({ zoomInTitle: ES.help.zoom_in, zoomOutTitle: ES.help.zoom_out }).addTo(map);
        [['osm', 150], ['pnoa', 160], ['umh', 200], ['trav', 250], ['cover', 370], ['osmv', 380], ['cov', 390], ['graph', 400], ['occ', 420],
         ['refs', 430], ['route', 450], ['marks', 590], ['robot', 650]].forEach(function (p) { map.createPane(p[0]).style.zIndex = p[1]; });
        map.getPane('occ').style.pointerEvents = 'none';
        var bounds = WEB ? L.latLngBounds(WEB.bounds) : null;
        L_.poiG = {};                          // the holders of the marked points, one per group (POI_GROUPS)
        if (WEB) {
            var q = '?v=' + encodeURIComponent(WEB.created_utc || '');
            var opt = function (pane) { return { pane: pane, maxNativeZoom: WEB.zoom_max, minNativeZoom: WEB.zoom_min,
                                                 maxZoom: 22, bounds: bounds.pad(0.05), keepBuffer: 2 }; };
            L_.base = L.tileLayer('/map/' + VER + '/' + WEB.layers.base.url + q, L.extend(opt('umh'), { attribution: 'Mapa UMH (ARVC)' }));
            L_.trav = L.tileLayer('/map/' + VER + '/' + WEB.layers.trav.url + q, L.extend(opt('trav'), { opacity: 0.9 }));
            L_.graphCase = L.geoJSON(null, { pane: 'graph', interactive: false, filter: function (f) { return f.properties.driven; }, style: caseStyle });
            L_.graphLine = L.geoJSON(null, { pane: 'graph', style: graphStyle, onEachFeature: graphFeature });
            L_.graph = L.layerGroup([L_.graphCase, L_.graphLine]);                    // «Caminos del robot» (applyLayers)
            fetch('/map/' + VER + '/' + WEB.path_graph + q).then(function (r) { return r.json(); })
                .then(function (d) { S.graphData = d; components(); L_.graphCase.addData(d); L_.graphLine.addData(d); })
                .catch(function (e) { reportClient('fetch', 'path graph: ' + e); toast('No se pudieron cargar los caminos del mapa', 'error'); });
            if (WEB.osm) {
                L_.osm = L.geoJSON(null, { pane: 'osmv', style: osmStyle, onEachFeature: osmFeature,
                                           filter: function (f) { return f.geometry.type !== 'Point'; },
                                           attribution: '© <a href="https://www.openstreetmap.org/copyright" target="_blank" rel="noopener">OpenStreetMap</a>' });
                L_.cov = L.geoJSON(null, { pane: 'cov', style: covStyle, interactive: false,
                                           filter: function (f) { return f.properties.kind === 'way'; } });
                fetch('/map/' + VER + '/' + WEB.osm + q).then(function (r) { return r.json(); })
                    .then(function (d) { L_.osm.addData(d); L_.cov.addData(d); buildingIndex(d); })
                    .catch(function (e) { reportClient('fetch', 'osm: ' + e); toast('No se pudo cargar la capa OSM', 'error'); });
            }
            if (WEB.cover || CFG.cover) L_.cover = L.geoJSON(null, { pane: 'cover', interactive: false, style: coverStyle });
        } else {
            toast('El mapa ' + VER + ' no tiene products/web (umh_map_build.py products --web-only): sin fondo', 'warning', 8000);
        }
        L_.pnoa = pnoaLayer();
        POI_GROUPS.forEach(function (g) { L_.poiG[g[0]] = L.layerGroup().addTo(map); });
        if (CFG.osm_online) {
            L_.osmOnline = L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png', { pane: 'osm', maxZoom: 22,
                maxNativeZoom: 19, attribution: '© <a href="https://www.openstreetmap.org/copyright" target="_blank" rel="noopener">OpenStreetMap</a>' });
        }
        // live occupancy: always drawn as «obstacles near the robot»; the whole grid (free cells too) is an Avanzado layer
        L_.occ = L.imageOverlay('data:image/gif;base64,R0lGODlhAQABAAAAACw=', [[0, 0], [0, 0]], { pane: 'occ', opacity: 0.95 }).addTo(map);
        L_.trail = L.polyline([], { color: '#ffa657', weight: 2.5, opacity: 0.9, interactive: false, pane: 'route' });
        var rp = { pane: 'route', interactive: false };
        L_.routeDone = L.polyline([], L.extend({ color: '#6e7681', weight: 7, opacity: 0.85 }, rp)).addTo(map);
        L_.route = L.polyline([], L.extend({ color: '#1f6feb', weight: 7, opacity: 0.95 }, rp)).addTo(map);
        L_.prevPreview = L.polyline([], L.extend({ color: '#8b949e', weight: 5, dashArray: '4 8', opacity: 0.8 }, rp)).addTo(map);
        L_.preview = L.polyline([], L.extend({ color: '#bc8cff', weight: 6, dashArray: '10 7', opacity: 1 }, rp)).addTo(map);
        L_.detour = L.polyline([], L.extend({ color: '#f0883e', weight: 6, dashArray: '12 8', opacity: 0.95 }, rp)).addTo(map);
        L_.routeMarks = L.layerGroup().addTo(map);       // narrow-passage stretches and doors of the active route
        L_.previewMarks = L.layerGroup().addTo(map);     // ... and of the route preview
        L_.wps = L.layerGroup().addTo(map);
        L_.reloc = L.layerGroup().addTo(map);
        L_.poiEdit = L.layerGroup().addTo(map);
        L_.ghost = L.layerGroup().addTo(map);
        robot.circle = L.circle([0, 0], { radius: 0.5, pane: 'robot', color: '#3fb950', weight: 1, fillOpacity: 0.15, interactive: false });
        robot.marker = L.marker([0, 0], { icon: robotIcon('#3fb950'), pane: 'robot', interactive: false, keyboard: false });

        S.lay = layerPrefs();
        layerControl().addTo(map);
        followControl().addTo(map);
        L.control.scale({ imperial: false, position: 'bottomright' }).addTo(map);
        applyLayers();
        if (bounds) map.fitBounds(bounds); else map.setView([38.2767, -0.6902], 17);
        map.on('click', onMapClick);
        map.on('contextmenu', function (e) { startPoi(null, [e.latlng.lat, e.latlng.lng], 'punto'); });
        map.on('mousemove', onMouseMove);
        map.on('mouseout', function () { L_.ghost.clearLayers(); });
        map.on('dragstart', function () { followPause(); });
        map.on('popupclose', function () { S.popT = Date.now(); });
        map.on('zoomend', function () { buildingLabels(); renderMarks(); });
        ['pointerdown', 'wheel'].forEach(function (ev) {       // any touch on the map restarts «Seguir robot»'s 8 s
            map.getContainer().addEventListener(ev, function () { if (!S.follow && S.followWanted) followLater(); }, { passive: true });
        });
    }

    // ── Layers: one background, the robot's paths, «Puntos», analysis layers (Avanzado), a legend of what is on the map ──
    var LAY_DEFAULT = { base: 'umh', paths: true, points: true, kinds: {}, adv: { trail: true, refs: true } };
    function layerPrefs() {
        var p = lsGet('navLayers3', null) || {};
        var o = { base: p.base || LAY_DEFAULT.base, paths: p.paths !== undefined ? !!p.paths : true, points: p.points !== undefined ? !!p.points : true,
                  kinds: p.kinds || {}, adv: p.adv || clone(LAY_DEFAULT.adv) };
        if (['umh', 'pnoa', 'osm', 'none'].indexOf(o.base) < 0 || (o.base === 'umh' && !WEB) || (o.base === 'osm' && !CFG.osm_online)) o.base = WEB ? 'umh' : 'pnoa';
        return o;
    }
    function want(layer, on) {
        if (!layer) return;
        if (on && !map.hasLayer(layer)) layer.addTo(map);
        if (!on && map.hasLayer(layer)) map.removeLayer(layer);
    }
    function applyLayers() {
        var b = S.lay.base, A = adv() ? S.lay.adv : {};
        want(L_.base, b === 'umh');
        want(L_.pnoa, b === 'pnoa');
        want(L_.osmOnline, b === 'osm');
        want(L_.osm, b !== 'none');
        if (L_.osm) L_.osm.setStyle(osmStyle);
        want(L_.graph, S.lay.paths);       // only the drawing: taps and routes use the paths all the same
        want(L_.trav, !!A.trav);
        want(L_.cov, !!A.cov);
        want(L_.trail, !!A.trail);
        if (A.cover) loadCover();
        want(L_.cover, !!A.cover);
        map.getPane('refs').style.display = A.refs ? '' : 'none';
        map.getContainer().setAttribute('data-base', b);
        paintOcc();
        buildingLabels();
        renderMarks();
        renderLayerPanel();
    }
    function pnoaLayer() {        // the PNOA aerial photo: the robot's offline cache, else the IGN's WMS (needs internet)
        var p = CFG.pnoa || {}, att = esc(p.attribution || 'PNOA cedido por © Instituto Geográfico Nacional de España') + ' (CC BY 4.0)';
        if (p.url) return L.tileLayer(p.url, { pane: 'pnoa', minNativeZoom: p.zmin || 16, maxNativeZoom: p.zmax || 19, maxZoom: 22,
                                               bounds: p.bounds ? L.latLngBounds(p.bounds) : undefined, attribution: att, keepBuffer: 2 });
        return L.tileLayer.wms(p.wms || 'https://www.ign.es/wms-inspire/pnoa-ma', { pane: 'pnoa', layers: p.layer || 'OI.OrthoimageCoverage',
            format: 'image/jpeg', version: '1.3.0', maxZoom: 22, maxNativeZoom: 20, attribution: att });
    }
    function loadCover() {
        if (!L_.cover || S.coverLoaded) return;
        S.coverLoaded = true;
        var f = (WEB && WEB.cover) || CFG.cover;
        fetch('/map/' + VER + '/' + f + '?v=' + encodeURIComponent((WEB && WEB.created_utc) || '')).then(function (r) { return r.json(); })
            .then(function (d) { L_.cover.addData(d); })
            .catch(function (e) { S.coverLoaded = false; reportClient('fetch', 'cover: ' + e); toast('No se pudo cargar la capa de cubiertos', 'error'); });
    }
    var COVER_COLOR = { cubierto: '#d29922', interior: '#a371f7' };
    function coverStyle(f) { var c = COVER_COLOR[f.properties.cover_class] || '#8b949e'; return { color: c, weight: 1.5, fillColor: c, fillOpacity: 0.28 }; }
    function layerControl() {
        var c = L.control({ position: 'topright' });
        c.onAdd = function () {
            var d = L.DomUtil.create('div', 'lay-ctl');
            d.innerHTML = '<button type="button" id="lay-btn" class="lay-btn" data-help="layers" aria-expanded="false" aria-controls="lay-panel">🗺<span class="tool-t"> Capas</span></button>' +
                          '<div class="lay-panel" id="lay-panel" hidden></div>';
            L.DomEvent.disableClickPropagation(d);
            L.DomEvent.disableScrollPropagation(d);
            d.querySelector('#lay-btn').addEventListener('click', function () { layerPanel(!!$('lay-panel').hidden); });
            d.addEventListener('change', function (e) {
                var t = e.target, k = t.getAttribute('data-lay');
                if (t.name === 'lay-base') S.lay.base = t.value;
                else if (k === 'paths' || k === 'points') S.lay[k] = t.checked;
                else if (k && k.indexOf('kind:') === 0) S.lay.kinds[k.slice(5)] = t.checked;
                else if (k && k.indexOf('adv:') === 0) S.lay.adv[k.slice(4)] = t.checked;
                lsSet('navLayers3', S.lay);
                applyLayers();
            });
            return d;
        };
        return c;
    }
    function layerPanel(open) {
        var p = $('lay-panel');
        if (!p) return;
        p.hidden = !open;
        $('lay-btn').setAttribute('aria-expanded', String(open));
        $('lay-btn').classList.toggle('active', open);
        renderLayerPanel();
        if (open) {                    // inside the map (it clips): scroll the panel instead of losing its end
            var mr = map.getContainer().getBoundingClientRect(), pr = p.getBoundingClientRect();
            p.style.maxHeight = Math.max(160, Math.round(mr.bottom - pr.top - 8)) + 'px';
        }
    }
    function renderLayerPanel() {
        var p = $('lay-panel');
        if (!p || p.hidden) return;
        var LY = ES.layers || { base: {}, kinds: {}, adv: {}, legend: {} };
        var h = '<div class="lay-sec" data-help="lay_base"><h4>Fondo</h4>';
        ['umh', 'pnoa', 'osm', 'none'].forEach(function (k) {
            if ((k === 'umh' && !L_.base) || (k === 'osm' && !L_.osmOnline)) return;
            h += '<label class="lay-row"><input type="radio" name="lay-base" value="' + k + '"' + (S.lay.base === k ? ' checked' : '') + '> ' + esc(LY.base[k] || k) + '</label>';
        });
        h += '</div><div class="lay-sec">';
        if (L_.graph) h += '<label class="lay-row" data-help="lay_paths"><input type="checkbox" data-lay="paths"' + (S.lay.paths ? ' checked' : '') + '> ' + esc(LY.paths || 'Caminos del robot') + '</label>';
        h += '<label class="lay-row" data-help="lay_points"><input type="checkbox" data-lay="points"' + (S.lay.points ? ' checked' : '') + '> ' + esc(LY.points || 'Puntos') + '</label>';
        if (adv()) {
            h += '<div class="lay-sub">';
            ['lab', 'entrada', 'puerta', 'obstaculo', 'estrecho', 'punto'].forEach(function (k) {
                h += '<label class="lay-row lay-s"><input type="checkbox" data-lay="kind:' + k + '"' + (S.lay.kinds[k] !== false ? ' checked' : '') +
                     (S.lay.points ? '' : ' disabled') + '> ' + esc(LY.kinds[k] || k) + '</label>';
            });
            h += '</div></div><div class="lay-sec" data-help="lay_adv"><h4>Análisis (Avanzado)</h4>';
            ['trav', 'cov', 'occ', 'trail', 'cover', 'osment', 'refs'].forEach(function (k) {
                if ((k === 'trav' && !L_.trav) || ((k === 'cov' || k === 'osment') && !L_.cov) || (k === 'cover' && !L_.cover)) return;
                h += '<label class="lay-row"><input type="checkbox" data-lay="adv:' + k + '"' + (S.lay.adv[k] ? ' checked' : '') + '> ' + esc(LY.adv[k] || k) + '</label>';
            });
        }
        h += '</div><div class="lay-sec lay-legend" data-help="legend"><h4>Leyenda</h4>' + legendHtml() + '</div>';
        if (S.lay.base === 'pnoa') h += '<p class="small muted">Foto aérea: PNOA cedido por © Instituto Geográfico Nacional de España (CC BY 4.0)' +
                                        (CFG.pnoa && CFG.pnoa.url ? '; copia guardada en el robot' : '; necesita internet') + '.</p>';
        p.innerHTML = h;
        applyHelp(p);
    }
    function legendHtml() {
        var LG = (ES.layers || {}).legend || {}, A = adv() ? S.lay.adv : {}, h = '';
        function line(sw, t) { h += '<div class="lg-row">' + sw + '<span>' + esc(t) + '</span></div>'; }
        function sq(css) { return '<i class="lg-sq" style="' + css + '"></i>'; }
        function rgba(c) { return 'rgba(' + c[0] + ',' + c[1] + ',' + c[2] + ',' + Math.max(c[3], 90) / 255 + ')'; }
        if (L_.graph && S.lay.paths) {
            line('<i class="lg lg-driven"></i>', LG.driven);
            if (S.comp && S.comp.n) line('<i class="lg lg-cut"></i>', 'recorrido pero sin conexión con el resto (no se puede ir)');
            line('<i class="lg lg-inferred"></i>', LG.inferred);
        }
        line('<i class="lg lg-route"></i>', LG.route);
        line('<i class="lg lg-preview"></i>', LG.preview);
        if (S.detour) line('<i class="lg" style="border-top: 4px ' + (S.detour === 'driving' ? 'solid' : 'dashed') + ' #f0883e"></i>', LG.detour[S.detour]);
        line('<i class="lg lg-narrow"></i>', LG.narrow);
        line('<i class="lg lg-door"></i>', LG.door);
        line(sq('background:rgba(255,40,200,.9)'), LG.obstacle);
        if (A.trav && WEB) (LG.trav || []).forEach(function (x) { line(sq('background:' + rgba(WEB.layers.trav.legend[x[1]])), x[0]); });
        if (A.cov) (LG.cov || []).forEach(function (x) { line('<i class="lg" style="border-top-color:' + LEVEL_COLOR[x[1]] + '"></i>', x[0]); });
        if (A.occ) (LG.occ || []).forEach(function (x) { line(sq('background:' + ['', 'rgba(80,200,120,.5)', 'rgba(120,20,20,.85)', 'rgba(255,40,200,.92)'][x[1]]), x[0]); });
        if (A.trail) line('<i class="lg lg-trail"></i>', LG.trail);
        if (A.cover) (LG.cover || []).forEach(function (x) { line(sq('background:' + COVER_COLOR[x[1]] + ';opacity:.6'), x[0]); });
        if (A.osment) line('<i class="lg-sq lg-osment"></i>', LG.osment);
        if (A.refs) line('<i class="lg lg-ref"></i>', LG.refs);
        return h;
    }
    // «Seguir robot»: on by default in Operación; a pan pauses it, it comes back after 8 s without touching the map
    // (not while a route is being prepared, a point marked or a popup is open)
    function followControl() {
        var c = L.control({ position: 'bottomright' });
        c.onAdd = function () {
            var d = L.DomUtil.create('div', 'follow-ctl');
            d.innerHTML = '<button type="button" class="tool" id="t-center" data-help="follow" aria-pressed="false">⌖<span class="tool-t"> Seguir robot</span></button>';
            L.DomEvent.disableClickPropagation(d);
            return d;
        };
        return c;
    }
    function setFollow(on) {
        S.follow = on;
        var b = $('t-center');
        if (b) { b.classList.toggle('active', on); b.setAttribute('aria-pressed', String(on)); }
        if (on) clearTimeout(S.followT);
    }
    function followToggle() {
        S.followWanted = !S.follow;
        lsSet('navFollow', S.followWanted);
        setFollow(S.followWanted);
        if (S.follow && S.live && S.live.pose) map.setView([S.live.pose.lat, S.live.pose.lon], Math.max(map.getZoom(), 19));
    }
    function followPause() {           // the operator looks elsewhere (pan, a preview, a guide route, a search)
        if (S.follow) setFollow(false);
        if (S.followWanted) followLater();
    }
    function followResume() {         // a route was just sent: back to the robot now
        if (!S.followWanted || S.follow) return;
        setFollow(true);
        if (S.live && S.live.pose) map.panTo([S.live.pose.lat, S.live.pose.lon]);
    }
    function followLater() {
        clearTimeout(S.followT);
        S.followT = setTimeout(function () {
            if (!S.followWanted || S.follow) return;
            if (S.ui || S.plan || S.choose || (map._popup && map.hasLayer(map._popup))) { followLater(); return; }
            setFollow(true);
            if (S.live && S.live.pose) map.panTo([S.live.pose.lat, S.live.pose.lon]);
        }, 8000);
    }
    function fitView(b, maxZoom) {     // fit inside the visible map (the toolbar on top, STOP / ⚑ on the left)
        if (!b || !b.isValid()) return;
        followPause();
        map.fitBounds(b, { paddingTopLeft: [PHONE ? 20 : 110, PHONE ? 70 : 64], paddingBottomRight: [30, 40], maxZoom: maxZoom || 19 });
    }

    // ── Path graph, OSM, coverage, entrances ──────────────────────────
    function inferredOn() { return $('allow-inferred').checked; }
    // Connected parts of the usable paths (driven; with the option, also inferred): the router only uses the largest
    // one, so the others are drawn as «recorrido pero sin conexión» (a tap there would be refused far away)
    function components() {
        var d = S.graphData;
        if (!d) return;
        var par = {}, use = function (f) { return f.properties.driven || inferredOn(); };
        function find(a) { while (par[a] !== undefined && par[a] !== a) a = par[a]; return a; }
        function key(c) { return c[0].toFixed(6) + ',' + c[1].toFixed(6); }
        d.features.forEach(function (f) {
            if (!use(f)) return;
            var c = f.geometry.coordinates, a = key(c[0]), b = key(c[c.length - 1]);
            if (par[a] === undefined) par[a] = a;
            if (par[b] === undefined) par[b] = b;
            par[find(a)] = find(b);
        });
        var len = {}, root = {};
        d.features.forEach(function (f) {
            if (!use(f)) return;
            var r = find(key(f.geometry.coordinates[0]));
            root[f.properties.id] = r;
            len[r] = (len[r] || 0) + (f.properties.length_m || 0);
        });
        var main = null;
        Object.keys(len).forEach(function (r) { if (main === null || len[r] > len[main]) main = r; });
        var off = {}, n = 0;
        Object.keys(root).forEach(function (id) { if (root[id] !== main) { off[id] = true; n++; } });
        S.comp = { off: off, n: n };
    }
    function graphStyle(f) {
        var p = f.properties, cut = S.comp && S.comp.off[p.id];
        if (p.driven && !cut) return { color: '#2ea043', weight: 4.5, opacity: 1, lineCap: 'round', dashArray: null };
        if (p.driven) return { color: '#7d9a84', weight: 3.5, opacity: 0.85, dashArray: '6 6', lineCap: 'round' };
        return inferredOn() ? { color: '#e3b341', weight: 3.5, opacity: cut ? 0.5 : 0.95, dashArray: '2 6', lineCap: 'round' }
                            : { color: '#c69026', weight: 2, opacity: 0.45, dashArray: '1 5', lineCap: 'round' };
    }
    function caseStyle(f) {
        return S.comp && S.comp.off[f.properties.id] ? { opacity: 0, weight: 0 } : { color: '#0b3d17', weight: 8, opacity: 0.55, lineCap: 'round' };
    }
    function edgeText(p) {
        var cut = S.comp && S.comp.off[p.id];
        return '<b>Camino ' + p.id + '</b><br>' + (cut ? 'Sin conexión con el resto de caminos: no se puede ir (no está unido a donde está el robot)'
            : p.driven ? 'Recorrido por el robot: se puede ir' : 'No recorrido (deducido del mapa): solo con «permitir tramos no recorridos»') +
            '<br>' + fmt(p.length_m, 0) + ' m, ancho p10 ' + fmt(p.width_p10_m, 1) + ' m' + (p.surface ? ', ' + esc(p.surface) : '');
    }
    function graphFeature(f, layer) {     // Avanzado (desktop): what a path is, on hover; a tap is a destination
        layer.on('mouseover', function (e) {
            if (!adv() || S.ui || L.Browser.mobile) return;
            layer.bindTooltip(edgeText(f.properties), { sticky: true, direction: 'top', offset: [0, -6], className: 'edge-tip' }).openTooltip(e.latlng);
        });
        layer.on('mouseout', function () { layer.unbindTooltip(); });
    }
    var OSM_STYLE = {
        building: { color: '#6e7681', weight: 1, fillColor: '#b9bec6', fillOpacity: 0.3 },
        green: { stroke: false, fillColor: '#3fb950', fillOpacity: 0.12 },
        sand: { stroke: false, fillColor: '#e3c16f', fillOpacity: 0.18 },
        parking: { stroke: false, fillColor: '#8b949e', fillOpacity: 0.14 },
        tree_row: { color: '#2f7d32', weight: 1.5, opacity: 0.5 },
        barrier: { color: '#57606a', weight: 1, opacity: 0.6 }
    };
    function osmStyle(f) {     // thin, muted, solid: context only (our graph is the line to follow)
        var p = f.properties;
        if (S.lay && S.lay.base === 'pnoa') {          // over the aerial photo: outlines only
            if (p.kind === 'building') return { color: '#f0f6fc', weight: 1, opacity: 0.7, fill: true, fillOpacity: 0 };
            if (p.kind === 'way') return { color: '#f0f6fc', weight: 1, opacity: 0.35 };
            return { stroke: false, fill: false };
        }
        if (p.kind === 'way') {
            if (p.highway === 'steps') return { color: '#bf3989', weight: 1.6, opacity: 0.6 };
            if (p.highway === 'service' || p.highway === 'residential') return { color: '#8b949e', weight: 2.5, opacity: 0.3 };
            return { color: '#8b949e', weight: 1.2, opacity: 0.55 };
        }
        return OSM_STYLE[p.kind] || { color: '#888', weight: 1 };
    }
    function wayCoverage(p) {
        if ((p.driven_cover || 0) >= 0.6) return ['ok', 'Recorrido por el robot (' + Math.round(p.driven_cover * 100) + ' % en el grafo)'];
        if ((p.graph_cover || 0) >= 0.6) return ['warn', 'En el grafo pero no recorrido (inferido): solo con «permitir tramos no recorridos»'];
        return ['bad', 'Camino de OSM no recorrido ni mapeado por el robot todavía'];
    }
    function covStyle(f) { return { color: LEVEL_COLOR[wayCoverage(f.properties)[0]], weight: 3, opacity: 0.85 }; }
    function osmFeature(f, layer) {
        var p = f.properties;
        layer.on('click', function (e) {     // a named building: its popup («Ir a este edificio»); else the tap is a destination
            if (S.ui || S.plan || S.choose) return;
            var html = null;
            if (p.kind === 'building' && p.name) {
                html = '<b>' + esc(p.name) + '</b><br>' + esc(buildingTargetText(p)) + '<br><button class="btn btn-go" data-help="poi_go" onclick="NAV.goBuilding(' + p.osm_id + ')">Ir a este edificio</button>';
            } else if (p.kind === 'way' && adv()) {
                html = '<b>' + esc(p.name || p.highway) + '</b> (OSM ' + esc(p.highway) + ')<br>' + esc(wayCoverage(p)[1]);
            }
            if (!html) return;
            S.clickSkipT = Date.now();
            L.popup().setLatLng(e.latlng).setContent(html).openOn(map);
        });
    }
    function buildingIndex(d) {
        S.buildings = d.features.filter(function (f) { return f.properties.kind === 'building' && f.properties.name; });
        S.entrances = d.features.filter(function (f) { return f.properties.kind === 'entrance'; });
        L_.labels = L.layerGroup();
        S.buildings.forEach(function (f) {
            L.tooltip({ permanent: true, direction: 'center', className: 'bld-label', interactive: false })
                .setLatLng(L.geoJSON(f).getBounds().getCenter()).setContent(esc(f.properties.name)).addTo(L_.labels);
        });
        buildingLabels();
        renderMarks();
        renderPlaces();
    }
    function buildingLabels() {
        if (!L_.labels || !L_.osm || !map) return;
        var show = map.getZoom() >= 17.5 && map.hasLayer(L_.osm);
        if (show && !map.hasLayer(L_.labels)) L_.labels.addTo(map);
        if (!show && map.hasLayer(L_.labels)) map.removeLayer(L_.labels);
    }
    function buildingById(id) { return S.buildings.filter(function (b) { return b.properties.osm_id === id; })[0] || null; }
    function ringDist(ll, ring) {      // metres from a point to a polygon ring [[lon, lat]...] (0 inside)
        var k = Math.cos(ll[0] * Math.PI / 180), best = Infinity, inside = false;
        var P = ring.map(function (c) { return [(c[0] - ll[1]) * 111320 * k, (c[1] - ll[0]) * 110540]; });
        for (var i = 0, j = P.length - 1; i < P.length; j = i++) {
            var a = P[j], b = P[i];
            if ((a[1] > 0) !== (b[1] > 0) && 0 < (b[0] - a[0]) * (0 - a[1]) / (b[1] - a[1]) + a[0]) inside = !inside;
            var dx = b[0] - a[0], dy = b[1] - a[1], L2 = dx * dx + dy * dy || 1e-9;
            var t = Math.max(0, Math.min(1, -(a[0] * dx + a[1] * dy) / L2));
            var x = a[0] + t * dx, y = a[1] + t * dy;
            best = Math.min(best, Math.sqrt(x * x + y * y));
        }
        return inside ? 0 : best;
    }
    function nearestBuilding(ll, maxM) {
        var best = null, bd = maxM;
        S.buildings.forEach(function (f) {
            if (f.geometry.type !== 'Polygon') return;
            var d = ringDist(ll, f.geometry.coordinates[0]);
            if (d <= bd) { bd = d; best = f; }
        });
        return best ? { f: best, d: bd } : null;
    }

    // ── Marked points (map annotations) and OSM entrances ─────────────
    function poiIcon(p, n) {
        var cls = 'poi-icon kind-' + p.kind + (p.kind === 'puerta' ? ' door-' + (p.door || 'auto') : '') + (p.glass ? ' glass' : '') +
                  (p.warn ? ' warn' : '') + (p.placed && p.placed !== 'same' ? ' reproj' : '');
        return L.divIcon({ className: cls, iconSize: [26, 26], iconAnchor: [13, 13], html: kindSvg(p) });
    }
    // Marked points by kind: each kind is an overlay (layer control); points closer than 30 px on screen are grouped in a
    // numbered bubble (tap: zoom in there), except the lab, always on its own; OSM entrances only from z18
    function renderMarks() {
        if (!L_.poiG || !map) return;
        var z = map.getZoom(), items = [];
        POI_GROUPS.forEach(function (g) { L_.poiG[g[0]].clearLayers(); });
        S.pois.forEach(function (p) { items.push({ g: poiGroup(p), ll: [p.lat, p.lon], p: p }); });
        S.entrances.forEach(function (f) { items.push({ g: 'osm', ll: [f.geometry.coordinates[1], f.geometry.coordinates[0]], f: f }); });
        var minZ = {};
        POI_GROUPS.forEach(function (g) { minZ[g[0]] = g[1]; });
        items = items.filter(function (it) { return groupOn(it.g) && z >= minZ[it.g]; });
        // greedy grouping in screen space (only when zoomed out: from z19 every point is drawn)
        var groups = [];
        items.forEach(function (it) {
            it.px = map.latLngToLayerPoint(it.ll);
            var alone = z >= 19 || it.g === 'lab';
            var hit = alone ? null : groups.filter(function (g) { return !g.alone && g.px.distanceTo(it.px) < 30; })[0];
            if (hit) hit.items.push(it); else groups.push({ px: it.px, items: [it], alone: alone });
        });
        groups.forEach(function (g) {
            if (g.items.length > 1) {
                var lat = 0, lon = 0;
                g.items.forEach(function (it) { lat += it.ll[0]; lon += it.ll[1]; });
                var c = [lat / g.items.length, lon / g.items.length];
                var names = g.items.map(function (it) { return it.p ? it.p.name : (it.f.properties.name || 'Entrada (OSM)'); });
                L.marker(c, { pane: 'marks', icon: L.divIcon({ className: 'poi-cluster', iconSize: [28, 28], iconAnchor: [14, 14], html: String(g.items.length) }) })
                    .bindTooltip(names.slice(0, 6).join(' · ') + (names.length > 6 ? ' …' : ''), { direction: 'top', offset: [0, -12] })
                    .on('click', function () { fitView(L.latLngBounds(g.items.map(function (it) { return it.ll; })), 20); })
                    .addTo(L_.poiG[g.items[0].g]);
                return;
            }
            var it = g.items[0];
            if (it.f) {
                var pr = it.f.properties, b = pr.building ? buildingById(pr.building) : null;
                L.marker(it.ll, { pane: 'marks', icon: L.divIcon({ className: 'poi-icon osm-entr', iconSize: [20, 20], iconAnchor: [10, 10], html: kindSvg({ kind: 'entrada' }) }) })
                    .bindTooltip((pr.name || 'Entrada') + ' (OSM)', { direction: 'top', offset: [0, -10] })
                    .bindPopup('<b>' + esc(pr.name || 'Entrada') + '</b> (OSM' + (pr.entrance && pr.entrance !== 'yes' ? ': ' + esc(pr.entrance) : '') + ')' +
                               (b ? '<br>' + esc(b.properties.name) : '') +
                               '<br><button class="btn btn-go" data-help="poi_go" onclick="NAV.goEntrance(' + pr.osm_id + ')">Ir a esta entrada</button>')
                    .addTo(L_.poiG.osm);
                return;
            }
            var p = it.p;
            if (p.kind === 'estrecho') L.circle(it.ll, { pane: 'marks', radius: p.radius_m || 5, color: '#d29922', weight: 2, dashArray: '6 5', fillOpacity: 0.06, interactive: false }).addTo(L_.poiG[it.g]);
            if (p.kind === 'puerta' && p.ends) L.polyline(p.ends, { pane: 'marks', color: p.warn ? '#f0883e' : '#39c5cf', weight: 5, opacity: 0.9, dashArray: p.glass ? '6 4' : null, interactive: false }).addTo(L_.poiG.puerta);
            if (p.kind === 'obstaculo') L.circle(it.ll, { pane: 'marks', radius: 1.5, color: '#f85149', weight: 2, dashArray: '3 4', fillOpacity: 0.12, interactive: false }).addTo(L_.poiG.obstaculo);
            L.marker(it.ll, { pane: 'marks', icon: poiIcon(p), zIndexOffset: it.g === 'lab' ? 1000 : 0 }).bindTooltip(p.name, { direction: 'top', offset: [0, -12] })
                .bindPopup(function () { return poiPopup(p); }).addTo(L_.poiG[it.g]);
        });
    }
    function poiPopup(p) {
        var h = '<b>' + esc(p.name) + '</b> · ' + esc(KIND_ES[p.kind] || p.kind);
        if (p.kind === 'puerta') h += ' ' + (p.door === 'manual' ? 'manual' : 'automática') + (p.glass ? ', acristalada' : '');
        if (p.building && p.building.name) h += '<br>Edificio: ' + esc(p.building.name);
        if (p.kind === 'puerta' && p.width_m) h += '<br>Ancho ' + fmt(p.width_m, 2, ' m');
        if (p.kind === 'estrecho') h += '<br>Zona de paso estrecho: radio ' + fmt(p.radius_m || 5, 1, ' m') + ' (despacio, por el centro, sin rodeos)';
        if (p.warn) h += '<br><span class="small warn-t">' + esc(p.warn) + '</span>';
        if (p.note) h += '<br><span class="small">' + esc(p.note) + '</span>';
        if (adv() && p.placed === 'keyframes') h += '<br><span class="small warn-t">Marcado en el mapa ' + esc(p.map_version) + '; colocado en ' + esc(VER) + ' por sus keyframes (se movió ' + fmt(p.shift_m, 1, ' m') + ')</span>';
        if (adv() && p.placed === 'latlon') h += '<br><span class="small warn-t">Marcado en el mapa ' + esc(p.map_version) + '; colocado por lat/lon (sin keyframes comunes)</span>';
        if (adv()) h += '<br><span class="small muted">' + esc((p.edited || '').replace('T', ' ')) + ' · ' + esc(p.edited_by || '') + '</span>';
        h += '<br>' + (p.kind === 'obstaculo' ? '' : '<button class="btn btn-go" data-help="poi_go" title="' + esc(ES.help.poi_go) + '" onclick="NAV.goPoi(\'' + esc(p.id) + '\')">Ir aquí</button> ') +
             '<button class="btn" data-help="poi_edit" title="' + esc(ES.help.poi_edit) + '" onclick="NAV.editPoi(\'' + esc(p.id) + '\')">Editar</button> ' +
             (adv() || p.kind === 'obstaculo' ? '<button class="btn btn-danger" data-help="poi_del" title="' + esc(ES.help.poi_del) + '" onclick="NAV.deletePoi(\'' + esc(p.id) + '\')">Borrar</button>' : '');
        return h;
    }
    function loadPois() {
        return api('/api/pois').then(function (r) {
            if (!r.success) return;
            S.pois = r.pois || [];
            renderMarks();
            renderPlaces();
            var ul = $('poi-list');
            ul.innerHTML = '';
            S.pois.forEach(function (p) {
                var li = document.createElement('li');
                li.innerHTML = '<span><i class="li-icon kind-' + esc(p.kind) + '">' + kindSvg(p) + '</i> ' + esc(p.name) + (p.warn ? ' <small class="warn-t">(¿ancho?)</small>' : '') + (p.placed && p.placed !== 'same' ? ' <small class="warn-t adv-only">(de ' + esc(p.map_version) + ')</small>' : '') +
                    '</span><button type="button" class="btn btn-s" data-help="poi_go" onclick="NAV.goPoi(\'' + esc(p.id) + '\')">Ir</button>' +
                    '<button type="button" class="btn btn-s" data-help="poi_edit" onclick="NAV.editPoi(\'' + esc(p.id) + '\')">Editar</button>' +
                    '<button type="button" class="btn btn-s btn-danger" data-help="poi_del" onclick="NAV.deletePoi(\'' + esc(p.id) + '\')">🗑</button>';
                ul.appendChild(li);
            });
            if (!S.pois.length) ul.innerHTML = '<li class="muted small">Ninguno todavía</li>';
            applyHelp(ul);
        });
    }
    function poiById(id) { return S.pois.filter(function (p) { return p.id === id; })[0] || null; }
    function deletePoi(id) {
        var p = poiById(id);
        if (!p || !window.confirm(T(ES.ask.poi_delete, { name: p.name }))) return;
        map.closePopup();
        api('/api/pois/' + encodeURIComponent(id), undefined, 'DELETE').then(say).then(loadPois);
    }
    function renderPlaces() {
        var dl = $('places');
        dl.innerHTML = '';
        S.pois.forEach(function (p) { var o = document.createElement('option'); o.value = (KIND_ICON[p.kind] || '📌') + ' ' + p.name; dl.appendChild(o); });
        S.buildings.forEach(function (f) { var o = document.createElement('option'); o.value = f.properties.name; dl.appendChild(o); });
    }
    function findPlace(q) {
        var n = norm(q).replace(/^[^a-z0-9]+/, '').trim();
        if (!n) return null;
        var pe = S.pois.filter(function (p) { return norm(p.name) === n; })[0];
        if (pe) return { poi: pe };
        var be = S.buildings.filter(function (f) { return norm(f.properties.name) === n; })[0];
        if (be) return { building: be };
        var b = S.buildings.filter(function (f) { return norm(f.properties.name).indexOf(n) >= 0; })[0];
        if (b) return { building: b };
        var p = S.pois.filter(function (x) { return norm(x.name).indexOf(n) >= 0; })[0];
        return p ? { poi: p } : null;
    }

    // ── Destinations: picking, preview, sending ───────────────────────
    function newPlan(target) { return { pts: [], target: target || null, loaded: null, res: null, busy: false, fit: true, finalYaw: null }; }
    function labelPoints() {
        var P = S.plan;
        P.pts.forEach(function (p, i) { if (p.kind === 'click') p.label = P.pts.length === 1 ? 'Destino' : 'Parada ' + (i + 1); });
    }
    // Undo of route edits (Ctrl+Z, «Deshacer»): a snapshot before every change
    function snap() {
        if (!S.plan && !S.hist.length) return;          // nothing to go back to (the first destination: «Quitar»)
        S.hist.push({ plan: S.plan ? { pts: clone(S.plan.pts), target: S.plan.target, loaded: S.plan.loaded, finalYaw: S.plan.finalYaw } : null,
                      multi: !!(S.pick && S.pick.multi) });
        if (S.hist.length > 50) S.hist.shift();
    }
    function undo() {
        var h = S.hist.pop();
        if (!h) { toast('Nada que deshacer', 'info', 2500); return; }
        S.choose = null;
        if (!h.plan) { S.plan = null; S.planSeq++; drawPlan(); setUi(null); return; }
        S.plan = newPlan(h.plan.target);
        S.plan.pts = h.plan.pts; S.plan.loaded = h.plan.loaded; S.plan.finalYaw = h.plan.finalYaw; S.plan.fit = false;
        if (h.multi) { if (S.ui !== 'pick' || !(S.pick && S.pick.multi)) setUi('pick', { multi: true }); }
        else if (S.ui === 'pick') setUi(null);
        plan();
        toast('Deshecho', 'info', 1500);
    }
    function addPoint(ll) {
        S.choose = null;
        snap();
        if (!S.plan) S.plan = newPlan();
        var P = S.plan;
        if (P.loaded) { P.loaded = null; P.pts = []; }
        if (!S.pick || !S.pick.multi) { P.pts = [{ ll: ll, kind: 'click' }]; P.target = null; }
        else { P.pts.push({ ll: ll, kind: 'click' }); if (P.pts.length > 1 && P.target && !P.target.keep) P.target = null; }
        P.fit = false;
        S.selStop = P.pts.length - 1;
        S.prevRes = null;
        labelPoints();
        if (S.ui === 'pick' && !(S.pick && S.pick.multi)) setUi(null);     // a preview: taps no longer move it («Cambiar destino»)
        plan();
    }
    function buildingRoute() { var P = S.plan; return !!P && !P.loaded && (P.pts.length >= 2 || (S.pick && S.pick.multi && P.pts.length >= 1)); }
    // A place (marked point, building, the lab) chosen while a multi-stop route is being built: ask before replacing
    function startPlan(pts, target, multi) {
        if (buildingRoute() && !multi) {
            S.choose = { pts: pts, target: target };
            map.closePopup();
            renderCard();
            return;
        }
        snap();
        S.choose = null;
        S.plan = newPlan(target);
        S.plan.pts = pts;
        S.saveOpen = false;
        S.prevRes = null;
        if (multi) setUi('pick', { multi: true }); else setUi(null);
        plan();
    }
    function chooseAdd() {
        var c = S.choose;
        if (!c || !S.plan) return;
        snap();
        S.choose = null;
        c.pts.forEach(function (q) { S.plan.pts.push(q); });
        S.plan.target = null;
        S.selStop = S.plan.pts.length - 1;
        labelPoints();
        if (!(S.pick && S.pick.multi)) setUi('pick', { multi: true });
        plan();
        toast('«' + (c.pts[0].label || 'Sitio') + '» añadido como parada ' + S.plan.pts.length, 'success', 2500);
    }
    function chooseReplace() {
        var c = S.choose;
        if (!c) return;
        snap();                                   // the route being built, for «Deshacer»
        S.choose = null;
        S.plan = newPlan(c.target);
        S.plan.pts = c.pts;
        S.saveOpen = false;
        setUi(null);
        plan();
        toast('Ruta sustituida («Deshacer» la recupera)', 'info', 3000);
    }
    function removePoint(i, quiet) {
        map.closePopup();
        if (!S.plan || i < 0 || i >= S.plan.pts.length) return;
        snap();
        var lb = S.plan.pts[i].label;
        S.plan.pts.splice(i, 1);
        S.selStop = null;
        labelPoints();
        if (!quiet) toast('Quitada «' + (lb || 'parada') + '» (Ctrl+Z / «Deshacer» la recupera)', 'info', 2500);
        if (!S.plan.pts.length) { S.plan = null; S.planSeq++; drawPlan(); renderCard(); return; }
        plan();
    }
    function moveStop(i, d) {
        var P = S.plan, j = i + d;
        if (!P || j < 0 || j >= P.pts.length) return;
        snap();
        var x = P.pts[i]; P.pts[i] = P.pts[j]; P.pts[j] = x;
        S.selStop = j;
        labelPoints();
        plan();
    }
    function undoPoint() { undo(); }
    function plan() {
        var P = S.plan;
        if (!P || (!P.pts.length && !P.loaded)) { drawPlan(); renderCard(); return; }
        var req = P.loaded ? clone(P.loaded.req) : { waypoints: P.pts.map(function (p) { return p.ll; }),
            labels: P.pts.map(function (p) { return p.label; }), kinds: P.pts.map(function (p) { return p.kind; }) };
        req.allow_inferred = inferredOn();
        var seq = ++S.planSeq;
        P.busy = true;
        renderCard();
        api('/api/plan', req).then(function (r) {
            if (seq !== S.planSeq || S.plan !== P) return;
            P.busy = false;
            P.res = r;
            drawPlan();
            // the whole route in view once per plan (a destination tapped near the edge, a building, the lab); later
            // re-plans (a stop dragged, an option) leave the view where the operator put it
            if (r.success && (P.fit || (!P.fitted && !map.getBounds().contains(L_.preview.getBounds())))) {
                fitView(L_.preview.getBounds().extend(S.live && S.live.pose ? L.latLng(S.live.pose.lat, S.live.pose.lon) : L_.preview.getBounds().getCenter()));
                P.fit = false;
            }
            if (r.success) P.fitted = true;
            renderCard();
        });
    }
    function planKey() { var P = S.plan; return P ? JSON.stringify([P.pts.map(function (p) { return p.ll; }), P.loaded ? P.loaded.name : null]) : ''; }
    function drawPlan() {
        L_.wps.clearLayers();
        if (L_.heading) L_.heading.clearLayers();
        L_.preview.setLatLngs([]);
        L_.previewMarks.clearLayers();
        L_.prevPreview.setLatLngs([]);
        var P = S.plan;
        if (!P) return;
        var r = P.res || {}, pts = (r.points && r.points.length === P.pts.length) ? r.points : [];
        if (r.success && r.route) {
            var ll = r.route.features[0].geometry.coordinates.map(function (c) { return [c[1], c[0]]; });
            L_.preview.setLatLngs(ll);
            alongMarks(ll, r.route.features[0].properties || {}, L_.previewMarks);
        }
        if (S.prevRes && adv() && S.prevRes.key === planKey()) L_.prevPreview.setLatLngs(S.prevRes.ll);
        if (P.loaded && !P.pts.length) {
            (P.loaded.waypoints || []).forEach(function (w, i) {
                L.marker(w, { interactive: false, icon: L.divIcon({ className: 'wp-icon lvl-ok', iconSize: [22, 22], iconAnchor: [11, 11], html: String(i + 1) }) }).addTo(L_.wps);
            });
        }
        P.pts.forEach(function (p, i) {
            var sp = pts[i], lvl = sp ? sp.level : 'ok';
            if (r.point === i && !r.success) lvl = 'far';
            var txt = P.pts.length === 1 && !(S.pick && S.pick.multi) ? '⚑' : String(i + 1);
            var m = L.marker(p.ll, { icon: L.divIcon({ className: 'wp-icon lvl-' + lvl, iconSize: [24, 24], iconAnchor: [12, 12], html: txt }),
                                     draggable: true, zIndexOffset: 500 });
            m.on('dragstart', function () { snap(); });
            m.on('dragend', function (ev) {
                var q = ev.target.getLatLng();
                P.pts[i] = { ll: [q.lat, q.lng], kind: 'click' };
                if (P.pts.length === 1) P.target = null;
                S.selStop = i;
                labelPoints();
                plan();
            });
            // right click (desktop) / long press (phone): remove this stop (undoable)
            m.on('contextmenu', function (ev) { if (ev.originalEvent) L.DomEvent.stop(ev.originalEvent); removePoint(i); });
            m.on('click', function () { S.selStop = i; S.cardSig = ''; renderCard(); });
            m.bindTooltip((p.label || 'Punto') + (P.pts.length > 1 ? ' · clic derecho / pulsación larga: quitar' : ''), { direction: 'auto', offset: [0, -12] });
            m.addTo(L_.wps);
            if (sp && sp.dist_m >= 0.5) {
                var s = [sp.lat, sp.lon], col = SNAP_COLOR[sp.level] || '#3fb950';
                L.polyline([p.ll, s], { color: col, weight: 2, dashArray: '3 5', opacity: 0.95, interactive: false }).addTo(L_.wps);
                var cm = L.circleMarker(s, { radius: 6, color: '#fff', weight: 2, fillColor: col, fillOpacity: 1, interactive: false }).addTo(L_.wps);
                if (sp.dist_m >= 3) cm.bindTooltip(fmt(sp.dist_m, 0, ' m'), { permanent: true, direction: 'right', className: 'snap-tip lvl-' + sp.level, offset: [6, 0] });
            }
        });
        drawHeading();
    }
    // Final heading: a handle beside the destination; drag it to where the robot should face on arrival
    function headingPoint(ll, deg, px) {
        var a = map.latLngToLayerPoint(ll), r = deg === null ? 0 : deg * Math.PI / 180;
        return map.layerPointToLatLng(L.point(a.x + px * Math.cos(r), a.y - px * Math.sin(r)));
    }
    function drawHeading() {
        var P = S.plan;
        if (L_.heading) { L_.heading.clearLayers(); } else { L_.heading = L.layerGroup().addTo(map); }
        if (!P || P.loaded || !P.pts.length || !(P.res && P.res.success) || PHONE) return;      // the final heading: desktop only
        var r = P.res, last = P.pts.length - 1, sp = r.points && r.points[last];
        var dest = sp ? [sp.lat, sp.lon] : P.pts[last].ll, fy = P.finalYaw;
        if (fy !== null && fy !== undefined) {
            L.polyline([dest, headingPoint(dest, fy, 34)], { color: '#f0883e', weight: 4, interactive: false }).addTo(L_.heading);
        }
        var h = L.marker(headingPoint(dest, fy === null || fy === undefined ? 0 : fy, 40), { draggable: true, zIndexOffset: 700,
            icon: L.divIcon({ className: 'heading-handle' + (fy === null || fy === undefined ? '' : ' set'), iconSize: [26, 26], iconAnchor: [13, 13],
                              html: fy === null || fy === undefined ? '↻' : '<span style="display:inline-block;transform:rotate(' + (-fy) + 'deg)">➜</span>' }) });
        h.bindTooltip(fy === null || fy === undefined ? 'Rumbo final: arrastra hacia donde debe mirar al llegar' : 'Rumbo final ' + Math.round(fy) + '° (arrastra para cambiarlo)', { direction: 'right', offset: [12, 0] });
        h.on('dragstart', function () { snap(); });
        h.on('drag', function (ev) { var q = ev.target.getLatLng(); P.finalYaw = Math.round(headingDeg(dest, [q.lat, q.lng])); });
        h.on('dragend', function () { drawHeading(); S.cardSig = ''; renderCard(); });
        h.addTo(L_.heading);
    }
    function clearPlan(keepUi) {
        if (S.plan) snap();
        S.choose = null;
        S.plan = null;
        S.prevRes = null;
        S.saveOpen = false;
        S.planSeq++;
        drawPlan();
        if (!keepUi && S.ui === 'pick') setUi(null); else renderCard();
    }
    // Light confirmation only for long routes or routes with not-yet-driven edges (item 9)
    function routeCheck(r) {
        var t = '';
        if ((r.length_m || 0) > 500) t += T(ES.ask.long, { m: Math.round(r.length_m), min: Math.round((r.eta_s || 0) / 60) });
        if ((r.inferred_length_m || 0) > 0.5) t += T(ES.ask.inferred, { m: Math.round(r.inferred_length_m) });
        return t;
    }
    function goRequest(P) {
        var req = clone(P.res.request);
        req.allow_inferred = inferredOn();
        var ms = $('max-speed').value;
        if (ms) req.max_speed = parseFloat(ms);
        if (P.finalYaw !== null && P.finalYaw !== undefined && !P.loaded) req.final_yaw_deg = P.finalYaw;
        return req;
    }
    function go(arm) {
        var P = S.plan, r = P && P.res;
        if (!r || !r.success || P.sending) return;
        var extra = routeCheck(r);
        if (arm) {
            if (!window.confirm(T(ES.ask.arm_go, { dl: DL, extra: extra, replace: routeActive() ? ' La ruta en marcha se pausa y se sustituye.' : '' }))) return;
        } else if (extra && !window.confirm(T(ES.ask.go_check, { extra: extra.trim() }))) return;
        var req = goRequest(P);
        req.ui = { pts: P.pts, target: P.target, finalYaw: P.finalYaw, multi: P.pts.length > 1, title: routeTitle(P),    // for «Reintentar» (any browser)
                   loaded: P.loaded ? { name: P.loaded.name, req: P.loaded.req, how: P.loaded.how, waypoints: P.loaded.waypoints } : null };
        P.sending = true;
        renderCard();
        (arm ? command('/api/arm_and', { then: 'go', request: req }) : command('/api/go', req)).then(function (res) {
            P.sending = false;
            if (res.success) S.lastGo = { request: req, ui: req.ui };      // (a newer server also sends it to every browser)
            if (res.success && S.plan === P) { S.hist = []; clearPlan(true); S.hist = []; setUi(null); followResume(); } else renderCard();
        });
    }
    function routeTitle(P) {
        if (P.loaded) return 'Ruta guardada «' + P.loaded.name + '»';
        if (P.target && P.target.title) return P.target.title;
        if (P.target && P.target.name) return /^el /.test(P.target.name) ? 'Ruta al ' + P.target.name.slice(3) : 'Ruta a ' + P.target.name;
        return P.pts.length > 1 ? 'Ruta con ' + P.pts.length + ' paradas' : 'Ruta al destino';
    }

    // Building / entrance / marked point targets
    function entranceTarget(f) {
        var userE = S.pois.filter(function (p) { return p.kind === 'entrada' && p.building && p.building.osm_id === f.properties.osm_id; });
        if (userE.length) return { ll: [userE[0].lat, userE[0].lon], how: 'Destino: entrada marcada «' + userE[0].name + '»', label: userE[0].name };
        var osmE = S.entrances.filter(function (e) { return e.properties.building === f.properties.osm_id && ['emergency', 'exit'].indexOf(e.properties.entrance) < 0; });
        osmE.sort(function (a, b) { return (a.properties.entrance === 'main' ? 0 : 1) - (b.properties.entrance === 'main' ? 0 : 1); });
        if (osmE.length) {
            var c = osmE[0].geometry.coordinates, main = osmE[0].properties.entrance === 'main';
            return { ll: [c[1], c[0]], how: 'Destino: ' + (main ? 'entrada principal' : 'entrada') + ' (OSM)', label: main ? 'Entrada principal' : 'Entrada' };
        }
        return null;
    }
    // A building without an entrance goes to the nearest driven path point: up to 40 m from the building it is «the
    // building»; 40-100 m «lo más cerca posible» (said in the title); farther it is refused (as a far tap)
    var BLD_NEAR_M = 40;
    function buildingTargetText(p) {
        var f = buildingById(p.osm_id), e = f ? entranceTarget(f) : null;
        if (e) return e.how;
        if (!p.goal) return 'Sin camino recorrido cerca';
        if (p.goal.dist_m > (CFG.snap_max_m || 100)) return 'El camino recorrido más cercano queda a ' + fmt(p.goal.dist_m, 0) + ' m: el robot no puede llegar';
        return p.goal.dist_m > BLD_NEAR_M ? 'Lo más cerca posible: a ' + fmt(p.goal.dist_m, 0) + ' m del edificio' : 'Destino: el camino recorrido junto al edificio';
    }
    function goBuilding(f) {
        if (typeof f === 'number') f = buildingById(f);
        if (!f) return;
        map.closePopup();
        closeMenu();
        var p = f.properties, e = entranceTarget(f);
        if (e) { startPlan([{ ll: e.ll, kind: 'entrance', label: e.label }], { name: p.name, how: e.how }); return; }
        if (!p.goal) { toast(p.name + ': no hay ningún camino recorrido cerca todavía', 'warning', 7000); return; }
        var d = p.goal.dist_m || 0;
        if (d > (CFG.snap_max_m || 100)) {
            toast(p.name + ': el camino recorrido más cercano queda a ' + fmt(d, 0) + ' m del edificio: el robot no puede llegar', 'warning', 8000);
            return;
        }
        var near = d > BLD_NEAR_M;
        startPlan([{ ll: [p.goal.lat, p.goal.lon], kind: 'building', label: p.name }], { name: p.name,
            title: near ? 'Lo más cerca posible: a ' + fmt(d, 0) + ' m de ' + p.name : null,
            how: near ? 'Destino: el punto del camino recorrido más cercano al edificio (no hay camino recorrido más cerca).' :
                        'Destino: el camino recorrido junto al edificio (a ' + fmt(d, 0) + ' m).' });
    }
    function goEntrance(id) {
        var e = S.entrances.filter(function (x) { return x.properties.osm_id === id; })[0];
        if (!e) return;
        map.closePopup();
        var b = e.properties.building ? buildingById(e.properties.building) : null, c = e.geometry.coordinates;
        startPlan([{ ll: [c[1], c[0]], kind: 'entrance', label: 'Entrada' }], { name: b ? b.properties.name : 'la entrada', how: 'Destino: entrada (OSM)' });
    }
    function goPoi(id, name, warn2) {
        var p = typeof id === 'string' ? poiById(id) : id;
        if (!p) return;
        map.closePopup();
        closeMenu();
        var how = { home: 'Destino: aparcamiento del laboratorio',
                    entrada: 'Destino: entrada marcada', puerta: 'Destino: puerta marcada' }[p.kind] || 'Destino: punto marcado';
        var warn = warn2 || (p.kind === 'home' ? p.note : null);
        if (adv() && (p.placed === 'keyframes' || p.placed === 'latlon')) how += ' (marcado en el mapa ' + p.map_version + ')';
        startPlan([{ ll: [p.lat, p.lon], kind: 'poi', label: p.name }], { name: name || p.name, how: how, warn: warn });
    }
    function goLab() {
        closeMenu();
        var home = S.pois.filter(function (p) { return p.kind === 'home'; })[0];
        if (home) {
            goPoi(home, 'el laboratorio', 'El último tramo es un pasillo estrecho: irá despacio y se parará si hay algo en medio.');
            return;
        }
        toast('No hay ningún punto «Laboratorio» marcado (Marcar → Punto, tipo Laboratorio)', 'warning', 7000);
    }

    // Hover preview of the snapped point (desktop)
    function onMouseMove(e) {
        var ll = [e.latlng.lat, e.latlng.lng], r = S.reloc;
        if (S.ui === 'reloc' && r && r.step === 1 && r.line) r.line.setLatLngs([r.pos, ll]);
        if (S.ui !== 'pick' || L.Browser.mobile) return;
        clearTimeout(S.hoverT);
        S.hoverT = setTimeout(function () {
            if (S.hoverBusy || S.ui !== 'pick') return;
            S.hoverBusy = true;
            api('/api/snap', { lat: ll[0], lon: ll[1], allow_inferred: inferredOn(), hover: true }).then(function (res) {
                S.hoverBusy = false;
                L_.ghost.clearLayers();
                if (!res.success || S.ui !== 'pick' || !res.points || !res.points[0]) return;
                var sp = res.points[0], col = SNAP_COLOR[sp.level];
                L.polyline([ll, [sp.lat, sp.lon]], { color: col, weight: 1.5, dashArray: '2 4', opacity: 0.8, interactive: false }).addTo(L_.ghost);
                L.circleMarker([sp.lat, sp.lon], { radius: 5, color: col, weight: 2, fillOpacity: 0.3, interactive: false })
                    .bindTooltip(sp.level === 'far' ? 'demasiado lejos (' + fmt(sp.dist_m, 0, ' m') + ')' : fmt(sp.dist_m, 0, ' m'), { direction: 'right', className: 'snap-tip lvl-' + sp.level })
                    .addTo(L_.ghost).openTooltip();
            });
        }, 140);
    }

    // ── Modes of the map (picking, relocalizing, marking) ─────────────
    function poiDirtyOk() {      // leaving the point being edited / created: ask when it has unsaved changes
        if (S.ui !== 'poi' || !S.poi || !S.poi.dirty) return true;
        return window.confirm(T(ES.ask.poi_discard, { name: (S.poi.edit && S.poi.edit.name) || $('poi-name').value || 'nuevo punto' }));
    }
    function editBanner() {
        var b = $('edit-banner'), P = S.poi;
        b.hidden = !(S.ui === 'poi' && P);
        if (b.hidden) return;
        var nm = P.edit ? P.edit.name : ($('poi-name').value || 'nuevo punto'), door = $('poi-kind').value === 'puerta';
        var step = P.step === 'place' ? 'toca el sitio en el mapa' : P.step === 'doorA' ? 'toca un lado del hueco (A)' : P.step === 'doorB' ? 'ahora el otro lado (B)' :
                   door ? 'arrastra A / B o «Rehacer lados»' : 'arrastra la marca; tocar el mapa la mueve';
        $('edit-title').textContent = (P.edit ? '✎ Editando: «' + nm + '»' : '✚ Nuevo: ' + (KIND_ES[$('poi-kind').value] || 'punto').toLowerCase()) + (P.dirty ? ' · sin guardar' : '') + ' — ' + step;
    }
    function setUi(mode, opt) {
        opt = opt || {};
        if (S.ui === 'poi' && mode !== 'poi' && !opt.force && !poiDirtyOk()) return false;
        if ((mode === 'reloc' || mode === 'poi') && S.ui !== mode && S.ui !== 'reloc' && S.ui !== 'poi')
            S.uiPrev = { ui: S.ui === 'pick' ? 'pick' : null, multi: !!(S.pick && S.pick.multi) };
        if (mode !== 'reloc') { S.reloc = null; L_.reloc.clearLayers(); }
        if (mode !== 'poi') { S.poi = null; L_.poiEdit.clearLayers(); }
        L_.ghost.clearLayers();
        S.ui = mode;
        S.pick = mode === 'pick' ? { multi: !!opt.multi } : null;
        if (mode === 'reloc') S.reloc = { step: 0, sim: !!opt.sim };
        map.getContainer().classList.toggle('picking', !!mode);       // marked points and the robot: not tappable then
        if (mode) followPause();
        var tg = $('t-goto'), tm = $('t-mark');
        if (tg) tg.classList.toggle('active', mode === 'pick');
        if (tm) tm.classList.toggle('active', mode === 'poi');
        hint();
        drawPlan();
        renderCard();
        editBanner();
        return true;
    }
    function uiBack(opt) {         // after relocalizing / marking a point: back to the route being prepared, as it was
        var p = S.uiPrev || {};
        S.uiPrev = null;
        return setUi(S.plan && p.ui === 'pick' ? 'pick' : null, L.extend({ multi: p.multi }, opt || {}));
    }
    function hint() {
        var h = '', r = S.reloc, P = S.poi;
        if (S.ui === 'reloc') h = r && r.step === 1 ? 'Ahora toca hacia dónde mira' : r && r.step === 2 ? 'Listo: «' + (r.sim ? 'Recolocar' : 'Enviar pose') + '» (otro toque: otra posición)' :
                                  (r && r.sim ? 'Toca dónde poner el robot (simulación)' : 'Toca dónde está el robot');
        else if (S.ui === 'pick') h = S.pick && S.pick.multi ? 'Toca las paradas en orden' : 'Toca el destino';
        else if (S.ui === 'poi' && P) h = P.step === 'doorA' ? 'Toca un lado de la puerta (A)' : P.step === 'doorB' ? 'Ahora toca el otro lado (B)' : P.step === 'place' ? 'Toca el sitio' : '';
        $('map-hint').hidden = !h;
        $('map-hint').textContent = h;
    }
    function onMapClick(e) {
        var open = ['goto-menu', 'mark-menu', 'lay-panel', 'help-pop'].some(function (id) { return $(id) && !$(id).hidden; });
        closeMenu();
        layerPanel(false);
        if (open && e.originalEvent) return;
        var ll = [e.latlng.lat, e.latlng.lng], now = Date.now();
        if (S.ui === 'pick') addPoint(ll);
        else if (S.ui === 'reloc') relocClick(ll);
        else if (S.ui === 'poi') poiClick(ll);
        else if (now - S.clickSkipT < 500 || now - S.popT < 500) return;      // a building's popup, or closing a popup
        else if (!S.plan && !S.choose) { setUi('pick'); addPoint(ll); }         // idle: a tap chooses the destination
        else if (S.plan && !S.plan.loaded && !(S.pick && S.pick.multi)) toast('Para mover el destino: «Cambiar destino» o arrastra la marca', 'info', 3000);
    }

    // Relocalization: position, then heading
    function relocClick(ll) {
        var r = S.reloc;
        if (!r) return;
        if (r.step === 0 || r.step === 2) {
            L_.reloc.clearLayers();
            r.pos = ll; r.step = 1; r.yaw = null;
            L.circleMarker(ll, { radius: 7, color: '#d29922', fillOpacity: 0.8, interactive: false }).addTo(L_.reloc);
            r.line = L.polyline([ll, ll], { color: '#d29922', weight: 4, interactive: false }).addTo(L_.reloc);
        } else {
            r.yaw = headingDeg(r.pos, ll); r.step = 2;
            r.line.setLatLngs([r.pos, ll]);
        }
        hint();
        renderCard();
    }
    function relocSend(withYaw) {
        var r = S.reloc;
        if (!r || !r.pos) return;
        var body = { lat: r.pos[0], lon: r.pos[1] };
        if (withYaw && r.yaw !== null) body.yaw_deg = r.yaw;
        command(r.sim ? '/api/sim/teleport' : '/api/relocalize', body).then(function (res) { if (res.success && S.ui === 'reloc') uiBack(); });
    }

    // Marking (Marcar → Puerta / Obstáculo / Punto, or right click / long press: a point): a door is exactly two new taps,
    // one on each side of the doorway (A, B; centre = midpoint, the map zooms in first); other kinds: one tap, then the
    // form. A tap after a door's sides never moves it (drag A / B or «Rehacer lados»).
    function ensureKinds() {
        var sel = $('poi-kind');
        if (sel && !sel.querySelector('option[value=obstaculo]')) {
            var o = document.createElement('option'); o.value = 'obstaculo'; o.textContent = 'Obstáculo (solo se dibuja)';
            sel.insertBefore(o, sel.querySelector('option[value=punto]') || null);
        }
    }
    function mid(a, b) { return [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2]; }
    function startPoi(existing, ll, kind) {
        closeMenu();
        map.closePopup();
        if (S.ui === 'poi' && !poiDirtyOk()) return;
        setUi('poi', { force: true });
        S.poi = { step: 'place', ll: null, ends: null, a: null, edit: existing || null, dirty: false };
        var P = S.poi;
        ensureKinds();
        if (existing) {
            P.step = 'form';
            P.ll = [existing.lat, existing.lon];
            P.ends = existing.ends ? clone(existing.ends) : null;
            $('poi-name').value = existing.name || '';
            $('poi-kind').value = existing.kind || 'punto';
            $('poi-door').value = existing.door || 'auto';
            $('poi-glass').checked = !!existing.glass;
            $('poi-radius').value = existing.radius_m || 5;
            drawPoi();
            if (P.ll) map.panTo(P.ll);
        } else {
            $('poi-kind').value = kind || 'punto';
            $('poi-name').value = '';
            $('poi-door').value = 'auto';
            $('poi-glass').checked = false;
            if ((kind || 'punto') === 'puerta') {
                P.step = 'doorA';
                map.setView(ll || map.getCenter(), Math.max(map.getZoom(), 20));
            } else if (ll) poiClick(ll);
        }
        followPause();
        hint();
        S.cardSig = '';
        renderCard();
        editBanner();
    }
    function poiRedo() {               // the door's sides again: two new taps
        var P = S.poi;
        if (!P) return;
        P.step = 'doorA'; P.a = null; P.ends = null; P.dirty = true;
        if (map.getZoom() < 20) map.setView(P.ll || map.getCenter(), 20);
        drawPoi(); hint(); S.cardSig = ''; renderCard(); editBanner();
    }
    function poiClick(ll) {
        var P = S.poi;
        if (!P) return;
        var door = $('poi-kind').value === 'puerta';
        if (P.step === 'doorA') {
            P.a = ll; P.step = 'doorB';
        } else if (P.step === 'doorB') {
            P.ends = [P.a, ll]; P.ll = mid(P.a, ll); P.a = null; P.step = 'form';
            if (!$('poi-name').value) { var nb = nearestBuilding(P.ll, 25); $('poi-name').value = 'Puerta' + (nb ? ' ' + nb.f.properties.name : ''); }
        } else if (P.step === 'form' && door && P.ends) {
            toast('Para corregir la puerta: arrastra A o B, o «Rehacer lados»', 'info', 3000);
            return;
        } else {
            P.ll = ll;
            if (P.step === 'place' && !$('poi-name').value && $('poi-kind').value === 'obstaculo') $('poi-name').value = 'Obstáculo';
            P.step = 'form';
        }
        P.dirty = true;
        drawPoi();
        hint();
        S.cardSig = '';
        renderCard();
        editBanner();
    }
    function doorWarn(P) {
        if (!P || !P.ends || $('poi-kind').value !== 'puerta') return '';
        var w = distM(P.ends[0], P.ends[1]);
        return w < ROBOT_W + 0.2 ? 'Puerta de ' + fmt(w, 2, ' m') + ': más estrecha que el robot (' + fmt(ROBOT_W, 2, ' m') + ') + 0.2 m. ¿Has marcado bien los lados? «Rehacer lados» y toca un lado y el otro del hueco.' : '';
    }
    function drawPoi() {
        L_.poiEdit.clearLayers();
        var P = S.poi;
        if (P && P.edit) {                              // where it is saved now (dashed ring) while it is being edited
            L.circleMarker([P.edit.lat, P.edit.lon], { radius: 19, color: '#f0883e', weight: 2, dashArray: '4 4', fill: false, interactive: false })
                .bindTooltip('Posición guardada de «' + P.edit.name + '»', { direction: 'top' }).addTo(L_.poiEdit);
        }
        editBanner();
        if (!P) return;
        if (P.a) L.marker(P.a, { interactive: false, icon: L.divIcon({ className: 'door-end lbl', iconSize: [22, 22], iconAnchor: [11, 11], html: 'A' }) }).addTo(L_.poiEdit);
        if (!P.ll) return;
        if (P.ends) {
            L.polyline(P.ends, { color: doorWarn(P) ? '#f0883e' : '#39c5cf', weight: 5, interactive: false, dashArray: $('poi-glass').checked ? '6 4' : null }).addTo(L_.poiEdit);
            P.ends.forEach(function (e, k) {               // the door's sides: drag to correct its width
                var h = L.marker(e, { draggable: true, zIndexOffset: 650, icon: L.divIcon({ className: 'door-end lbl', iconSize: [22, 22], iconAnchor: [11, 11], html: k ? 'B' : 'A' }) });
                h.bindTooltip('Lado ' + (k ? 'B' : 'A') + ' de la puerta: arrástralo', { direction: 'top', offset: [0, -8] });
                h.on('drag', function (ev) { var q = ev.target.getLatLng(); P.ends[k] = [q.lat, q.lng]; P.dirty = true; });
                h.on('dragend', function () { P.ll = mid(P.ends[0], P.ends[1]); drawPoi(); S.cardSig = ''; renderCard(); });
                h.addTo(L_.poiEdit);
            });
        }
        var m = L.marker(P.ll, { draggable: true, zIndexOffset: 600, icon: L.divIcon({ className: 'poi-icon editing', iconSize: [30, 30], iconAnchor: [15, 15], html: P.edit ? '✎' : '✚' }) });
        m.on('dragend', function (ev) {
            var q = ev.target.getLatLng(), d = [q.lat - P.ll[0], q.lng - P.ll[1]];
            P.ll = [q.lat, q.lng];
            P.dirty = true;
            if (P.ends) P.ends = P.ends.map(function (e) { return [e[0] + d[0], e[1] + d[1]]; });   // the door moves whole
            drawPoi(); S.cardSig = ''; renderCard();
        });
        m.addTo(L_.poiEdit);
    }
    function poiInfo() {
        var P = S.poi;
        if (!P || !P.ll) return '';
        var nb = nearestBuilding(P.ll, 30), kind = $('poi-kind').value, t = [];
        t.push(nb ? 'Edificio: ' + nb.f.properties.name + (nb.d > 0.5 ? ' (a ' + fmt(nb.d, 0) + ' m)' : '') : 'Sin edificio cerca');
        if (kind === 'puerta') t.push(P.ends ? 'ancho ' + fmt(distM(P.ends[0], P.ends[1]), 2, ' m') : 'sin lados: «Marcar lados»');
        if (kind === 'obstaculo') t.push('se dibuja para todos; el planificador no lo usa');
        return t.join(' · ');
    }
    function poiSave() {
        var P = S.poi;
        if (!P || !P.ll) return;
        var name = $('poi-name').value.trim();
        if (!name) { toast('Ponle un nombre al punto', 'info'); $('poi-name').focus(); return; }
        var nb = nearestBuilding(P.ll, 30), body = { name: name, kind: $('poi-kind').value, lat: P.ll[0], lon: P.ll[1] };
        if (P.edit) { body.id = P.edit.id; if (P.edit.note) body.note = P.edit.note; }
        if (nb) body.building = { osm_id: nb.f.properties.osm_id, name: nb.f.properties.name };
        if (body.kind === 'estrecho') body.radius_m = parseFloat($('poi-radius').value) || 5;
        if (body.kind === 'puerta') {
            body.door = $('poi-door').value;
            if ($('poi-glass').checked) body.glass = true;
        }
        if (body.kind === 'puerta' && !P.ends && !P.edit) { toast('Marca los dos lados de la puerta (A y B)', 'info'); return; }
        if (body.kind === 'puerta' && P.ends) {
            body.ends = P.ends;
            body.width_m = Math.round(distM(P.ends[0], P.ends[1]) * 100) / 100;
            body.heading_deg = Math.round(headingDeg(P.ends[0], P.ends[1]) * 10) / 10;
        }
        command('/api/pois', body).then(function (r) { if (r.success) { if (S.poi) S.poi.dirty = false; if (S.ui === 'poi') uiBack({ force: true }); loadPois(); } });
    }

    // ── The action card ───────────────────────────────────────────────
    function A(action, label) { return { action: action, label: label }; }
    function liveArmed() { var g = S.live && S.live.gate; return g ? g.armed : undefined; }
    function routeActive() {
        var st = S.live && S.live.mission && S.live.mission.state;
        return !!st && ['IDLE', 'SUCCEEDED', 'FAILED', 'CANCELED', 'REFUSED'].indexOf(st) < 0;
    }
    function planCard() {
        var P = S.plan, r = P.res, title = routeTitle(P), multi = S.pick && S.pick.multi;
        var clear = A('clear', 'Descartar ruta'), undo = S.hist.length ? [A('undo', 'Deshacer')] : [];
        var stops = !P.loaded && P.pts.length ? 'stops' : null;
        if (!r || (P.busy && !r.success)) return { key: 'planning', level: 'info', title: title + ': calculando…', secondary: undo.concat([clear]), stops: stops };
        var notes = (r.notes || []).map(function (n) { return { level: n.level || 'warn', text: n.text }; });
        if (!r.success) return { key: 'plan_error', level: 'bad', title: 'No se puede ir ahí', text: r.message, lines: notes, secondary: undo.concat([clear]), stops: stops };
        var lines = [], sec = [], armed = liveArmed();
        var how = P.target && P.target.how ? P.target.how + (P.target.warn ? (/[.:!?]$/.test(P.target.how) ? ' ' : '. ') + P.target.warn : '') : (P.target && P.target.warn) || '';
        if (how) lines.push({ level: P.target.warn ? 'warn' : 'info', text: how });
        if (P.loaded) lines.push({ level: 'info', text: 'Ruta guardada: ' + P.loaded.how });
        lines = lines.concat(notes).concat(alongLines(r.route && r.route.features[0] ? r.route.features[0].properties || {} : {}));
        if (S.prevRes && adv() && S.prevRes.key === planKey()) lines.push({ level: 'info', text: (S.prevRes.ai ? 'Con' : 'Sin') + ' tramos no recorridos: ' + fmt(S.prevRes.length_m, 0) +
                                                    ' m (gris) · ahora ' + (inferredOn() ? 'con' : 'sin') + ' ellos: ' + fmt(r.length_m, 0) + ' m' });
        if (armed === false) lines.push({ level: 'warn', text: 'Desarmado: «ARMAR Y ENVIAR» para que se mueva, o «Enviar en seco» para probar sin moverlo.' });
        if (S.husky && S.husky.e_stop) lines.push({ level: 'warn', text: 'La seta de emergencia está pulsada: no se moverá hasta soltarla.' });
        if (routeActive()) lines.push({ level: 'info', text: 'Hay una ruta en marcha: enviar esta la sustituye.' });
        if (P.finalYaw !== null && P.finalYaw !== undefined && !P.loaded) lines.push({ level: 'info', text: 'Al llegar gira en el sitio hacia la flecha, si hay sitio.' });
        if (multi) lines.push({ level: 'info', text: 'Toca el mapa para añadir paradas; arrastra los números para moverlas.' });
        if (!P.loaded && !multi) sec.push(A('change_dest', 'Cambiar destino'));
        if (!P.loaded && !multi && adv()) sec.push(A('add_stop', '+ parada'));
        sec = sec.concat(undo);
        if (adv()) sec.push(A('save_open', 'Guardar'));
        if (P.loaded && adv()) sec.push(A('route_delete', '🗑 Borrar guardada'));
        sec.push(clear);
        var inf = r.inferred_length_m || 0, primary;
        if (P.sending) primary = null;
        else if (armed === false) { primary = A('arm_go', 'ARMAR Y ENVIAR'); sec.unshift(A('go_dry', 'Enviar en seco')); }
        else primary = A('go', 'ENVIAR RUTA');
        var bad = (r.route && r.route.features[0] && ((r.route.features[0].properties || {}).doors || []).some(doorTooNarrow));
        return { key: 'preview', level: bad ? 'warn' : 'ok', title: title,
                 text: fmt(r.length_m, 0) + ' m · ' + mmss(r.eta_s) + ' · ' + (inf > 0.5 ? 'incluye ' + fmt(inf, 0) + ' m por tramos no recorridos' : 'todo por caminos recorridos'),
                 lines: lines, primary: primary, secondary: sec, extra: S.saveOpen ? 'save' : null, stops: stops };
    }
    function chooseCard() {
        var c = S.choose, nm = (c.target && c.target.name) || c.pts[0].label || 'este sitio';
        return { key: 'choose', level: 'info', title: '¿Añadir «' + nm + '» a la ruta o ir solo ahí?',
                 text: 'Estás preparando una ruta con ' + S.plan.pts.length + ' paradas.',
                 primary: A('choose_add', 'Añadir como parada'), secondary: [A('choose_replace', 'Ir solo aquí (sustituye la ruta)'), A('choose_cancel', 'Cancelar')], stops: 'stops' };
    }
    function pickCard() {
        if (S.pick.multi) return { key: 'pick', level: 'info', title: 'Ruta con paradas: toca las paradas en orden',
            text: 'La última es el destino. Mejor sobre los caminos verdes: un toque lejos se ajusta al camino más cercano y se avisa.',
            secondary: (S.hist.length ? [A('undo', 'Deshacer')] : []).concat([A('pick_cancel', 'Cancelar')]) };
        return { key: 'pick', level: 'info', title: 'Toca el destino en el mapa',
                 text: 'Mejor sobre un camino verde (recorrido). Si tocas lejos, se ajusta al punto más cercano del camino y se avisa.',
                 secondary: (S.plan ? [] : [A('pick_multi', 'Ruta con paradas')]).concat([A('pick_cancel', 'Cancelar')]) };
    }
    function relocCard() {
        var r = S.reloc || { step: 0 };
        if (r.sim) {
            if (r.step === 0) return { key: 'reloc', level: 'info', title: 'Recolocar el robot (simulación): toca dónde ponerlo',
                text: 'Después, hacia dónde mira (o «Sin rumbo»). Solo en simulación: el robot simulado aparece ahí.', secondary: [A('reloc_cancel', 'Cancelar')] };
            return { key: 'reloc', level: 'info', title: r.step === 1 ? 'Ahora toca hacia dónde mira' : 'Posición y rumbo marcados',
                text: 'Simulación: después, «Reanudar» o envía otra ruta.', primary: r.step === 2 ? A('sim_send', 'Recolocar') : null,
                secondary: [A('sim_send', 'Sin rumbo'), A('reloc_cancel', 'Cancelar')].slice(r.step === 2 ? 1 : 0) };
        }
        if (r.step === 0) return { key: 'reloc', level: 'info', title: 'Relocalizar: toca dónde está el robot',
            text: 'Después, hacia dónde mira (o «Sin rumbo»). La localización busca alrededor (±3 m, ±20°).', secondary: [A('reloc_cancel', 'Cancelar')] };
        if (r.step === 1) return { key: 'reloc', level: 'info', title: 'Ahora toca hacia dónde mira el robot', text: 'O envía solo la posición.',
            secondary: [A('reloc_noyaw', 'Sin rumbo'), A('reloc_cancel', 'Cancelar')] };
        return { key: 'reloc', level: 'info', title: 'Posición y rumbo marcados', text: 'Tocar otra vez el mapa repite la posición.',
                 primary: A('reloc_send', 'Enviar pose'), secondary: [A('reloc_noyaw', 'Sin rumbo'), A('reloc_cancel', 'Cancelar')] };
    }
    function poiCard() {
        var P = S.poi, kind = $('poi-kind').value, kn = (KIND_ES[kind] || 'punto').toLowerCase();
        if (P.step === 'doorA' || P.step === 'doorB')
            return { key: 'poi_door', level: 'info', title: P.step === 'doorA' ? 'Puerta: toca un lado del hueco (A)' : 'Ahora toca el otro lado del hueco (B)',
                     text: 'Toca justo donde acaba el hueco por cada lado (el marco). El centro y el ancho salen de los dos toques.' + (map.getZoom() < 20 ? ' Acerca más el mapa para acertar.' : ''),
                     secondary: (P.step === 'doorB' ? [A('poi_redo', 'Rehacer lados')] : []).concat([A('poi_cancel', 'Cancelar')]) };
        if (P.step === 'place') return { key: 'poi', level: 'info', title: 'Marcar ' + kn + ': toca el sitio en el mapa',
            text: 'Se guarda con el mapa, para todos.', secondary: [A('poi_cancel', 'Cancelar')] };
        var sec = [];
        if (kind === 'puerta') sec.push(A('poi_redo', P.ends ? 'Rehacer lados' : 'Marcar lados'));
        sec.push(A('poi_cancel', 'Cancelar'));
        if (P.edit) sec.push(A('poi_delete', '🗑 Borrar'));
        var needSides = kind === 'puerta' && !P.ends && !P.edit;
        return { key: 'poi_form', level: 'info', title: P.edit ? 'Editar «' + P.edit.name + '»' : 'Nuevo: ' + kn,
                 text: kind === 'puerta' ? 'Arrastra A o B para ajustar un lado; la marca del centro mueve la puerta entera.' : 'Arrastra la marca para moverla; tocar el mapa la pone ahí.',
                 primary: needSides ? null : A('poi_save', P.edit ? 'Guardar cambios' : 'Guardar'), secondary: sec, extra: 'poi', info: poiInfo(), warn: doorWarn(P) };
    }
    function localCard() {
        if (S.ui === 'reloc') return relocCard();
        if (S.ui === 'poi' && S.poi) return poiCard();
        if (S.choose && S.plan) return chooseCard();
        if (S.plan && (S.plan.pts.length || S.plan.loaded)) return planCard();
        if (S.ui === 'pick') return pickCard();
        return null;
    }
    function renderCard() {
        var live = S.live && S.live.card, loc = localCard(), c;
        if (loc && loc.key === 'reloc') c = loc;
        else if (live && live.urgent) c = live;
        else c = loc || live || { key: 'wait', level: 'unknown', title: 'Esperando datos del robot…' };
        var isLive = c === live;
        if (isLive && ['idle', 'done', 'failed', 'canceled'].indexOf(c.key) >= 0 && S.routes.length) c = L.extend({ extra: 'routes' }, c);
        // a route that failed / has no way on: what to do next, as buttons (retry from here, a new destination, and in
        // simulation put the robot elsewhere)
        if (isLive && ['failed', 'no_alt', 'blocked', 'stuck'].indexOf(c.key) >= 0) {
            var nx = [];
            if (c.key === 'failed' && S.lastGo) nx.push(A('retry', 'Reintentar'));
            if (c.key === 'failed' || c.key === 'no_alt') nx.push(A('pick_new', 'Nuevo destino'));
            if (CFG.sim_teleport && adv()) nx.push(A('sim_teleport', 'Recolocar robot aquí (simulación)'));
            c = L.extend({}, c, { primary: c.primary || (nx.length && nx[0].action === 'retry' ? nx.shift() : null), secondary: nx.concat(c.secondary || []) });
        }
        // a dry-run route running: «Armar» pauses, arms and resumes it (one confirmation)
        if (isLive && ARM_RUN_KEYS.indexOf(c.key) >= 0 && liveArmed() === false && !(S.husky && S.husky.e_stop))
            c = L.extend({}, c, { secondary: [A('arm_run', 'Armar (pausa y sigue)')].concat(c.secondary || []) });
        // «⚑ Incidencia» is always on screen: not repeated in the card
        if (c.secondary && c.secondary.some(function (a) { return a.action === 'incident'; }))
            c = L.extend({}, c, { secondary: c.secondary.filter(function (a) { return a.action !== 'incident'; }) });
        if (viewOnly()) c = L.extend({}, c, { lines: [{ level: 'warn', text: T(ES.off.view_only, { owner: S.ctl.owner || 'otro navegador' }) }].concat(c.lines || []),
                                              secondary: [A('take', 'Tomar el control')].concat(c.secondary || []) });
        paintCard(c);
        liveStrip(!isLive && routeActive() && !!live);
    }
    var ARM_RUN_KEYS = ['following', 'narrow', 'door_wait', 'door_cross', 'door_ask', 'aligning'];
    // the route in progress while the operator prepares something else (a point, another route): state + «Pausa»
    function liveStrip(show) {
        var el = $('live-strip');
        if (!el) {
            el = document.createElement('div');
            el.id = 'live-strip'; el.className = 'live-strip'; el.setAttribute('data-help', 'live_strip');
            $('card').parentNode.insertBefore(el, $('card'));
        }
        el.hidden = !show;
        if (!show) return;
        var live = S.live.card, st = (S.live.mission || {}).state, pr = live.progress;
        var act = st === 'PAUSED' ? A('resume', 'Reanudar') : A('pause', 'Pausa');
        var t = live.title + (pr && pr.total_m ? ' · ' + fmt(pr.done_m, 0) + ' / ' + fmt(pr.total_m, 0) + ' m' : '');
        var sig = t + act.action + viewOnly();
        if (el._sig === sig) return;
        el._sig = sig;
        el.setAttribute('data-level', live.level || 'info');
        el.innerHTML = '<span class="ls-t">' + esc(t) + '</span><button type="button" class="btn btn-s act-' + act.action + '" data-action="' + act.action + '">' + act.label + '</button>';
        setAvail(el.querySelector('button'), !viewOnly(), T(ES.off.view_only, { owner: (S.ctl && S.ctl.owner) || 'otro navegador' }));
    }
    function viewOnly() { return !!(S.ctl && !S.ctl.mine && !S.ctl.free); }
    // card actions that need the control (the others: local steps, previews; STOP is not a card action)
    var CONTROLLED = ['go', 'go_dry', 'arm_go', 'arm_run', 'arm', 'resume', 'pause', 'cancel', 'door_confirm', 'accept_reroute', 'finish', 'start_nav', 'reloc_global', 'reloc_send', 'reloc_noyaw',
                      'save', 'route_delete', 'poi_save', 'poi_delete', 'sim_teleport', 'sim_send'];
    function stopRows(c) {
        var ol = $('card-stops'), P = S.plan;
        ol.hidden = !(c.stops && P && P.pts.length);
        if (ol.hidden) { ol.innerHTML = ''; return; }
        var pts = (P.res && P.res.points && P.res.points.length === P.pts.length) ? P.res.points : [], h = '';
        P.pts.forEach(function (p, i) {
            var sp = pts[i], note = sp && sp.dist_m >= 3 ? ' <small class="' + (sp.level === 'ok' ? 'muted' : 'warn-t') + '">ajustada ' + fmt(sp.dist_m, 0) + ' m</small>' : '';
            h += '<li class="stop-row' + (S.selStop === i ? ' sel' : '') + '" draggable="true" data-i="' + i + '" data-help="stop_row">' +
                 '<span class="n lvl-' + (sp ? sp.level : 'ok') + '">' + (i + 1) + '</span><span class="lb">' + esc(p.label || 'Parada ' + (i + 1)) + note + '</span>' +
                 (P.pts.length > 1 ? '<button type="button" class="btn btn-s' + (i === 0 ? ' is-off" aria-disabled="true" data-why="Ya es la primera' : '') + '" data-stop="up" data-i="' + i + '" data-help="stop_up">↑</button>' +
                 '<button type="button" class="btn btn-s' + (i === P.pts.length - 1 ? ' is-off" aria-disabled="true" data-why="Ya es la última' : '') + '" data-stop="down" data-i="' + i + '" data-help="stop_down">↓</button>' : '') +
                 '<button type="button" class="btn btn-s btn-danger" data-stop="del" data-i="' + i + '" data-help="stop_del">✕</button></li>';
        });
        if (P.pts.length === 1) h = '';                    // one destination: nothing to order (the heading row below)
        if (P.finalYaw !== null && P.finalYaw !== undefined)
            h += '<li class="stop-row heading"><span class="n">↻</span><span class="lb">Rumbo final ' + Math.round(P.finalYaw) + '°</span>' +
                 '<button type="button" class="btn btn-s btn-danger" data-stop="heading" data-help="heading_del">✕</button></li>';
        ol.innerHTML = h;
        ol.hidden = !h;
        applyHelp(ol);
    }
    function paintCard(c) {
        S.card = c;
        var card = $('card');
        var sig = JSON.stringify([c.key, c.level, c.title, c.text, c.lines, c.progress, c.extra, c.info, c.warn, c.stops, c.stops && S.plan ?
                                  [S.plan.pts.map(function (p) { return p.label; }), S.plan.res && S.plan.res.points, S.selStop, S.plan.finalYaw] : null]);
        if (sig !== S.cardSig) {
            S.cardSig = sig;
            card.setAttribute('data-level', c.level || 'unknown');
            card.setAttribute('data-key', c.key || '');
            $('card-title').textContent = c.title || '';
            $('card-text').textContent = c.text || '';
            $('card-text').hidden = !c.text;
            var pr = c.progress;
            $('card-progress').hidden = !pr;
            if (pr) {
                $('progress-bar').style.width = (pr.total_m > 0 ? Math.min(100, 100 * pr.done_m / pr.total_m) : 0) + '%';
                $('progress-text').textContent = fmt(pr.done_m, 0) + ' / ' + fmt(pr.total_m, 0) + ' m';
            }
            var ul = $('card-lines');
            ul.innerHTML = '';
            (c.lines || []).forEach(function (l) { var li = document.createElement('li'); li.setAttribute('data-level', l.level || 'info'); li.textContent = l.text; ul.appendChild(li); });
            // a long card on a phone: title, one line and the buttons; the rest behind «Más…»
            var long = (c.text || '').length > 110 || (c.lines || []).length > 1;
            card.classList.toggle('clamped', long);
            if (c.key !== S.cardKey) { card.classList.remove('expanded'); S.cardKey = c.key; }
            var more = $('card-more');
            if (!more) {
                more = document.createElement('button');
                more.type = 'button'; more.id = 'card-more'; more.className = 'card-more'; more.setAttribute('data-help', 'more');
                more.addEventListener('click', function () { $('card').classList.toggle('expanded'); more.textContent = $('card').classList.contains('expanded') ? 'Menos' : 'Más…'; });
                ul.parentNode.insertBefore(more, ul.nextSibling);
            }
            more.hidden = !long;
            more.textContent = card.classList.contains('expanded') ? 'Menos' : 'Más…';
            $('card-routes').hidden = c.extra !== 'routes';
            $('card-save').hidden = c.extra !== 'save';
            $('card-poi').hidden = c.extra !== 'poi';
            $('poi-info').textContent = c.info || '';
            $('poi-warn').hidden = !c.warn;
            $('poi-warn').textContent = c.warn || '';
            $('poi-door-fields').hidden = c.extra !== 'poi' || $('poi-kind').value !== 'puerta';
            $('poi-zone-fields').hidden = c.extra !== 'poi' || $('poi-kind').value !== 'estrecho';
            stopRows(c);
        }
        var vo = viewOnly();
        var asig = JSON.stringify([c.primary, c.secondary, vo, S.ctl && S.ctl.owner]);
        if (asig === S.actSig) return;
        S.actSig = asig;
        var why = T(ES.off.view_only, { owner: (S.ctl && S.ctl.owner) || 'otro navegador' });
        var pb = $('card-primary');
        pb.hidden = !c.primary;
        if (c.primary) {
            pb.textContent = c.primary.label;
            pb.setAttribute('data-action', c.primary.action);
            pb.className = 'btn-primary act-' + c.primary.action;
            setAvail(pb, !(vo && CONTROLLED.indexOf(c.primary.action) >= 0), why);
        } else { pb.removeAttribute('data-action'); pb.removeAttribute('title'); }
        var sd = $('card-secondary');
        sd.innerHTML = '';
        (c.secondary || []).forEach(function (a) {
            var b = document.createElement('button');
            b.type = 'button';
            b.className = 'btn act-' + a.action + (/^(cancel|route_delete|poi_delete)$/.test(a.action) ? ' btn-danger' : '') + (a.action === 'take' ? ' btn-take' : '');
            b.setAttribute('data-action', a.action);
            b.textContent = a.label;
            sd.appendChild(b);
            setAvail(b, !(vo && CONTROLLED.indexOf(a.action) >= 0), why);
        });
    }

    var ACTIONS = {
        start_nav: function () { if (window.confirm(ES.ask.start_nav)) command('/api/mode', { mode: 'nav' }); },
        resume: function () { if (window.confirm(S.stop ? ES.ask.resume_stop : ES.ask.resume)) command('/api/resume'); },
        pause: function () { command('/api/pause'); },
        cancel: function () { if (window.confirm(ES.ask.cancel)) command('/api/cancel'); },
        door_confirm: function () { if (window.confirm(ES.ask.door_confirm)) command('/api/door_confirm'); },
        accept_reroute: function () { if (window.confirm(ES.ask.accept_reroute)) command('/api/accept_reroute'); },
        incident: saveIncident,
        relocalize: function () {
            setUi('reloc');
            if (S.live && S.live.pose) map.setView([S.live.pose.lat, S.live.pose.lon], Math.max(map.getZoom(), 19));
        },
        reloc_global: function () { if (window.confirm(ES.ask.reloc_global)) command('/api/relocalize', {}); },
        reloc_send: function () { relocSend(true); },
        reloc_noyaw: function () { relocSend(false); },
        reloc_cancel: function () { uiBack(); },
        go: function () { go(false); },
        go_dry: function () { go(false); },
        arm_go: function () { go(true); },
        arm_run: armRunning,
        choose_add: chooseAdd,
        choose_replace: chooseReplace,
        choose_cancel: function () { S.choose = null; renderCard(); },
        take: takeControl,
        retry: function () {      // the last route sent (by any browser: the server keeps it), from where the robot is now
            var g = S.lastGo, u = (g && g.ui) || {};
            if (!g) return;
            if (u.pts && u.pts.length) {
                S.plan = newPlan(u.target);
                S.plan.pts = clone(u.pts); S.plan.loaded = u.loaded || null; S.plan.finalYaw = u.finalYaw === undefined ? null : u.finalYaw;
            } else if (u.loaded) { S.plan = newPlan(); S.plan.loaded = u.loaded; }
            else if (g.request && g.request.waypoints && g.request.waypoints.length) {
                var n = g.request.waypoints.length;
                S.plan = newPlan();
                S.plan.pts = g.request.waypoints.map(function (w, i) { return { ll: w, kind: 'click', label: n > 1 ? 'Parada ' + (i + 1) : 'Destino' }; });
                if (g.request.final_yaw_deg !== undefined) S.plan.finalYaw = g.request.final_yaw_deg;
            } else { toast('La última ruta no se puede repetir desde aquí (se envió como línea)', 'info'); return; }
            if (S.plan.pts.length > 1) setUi('pick', { multi: true }); else setUi(null);
            plan();
        },
        finish: function () { if (window.confirm(ES.ask.finish)) command('/api/finish'); },
        goto_lab: function () { goLab(); },
        change_dest: function () { setUi('pick'); },
        poi_redo: function () { poiRedo(); },
        pick_new: function () { clearPlan(true); setUi('pick'); },
        sim_teleport: function () { setUi('reloc', { sim: true }); },
        sim_send: function () { relocSend(true); },
        heading_clear: function () { if (S.plan) { snap(); S.plan.finalYaw = null; drawHeading(); S.cardSig = ''; renderCard(); } },
        add_stop: function () { setUi('pick', { multi: true }); },
        pick_multi: function () { setUi('pick', { multi: true }); },
        pick_cancel: function () { clearPlan(); },
        undo: undo,
        clear: function () { clearPlan(); },
        save_open: function () {
            S.saveOpen = !S.saveOpen;
            if (S.saveOpen && S.plan && !$('route-name').value) $('route-name').value = S.plan.loaded ? S.plan.loaded.name : (S.plan.target && S.plan.target.name) || '';
            renderCard();
            if (S.saveOpen) $('route-name').focus();
        },
        save: saveRoute,
        route_delete: function () { if (S.plan && S.plan.loaded) deleteRoute(S.plan.loaded.name); },
        arm: armToggle,
        poi_new: function () { startPoi(null, null, 'punto'); },
        poi_save: poiSave,
        poi_cancel: function () { if (S.poi) S.poi.dirty = false; uiBack({ force: true }); toast('Punto sin guardar: cancelado', 'info', 2000); },
        poi_delete: function () { if (S.poi && S.poi.edit) { var id = S.poi.edit.id; S.poi.dirty = false; setUi(null, { force: true }); deletePoi(id); } }
    };
    function doAction(name) { if (ACTIONS[name]) ACTIONS[name](); }
    function armToggle() {
        if (S.armed) { command('/api/arm', { armed: false }); return; }
        if (routeActive() && ['FOLLOWING', 'DETOUR', 'ALIGNING', 'HELD', 'BLOCKED', 'DOOR_WAIT', 'DOOR_CROSSING'].indexOf((S.live.mission || {}).state) >= 0) { armRunning(); return; }
        if (window.confirm(T(ES.ask.arm, { dl: DL }))) command('/api/arm', { armed: true });
    }
    function armRunning() {     // a dry-run route running: pause → arm → resume (the gate never arms while a route is driven)
        if (window.confirm(T(ES.ask.arm_run, { dl: DL }))) command('/api/arm_and', { then: 'resume' });
    }

    // ── Live state ────────────────────────────────────────────────────
    function applyLive(d) {
        S.live = d;
        var loc = d.loc || {}, mi = d.mission || {}, g = d.gate || {}, why = d.why || [];
        var ll = loc.stale ? 'bad' : (LOC_LEVEL[loc.status] || 'unknown');
        setLevel($('st-loc'), ll, loc.stale ? 'Sin localización' : (LOC_TEXT[loc.status] || 'Localización ?'),
                 'Localización: ' + (loc.status || 'sin datos') + (loc.reason ? ' — ' + loc.reason : '') + (loc.lock ? '\nbloqueo: ' + loc.lock : ''));
        var armed = g.armed;
        setLevel($('st-armed'), armed ? 'armed' : armed === false ? 'info' : 'unknown',
                 armed ? 'ARMADO' : armed === false ? 'EN SECO' : 'SIN AUTONOMÍA',
                 armed ? 'ARMADO: los comandos de la autonomía van al robot (' + (g.cmd_out || '?') + ')' :
                 armed === false ? 'EN SECO (desarmado): los comandos van a ' + (g.cmd_out || '?') + ' y no mueven el robot' :
                 'El limitador de velocidad no está en marcha: la autonomía no puede mover el robot');
        if (d.pose) {
            var p = [d.pose.lat, d.pose.lon], col = LEVEL_COLOR[loc.stale ? 'unknown' : ll];
            if (!map.hasLayer(robot.marker)) { robot.marker.addTo(map); robot.circle.addTo(map); }
            robot.marker.setLatLng(p);
            if (robot.color !== col) { robot.marker.setIcon(robotIcon(col)); robot.color = col; robot.circle.setStyle({ color: col }); }
            var svg = robot.marker.getElement() && robot.marker.getElement().querySelector('svg');
            if (svg) svg.style.transform = d.pose.yaw_deg === null ? 'scale(.6)' : 'rotate(' + (90 - d.pose.yaw_deg) + 'deg)';
            robot.circle.setLatLng(p).setRadius(Math.max(0.3, 2 * (d.pose.sxy || 0.3)));
            if (S.follow) map.panTo(p, { animate: false });
            if (S.firstPose) { S.firstPose = false; if (!S.plan && !S.ui) map.setView(p, Math.max(map.getZoom(), 18.5)); }
            $('v-sigma').textContent = d.pose.sxy !== null ? fmt(d.pose.sxy, 2, ' m') : '—';
        }
        var ul = $('why-list'); ul.innerHTML = '';
        why.forEach(function (w) { var li = document.createElement('li'); li.setAttribute('data-level', w.level); li.textContent = w.text; ul.appendChild(li); });
        var len = mi.length_m || 0, prog = mi.progress_m || 0;
        $('st-mission').textContent = mi.state ? 'Ruta: ' + (MISSION_ES[mi.state] || mi.state) + (len > 0 ? ' · ' + fmt(prog, 0) + ' / ' + fmt(len, 0) + ' m' : '') +
            (mi.cross_track_m !== null && mi.cross_track_m !== undefined ? ' · desvío ' + fmt(mi.cross_track_m, 2) + ' m' : '') : (d.nav ? '' : 'Navegación no arrancada');
        splitRoute(prog);
        drawDetour(mi);
        var ended = !mi.state || ['IDLE', 'SUCCEEDED', 'FAILED', 'CANCELED', 'REFUSED'].indexOf(mi.state) >= 0;
        if (ended !== S.routeEnded) {                  // a finished route stays on the map, greyed
            S.routeEnded = ended;
            L_.route.setStyle(ended ? { color: '#8b949e', opacity: 0.55, dashArray: '2 8', weight: 5 } : { color: '#1f6feb', opacity: 0.95, dashArray: null, weight: 7 });
        }
        $('v-cmd').textContent = g.out ? fmt(g.out[0], 2) : '—';
        $('v-real').textContent = d.speed && d.speed.v !== undefined ? fmt(d.speed.v, 2) : '—';
        $('v-limit').textContent = fmt((mi.state === 'FOLLOWING' || mi.state === 'DETOUR') ? mi.speed_limit : g.limit, 2);
        $('det-sum').textContent = d.speed && d.speed.v !== undefined ? fmt(d.speed.v, 2, ' m/s') : '';
        var dm = g.deadman || {};
        setLevel($('c-deadman'), !dm.configured ? 'info' : dm.held ? 'ok' : 'warn',
                 !dm.configured ? 'sin dead-man' : dm.held ? 'dead-man pulsado' : 'dead-man suelto', 'Dead-man de la autonomía: ' + DL);
        var joy = d.joy || {};
        setLevel($('c-joy'), joy.in_use ? 'warn' : joy.connected ? 'ok' : 'unknown', joy.in_use ? 'mando en uso' : joy.connected ? 'mando conectado' : 'mando sin datos');
        var rmi = g.reason === 'route_manager_inactive' && mi.state;
        setLevel($('c-gate'), g.reason === 'ok' ? 'ok' : (g.reason === 'stop_latched' || g.reason === 'e_stop') ? 'bad' : rmi ? (mi.state === 'BLOCKED' ? 'warn' : 'info') : g.reason ? 'warn' : 'unknown',
                 'limitador: ' + (rmi ? 'a cero (ruta ' + (MISSION_ES[mi.state] || mi.state) + ')' : (GATE_ES[g.reason] || g.reason || '?')), 'Motivo del limitador de velocidad: ' + (g.reason || 'sin datos'));
        applyHusky(d.husky);
        var latched = !!(g.stop && g.stop.latched);
        S.stop = latched;
        var sb = $('stop-btn');
        sb.classList.toggle('latched', latched);
        sb.innerHTML = latched ? 'STOP<br><small>ACTIVO</small>' : 'STOP';
        S.armed = armed;
        var ab = $('btn-arm'), running = routeActive() && ['FOLLOWING', 'DETOUR', 'ALIGNING', 'HELD', 'BLOCKED', 'DOOR_WAIT', 'DOOR_CROSSING'].indexOf(mi.state) >= 0;
        ab.textContent = armed ? 'Desarmar (pasar a en seco)' : running ? 'Armar (pausa, arma y sigue)' : 'Armar';
        ab.setAttribute('data-help', armed ? 'disarm' : 'arm');
        ab.classList.toggle('btn-armed', !!armed);
        var dmc = (g.deadman || {}).configured;
        setAvail(ab, armed !== undefined && (armed || (!latched && dmc !== false)) && !(viewOnly() && true),
                 armed === undefined ? ES.off.no_gate : viewOnly() ? T(ES.off.view_only, { owner: S.ctl.owner }) :
                 latched ? ES.off.stop_latched : ES.off.no_deadman);
        $('arm-info').textContent = armed === undefined ? 'Limitador de velocidad sin datos (¿navegación arrancada?)' :
            (armed ? 'ARMADA: sus órdenes van a los motores (' + (g.cmd_out || '?') + '). Solo se mueve con ' + DL + ' pulsado.'
                   : 'EN SECO: sus órdenes van a ' + (g.cmd_out || '?') + ' (nadie las escucha): el robot no se mueve.') + ' Velocidad máx. ' + fmt(g.max_speed, 2) + ' m/s.';
        robotSummary();
        // a route that ended: said once, when the route manager's state changes (not when an urgent card clears), and
        // not right after this page's own command (its toast said it)
        var ms = mi.state || null, END = ['SUCCEEDED', 'FAILED', 'CANCELED'];
        if (S.mstate !== undefined && ms !== S.mstate && END.indexOf(ms) >= 0 && S.mstate && END.concat(['IDLE', 'REFUSED']).indexOf(S.mstate) < 0 &&
            Date.now() - (S.cmdT || 0) > 4000 && d.card)
            toast(ms === 'SUCCEEDED' ? 'Ruta completada' : d.card.title, ms === 'SUCCEEDED' ? 'success' : ms === 'FAILED' ? 'error' : 'info', 7000);
        S.mstate = ms;
        locQuality(loc);
        renderCard();
    }
    // Avanzado → Detalles: localization quality (σ, lock and its score, registrations, last prior; σ xy over 60 s)
    function locQuality(loc) {
        var now = Date.now();
        if (loc.sigma_xy !== undefined) S.locHist.push([now, loc.stale ? null : loc.sigma_xy]);
        while (S.locHist.length && now - S.locHist[0][0] > 60000) S.locHist.shift();
        if (!adv()) return;
        var el = $('loc-q');
        if (!el) {
            el = document.createElement('div');
            el.id = 'loc-q'; el.className = 'loc-q';
            var sec = $('sec-details'), sm = sec && sec.querySelector('summary');
            if (!sm) return;
            sm.parentNode.insertBefore(el, sm.nextSibling);
        }
        if (!$('sec-details').open) return;
        var ll = loc.last_lock, lp = loc.last_prior, rows = '';
        rows += row('Localización', esc(LOC_TEXT[loc.status] || loc.status || 'sin datos') + (loc.reason ? ' · ' + esc(loc.reason) : ''));
        rows += row('σ', 'xy ' + fmt(loc.sigma_xy, 2, ' m') + ' · yaw ' + fmt(loc.sigma_yaw_deg, 1, '°'));
        rows += row('Bloqueo', esc(loc.lock || '—') + (ll ? ' · ' + (ll.kind === 'lock_confirmed' ? 'confirmado' : 'tentativo') + (ll.score !== null && ll.score !== undefined ? ' (score ' + fmt(ll.score, 2) + ')' : '') + ' hace ' + fmt(ll.age_s, 0, ' s') : ''));
        rows += row('Registros', (loc.registrations_ok !== undefined && loc.registrations_ok !== null ? loc.registrations_ok + ' ok' : '—') +
                    (loc.registration_failures ? ' · <span class="warn-t">' + loc.registration_failures + ' fallos seguidos</span>' : '') +
                    (loc.last_registration_age !== null && loc.last_registration_age !== undefined ? ' · último hace ' + fmt(loc.last_registration_age, 1, ' s') : ''));
        rows += row('Mapa', (loc.in_map === false ? '<span class="warn-t">fuera</span>' : 'dentro') + (loc.map_distance !== null && loc.map_distance !== undefined ? ' · a ' + fmt(loc.map_distance, 1, ' m') + ' de un keyframe' : '') +
                    (loc.segment ? ' · segmento ' + esc(loc.segment) : ''));
        if (lp) rows += row('Última pose a mano', 'hace ' + fmt(lp.age_s, 0, ' s'));
        var pts = S.locHist.filter(function (x) { return x[1] !== null && x[1] !== undefined; }), svg = '';
        if (pts.length > 1) {
            var mx = Math.max(0.1, Math.max.apply(null, pts.map(function (x) { return x[1]; })));
            svg = '<svg class="spark" viewBox="0 0 120 28" preserveAspectRatio="none"><polyline points="' + pts.map(function (x) {
                return ((120 * (1 - (now - x[0]) / 60000)).toFixed(1)) + ',' + (27 - 25 * x[1] / mx).toFixed(1); }).join(' ') + '"/></svg>' +
                '<span class="small muted">σ xy, últimos 60 s (máx. ' + fmt(mx, 2, ' m') + ')</span>';
        }
        el.innerHTML = '<table class="dbg">' + rows + '</table>' + svg;
    }
    function currentMode() {
        var m = S.mode || {};
        if (m.running && m.mode) return ES.modes[m.mode] || m.mode;
        if (m.backend === 'none') return (S.live && S.live.nav) ? 'Navegar (arrancado fuera de esta página)' : (S.live && S.live.loc && !S.live.loc.stale ? 'Localizar (arrancado fuera de esta página)' : 'desconocido (control de modos desactivado)');
        return 'parado';
    }
    function robotSummary() {
        var m = S.mode || {}, a = S.armed;
        $('robot-sum').textContent = [m.running && m.mode ? (ES.modes[m.mode] || m.mode) : m.backend === 'none' ? '' : 'parado',
            a === true ? 'ARMADO' : a === false ? 'en seco' : ''].filter(function (x) { return x; }).join(' · ');
        $('mode-now').innerHTML = '<b>Modo actual:</b> ' + esc(currentMode()) + (a === true ? ' · <span class="armed-t">ARMADA</span>' : a === false ? ' · en seco' : '');
    }
    // The Husky's own status (/status): battery in the header, the e-stop as a chip, details in «Detalles»
    function applyHusky(h) {
        S.husky = h || null;
        var b = $('st-bat'), e = $('st-estop');
        if (!h) { b.hidden = true; e.hidden = true; $('husky-table').innerHTML = '<tr><td>sin datos (/status)</td></tr>'; return; }
        b.hidden = false;
        var btxt = '🔋 ' + fmt(h.v, 1, ' V'), has = h.charge !== null && h.charge !== undefined, pct = has ? ' · ' + Math.round(h.charge * 100) + ' %' : '';
        setLevel(b, h.battery === 'ok' ? 'ok' : h.battery);
        var bh = '<span class="l">' + esc(btxt + pct) + '</span><span class="s">' + esc(has ? '🔋 ' + Math.round(h.charge * 100) + ' %' : btxt) + '</span>';
        if (b.innerHTML !== bh) b.innerHTML = bh;
        b.title = ES.help.bat_chip + '\n' + (h.battery === 'bad' ? 'CRÍTICA: carga el robot / vuelve ya.' : h.battery === 'warn' ? 'Baja: rutas cortas, vuelve pronto.' : 'Bien.') +
                  '\nUmbrales: carga < 30 % / < 20 % (husky_base), < 24.0 V / < 23.2 V (plomo 24 V).';
        e.hidden = !h.e_stop;
        var rows = row('Batería', fmt(h.v, 2, ' V') + (h.charge !== null && h.charge !== undefined ? ' · ' + Math.round(h.charge * 100) + ' %' : '') + ' · ' + ({ ok: 'bien', warn: 'baja', bad: 'crítica' }[h.battery] || '?'));
        rows += row('Seta / lockout', (h.e_stop ? '<b class="bad-t">seta PULSADA</b>' : 'seta suelta') + ' · ' + (h.lockout ? '<b class="bad-t">lockout</b>' : 'sin lockout'));
        rows += row('Temperatura', 'drivers ' + fmt(h.driver_temp, 0, ' °C') + ' · motores ' + fmt(h.motor_temp, 0, ' °C'));
        rows += row('Corriente', 'izq. ' + fmt((h.currents || [])[0], 1, ' A') + ' · der. ' + fmt((h.currents || [])[1], 1, ' A') + ' · MCU/usuario ' + fmt((h.currents || [])[2], 1, ' A'));
        (h.faults || []).forEach(function (f) { rows += row('Aviso', '<span class="' + (f.level === 'bad' ? 'bad-t' : 'warn-t') + '">' + esc(f.text) + '</span>'); });
        $('husky-table').innerHTML = rows;
    }
    // Control ownership: who has it, take / release, and every control that needs it marked when this page only watches
    function applyControl(c) {
        S.ctl = c || { owner: null, mine: false, free: true };
        var ch = $('st-ctl'), vo = viewOnly();
        ch.hidden = !vo && !adv();          // Operación: only when someone else has the control
        setLevel(ch, S.ctl.mine ? 'ok' : vo ? 'warn' : 'unknown');
        ch.innerHTML = S.ctl.mine ? '<span class="l">Tienes el control</span><span class="s">✓ control</span>' :
            vo ? '<span class="l">Solo vista: ' + esc(S.ctl.owner || 'otro') + ' manda</span><span class="s">Solo vista</span>' : '<span class="l">Nadie tiene el control</span><span class="s">nadie manda</span>';
        ch.title = ES.help.ctl_chip + '\n' + (S.ctl.mine ? 'Este navegador manda.' : vo ? 'Lo tiene ' + S.ctl.owner + '.' : 'Nadie lo tiene: lo toma el primero que mande algo.');
        $('ctl-info').textContent = S.ctl.mine ? 'Tienes el control (este navegador manda; el STOP funciona en todos).' :
            vo ? 'Solo vista: lo tiene ' + S.ctl.owner + '. Puedes preparar rutas y pulsar STOP.' : 'Nadie tiene el control: lo toma el primer navegador que mande algo.';
        setAvail($('btn-take'), !S.ctl.mine, 'Ya tienes el control');
        setAvail($('btn-release'), !!S.ctl.mine, 'No tienes el control');
        document.querySelectorAll('#mode-btns [data-mode], #btn-mode-stop, #sec-robot [data-action], #btn-arm').forEach(function (b) { b.classList.toggle('vo', vo); });
        if (S.mode) applyMode(S.mode);
        S.actSig = '';
        renderCard();
    }
    function takeControl() {
        if (viewOnly() && !window.confirm(T(ES.ask.take, { owner: S.ctl.owner }))) return;
        api('/api/control', { action: 'take' }).then(function (r) { say(r); applyControl(r); });
    }
    function applyRoute(r) {
        var gj = r && r.geojson, coords = [];
        if (gj && gj.features && gj.features[0]) coords = gj.features[0].geometry.coordinates.map(function (c) { return [c[1], c[0]]; });
        S.routeLL = coords;
        S.routeCum = cumLen(coords);
        splitRoute(S.live && S.live.mission ? S.live.mission.progress_m || 0 : 0);
        L_.routeMarks.clearLayers();
        alongMarks(coords, gj && gj.features && gj.features[0] ? gj.features[0].properties || {} : {}, L_.routeMarks);
    }
    function cumLen(ll) { var c = [0]; for (var i = 1; i < ll.length; i++) c.push(c[i - 1] + distM(ll[i - 1], ll[i])); return c; }
    // A door's width: the route manager's (plan / route GeoJSON doors[].width_m, too_narrow, need_m) or, from an older
    // route manager, the marked point's (by id)
    function doorWidth(d) {
        if (d.width_m !== undefined && d.width_m !== null) return d.width_m;
        var p = d.id ? poiById(d.id) : null;
        return p && p.width_m !== undefined ? p.width_m : null;
    }
    function doorTooNarrow(d) {
        if (d.too_narrow !== undefined && d.too_narrow !== null) return !!d.too_narrow;
        var w = doorWidth(d);
        return w !== null && w < (d.need_m || ROBOT_W + 0.2);
    }
    // narrow-passage stretches (narrow_m [[s0, s1]...]) and doors ([{name, s, glass, width_m ...}]) along a route line
    function alongMarks(ll, pr, layer) {
        var cum = cumLen(ll);
        function between(a, b) { var out = []; ll.forEach(function (c, i) { if (cum[i] >= a && cum[i] <= b) out.push(c); }); return out; }
        (pr.narrow_m || []).forEach(function (iv) {
            var seg = between(iv[0], iv[1]);
            if (seg.length > 1) L.polyline(seg, { pane: 'route', interactive: false, color: '#d29922', weight: 3, opacity: 1, dashArray: '7 6' }).addTo(layer);
        });
        (pr.doors || []).forEach(function (d) {
            var seg = between(d.s - 0.75, d.s + 0.75), bad = doorTooNarrow(d), w = doorWidth(d);
            if (!seg.length) return;
            L.circleMarker(seg[Math.floor(seg.length / 2)], { pane: 'route', radius: bad ? 9 : 7, color: bad ? '#f85149' : '#39c5cf', weight: 3, fill: true, fillOpacity: 0.25, dashArray: d.glass ? '3 3' : null })
                .bindTooltip('Puerta ' + esc(d.name || '') + (d.glass ? ' (acristalada)' : '') + (w !== null ? ', ' + fmt(w, 2, ' m') : '') +
                             (bad ? ': MÁS ESTRECHA QUE EL ROBOT — puede no pasar' : ': el robot para delante, espera a que se abra y cruza despacio')).addTo(layer);
        });
    }
    // the preview's doors and narrow stretches, said in the card (a door too narrow for the robot in red)
    function alongLines(pr) {
        var out = [], doors = pr.doors || [], nar = pr.narrow_stretches || (pr.narrow_m || []).map(function (iv) { return { s0_m: iv[0], s1_m: iv[1] }; });
        doors.forEach(function (d) {
            var w = doorWidth(d);
            if (doorTooNarrow(d)) out.push({ level: 'bad', text: 'Puerta «' + (d.name || '?') + '» marcada de ' + fmt(w, 2, ' m') + ': el robot necesita ' +
                                              fmt(d.need_m || ROBOT_W + 0.2, 2, ' m') + '. Puede no pasar: revisa sus lados (¿mal marcada?) o termina con el mando.' });
        });
        (pr.warnings || []).forEach(function (w) {
            if (w.kind !== 'door_narrow' || doors.some(function (d) { return doorTooNarrow(d) && (d.id === w.id || d.name === w.name); })) return;
            out.push({ level: 'bad', text: 'Puerta «' + (w.name || '?') + '» marcada de ' + fmt(w.width_m, 2, ' m') + ': el robot necesita ' + fmt(w.need_m, 2, ' m') + '. Puede no pasar.' });
        });
        var ok = doors.filter(function (d) { return !doorTooNarrow(d); });
        if (ok.length) out.push({ level: 'info', text: (ok.length === 1 ? 'Cruza la puerta «' : 'Cruza ' + ok.length + ' puertas: «') + ok.map(function (d) { return d.name || '?'; }).join('», «') +
                                  '» (para delante y espera a que se abra).' });
        if (nar.length) {
            var tot = nar.reduce(function (a, x) { return a + Math.max(0, (x.s1_m || 0) - (x.s0_m || 0)); }, 0);
            var mins = nar.map(function (x) { return x.free_width_min_m; }).filter(function (x) { return x !== null && x !== undefined; });
            out.push({ level: 'info', text: (nar.length === 1 ? 'Un paso estrecho' : nar.length + ' pasos estrechos') + ' (' + fmt(tot, 0, ' m') + (mins.length ? ', hueco mín. ' + fmt(Math.min.apply(null, mins), 2, ' m') : '') + '): despacio, sin rodeos.' });
        }
        return out;
    }
    // orange: the detour being driven around an obstacle (solid) or a long re-route waiting for the operator (dashed)
    function drawDetour(mi) {
        var ll = mi.state === 'DETOUR' ? mi.detour_latlon : mi.no_alternative === 'long_reroute' && mi.long_reroute ? mi.long_reroute.path_latlon : null;
        var kind = ll && ll.length > 1 ? (mi.state === 'DETOUR' ? 'driving' : 'proposed') : null;
        L_.detour.setLatLngs(kind ? ll : []);
        if (kind === S.detour) return;
        S.detour = kind;
        L_.detour.setStyle({ dashArray: kind === 'driving' ? null : '12 8' });
        renderLayerPanel();                            // its legend line
    }
    function splitRoute(prog) {
        var c = S.routeLL, cum = S.routeCum;
        if (!c.length) { L_.route.setLatLngs([]); L_.routeDone.setLatLngs([]); return; }
        var k = 0;
        while (k < cum.length - 1 && cum[k + 1] <= prog) k++;
        L_.routeDone.setLatLngs(c.slice(0, k + 1));
        L_.route.setLatLngs(c.slice(k));
    }
    function applyTrail(t) {
        if (!t) return;
        if (t.full || !S.trailSegs) S.trailSegs = [[]];
        (t.points || []).forEach(function (p) {
            if (p === null) S.trailSegs.push([]); else S.trailSegs[S.trailSegs.length - 1].push(L.latLng(p[0], p[1]));
        });
        L_.trail.setLatLngs(S.trailSegs);
    }
    // Live occupancy: in Operación (and Avanzado without «Ocupación local») only the obstacles (palette index 2: the
    // map's, faint; 3: unexpected, magenta), by rewriting the PNG's tRNS alphas; the whole grid with the layer on
    function applyOcc(o) {
        if (!o || !o.png) return;
        S.occRaw = o;
        paintOcc();
    }
    var CRC = (function () { var t = [], c, n, k; for (n = 0; n < 256; n++) { c = n; for (k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320 ^ (c >>> 1) : c >>> 1; t[n] = c >>> 0; } return t; })();
    function crc32(b, off, len) { var c = 0xFFFFFFFF; for (var i = off; i < off + len; i++) c = CRC[(c ^ b[i]) & 255] ^ (c >>> 8); return (c ^ 0xFFFFFFFF) >>> 0; }
    function pngAlphas(buf, alphas) {           // a copy of the palette PNG with its tRNS alphas replaced where given
        var b = new Uint8Array(buf.slice ? buf.slice(0) : buf), dv = new DataView(b.buffer), off = 8;
        while (off + 12 <= b.length) {
            var len = dv.getUint32(off), type = String.fromCharCode(b[off + 4], b[off + 5], b[off + 6], b[off + 7]);
            if (type === 'tRNS') {
                for (var i = 0; i < len && i < alphas.length; i++) if (alphas[i] !== null) b[off + 8 + i] = alphas[i];
                dv.setUint32(off + 8 + len, crc32(b, off + 4, len + 4));
                return b;
            }
            if (type === 'IDAT' || type === 'IEND') break;
            off += 12 + len;
        }
        return b;
    }
    function paintOcc() {
        var o = S.occRaw;
        if (!o || !L_.occ) return;
        var full = adv() && S.lay.adv.occ, data = full ? o.png : pngAlphas(o.png, [null, 0, 110, null]);
        var url = URL.createObjectURL(new Blob([data], { type: 'image/png' }));
        L_.occ.setUrl(url);
        L_.occ.setBounds(L.latLngBounds(o.bounds));
        if (S.occUrl) URL.revokeObjectURL(S.occUrl);
        S.occUrl = url;
    }
    function addEvents(list, reset) {
        var ul = $('events');
        if (reset) ul.innerHTML = '';
        (list || []).forEach(function (e) {
            var li = document.createElement('li');
            li.setAttribute('data-level', e.level);
            li.textContent = clock(e.t) + ' [' + e.src + '] ' + e.text;
            ul.insertBefore(li, ul.firstChild);
            var own = (e.src === 'limitador' || e.src === 'puerta') && Date.now() - (S.cmdT || 0) < 4000;     // the command's own toast said it
            if (!reset && e.es && !own && (e.level === 'bad' || e.level === 'warn')) toast(e.text, e.level === 'bad' ? 'error' : 'warning', 6000);
        });
        while (ul.children.length > 150) ul.removeChild(ul.lastChild);
    }
    function row(k, v) { return '<tr><td>' + esc(k) + '</td><td>' + v + '</td></tr>'; }
    function applyHealth(h) {
        if (!h) return;
        var lg = h.logger, t = h.traffic || {}, rows = '', loc = (S.live && S.live.loc) || {};
        var fl = h.fastlio_hz, noFl = CFG.sim && !fl;          // the closed-loop simulation runs without FAST-LIO
        rows += row('FAST-LIO', noFl ? 'no se usa en la simulación' : '<span style="color:' + (fl >= 9 ? 'var(--clr-success)' : fl > 0 ? 'var(--clr-warning)' : 'var(--clr-danger)') + '">' +
                    fmt(fl, 1, ' Hz') + '</span>' + (h.fastlio ? ' · ' + esc(h.fastlio) : '') +
                    (h.fastlio_restarts !== null && h.fastlio_restarts !== undefined ? ' · reinicios ' + h.fastlio_restarts : ''));
        rows += row('Localización', esc(loc.status || 'sin datos') + (loc.reason ? ' · ' + esc(loc.reason) : '') + ' · σ ' + fmt(h.loc_sigma_xy, 2, ' m'));
        rows += row('Sesión de mapa', lg ? (lg.recording ? '● grabando ' : '○ ') + esc(lg.session || '—') + ' · ' + (lg.keyframes || 0) +
                    ' kf · ' + fmt((lg.run_path_m || lg.path_m || 0) / 1000, 2, ' km') + (lg.closed_count ? ' · ' + lg.closed_count + ' cerradas' : '') +
                    (lg.disabled ? ' · <b>PARADO (disco)</b>' : '') : 'sin datos (logger no arrancado)');
        var cpu = h.cpu || {};
        rows += row('CPU host', cpu.host_cores !== undefined && cpu.host_cores !== null ? fmt(cpu.host_cores, 1) + ' / ' + cpu.ncpu + ' núcleos · load ' + fmt(cpu.load1, 1) : '—');
        Object.keys(h.disks || {}).forEach(function (k) { var d = h.disks[k]; rows += row('Disco ' + k, fmt(d.free_gb, 0) + ' GB libres de ' + fmt(d.total_gb, 0)); });
        rows += row('Tráfico', 'servidor ' + fmt(t.kB_s, 1, ' kB/s') + ' · esta conexión ' + fmt(rxRate(), 1, ' kB/s') + ' · ' + (h.clients || 0) + ' navegador(es)');
        $('dbg-table').innerHTML = rows;
        var ct = '';
        Object.keys(cpu.nodes || {}).slice(0, 14).forEach(function (n) {
            var c = cpu.nodes[n]; ct += '<tr><td>' + esc(n) + '</td><td class="num">' + fmt(c.cores, 2) + '</td><td class="num">' + (c.rss_mb || 0) + ' MB</td></tr>';
        });
        $('cpu-table').innerHTML = ct || '<tr><td>sin datos</td></tr>';
        $('dbg-summary').textContent = (noFl ? '' : 'FAST-LIO ' + fmt(fl, 1, ' Hz') + ' · ') + fmt(t.kB_s, 1, ' kB/s');
        $('f-traffic').textContent = fmt(rxRate(), 1, ' kB/s');
    }
    function applyMode(m) {
        if (!m) return;
        S.mode = m;
        var info = m.backend === 'none' ? 'Control de modos desactivado (' + (CFG.sim ? 'simulación' : 'configuración') + ')' :
            m.backend === 'systemd' ? 'Servicios del robot: ' + (!m.running ? 'SLAM y autonomía parados' : m.mode === 'nav' ? 'SLAM y autonomía en marcha' : 'SLAM en marcha, autonomía parada') :
            m.running ? 'robot.launch mode:=' + m.mode + ' (' + (m.owner || '?') + (m.pid ? ', pid ' + m.pid : '') + ')' : 'robot.launch parado';
        $('mode-info').textContent = info;
        $('mode-info').title = m.message || '';
        var vo = viewOnly(), vw = T(ES.off.view_only, { owner: S.ctl.owner }), nw = T(ES.off.modes_none, { why: CFG.sim ? 'simulación' : 'configuración' });
        document.querySelectorAll('#mode-btns [data-mode]').forEach(function (b) {
            var cur = !!m.running && m.mode === b.dataset.mode;
            b.hidden = !!m.modes && m.modes.indexOf(b.dataset.mode) < 0;
            b.classList.toggle('on', cur);
            setAvail(b, m.backend !== 'none' && !cur && !vo, m.backend === 'none' ? nw : cur ? ES.off.mode_current : vw);
        });
        setAvail($('btn-mode-stop'), m.backend !== 'none' && !!m.running && !vo, m.backend === 'none' ? nw : !m.running ? ES.off.mode_stopped : vw);
        document.querySelectorAll('#sec-robot [data-action]').forEach(function (b) { setAvail(b, !vo || b.getAttribute('data-action') === 'relocalize', vw); });
        robotSummary();
    }
    function applyFull(s) {
        if (s.map_version && s.map_version !== VER) toast('La GUI del robot usa el mapa ' + s.map_version + ' (página: ' + VER + '): recarga', 'warning', 10000);
        if (s.last_go !== undefined) S.lastGo = s.last_go;
        applyMode(s.mode);
        applyLive(s.live || {});
        applyRoute(s.route);
        applyTrail(s.trail);
        addEvents(s.events, true);
        applyHealth(s.health);
    }

    // ── Socket ────────────────────────────────────────────────────────
    function rxAdd(d) {
        var n = 0;
        try { n = d && d.png ? d.png.byteLength + JSON.stringify(L.extend({}, d, { png: 0 })).length : JSON.stringify(d).length; } catch (e) { }
        var now = Date.now();
        S.rx.push([now, n]);
        while (S.rx.length && now - S.rx[0][0] > 10000) S.rx.shift();
    }
    function rxRate() {
        var now = Date.now(), n = 0;
        S.rx.forEach(function (x) { if (now - x[0] <= 10000) n += x[1]; });
        return n / 10 / 1000;
    }
    function initSocket() {
        var socket = io({ auth: { token: TOKEN } });
        var on = function (ev, fn) {
            socket.on(ev, function (d) {
                S.lastRx = Date.now();
                rxAdd(d);
                try { fn(d); } catch (e) { reportClient('handler', ev + ': ' + (e && e.stack || e)); }
            });
        };
        socket.on('connect', function () { S.lastRx = Date.now(); $('st-conn').hidden = true; $('conn-banner').hidden = true; });
        socket.on('disconnect', function () { $('st-conn').hidden = false; $('conn-banner').hidden = false; });
        on('full', applyFull);
        on('live', applyLive);
        on('route', applyRoute);
        on('trail', applyTrail);
        on('occ', applyOcc);
        on('health', applyHealth);
        on('event', function (l) { addEvents(l, false); });
        on('mode', applyMode);
        on('control', applyControl);
        on('hb', function () { S.hb = true; });
        on('lastgo', function (g) { S.lastGo = g; S.cardSig = ''; renderCard(); });
        on('sync', function (d) {             // another browser changed them
            if (d.what === 'pois') loadPois(); else if (d.what === 'routes') loadRouteList(); else if (d.what === 'refs') loadRefs();
        });
        on('control_lost', function (d) { toast((d.by || 'Otro navegador') + ' tomó el control: ahora solo ves (pulsa «Tomar el control» para recuperarlo). El STOP sigue funcionando.', 'warning', 9000); });
        window.NAV.socket = socket;
        window.NAV.map = map;
        setInterval(watchdog, 1000);
    }
    // Stale data: nothing from the robot's GUI for 3 s (an older server without the 1 s heartbeat: 12 s) or no
    // connection → everything that shows live state is greyed and the header says since when
    function watchdog() {
        var age = Date.now() - S.lastRx, sock = window.NAV.socket;
        var stale = age > (S.hb ? 3000 : 12000) || !!(sock && !sock.connected);
        if (stale !== S.stale) { S.stale = stale; document.body.classList.toggle('stale', stale); }
        var el = $('st-stale');
        if (el) {
            el.hidden = !stale;
            if (stale) el.textContent = 'Sin datos · ' + (age < 600000 ? Math.round(age / 1000) + ' s' : Math.round(age / 60000) + ' min');
        }
    }

    // ── Saved routes ──────────────────────────────────────────────────
    function loadRouteList() {
        api('/api/routes').then(function (r) {
            S.routes = r.routes || [];
            var sel = $('saved-select'), ul = $('saved-list');
            sel.innerHTML = '<option value="">Rutas guardadas…</option>';
            ul.innerHTML = '';
            S.routes.forEach(function (x) {
                var label = x.name + ' (' + (x.length_m ? Math.round(x.length_m) + ' m, ' : '') + (x.map_version || '?') + ')';
                var o = document.createElement('option'); o.value = x.name; o.textContent = label; sel.appendChild(o);
                var li = document.createElement('li'), sp = document.createElement('span');
                sp.textContent = label;
                var b1 = document.createElement('button'); b1.type = 'button'; b1.className = 'btn btn-s'; b1.textContent = 'Cargar'; b1.setAttribute('data-help', 'route_load'); b1.title = ES.help.route_load;
                b1.addEventListener('click', function () { loadRoute(x.name); });
                var b2 = document.createElement('button'); b2.type = 'button'; b2.className = 'btn btn-s btn-danger'; b2.textContent = '🗑'; b2.setAttribute('data-help', 'route_del'); b2.title = ES.help.route_del;
                b2.addEventListener('click', function () { deleteRoute(x.name); });
                li.appendChild(sp); li.appendChild(b1); li.appendChild(b2); ul.appendChild(li);
            });
            if (!S.routes.length) ul.innerHTML = '<li class="muted small">Ninguna todavía (previsualiza una y «Guardar»)</li>';
            S.cardSig = '';
            renderCard();
        });
    }
    function saveRoute() {
        var P = S.plan, r = P && P.res;
        var name = $('route-name').value.trim();
        if (!name) { toast('Pon un nombre a la ruta', 'info'); $('route-name').focus(); return; }
        if (!r || !r.success) { toast('Previsualiza la ruta antes de guardarla', 'info'); return; }
        var wps = r.request && r.request.waypoints ? r.request.waypoints : (P.loaded && P.loaded.waypoints && P.loaded.waypoints.length ? P.loaded.waypoints :
                  r.route.features[0].geometry.coordinates.slice(-1).map(function (c) { return [c[1], c[0]]; }));
        command('/api/routes', { name: name, waypoints: wps, route_geojson: r.route, edge_ids: r.edge_ids,
                                 length_m: r.length_m, map_version: r.map_version, allow_inferred: inferredOn() })
            .then(function (res) { if (res.success) { S.saveOpen = false; loadRouteList(); } });
    }
    function loadRoute(name) {
        $('saved-select').value = '';
        if (!name) return;
        api('/api/routes/' + encodeURIComponent(name)).then(function (r) {
            if (!r.success) { toast(r.message, 'error'); return; }
            $('allow-inferred').checked = !!(r.route.options || {}).allow_inferred;
            restyleGraph();
            S.plan = newPlan();
            S.plan.loaded = { name: r.route.name, req: r.request, how: r.how, waypoints: r.route.waypoints || [] };
            S.saveOpen = false;
            $('route-name').value = r.route.name;
            setUi(null);
            plan();
        });
    }
    function deleteRoute(name) {
        if (!window.confirm(T(ES.ask.route_delete, { name: name }))) return;
        api('/api/routes/' + encodeURIComponent(name), undefined, 'DELETE').then(function (r) {
            say(r);
            if (r.success && S.plan && S.plan.loaded && S.plan.loaded.name === name) clearPlan();
            loadRouteList();
        });
    }

    // ── Reference routes: drawn only (dashed, arrows, numbered legs), never sent to the planner ──
    var REF_COLORS = ['#f778ba', '#ffa657', '#d2a8ff', '#79c0ff', '#56d364'];
    function refLegs(gj) {
        var f = (gj.features || []).filter(function (x) { return x.geometry.type !== 'Point'; });
        var legs = f.filter(function (x) { return (x.properties || {}).kind === 'leg'; });
        return legs.length ? legs : f;
    }
    function drawRef(name, gj, k) {
        var g = L.layerGroup(), col = REF_COLORS[k % REF_COLORS.length];
        refLegs(gj).forEach(function (f, i) {
            var parts = f.geometry.type === 'LineString' ? [f.geometry.coordinates] : f.geometry.coordinates;
            var pr = f.properties || {}, lab = (i + 1) + (pr.name ? ' · ' + pr.name : '');
            parts.forEach(function (cs, j) {
                var ll = cs.map(function (c) { return [c[1], c[0]]; });
                var line = L.polyline(ll, { pane: 'refs', color: col, weight: 4, opacity: 0.9, dashArray: '9 7' });
                line.bindPopup('<b>Ruta guía «' + esc(name) + '»</b><br>Tramo ' + esc(lab) + (pr.length_m ? ' · ' + fmt(pr.length_m, 0, ' m') : '') +
                               '<br><span class="small">Para conducirla tú con el mando. El robot no la sigue solo.</span>');
                line.addTo(g);
                // direction arrows every ~25 m, the leg number at its start
                var acc = 0, next = 12;
                for (var q = 1; q < ll.length; q++) {
                    var d = distM(ll[q - 1], ll[q]);
                    while (acc + d >= next && d > 0) {
                        var t = (next - acc) / d, p = [ll[q - 1][0] + t * (ll[q][0] - ll[q - 1][0]), ll[q - 1][1] + t * (ll[q][1] - ll[q - 1][1])];
                        var a = headingDeg(ll[q - 1], ll[q]);
                        L.marker(p, { pane: 'refs', interactive: false, icon: L.divIcon({ className: 'ref-arrow', iconSize: [14, 14], iconAnchor: [7, 7],
                            html: '<span style="color:' + col + ';transform:rotate(' + (-a) + 'deg)">➤</span>' }) }).addTo(g);
                        next += 25;
                    }
                    acc += d;
                }
                if (j === 0) L.marker(ll[Math.min(2 + 2 * i, ll.length - 1)], { pane: 'refs', icon: L.divIcon({ className: 'ref-leg', iconSize: [20, 20], iconAnchor: [10, 10], html: String(i + 1) }) })
                    .bindTooltip('Tramo ' + esc(lab), { direction: 'top' }).addTo(g);
            });
        });
        (gj.features || []).filter(function (x) { return x.geometry.type === 'Point'; }).forEach(function (f) {
            var c = f.geometry.coordinates;
            L.circleMarker([c[1], c[0]], { pane: 'refs', radius: 5, color: col, weight: 2, fillOpacity: 0.6 })
                .bindTooltip(esc((f.properties || {}).name || 'punto'), { direction: 'right' }).addTo(g);
        });
        return g;
    }
    function loadRefs() {
        api('/api/refroutes').then(function (r) {
            if (!r.success) return;
            S.refs = r.routes || [];
            S.refLayers = S.refLayers || {};
            S.refSig = S.refSig || {};
            var listed = {};
            S.refs.forEach(function (x) {              // changed (re-uploaded) in any browser: drawn again
                var sig = [x.legs, x.length_m, x.mtime || x.modified || ''].join('/');
                listed[x.name] = true;
                if (S.refSig[x.name] !== undefined && S.refSig[x.name] !== sig) dropRef(x.name);
                S.refSig[x.name] = sig;
            });
            Object.keys(S.refLayers).forEach(function (n) { if (!listed[n]) dropRef(n); });     // deleted elsewhere
            $('ref-dir').textContent = r.dir || '';
            var on = lsGet('navRefs', {}), ul = $('ref-list');
            ul.innerHTML = '';
            S.refs.forEach(function (x, k) {
                var li = document.createElement('li');
                li.innerHTML = '<label class="check" data-help="ref_show"><input type="checkbox" data-ref="' + esc(x.name) + '" data-help="ref_show"' + (on[x.name] ? ' checked' : '') + '> ' +
                    '<span>' + esc(x.name) + (x.error ? ' <small class="warn-t">(' + esc(x.error) + ')</small>' : ' <small class="muted">' + x.legs + ' tramos · ' + fmt(x.length_m / 1000, 2, ' km') + '</small>') + '</span></label>' +
                    '<button type="button" class="btn btn-s" data-refzoom="' + esc(x.name) + '" data-help="ref_zoom">🔍</button>' +
                    '<button type="button" class="btn btn-s btn-danger" data-refdel="' + esc(x.name) + '" data-help="ref_del">🗑</button>';
                ul.appendChild(li);
                if (on[x.name]) showRef(x.name, true, k);
            });
            if (!S.refs.length) ul.innerHTML = '<li class="muted small">Ninguna (sube un GeoJSON o cópialo en la carpeta)</li>';
            applyHelp(ul);
        });
    }
    function dropRef(name) {
        if (S.refLayers && S.refLayers[name]) { map.removeLayer(S.refLayers[name]); delete S.refLayers[name]; }
    }
    function showRef(name, show, k, fit) {
        var on = lsGet('navRefs', {});
        on[name] = !!show; lsSet('navRefs', on);
        var have = S.refLayers[name];
        if (!show) { if (have) map.removeLayer(have); return; }
        if (have) { have.addTo(map); if (fit) fitView(L.featureGroup(have.getLayers()).getBounds().pad(0.1), 20); return; }
        S.refPending = S.refPending || {};
        if (S.refPending[name]) { if (fit) S.refPending[name] = 'fit'; return; }     // already being fetched
        S.refPending[name] = fit ? 'fit' : true;
        api('/api/refroutes/' + encodeURIComponent(name)).then(function (r) {
            fit = S.refPending[name] === 'fit';
            delete S.refPending[name];
            if (!r.success) { toast(r.message, 'error'); return; }
            dropRef(name);
            S.refLayers[name] = drawRef(name, r.geojson, k === undefined ? S.refs.map(function (x) { return x.name; }).indexOf(name) : k);
            if (lsGet('navRefs', {})[name]) S.refLayers[name].addTo(map);
            if (fit) fitView(L.featureGroup(S.refLayers[name].getLayers()).getBounds().pad(0.1), 20);
        });
    }
    function uploadRef(file) {
        if (!file) return;
        var rd = new FileReader();
        rd.onload = function () {
            var gj;
            try { gj = JSON.parse(rd.result); } catch (e) { toast('No es un GeoJSON válido: ' + e.message, 'error', 7000); return; }
            var name = file.name.replace(/\.(geo)?json$/i, '');
            command('/api/refroutes', { name: name, geojson: gj }).then(function (r) {
                if (r.success) { var on = lsGet('navRefs', {}); on[r.route.name] = true; lsSet('navRefs', on); dropRef(r.route.name); loadRefs(); setTimeout(function () { showRef(r.route.name, true, undefined, true); }, 400); }
            });
        };
        rd.readAsText(file);
    }

    // ── Diagnostics ───────────────────────────────────────────────────
    function copyDiag() {
        api('/api/diagnostics').then(function (d) {
            var P = S.plan;
            d.page = { url: location.href, ua: navigator.userAgent, size: window.innerWidth + 'x' + window.innerHeight, ui: S.ui, card: S.card,
                       plan: P ? { pts: P.pts, loaded: P.loaded && P.loaded.name, target: P.target,
                                   res: P.res ? { success: P.res.success, code: P.res.code, message: P.res.message, detail: P.res.detail, points: P.res.points,
                                                  robot: P.res.robot, notes: P.res.notes, length_m: P.res.length_m } : null } : null,
                       client_errors: S.clientErrors.slice(-20) };
            var txt = JSON.stringify(d, null, 1), ta = $('diag-text'), a = $('diag-download');
            ta.value = txt;
            ta.hidden = false;
            if (S.diagUrl) URL.revokeObjectURL(S.diagUrl);
            S.diagUrl = URL.createObjectURL(new Blob([txt], { type: 'application/json' }));
            a.href = S.diagUrl;
            a.hidden = false;
            var kb = Math.round(txt.length / 1024);
            var fallback = function () {
                ta.focus(); ta.select();
                var ok = false;
                try { ok = document.execCommand('copy'); } catch (e) { }
                toast(ok ? 'Diagnóstico copiado (' + kb + ' kB)' : 'No se pudo copiar: selecciona el texto o usa «Descargar»', ok ? 'success' : 'warning');
            };
            if (navigator.clipboard && window.isSecureContext) navigator.clipboard.writeText(txt).then(function () { toast('Diagnóstico copiado (' + kb + ' kB)', 'success'); }, fallback);
            else fallback();
        });
    }

    // ── Menus, sections, help ─────────────────────────────────────────
    function closeMenu() {
        ['goto-menu', 'mark-menu'].forEach(function (id) { if ($(id)) $(id).hidden = true; });
        ['t-goto-menu', 't-mark'].forEach(function (id) { if ($(id)) $(id).setAttribute('aria-expanded', 'false'); });
    }
    function restyleGraph() {
        components();
        if (L_.graphLine) L_.graphLine.setStyle(graphStyle);
        if (L_.graphCase) L_.graphCase.setStyle(caseStyle);
        $('opts-sum').textContent = inferredOn() ? 'con tramos no recorridos' : 'solo caminos recorridos';
    }
    // The page's own chrome (built here, so an older cached template works too): toolbar, ⚑ Incidencia, the view
    // switch (header on a desktop, the «?» popup on a phone), the stale-data chip; the parts only for «Avanzado»
    function buildChrome() {
        $('map-tools').innerHTML =
            '<div class="goto-split" id="goto-split">' +
              '<button type="button" class="tool tool-main" id="t-goto" data-help="goto">📍<span class="tool-t"> Ir a</span></button>' +
              '<button type="button" class="tool tool-caret" id="t-goto-menu" aria-haspopup="true" aria-expanded="false" data-help="goto_menu">▾</button>' +
              '<div class="goto-menu" id="goto-menu" role="menu" hidden>' +
                '<button type="button" role="menuitem" data-goto="one" data-help="goto_one">📍 Un destino <small>(toca el mapa)</small></button>' +
                '<button type="button" role="menuitem" data-goto="multi" data-help="goto_multi">〰 Ruta con paradas <small>(varios toques)</small></button>' +
                '<button type="button" role="menuitem" data-goto="search" data-help="goto_search">🏢 Edificio o punto…</button>' +
                '<button type="button" role="menuitem" data-goto="saved" data-help="goto_saved">⭐ Ruta guardada…</button>' +
              '</div></div>' +
            '<button type="button" class="tool" id="t-lab" data-help="lab">🏠<span class="tool-t tl-long"> Volver al lab</span><span class="tool-t tl-short"> Lab</span></button>' +
            '<div class="goto-split" id="mark-split">' +
              '<button type="button" class="tool" id="t-mark" aria-haspopup="true" aria-expanded="false" data-help="mark">✚<span class="tool-t"> Marcar</span> ▾</button>' +
              '<div class="goto-menu" id="mark-menu" role="menu" hidden>' +
                '<button type="button" role="menuitem" data-mark="puerta" data-help="mark_puerta">🚪 Puerta <small>(toca un lado y el otro)</small></button>' +
                '<button type="button" role="menuitem" data-mark="obstaculo" data-help="mark_obstaculo">⚠ Obstáculo</button>' +
                '<button type="button" role="menuitem" data-mark="punto" data-help="mark_punto">📍 Punto</button>' +
              '</div></div>' +
            '<div class="search-box"><input id="search" type="search" list="places" placeholder="Ir a edificio…" autocomplete="off" aria-label="Buscar edificio o punto" data-help="search">' +
              '<datalist id="places"></datalist></div>' +
            '<button type="button" class="tool" id="t-search" data-help="search_btn" aria-label="Buscar">🔍</button>';
        if (!$('incident-btn')) {
            var ib = document.createElement('button');
            ib.type = 'button'; ib.id = 'incident-btn'; ib.className = 'incident-btn'; ib.setAttribute('data-help', 'incident_btn');
            ib.innerHTML = '⚑<span class="tool-t"> Incidencia</span>';
            $('stop-btn').parentNode.insertBefore(ib, $('stop-btn'));
        }
        if (!$('st-stale')) {
            var sc = document.createElement('span');
            sc.id = 'st-stale'; sc.className = 'st-stale'; sc.hidden = true; sc.setAttribute('data-help', 'stale');
            $('status-line').insertBefore(sc, $('status-line').firstChild);
        }
        if (!document.querySelector('.view-switch')) {
            [[document.querySelector('.header-tools'), 'in-header'], [$('help-pop'), 'in-help']].forEach(function (x) {
                if (!x[0]) return;
                var d = document.createElement('div');
                d.className = 'view-switch ' + x[1]; d.setAttribute('role', 'group'); d.setAttribute('aria-label', 'Vista'); d.setAttribute('data-help', 'view_switch');
                d.innerHTML = (x[1] === 'in-help' ? '<span class="small muted">Vista:</span>' : '') +
                              '<button type="button" data-view="op" data-help="view_switch">Operación</button><button type="button" data-view="adv" data-help="view_switch">Avanzado</button>';
                x[0].insertBefore(d, x[1] === 'in-help' ? x[0].querySelector('h3') : x[0].firstChild);
            });
        }
        ensureKinds();
        advTag();
    }
    function advTag() {          // parts of the side panel only for «Avanzado» (works on the older template too)
        function tag(el) { if (el) el.classList.add('adv-only'); }
        function h3Before(el) { var p = el && el.previousElementSibling; while (p && p.tagName !== 'H3') p = p.previousElementSibling; return p; }
        ['mode-btns', 'mode-info', 'mode-now', 'arm-info', 'map-info', 'sim-tools', 'ctl-info', 'sec-details', 'card-debug', 'hd-map', 'ref-list', 'opts-sum'].forEach(function (id) { tag($(id)); });
        tag(h3Before($('mode-btns')));
        if ($('btn-arm')) { tag($('btn-arm').parentNode); tag(h3Before($('btn-arm').parentNode)); }
        tag(h3Before($('map-info')));
        tag(h3Before($('ctl-info')));
        if ($('btn-take')) tag($('btn-take').parentNode);
        tag(document.querySelector('#sec-robot [data-action=reloc_global]'));
        tag($('allow-inferred') && $('allow-inferred').closest('label'));
        tag($('max-speed') && $('max-speed').closest('label'));
        tag(h3Before($('ref-list')));
        tag($('ref-file') && $('ref-file').closest('label'));
        tag($('ref-dir') && $('ref-dir').closest('p'));
        var pn = document.querySelector('#sec-route-opts > [data-action=poi_new]');
        if (pn) { tag(pn); tag(pn.nextElementSibling); }
        tag(document.querySelector('.footer'));
    }
    function applyView() {
        var a = adv();
        document.body.classList.toggle('view-op', !a);
        document.body.classList.toggle('view-adv', a);
        document.querySelectorAll('.view-switch [data-view]').forEach(function (b) {
            var on = b.getAttribute('data-view') === S.view;
            b.classList.toggle('on', on);
            b.setAttribute('aria-pressed', String(on));
        });
        var st = document.querySelector('#sec-route-opts .sec-t');
        if (st) st.textContent = a ? 'Opciones de ruta' : 'Rutas guardadas y puntos';
        if (!a) {                 // Operación: no hidden route options (only driven paths, the configured speed)
            if ($('allow-inferred').checked) { $('allow-inferred').checked = false; restyleGraph(); if (S.plan) plan(); }
            $('max-speed').value = '';
        }
        if (map) { applyLayers(); drawPlan(); setTimeout(function () { map.invalidateSize(); }, 50); }
        applyControl(S.ctl);
        S.cardSig = ''; S.actSig = '';
        renderCard();
    }
    function setView(v) {
        if (v !== 'op' && v !== 'adv') return;
        var changed = v !== S.view;
        S.view = v;
        lsSet('navView', v);
        if (changed) {
            applyView();
            toast(v === 'adv' ? 'Vista Avanzado: capas de análisis, modos, detalles y depuración' : 'Vista Operación: lo justo para llevar y ver el robot', 'info', 2500);
        }
    }
    function initSections() {
        var st = lsGet('navSections', {});
        document.querySelectorAll('details.sec').forEach(function (d) {
            if (st[d.id] !== undefined) d.open = !!st[d.id];
            d.addEventListener('toggle', function () { var s = lsGet('navSections', {}); s[d.id] = d.open; lsSet('navSections', s); });
        });
    }

    // ── Start-up ──────────────────────────────────────────────────────
    window.NAV = {
        goBuilding: function (id) { goBuilding(id); }, goEntrance: goEntrance, goPoi: function (id) { goPoi(id); },
        editPoi: function (id) { startPoi(poiById(id)); }, deletePoi: deletePoi, removePoint: removePoint, state: S, layers: L_,
        test: {     // hooks for the smoke tests (same paths as a click / tap)
            gotoClick: function (lat, lon) { if (S.ui !== 'pick') setUi('pick'); onMapClick({ latlng: L.latLng(lat, lon) }); },
            multiClicks: function (pts) { clearPlan(true); setUi('pick', { multi: true }); pts.forEach(function (p) { onMapClick({ latlng: L.latLng(p[0], p[1]) }); }); },
            mapClick: function (lat, lon) { onMapClick({ latlng: L.latLng(lat, lon) }); },
            primary: function () { $('card-primary').click(); },
            action: function (a) { var b = document.querySelector('#card [data-action="' + a + '"]'); if (b) b.click(); else doAction(a); },
            follow: function (z) { if (!S.follow) $('t-center').click(); if (z) map.setZoom(z); },
            following: function () { return { follow: S.follow, wanted: S.followWanted }; },
            view: function (v) { if (v) setView(v); return S.view; },
            // the layer control: set (any of base, paths, points, kinds{}, adv{}) and read what is on the map
            layers: function (o) {
                if (o) {
                    ['base', 'paths', 'points'].forEach(function (k) { if (o[k] !== undefined) S.lay[k] = o[k]; });
                    ['kinds', 'adv'].forEach(function (k) { if (o[k]) Object.keys(o[k]).forEach(function (x) { S.lay[k][x] = o[k][x]; }); });
                    lsSet('navLayers3', S.lay);
                    applyLayers();
                }
                var on = function (l) { return !!(l && map.hasLayer(l)); };
                return { base: S.lay.base, paths: S.lay.paths, points: S.lay.points, kinds: S.lay.kinds, adv: S.lay.adv,
                         on: { umh: on(L_.base), pnoa: on(L_.pnoa), osmOnline: on(L_.osmOnline), osm: on(L_.osm), graph: on(L_.graph), trav: on(L_.trav),
                               cov: on(L_.cov), trail: on(L_.trail), cover: on(L_.cover), occ: on(L_.occ), refs: map.getPane('refs').style.display !== 'none' },
                         detour: S.detour || null, marks: document.querySelectorAll('.leaflet-marks-pane .poi-icon').length,
                         panel: $('lay-panel') && !$('lay-panel').hidden ? $('lay-panel').textContent : null,
                         legend: legendHtml().replace(/<[^>]+>/g, '|').split('|').filter(function (x) { return x.trim(); }) };
            },
            stale: function () { return { stale: S.stale, age_ms: Date.now() - S.lastRx, hb: S.hb, chip: $('st-stale') && !$('st-stale').hidden ? $('st-stale').textContent : null }; },
            mark: function (kind) { startPoi(null, null, kind); },
            poi: function () { var P = S.poi; return P ? { step: P.step, ll: P.ll, ends: P.ends, a: P.a, kind: $('poi-kind').value, name: $('poi-name').value } : null; },
            lastGo: function () { return S.lastGo; },
            ui: function () { return S.ui; },
            comp: function () { return S.comp ? { n: S.comp.n } : null; },
            openSection: function (id, open) { $(id).open = open; },
            card: function () {
                var c = S.card || {};
                return { key: c.key, level: c.level, title: c.title, text: c.text, lines: c.lines || [], primary: c.primary ? c.primary.action : null,
                         secondary: (c.secondary || []).map(function (a) { return a.action; }) };
            },
            plan: function () { var P = S.plan; return P ? { n: P.pts.length, busy: P.busy, res: P.res, finalYaw: P.finalYaw, labels: P.pts.map(function (p) { return p.label; }) } : null; },
            // every visible control has a non-empty help text (tooltip / long press): returns the ones without
            helpAudit: function () {
                applyHelp(document);
                var bad = [];
                document.querySelectorAll('button, select, input, summary, a.btn, [data-action], .leaflet-control-zoom a, .leaflet-control-layers-toggle').forEach(function (e) {
                    var r = e.getBoundingClientRect();
                    if (!r.width || !r.height || getComputedStyle(e).visibility === 'hidden') return;
                    var host = e.closest('[data-help]'), t = helpOf(e) || e.title || (host ? helpOf(host) : '');
                    if (!t || !String(t).trim()) bad.push((e.id || e.getAttribute('data-action') || e.className || e.tagName) + ': ' + (e.textContent || e.value || '').trim().slice(0, 30));
                });
                return bad;
            },
            takeControl: function () { return api('/api/control', { action: 'take' }).then(function (r) { applyControl(r); return r; }); },
            setHeading: function (deg) { if (S.plan) { S.plan.finalYaw = deg; drawHeading(); S.cardSig = ''; renderCard(); } },
            undo: undo,
            chooseOpen: function () { return !!S.choose; },
            control: function () { return S.ctl; },
            refs: function () { return { list: (S.refs || []).map(function (x) { return x.name; }), shown: Object.keys(S.refLayers || {}).filter(function (k) { return map.hasLayer(S.refLayers[k]); }) }; },
            showRef: function (n) { var cb = document.querySelector('#ref-list [data-ref="' + n + '"]'); if (cb) cb.checked = true; showRef(n, true, undefined, true); },
            key: function (k, ctrl) { document.dispatchEvent(new KeyboardEvent('keydown', { key: k, ctrlKey: !!ctrl, bubbles: true })); }
        }
    };
    document.addEventListener('DOMContentLoaded', function () {
        if (window.SharedUiCore) SharedUiCore.initThemeToggle();
        var th = document.querySelector('[data-theme-toggle-host] button, [data-theme-toggle-host] [role=button]');
        if (th) { th.setAttribute('data-help', 'theme'); th.setAttribute('aria-label', 'Tema claro u oscuro'); }
        $('f-version').textContent = VER;
        var hm = $('hd-map'), hp = hm.previousSibling;          // «· mapa vXXXX» (Avanzado only): the dot goes with it
        if (hp && hp.nodeType === 3) hp.textContent = hp.textContent.replace(/\s*·\s*$/, ' ');
        hm.textContent = '· mapa ' + VER;
        $('map-info').textContent = 'Versión ' + VER + (CFG.map_built ? ' (productos web de ' + String(CFG.map_built).slice(0, 16).replace('T', ' ') + ' UTC)' : '') +
            '. Una sola versión por GUI: para usar otra, reinicia la GUI con map_version:=vXXXX (la navegación debe usar la misma).';
        $('sim-tools').hidden = !CFG.sim_teleport;
        $('api-log-path').textContent = CFG.api_log || '—';
        document.querySelectorAll('.dl').forEach(function (e) { e.textContent = DL; });
        buildChrome();
        initSections();
        initMap();
        S.followWanted = lsGet('navFollow', null);
        if (S.followWanted === null) S.followWanted = !adv();          // «Seguir robot»: on by default in Operación
        setFollow(S.followWanted);
        applyView();
        initSocket();
        loadRouteList();
        loadPois();
        loadRefs();
        restyleGraph();
        initHelp();
        $('ref-list').addEventListener('change', function (e) { var n = e.target.getAttribute('data-ref'); if (n) showRef(n, e.target.checked); });
        $('ref-list').addEventListener('click', function (e) {
            var z = e.target.closest('[data-refzoom]'), d = e.target.closest('[data-refdel]');
            if (z) { var n = z.getAttribute('data-refzoom'), cb = document.querySelector('#ref-list [data-ref="' + n + '"]'); if (cb) cb.checked = true; showRef(n, true, undefined, true); }
            if (d) {
                var nm = d.getAttribute('data-refdel');
                if (!window.confirm(T(ES.ask.ref_delete, { name: nm }))) return;
                showRef(nm, false);
                api('/api/refroutes/' + encodeURIComponent(nm), undefined, 'DELETE').then(function (r) { say(r); if (S.refLayers) delete S.refLayers[nm]; loadRefs(); });
            }
        });
        $('ref-file').addEventListener('change', function () { uploadRef($('ref-file').files[0]); $('ref-file').value = ''; });
        applyControl(S.ctl);
        api('/api/control').then(function (r) { if (r && r.success !== false) applyControl(r); });
        document.addEventListener('click', function (e) {
            var t = e.target, b = t.closest ? t.closest('[data-action]') : null;
            if (b && !b.disabled) { e.preventDefault(); doAction(b.getAttribute('data-action')); }
            if (!t.closest || !t.closest('#goto-split, #mark-split')) closeMenu();
            if (!t.closest || !t.closest('.lay-ctl')) { if ($('lay-panel') && !$('lay-panel').hidden) layerPanel(false); }
            if (!$('help-pop').hidden && t.closest && !t.closest('#help-pop') && !t.closest('#help-btn')) $('help-pop').hidden = true;
        });
        $('t-goto').addEventListener('click', function () {
            closeMenu();
            if (S.ui === 'pick') { if (S.plan) setUi(null); else clearPlan(); } else setUi('pick');
        });
        function menu(btn, id) {
            $(btn).addEventListener('click', function (e) {
                e.stopPropagation();
                var m = $(id), open = m.hidden;
                closeMenu();
                m.hidden = !open;
                $(btn).setAttribute('aria-expanded', String(open));
            });
        }
        menu('t-goto-menu', 'goto-menu');
        menu('t-mark', 'mark-menu');
        document.querySelectorAll('#goto-menu [data-goto]').forEach(function (b) {
            b.addEventListener('click', function (e) {
                e.stopPropagation();
                var k = b.getAttribute('data-goto');
                closeMenu();
                if (k === 'one') { clearPlan(true); setUi('pick'); }
                else if (k === 'multi') { clearPlan(true); setUi('pick', { multi: true }); }
                else if (k === 'search') { $('map-tools').classList.add('search-open'); $('search').focus(); }
                else if (k === 'saved') {
                    if (!S.routes.length) { toast('No hay rutas guardadas todavía', 'info'); return; }
                    $('sec-route-opts').open = true;
                    $('saved-list').scrollIntoView({ block: 'center' });
                }
            });
        });
        document.querySelectorAll('#mark-menu [data-mark]').forEach(function (b) {
            b.addEventListener('click', function (e) {
                e.stopPropagation();
                closeMenu();
                startPoi(null, null, b.getAttribute('data-mark'));
            });
        });
        $('t-lab').addEventListener('click', function () { closeMenu(); goLab(); });
        $('t-search').addEventListener('click', function () {
            var o = !$('map-tools').classList.contains('search-open');
            $('map-tools').classList.toggle('search-open', o);
            if (o) $('search').focus();
        });
        $('t-center').addEventListener('click', followToggle);
        $('incident-btn').addEventListener('click', saveIncident);
        document.querySelectorAll('.view-switch [data-view]').forEach(function (b) {
            b.addEventListener('click', function (e) { e.stopPropagation(); setView(b.getAttribute('data-view')); });
        });
        $('help-btn').addEventListener('click', function (e) {
            e.stopPropagation();
            $('help-pop').hidden = !$('help-pop').hidden;
            $('help-btn').setAttribute('aria-expanded', String(!$('help-pop').hidden));
        });
        $('help-close').addEventListener('click', function () { $('help-pop').hidden = true; });
        $('allow-inferred').addEventListener('change', function () {     // Avanzado: the previous preview stays, grey, to compare
            var P = S.plan;
            S.prevRes = P && P.res && P.res.success && adv() ? { ai: !inferredOn(), length_m: P.res.length_m, ll: L_.preview.getLatLngs().slice(), key: planKey() } : null;
            restyleGraph();
            if (S.plan) plan();
        });
        $('poi-radius').addEventListener('input', function () { if (S.poi) S.poi.dirty = true; });
        $('poi-kind').addEventListener('change', function () {
            var P = S.poi;
            if (P) {
                P.dirty = true;
                if ($('poi-kind').value === 'puerta') {
                    if (!P.ends && !P.edit) { P.step = 'doorA'; P.a = null; if (map.getZoom() < 20) map.setView(P.ll || map.getCenter(), 20); }
                } else {
                    P.ends = null; P.a = null;
                    if (P.step === 'doorA' || P.step === 'doorB') P.step = P.ll ? 'form' : 'place';
                }
            }
            drawPoi(); hint(); S.cardSig = ''; renderCard();
        });
        ['poi-glass', 'poi-door'].forEach(function (id) { $(id).addEventListener('change', function () { if (S.poi) S.poi.dirty = true; drawPoi(); }); });
        $('poi-name').addEventListener('input', function () { if (S.poi) { S.poi.dirty = true; editBanner(); } });
        // Esc inside the point's form cancels the edit (elsewhere Esc is STOP, always)
        $('card-poi').addEventListener('keydown', function (e) { if (e.key === 'Escape') { e.preventDefault(); e.stopPropagation(); ACTIONS.poi_cancel(); } });
        $('stop-btn').addEventListener('click', function () { command('/api/stop', {}); });
        document.addEventListener('keydown', function (e) {            // Esc = STOP; Ctrl+Z = undo; Supr = remove stop
            var typing = /INPUT|SELECT|TEXTAREA/.test(document.activeElement.tagName);
            if (e.key === 'Escape' && !typing) { e.preventDefault(); command('/api/stop', {}); return; }
            if (typing) return;
            if ((e.ctrlKey || e.metaKey) && (e.key === 'z' || e.key === 'Z')) { e.preventDefault(); undo(); return; }
            if (e.key === 'Delete' && S.plan && S.plan.pts.length && !S.plan.loaded) {
                e.preventDefault();
                removePoint(S.selStop !== null && S.selStop < S.plan.pts.length ? S.selStop : S.plan.pts.length - 1);
            }
        });
        // page activity keeps this browser's control (at most one ping every 30 s)
        ['pointerdown', 'keydown'].forEach(function (ev) {
            document.addEventListener(ev, function () {
                if (S.ctl && S.ctl.mine && Date.now() - S.pingT > 30000) { S.pingT = Date.now(); api('/api/control', { action: 'ping' }); }
            }, true);
        });
        $('st-ctl').addEventListener('click', function () {
            if (S.ctl.mine) { $('sec-robot').open = true; $('ctl-info').scrollIntoView({ block: 'center' }); } else takeControl();
        });
        $('btn-take').addEventListener('click', takeControl);
        $('btn-release').addEventListener('click', function () { api('/api/control', { action: 'release' }).then(function (r) { say(r); applyControl(r); }); });
        // the stop list in the card: ↑ ↓ ✕, a tap selects (and shows it), drag to reorder on a desktop
        $('card-stops').addEventListener('click', function (e) {
            var b = e.target.closest('[data-stop]'), li = e.target.closest('li[data-i]');
            if (b) {
                var i = parseInt(b.getAttribute('data-i'), 10), k = b.getAttribute('data-stop');
                if (k === 'up') moveStop(i, -1); else if (k === 'down') moveStop(i, 1); else if (k === 'del') removePoint(i);
                else if (k === 'heading') ACTIONS.heading_clear();
                return;
            }
            if (li) { S.selStop = parseInt(li.getAttribute('data-i'), 10); map.panTo(S.plan.pts[S.selStop].ll); S.cardSig = ''; renderCard(); }
        });
        $('card-stops').addEventListener('dragstart', function (e) { var li = e.target.closest('li[data-i]'); if (li) { S.dragI = parseInt(li.getAttribute('data-i'), 10); e.dataTransfer.effectAllowed = 'move'; } });
        $('card-stops').addEventListener('dragover', function (e) { if (S.dragI !== undefined) e.preventDefault(); });
        $('card-stops').addEventListener('drop', function (e) {
            var li = e.target.closest('li[data-i]');
            if (!li || S.dragI === undefined || !S.plan) return;
            e.preventDefault();
            var to = parseInt(li.getAttribute('data-i'), 10), from = S.dragI;
            S.dragI = undefined;
            if (to === from) return;
            snap();
            var x = S.plan.pts.splice(from, 1)[0];
            S.plan.pts.splice(to, 0, x);
            S.selStop = to;
            labelPoints();
            plan();
        });
        $('btn-arm').addEventListener('click', armToggle);
        document.querySelectorAll('#mode-btns [data-mode]').forEach(function (b) {
            b.addEventListener('click', function () {
                if (window.confirm(T(ES.ask.mode, { mode: ES.modes[b.dataset.mode] || b.dataset.mode, cur: currentMode() }))) command('/api/mode', { mode: b.dataset.mode });
            });
        });
        $('btn-mode-stop').addEventListener('click', function () { if (window.confirm(ES.ask.mode_stop)) command('/api/mode', { action: 'stop' }); });
        $('saved-select').addEventListener('change', function () { loadRoute($('saved-select').value); });
        $('route-name').addEventListener('keydown', function (e) { if (e.key === 'Enter') saveRoute(); });
        $('btn-diag').addEventListener('click', copyDiag);
        $('btn-incident').addEventListener('click', saveIncident);
        $('search').addEventListener('change', function () {
            var v = $('search').value, f = findPlace(v);
            if (!f) { if (v) toast('Ningún edificio ni punto se llama «' + v + '»', 'warning'); return; }
            if (f.poi) goPoi(f.poi); else goBuilding(f.building);
            $('search').value = '';
            $('search').blur();
            $('map-tools').classList.remove('search-open');
        });
        renderCard();
    });
})();
