// Panels, orders and the connection to the ground station. The map itself is in map.js.
import { SwarmMap, kind } from './map.js';

const $ = s => document.querySelector(s), $$ = s => [...document.querySelectorAll(s)];
const name = i => i === 0 ? 'ground station' : 'D' + String(i).padStart(2, '0');
const fixed = (v, k = 0) => (Math.round(v * 10 ** k) / 10 ** k + 0).toFixed(k);   // never "-0"
const WORD = {
  boot: 'starting', init: 'checking sensors', ready: 'ready', arming: 'arming', takeoff: 'taking off', hold: 'holding', formation: 'in formation',
  transit: 'on the way', task: 'surveying', relay: 'relaying', standby: 'waiting', return: 'returning', landing: 'landing',
  lost_link: 'no link', fault: 'fault', offline: 'not started',
};
let ws, world, map, state, picked = [], planned = null, shape = 'grid', logId = 0;

// ---- connection ------------------------------------------------------------------------------
function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onmessage = e => {
    const m = JSON.parse(e.data);
    if (m.type === 'scene') start(m);
    else if (m.type === 'state') update(m);
    else if (m.type === 'plan') showPlan(m);
  };
  ws.onopen = () => { $('#offline').hidden = true; };
  ws.onclose = () => { $('#offline').hidden = false; setTimeout(connect, 1500); };
}
const send = m => ws.readyState === 1 && ws.send(JSON.stringify(m));
const sim = m => send({ op: 'sim', cmd: m, manual: false });

function start(scene) {
  if (world) return location.reload();                 // the simulation was restarted: begin afresh
  world = scene;
  map = new SwarmMap($('#map'), scene, {
    pick(id, add) { choose(id === null ? [] : add ? (picked.includes(id) ? picked.filter(i => i !== id) : [...picked, id]) : [id]); },
    hover: hover, hint: hint, unfollow: () => toggle('follow', false),
    routePoint: n => { hint(`${n} point${n > 1 ? 's' : ''}. Click to add more.`); $('#route').textContent = 'Fly this route'; },
  });
  for (const s of scene.shapes) $('#shapes').append(shapeButton(s, scene.icons[s]));
  for (let i = 1; i <= scene.n; i++) $('#bay').append(strip(i));
  setShape('grid');
  $('#gazebo').hidden = !scene.gazebo;
}

function shapeButton(s, pts) {
  const xs = pts.map(p => p[0]), ys = pts.map(p => p[1]);
  const x0 = Math.min(...xs), y0 = Math.min(...ys), k = Math.min(26 / Math.max(Math.max(...xs) - x0, .1), 20 / Math.max(Math.max(...ys) - y0, .1));
  const dx = 16 - (Math.max(...xs) + x0) / 2 * k, dy = 13 + (Math.max(...ys) + y0) / 2 * k;
  const b = document.createElement('button');
  b.dataset.shape = s;
  b.innerHTML = `<svg viewBox="0 0 32 26" aria-hidden="true">${pts.map(p => `<circle cx="${(dx + p[0] * k).toFixed(1)}" cy="${(dy - p[1] * k).toFixed(1)}" r="1.7"/>`).join('')}</svg>${s}`;
  b.onclick = () => { setShape(s); formation([]); };
  return b;
}
function setShape(s) { shape = s; }

function strip(i) {
  const b = document.createElement('button');
  b.className = 'strip off'; b.id = 's' + i;
  b.innerHTML = `<b>${name(i)}</b><span class="s"></span><span class="z"></span><span class="b"><i></i></span>`;
  b.onclick = e => choose(e.shiftKey || e.ctrlKey ? (picked.includes(i) ? picked.filter(k => k !== i) : [...picked, i]) : picked.length === 1 && picked[0] === i ? [] : [i]);
  return b;
}

// ---- live status -----------------------------------------------------------------------------
const put = (el, text) => { if (el.textContent !== text) el.textContent = text; };
const level = b => b < 25 ? 'empty' : b < 40 ? 'low' : '';

function update(s) {
  state = s;
  map.setState(s);
  const air = s.drones.filter(d => d.air && !d.lost).length, n = world.n, w = s.world.stats || {};
  $('#f-air').innerHTML = `${air} <small>of ${n}</small>`;
  $('#f-link').innerHTML = `${s.net.reach} <small>of ${n}</small>`;
  put($('#f-lead'), s.leader ? name(s.leader) : 'none');
  put($('#f-chan'), String(s.net.channel));
  $('#f-chan').classList.toggle('alert', s.net.noise > -84);
  put($('#f-sep'), w.min_sep == null ? 'on the ground' : w.min_sep.toFixed(1) + ' m');
  $('#f-sep').classList.toggle('alert', w.min_sep != null && w.min_sep < 2);
  const bad = Object.entries(s.net.rejected).filter(([k]) => k !== 'unknown_key');       // unknown_key: heard before the sender had joined
  put($('#f-rej'), bad.reduce((n, [, k]) => n + k, 0).toLocaleString('en'));
  $('#refused').title = 'Messages that drones and ground station refused. ' + (bad.map(([k, n]) => `${k.replace('_', ' ')}: ${n.toLocaleString('en')}`).join(', ') || 'None so far.');
  put($('#headline'), headline(s));
  for (const b of $$('[data-order]')) b.setAttribute('aria-current', String(b.dataset.order === s.goal.kind));
  for (const b of $$('[data-shape]')) b.setAttribute('aria-pressed', String(s.goal.kind === 'formation' && s.goal.shape === b.dataset.shape));
  for (const d of s.drones) {
    const el = $('#s' + d.id), k = kind(d);
    const cls = `strip ${k}${d.id === s.leader ? ' lead' : ''}`;
    if (el.className !== cls) { el.className = cls; el.title = d.id === s.leader ? `${name(d.id)} leads the swarm` : ''; }
    put(el.children[1], d.revoked ? 'locked out' : d.lost ? 'no contact' : d.swap ? 'battery swap' : WORD[d.mode]);
    put(el.children[2], d.known && d.air ? `${fixed(d.z)} m` : '');
    const bar = el.children[3], c = 'b ' + level(d.batt);
    if (bar.className !== c) bar.className = c;
    bar.firstChild.style.width = (d.known ? d.batt : 0) + '%';
  }
  $('#zone-clear').hidden = !s.zones.length;
  $('#point').disabled = s.goal.kind !== 'survey';
  test('radio-on').hidden = !(s.world.radio_off || []).length;
  test('replace').hidden = !(s.world.dead || []).length;
  test('jam-off').hidden = !(s.world.jammers || []).length;
  test('obstacle-off').hidden = !(s.world.extra || []).length;
  put(test('rogue'), s.world.rogue ? 'Remove the intruder' : 'Intruder transmitter');
  $('#demo').textContent = s.demo.on ? 'Stop the demo' : 'Run the demo';
  $('#caption').hidden = !s.demo.on;
  if (s.demo.on) { put($('#caption-step'), `Step ${s.demo.step} of ${s.demo.steps}`); put($('#caption-text'), s.demo.caption); }
  detail();
  log(s.events);
}
const test = k => $(`[data-test="${k}"]`);

function headline(s) {
  const g = s.goal, m = s.mission, clock = t => `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, '0')}`;
  const ready = s.drones.filter(d => d.mode === 'ready').length, up = s.drones.filter(d => d.air).length;
  if (g.kind === 'survey' && m) {
    const cells = m.tasks.filter(t => t[1] !== 'relay'), done = cells.filter(t => t[5]).length;
    return m.finished ? `Survey finished in ${clock(m.t)}` : `Survey: ${done} of ${cells.length} tasks done after ${clock(m.t)}`;
  }
  if (g.kind === 'formation') return `Formation: ${g.shape}${s.formation ? `, ${s.formation.members.length} drones` : ''}`;
  if (g.kind === 'takeoff') return up < s.drones.length ? 'Taking off' : `Holding at ${g.alt} m`;
  if (g.kind === 'hold') return 'Holding position';
  if (g.kind === 'return') return up ? `Returning to the pads row by row, ${up} still in the air` : 'Everyone is on the ground';
  if (g.kind === 'land') return up ? 'Landing' : 'Landed';
  return ready < s.drones.length ? `Drones are checking their sensors: ${ready} of ${s.drones.length} ready` : 'All drones are ready for take-off';
}

function choose(ids) {
  picked = ids;
  map.select(ids);
  for (let i = 1; i <= world.n; i++) $('#s' + i).setAttribute('aria-pressed', String(ids.includes(i)));
  delete $('#detail').dataset.key;                     // draw the panel anew
  detail();
}

const ACTIONS = [
  ['goto', 'Send to a point'], ['hold', 'Hold here'], ['return', 'Return to pad'], ['resume', 'Rejoin the swarm'], ['revoke', 'Lock out of network'],
];
function detail() {
  const box = $('#detail'), key = picked.join();
  if (box.dataset.key !== key || !box.childElementCount) {
    box.dataset.key = key;
    box.innerHTML = picked.length
      ? `<h2>${picked.length > 1 ? picked.length + ' drones' : name(picked[0])}<span></span></h2>${picked.length > 1 ? '' : '<dl></dl>'}<div class="do">${ACTIONS.map(a => `<button data-do="${a[0]}">${a[1]}</button>`).join('')}<button data-do="none">Deselect</button></div>`
      : '<p class="note">Click a drone on the map or on the board below to see it in detail or to give it its own order. Hold Shift to select several.</p>';
  }
  if (picked.length !== 1 || !state) return;
  const d = state.drones[picked[0] - 1];
  put(box.querySelector('h2 span'), d.revoked ? 'locked out' : d.lost ? 'no contact' : WORD[d.mode]);
  const speed = Math.hypot(d.vx, d.vy);
  const rows = !d.known ? [['State', 'not heard from yet']] : [
    ['Position', `${fixed(d.x)} E, ${fixed(d.y)} N`],
    ['Height', `${fixed(d.z, 1)} m`],
    ['Speed', `${speed.toFixed(1)} m/s`],
    ['Battery', `<span class="meter ${level(d.batt)}"><i style="width:${d.batt}%"></i></span>${d.batt} %${d.volt ? `, ${d.volt.toFixed(1)} V` : ''}`],
    ['Route', d.hops == null ? 'none' : d.via.slice(1).map(name).join(', ')],
    ['Neighbours', d.nb == null ? 'unknown' : `${d.nb} in radio range`],
    ['Delivery', d.pdr == null ? 'measuring' : `${Math.round(d.pdr * 100)} % of reports`],
    ['Nearest drone', d.near == null || d.near > 98 ? 'none close' : `${d.near.toFixed(1)} m`],
    ['Obstacle', d.obst == null || d.obst > 98 ? 'none in sight' : `${d.obst.toFixed(1)} m away`],
    ['Last heard', d.age < 1 ? 'just now' : `${d.age.toFixed(0)} s ago`],
  ];
  if (d.fault) rows.unshift(['Fault', d.fault]);
  const html = rows.map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join(''), dl = box.querySelector('dl');
  if (dl.innerHTML !== html) dl.innerHTML = html;
}

function hover(id, e) {
  const tip = $('#tip');
  tip.hidden = id === null || !state;
  if (tip.hidden) return;
  const d = state.drones[id - 1], r = $('#map').getBoundingClientRect();
  tip.textContent = `${name(id)}, ${d.lost ? 'no contact' : WORD[d.mode]}, ${fixed(d.z)} m, battery ${d.batt} %`;
  tip.style.left = Math.min(e.clientX - r.left + 14, r.width - 260) + 'px';
  tip.style.top = e.clientY - r.top + 14 + 'px';
}

// ---- log: newest first, repeated messages from several drones become one line --------------------
function log(events) {
  const list = $('#log');
  for (const e of events) {
    if (e.id <= logId) continue;
    logId = e.id;
    const top = e.who && [...list.children].slice(0, 12).find(li => li.dataset.text === e.text && Math.abs(e.t - li.dataset.t) < 12);
    if (top) {
      const who = JSON.parse(top.dataset.who);
      if (!who.includes(e.who)) who.push(e.who);
      top.dataset.who = JSON.stringify(who);
      const names = who.slice(0, 3).map(name).join(', ') + (who.length > 3 ? ` and ${who.length - 3} more` : '');
      top.lastElementChild.textContent = `${names}: ${e.text}`;
      continue;
    }
    const li = document.createElement('li'), t = document.createElement('time'), p = document.createElement('span');
    Object.assign(li.dataset, { text: e.text, t: e.t, who: JSON.stringify([e.who]) });
    t.textContent = `${Math.floor(e.t / 60)}:${String(Math.floor(e.t % 60)).padStart(2, '0')}`;
    p.className = e.level;
    const own = e.text.includes(name(e.who));
    p.textContent = e.who && !own ? `${name(e.who)}: ${e.text}` : e.text[0].toUpperCase() + e.text.slice(1);
    li.append(t, p);
    // a report that came late over the mesh goes where it belongs in time
    list.insertBefore(li, [...list.children].find(o => Number(o.dataset.t) <= e.t) || null);
    while (list.childElementCount > 200) list.lastElementChild.remove();
  }
}

// ---- orders ----------------------------------------------------------------------------------
function hint(text) { $('#hint').hidden = !text; put($('#hint'), text || ''); }
function tool(kindOf, text, done) { cancel(); hint(text + ' Esc cancels.'); map.setTool(kindOf, r => { hint(''); done(r); }); }
function cancel() { map.setTool(null); map.clearPreview(); map.controls.enabled = true; hint(''); $('#route').textContent = 'Draw a route'; planned = null; $('#plan').hidden = true; }
const num = id => Number($(id).value);
function formation(route) { send({ op: 'formation', shape, spacing: num('#spacing'), alt: num('#height'), route }); }

function confirmed(b) {
  if (!b.dataset.confirm || b.classList.contains('arming')) { b.classList.remove('arming'); if (b.dataset.label) b.textContent = b.dataset.label; return true; }
  b.dataset.label = b.textContent;
  b.textContent = b.dataset.confirm;
  b.classList.add('arming');
  setTimeout(() => { b.classList.remove('arming'); b.textContent = b.dataset.label; }, 3500);
  return false;
}
for (const b of $$('[data-order]')) if (b.id !== 'area') b.onclick = () => { if (confirmed(b)) send({ op: b.dataset.order, alt: 25 }); };

$('#area').onclick = () => tool('rect', 'Drag a rectangle over the area to survey.', r => { planned = r; send({ op: 'plan', area: r }); });
function showPlan(p) {
  planned = p.area;
  $('#plan').hidden = false;
  const min = Math.max(1, Math.round(p.seconds / 60));
  $('#plan-text').textContent = `${Math.round(p.area[2] - p.area[0])} × ${Math.round(p.area[3] - p.area[1])} m in ${p.cells} cells with ${p.relays} radio relays. About ${min} minute${min > 1 ? 's' : ''}.`;
  $('#plan-go').focus();
}
$('#plan-go').onclick = () => { send({ op: 'survey', area: planned }); cancel(); };
$('#plan-no').onclick = cancel;
$('#route').onclick = () => {
  if (map.tool?.kind === 'route' && map.tool.pts.length) return map.finish();
  tool('route', 'Click the points the formation should fly to, then press "Fly this route".', pts => { formation(pts); $('#route').textContent = 'Draw a route'; });
};
$('#zone').onclick = () => { tool('rect', 'Drag a rectangle that drones must stay out of.', r => { send({ op: 'zone', rect: r }); map.clearPreview(); }); map.tool.color = 0xb3261e; };
$('#zone-clear').onclick = () => send({ op: 'zone_clear' });
$('#point').onclick = () => tool('point', 'Click the point a drone should visit.', p => send({ op: 'task', x: p[0], y: p[1] }));

$('#detail').onclick = e => {
  const op = e.target.dataset.do;
  if (!op) return;
  if (op === 'none') return choose([]);
  const ids = [...picked];
  if (op === 'goto') return tool('point', `Click where ${ids.length > 1 ? 'they' : name(ids[0])} should go.`, p => send({ op: 'drone', ids, cmd: 'goto', x: p[0], y: p[1] }));
  if (op === 'revoke') { e.target.dataset.confirm = 'Lock out for good?'; if (confirmed(e.target)) send({ op: 'revoke', ids }); return; }
  send({ op: 'drone', ids, cmd: op });
};
$('#demo').onclick = () => { cancel(); if (!state?.demo.on) toggle('follow', false); send({ op: 'demo', on: !state?.demo.on }); };

// ---- failure tests ---------------------------------------------------------------------------
function victims() {
  if (picked.length) return picked;
  const up = state.drones.filter(d => d.air && !d.lost && d.id !== state.leader);
  return up.length ? [up[Math.floor(Math.random() * up.length)].id] : [];
}
const place = (text, op) => tool('point', text, p => sim({ op, x: p[0], y: p[1], on: true }));
const TESTS = {
  kill: () => sim({ op: 'kill', ids: victims() }),
  radio: () => sim({ op: 'radio', ids: victims(), on: false }),
  'radio-on': () => sim({ op: 'radio', ids: state.world.radio_off, on: true }),
  battery: () => sim({ op: 'battery', ids: victims(), pct: 20 }),
  leader: () => state.leader && sim({ op: 'kill', ids: [state.leader] }),
  replace: () => sim({ op: 'restart', ids: state.world.dead }),
  jam: () => place('Click where the jammer should stand.', 'jam'),
  'jam-off': () => sim({ op: 'jam_clear' }),
  rogue: () => state.world.rogue ? sim({ op: 'rogue', x: 0, y: 0, on: false }) : place('Click where the intruder should stand.', 'rogue'),
  obstacle: () => place('Click where an obstacle should appear that is on no map.', 'obstacle'),
  'obstacle-off': () => sim({ op: 'obstacle_clear' }),
};
for (const b of $$('[data-test]')) b.onclick = () => state && TESTS[b.dataset.test]();
$('#wind').oninput = e => put($('#wind-out'), e.target.value + ' m/s');
$('#wind').onchange = e => sim({ op: 'wind', speed: Number(e.target.value) });

// ---- view and tabs ---------------------------------------------------------------------------
function toggle(k, on = !map.show[k]) {
  map.show[k] = on;
  $(`[data-toggle="${k}"]`).setAttribute('aria-pressed', String(on));
  if (state) map.setState(state);
}
for (const b of $$('[data-toggle]')) b.onclick = () => toggle(b.dataset.toggle);
for (const b of $$('[data-view]')) b.onclick = () => { map.view(b.dataset.view); for (const o of $$('[data-view]')) o.setAttribute('aria-pressed', String(o === b)); };
$('#gazebo').onclick = () => { send({ op: 'gazebo' }); hint('Gazebo is starting. Its window opens in about 20 seconds.'); setTimeout(() => { if (!map.tool) hint(''); }, 9000); };
const tabs = $$('[role="tab"]');
for (const t of tabs) {
  t.onclick = () => { for (const o of tabs) { o.setAttribute('aria-selected', String(o === t)); o.tabIndex = o === t ? 0 : -1; $('#' + o.getAttribute('aria-controls')).hidden = o !== t; } };
  t.onkeydown = e => { if (e.key === 'ArrowRight' || e.key === 'ArrowLeft') { const o = tabs[1 - tabs.indexOf(t)]; o.click(); o.focus(); } };
}
addEventListener('keydown', e => { if (e.key === 'Escape') cancel(); });

window.swarm = { get state() { return state; }, get map() { return map; }, send };   // handy in the browser console
connect();
