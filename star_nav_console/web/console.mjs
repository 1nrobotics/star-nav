// The console's page: the map with the robot, its camera, its state, the
// mission, waypoints and manual control, over the calls of
// proto/console.proto.

import {connect} from './grpcweb.mjs';

const TEXT = {
  en: {
    title: 'console', other: '中文', live: 'live', down: 'no link',
    noNavigation: 'the navigation is not running',
    fit: 'Fit', follow: 'Follow',
    legendRobot: 'robot', legendGoal: 'planner\'s goal', legendDraft: 'new waypoints',
    legendRoute: 'route', legendMission: 'mission',
    camera: 'Camera', noCamera: 'No camera image. A MuJoCo simulation sends one when ' +
      'launched with camera_rate:=10.',
    state: 'Robot', control: 'In control', position: 'Position', heading: 'Heading',
    speed: 'Speed', mission: 'Mission', route: 'Route', contacts: 'Contacts',
    byMission: 'mission', byRoute: 'route', byManual: 'manual', byNone: 'nothing',
    blocked: 'manual: an obstacle in the way',
    noOdometry: 'no odometry', noMission: 'no mission manager',
    NONE: '—', PENDING: 'waiting', RUNNING: 'on the way', DONE: 'done', FAILED: 'failed',
    CANCELLED: 'cancelled',
    missionTitle: 'Mission', start: 'Start mission', stop: 'Stop',
    missionHint: 'The mission, a route and manual control each end the others. ' +
      'Stop (Space) ends all three and holds the robot.',
    waypoints: 'Waypoints', waypointsHint: 'Click the map to add waypoints, then send them.',
    height: 'Height (m)', send: 'Send', undo: 'Undo', clear: 'Clear',
    manual: 'Manual control', manualSpeed: 'Speed', messages: 'Messages',
    hintBODY: 'Hold a button or a key. The robot stops when it is released, and before ' +
      'an obstacle its lidar has seen: there it only turns.',
    hintWORLD: 'Hold a button or a key: the planner flies the robot that way on the map, ' +
      'at its height and round obstacles, and stops it when the key is released. It flies ' +
      'at the planner\'s speed.',
    forward: 'forward', back: 'back', left: 'turn left', right: 'turn right',
    slideLeft: 'step left', slideRight: 'step right',
    north: 'map up', south: 'map down', west: 'map left', east: 'map right',
    startMission: 'Start mission', sendWaypoints: 'Send', stopAll: 'Stop',
  },
  zh: {
    title: '控制台', other: 'English', live: '已连接', down: '未连接',
    noNavigation: '导航未运行',
    fit: '全图', follow: '跟随',
    legendRobot: '机器人', legendGoal: '规划器目标', legendDraft: '待发送任务点',
    legendRoute: '任务点路线', legendMission: '任务航点',
    camera: '摄像头', noCamera: '没有摄像头图像。MuJoCo 仿真启动时加 camera_rate:=10 即可发送图像。',
    state: '机器人状态', control: '当前控制', position: '位置', heading: '朝向',
    speed: '速度', mission: '任务', route: '任务点路线', contacts: '碰撞次数',
    byMission: '任务', byRoute: '任务点', byManual: '手动遥控', byNone: '无',
    blocked: '手动遥控：前方有障碍',
    noOdometry: '没有里程计', noMission: '任务管理节点未运行',
    NONE: '—', PENDING: '等待', RUNNING: '执行中', DONE: '已完成', FAILED: '失败',
    CANCELLED: '已取消',
    missionTitle: '任务', start: '启动任务', stop: '停止',
    missionHint: '任务、任务点路线、手动遥控三者互斥，后发出的生效。' +
      '停止（空格键）结束全部并让机器人原地保持。',
    waypoints: '任务点', waypointsHint: '在地图上点击添加任务点，然后发送。',
    height: '高度 (m)', send: '发送', undo: '撤销', clear: '清空',
    manual: '手动遥控', manualSpeed: '速度', messages: '消息',
    hintBODY: '按住按钮或按键，松开即停。靠近激光雷达看到的障碍物时停止平移，只能转向。',
    hintWORLD: '按住按钮或按键：规划器让机器人保持当前高度朝地图上的该方向飞并绕开障碍，' +
      '松开后停下。飞行速度由规划器决定。',
    forward: '前进', back: '后退', left: '左转', right: '右转',
    slideLeft: '左移', slideRight: '右移',
    north: '地图上', south: '地图下', west: '地图左', east: '地图右',
    startMission: '启动任务', sendWaypoints: '发送任务点', stopAll: '停止',
  },
};

// The notes of the service's replies, which are in English
const NOTES_ZH = [
  [/^mission started$/, '任务已启动'],
  [/^the mission is running already$/, '任务已在运行'],
  [/^the mission was started$/, '任务已启动'],
  [/^no mission manager is running$/, '任务管理节点未运行'],
  [/^no waypoints$/, '没有任务点'],
  [/^more than 200 waypoints$/, '任务点超过 200 个'],
  [/^a waypoint is not a number$/, '任务点坐标无效'],
  [/^a velocity is not a number$/, '速度无效'],
  [/^the navigation is not running$/, '导航未运行'],
  [/^no odometry$/, '没有里程计'],
  [/^stopped$/, '已停止'],
  [/^manual control$/, '手动遥控'],
  [/^the mission did not end$/, '任务未能结束'],
  [/^(\d+) waypoints?$/, '$1 个任务点'],
  [/^waypoint (\d+) was not reached in (\d+) s$/, '任务点 $1 在 $2 秒内未到达'],
];

// What the pad's buttons do, by the frame the robot takes its commands in:
// the key's label and its part of (forward, sideways, turn)
const PAD = {
  BODY: {
    w: ['forward', [1, 0, 0]], s: ['back', [-1, 0, 0]],
    a: ['left', [0, 0, 1]], d: ['right', [0, 0, -1]],
    q: ['slideLeft', [0, 0.5, 0]], e: ['slideRight', [0, -0.5, 0]],
  },
  WORLD: {
    w: ['north', [0, 1, 0]], s: ['south', [0, -1, 0]],
    a: ['west', [-1, 0, 0]], d: ['east', [1, 0, 0]],
  },
};
const ARROWS = {ArrowUp: 'w', ArrowDown: 's', ArrowLeft: 'a', ArrowRight: 'd'};

const $ = (id) => document.getElementById(id);

let language = 'en';
let client = null;
let info = null;        // Info
let state = null;       // the last State
let stateAt = -1e9;     // when it came (ms)
let imageAt = -1e9;     // when the camera's last image came (ms)
let painting = false;   // an image is being drawn
let world = null;       // the map: {image, x, y, resolution}
const drafts = [];      // waypoints not sent yet: {x, y, z}
const trail = [];       // where the robot has been: [x, y]
const held = new Set(); // the pad's keys held
let driving = false;

// -- words ----------------------------------------------------------------------

function t(key) {
  return TEXT[language][key] ?? TEXT.en[key] ?? key;
}

function note(text) {
  if (language === 'zh') {
    for (const [pattern, zh] of NOTES_ZH) {
      if (pattern.test(text)) return text.replace(pattern, zh);
    }
  }
  return text;
}

function setLanguage(to) {
  language = to;
  try {
    localStorage.setItem('language', to);
  } catch (e) {
    // The choice is not kept: nothing else changes
  }
  document.documentElement.lang = to === 'zh' ? 'zh-CN' : 'en';
  for (const element of document.querySelectorAll('[data-t]')) {
    element.textContent = t(element.dataset.t);
  }
  $('language').textContent = t('other');
  showInfo();
  showState();
  showDrafts();
}

function say(text, bad = false) {
  const item = document.createElement('li');
  const time = document.createElement('time');
  time.textContent = new Date().toTimeString().slice(0, 8);
  item.append(time, text);
  item.classList.toggle('bad', bad);
  $('log').prepend(item);
  while ($('log').children.length > 30) $('log').lastChild.remove();
}

// -- calls ------------------------------------------------------------------------

async function ask(label, method, request) {
  try {
    const reply = await client.call(method, request);
    say(`${t(label)}: ${note(reply.note)}`, !reply.ok);
    return reply.ok;
  } catch (e) {
    say(`${t(label)}: ${e.message}`, true);
    return false;
  }
}

async function watchState() {
  for (;;) {
    try {
      await client.call('StreamState', {rate: 10}, {onMessage: onState});
    } catch (e) {
      // The gateway is away: again in a moment
    }
    await new Promise((resolve) => setTimeout(resolve, 1000));
  }
}

function onState(message) {
  state = message;
  stateAt = performance.now();
  const {x, y} = state.position;
  const last = trail[trail.length - 1];
  if (state.odom_ok) {
    if (last && Math.hypot(x - last[0], y - last[1]) > 2) trail.length = 0;  // another run
    if (!last || Math.hypot(x - last[0], y - last[1]) > 0.03) trail.push([x, y]);
    if (trail.length > 4000) trail.splice(0, 1000);
  }
  if (firstLook && state.odom_ok) fit();
  showState();
  draw();
}

async function watchCamera() {
  for (;;) {
    try {
      await client.call('StreamImage', {rate: 10}, {onMessage: onImage});
    } catch (e) {
      // The gateway is away: again in a moment
    }
    await new Promise((resolve) => setTimeout(resolve, 1000));
  }
}

async function onImage(image) {
  imageAt = performance.now();
  // A slow browser leaves out images rather than fall behind
  if (painting) return;
  painting = true;
  try {
    const bitmap = await createImageBitmap(new Blob([image.data], {type: image.format}));
    const canvas = $('camera');
    if (canvas.width !== bitmap.width || canvas.height !== bitmap.height) {
      canvas.width = bitmap.width;
      canvas.height = bitmap.height;
    }
    canvas.getContext('2d').drawImage(bitmap, 0, 0);
    bitmap.close();
  } catch (e) {
    // Not an image the browser reads: the next one may be
  } finally {
    painting = false;
  }
  showCamera();
}

function showCamera() {
  const live = performance.now() - imageAt < 2000;
  $('camera').hidden = !live;
  $('camera-none').hidden = live;
}

async function readInfo() {
  try {
    info = await client.call('GetInfo');
    showInfo();
  } catch (e) {
    // The state's stream shows that the gateway is away
  }
}

async function readMap() {
  let map;
  try {
    map = await client.call('GetMap');
  } catch (e) {
    return;
  }
  if (!map.width || !map.height) {
    world = null;
    return;
  }
  const image = document.createElement('canvas');
  image.width = map.width;
  image.height = map.height;
  const context = image.getContext('2d');
  const pixels = context.createImageData(map.width, map.height);
  const [r, g, b] = rgb(colour('--wall'));
  for (let i = 0; i < map.cells.length; i++) {
    if (map.cells[i]) pixels.data.set([r, g, b, 255], 4 * i);
  }
  context.putImageData(pixels, 0, 0);
  const first = world === null;
  world = {image, x: map.origin_x, y: map.origin_y, resolution: map.resolution,
           width: map.width * map.resolution, height: map.height * map.resolution};
  if (first) fit();
  draw();
}

// -- the panels -----------------------------------------------------------------

function fixed(value, digits = 2) {
  return value.toFixed(digits);
}

function showInfo() {
  const running = info && info.robot_type;
  $('robot').textContent = running ?
    [info.robot, info.robot_type, info.planner].filter(Boolean).join(' · ') : t('noNavigation');
  const frame = info ? info.teleop_frame : 'BODY';
  const aerial = running && info.robot_type === 'aerial';
  $('height-row').hidden = !aerial;
  if (aerial && !$('height').value) $('height').value = fixed(info.altitude, 1);
  for (const button of $('pad').querySelectorAll('[data-key]')) {
    const action = PAD[frame][button.dataset.key];
    button.classList.toggle('off', !action);
    button.replaceChildren();
    if (action) {
      const key = document.createElement('kbd');
      key.textContent = button.dataset.key.toUpperCase();
      button.append(t(action[0]), key);
    }
  }
  $('manual-hint').textContent = t(`hint${frame}`);
  $('fraction-row').hidden = frame === 'WORLD';
  showFraction();
}

function showFraction() {
  const speed = (info ? info.max_speed : 1) * Number($('fraction').value);
  $('fraction-value').textContent = `${fixed(speed)} m/s`;
}

function set(id, text, bad = false) {
  $(id).textContent = text;
  $(id).classList.toggle('bad', bad);
}

function showState() {
  const live = performance.now() - stateAt < 1500;
  $('link').textContent = t(live ? 'live' : 'down');
  $('link').classList.toggle('down', !live);
  if (!state || !live) {
    for (const id of ['control', 'position', 'heading', 'speed', 'mission', 'route',
                      'contacts']) set(id, '—');
    return;
  }
  const route = state.route;
  const running = route.status === 'PENDING' || route.status === 'RUNNING';
  set('control', t(state.blocked ? 'blocked' : state.manual ? 'byManual' :
                   running ? 'byRoute' : state.mission_active ? 'byMission' : 'byNone'),
      state.blocked);
  if (state.odom_ok) {
    const p = state.position;
    set('position', `${fixed(p.x)}, ${fixed(p.y)}, ${fixed(p.z)} m`);
    set('heading', `${fixed(state.yaw * 180 / Math.PI, 0)}°`);
    set('speed', `${fixed(state.speed)} m/s`);
  } else {
    set('position', t('noOdometry'), true);
    set('heading', '—');
    set('speed', '—');
  }
  set('mission', state.mission_state || t('noMission'));
  const count = route.waypoints.length;
  const progress = count ? `${route.reached}/${count} · ` : '';
  const why = route.note ? ` (${note(route.note)})` : '';
  set('route', `${progress}${t(route.status)}${why}`, route.status === 'FAILED');
  set('contacts', state.has_contacts ? String(state.contacts) : '—', state.contacts > 0);
}

function showDrafts() {
  const list = $('drafts');
  list.replaceChildren();
  drafts.forEach((p, i) => {
    const item = document.createElement('li');
    const number = document.createElement('b');
    number.textContent = i + 1;
    const where = document.createElement('span');
    where.textContent = `${fixed(p.x)}, ${fixed(p.y)}${p.z ? `, ${fixed(p.z, 1)}` : ''}`;
    const remove = document.createElement('button');
    remove.type = 'button';
    remove.textContent = '×';
    remove.addEventListener('click', () => {
      drafts.splice(i, 1);
      showDrafts();
    });
    item.append(number, where, remove);
    list.append(item);
  });
  for (const id of ['send', 'undo', 'clear']) $(id).disabled = drafts.length === 0;
  draw();
}

// -- the map ----------------------------------------------------------------------

const canvas = $('map');
const view = {x: 0, y: 0, scale: 40};  // the world point at the centre; pixels per metre
let firstLook = true;
let drawing = false;
const colours = new Map();

function colour(name) {
  if (!colours.has(name)) {
    colours.set(name, getComputedStyle(document.documentElement).getPropertyValue(name).trim());
  }
  return colours.get(name);
}

function rgb(hex) {
  return [1, 3, 5].map((i) => parseInt(hex.slice(i, i + 2), 16));
}

function toScreen(x, y) {
  return [canvas.clientWidth / 2 + (x - view.x) * view.scale,
          canvas.clientHeight / 2 - (y - view.y) * view.scale];
}

function toWorld(sx, sy) {
  return [view.x + (sx - canvas.clientWidth / 2) / view.scale,
          view.y - (sy - canvas.clientHeight / 2) / view.scale];
}

function zoom(factor, sx = canvas.clientWidth / 2, sy = canvas.clientHeight / 2) {
  const [x, y] = toWorld(sx, sy);
  view.scale = Math.min(400, Math.max(4, view.scale * factor));
  // The point under the cursor stays there
  view.x = x - (sx - canvas.clientWidth / 2) / view.scale;
  view.y = y + (sy - canvas.clientHeight / 2) / view.scale;
  draw();
}

// The whole world in view, or the robot's surroundings without a map.
function fit() {
  let box;
  if (world) {
    box = [world.x, world.y, world.x + world.width, world.y + world.height];
  } else if (state && state.odom_ok) {
    box = [state.position.x - 6, state.position.y - 6, state.position.x + 6,
           state.position.y + 6];
  } else {
    return;
  }
  firstLook = false;
  view.x = (box[0] + box[2]) / 2;
  view.y = (box[1] + box[3]) / 2;
  view.scale = Math.min(400, Math.max(4, 0.9 * Math.min(
    canvas.clientWidth / (box[2] - box[0]), canvas.clientHeight / (box[3] - box[1]))));
  draw();
}

function draw() {
  if (!drawing) {
    drawing = true;
    requestAnimationFrame(paint);
  }
}

function dot(c, x, y, radius, fill, stroke) {
  const [sx, sy] = toScreen(x, y);
  c.beginPath();
  c.arc(sx, sy, radius, 0, 2 * Math.PI);
  if (fill) {
    c.fillStyle = fill;
    c.fill();
  }
  if (stroke) {
    c.strokeStyle = stroke;
    c.stroke();
  }
}

function line(c, points, stroke, dash = []) {
  if (points.length < 2) return;
  c.beginPath();
  points.forEach(([x, y], i) => {
    const [sx, sy] = toScreen(x, y);
    if (i) c.lineTo(sx, sy); else c.moveTo(sx, sy);
  });
  c.setLineDash(dash);
  c.strokeStyle = stroke;
  c.stroke();
  c.setLineDash([]);
}

function label(c, x, y, text, fill) {
  const [sx, sy] = toScreen(x, y);
  c.fillStyle = fill;
  c.fillText(text, sx + 9, sy - 7);
}

function paint() {
  drawing = false;
  const ratio = window.devicePixelRatio || 1;
  const width = canvas.clientWidth, height = canvas.clientHeight;
  if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
  }
  const live = state && performance.now() - stateAt < 1500 && state.odom_ok;
  if (live && $('follow').checked) {
    view.x = state.position.x;
    view.y = state.position.y;
  }
  const c = canvas.getContext('2d');
  c.setTransform(ratio, 0, 0, ratio, 0, 0);
  c.clearRect(0, 0, width, height);
  c.lineWidth = 1;
  c.font = '12px system-ui, sans-serif';

  // A line every metre, or every 5 m from far away
  const step = view.scale >= 18 ? 1 : 5;
  const [left, top] = toWorld(0, 0), [right, bottom] = toWorld(width, height);
  c.beginPath();
  for (let x = Math.ceil(left / step) * step; x <= right; x += step) {
    const sx = Math.round(toScreen(x, 0)[0]) + 0.5;
    c.moveTo(sx, 0);
    c.lineTo(sx, height);
  }
  for (let y = Math.ceil(bottom / step) * step; y <= top; y += step) {
    const sy = Math.round(toScreen(0, y)[1]) + 0.5;
    c.moveTo(0, sy);
    c.lineTo(width, sy);
  }
  c.strokeStyle = colour('--grid');
  c.stroke();

  if (world) {
    // The image's first row is the lowest y: drawn upside down
    const [sx, sy] = toScreen(world.x, world.y);
    c.save();
    c.imageSmoothingEnabled = false;
    c.translate(sx, sy);
    c.scale(1, -1);
    c.drawImage(world.image, 0, 0, world.width * view.scale, world.height * view.scale);
    c.restore();
  }

  // The origin's axes: x red, y green, one metre
  line(c, [[0, 0], [1, 0]], '#d14343');
  line(c, [[0, 0], [0, 1]], '#3c9a5f');

  if (info) {
    for (const p of info.mission_waypoints) {
      const [sx, sy] = toScreen(p.x, p.y);
      c.strokeStyle = colour('--wall');
      c.strokeRect(sx - 3.5, sy - 3.5, 7, 7);
    }
  }

  line(c, trail, colour('--ros'));

  if (state && state.route.waypoints.length) {
    const route = state.route, points = route.waypoints.map((p) => [p.x, p.y]);
    const over = route.status !== 'PENDING' && route.status !== 'RUNNING';
    c.globalAlpha = over ? 0.45 : 1;
    line(c, points, colour('--accent'));
    points.forEach(([x, y], i) => {
      dot(c, x, y, 5, i < route.reached ? colour('--sim') : colour('--accent'));
      label(c, x, y, String(i + 1), colour('--muted'));
    });
    c.globalAlpha = 1;
  }

  if (drafts.length) {
    const points = drafts.map((p) => [p.x, p.y]);
    const from = live ? [[state.position.x, state.position.y]] : [];
    line(c, from.concat(points), colour('--accent'), [5, 4]);
    points.forEach(([x, y], i) => {
      dot(c, x, y, 5, colour('--surface'), colour('--accent'));
      label(c, x, y, String(i + 1), colour('--accent'));
    });
  }

  if (state && state.has_goal) {
    c.lineWidth = 2;
    dot(c, state.goal.x, state.goal.y, 8, null, colour('--plan'));
    c.lineWidth = 1;
  }

  if (live) paintRobot(c);

  // A scale: one step of the grid
  c.fillStyle = colour('--muted');
  c.fillRect(width - 20 - step * view.scale, height - 16, step * view.scale, 2);
  c.textAlign = 'right';
  c.fillText(`${step} m`, width - 20, height - 22);
  c.textAlign = 'left';
}

function paintRobot(c) {
  const [sx, sy] = toScreen(state.position.x, state.position.y);
  // Its real size, but never too small to see
  const length = Math.max((info ? info.length : 0.4) * view.scale, 16);
  const width = Math.max((info ? info.width : 0.4) * view.scale, 10);
  c.save();
  c.translate(sx, sy);
  c.rotate(-state.yaw);
  c.fillStyle = colour('--ros');
  c.globalAlpha = 0.85;
  c.beginPath();
  if (info && info.robot_type === 'aerial') {
    c.arc(0, 0, length / 2, 0, 2 * Math.PI);
  } else {
    c.rect(-length / 2, -width / 2, length, width);
  }
  c.fill();
  c.globalAlpha = 1;
  // Which way it faces
  c.fillStyle = colour('--surface');
  c.beginPath();
  c.moveTo(length / 2 - 2, 0);
  c.lineTo(length / 2 - 2 - width * 0.45, -width * 0.3);
  c.lineTo(length / 2 - 2 - width * 0.45, width * 0.3);
  c.fill();
  c.restore();
}

function mapEvents() {
  let press = null;  // where a press began, and whether it became a drag
  canvas.addEventListener('pointerdown', (e) => {
    press = {x: e.offsetX, y: e.offsetY, viewX: view.x, viewY: view.y, dragged: false};
    canvas.setPointerCapture(e.pointerId);
  });
  canvas.addEventListener('pointermove', (e) => {
    const [x, y] = toWorld(e.offsetX, e.offsetY);
    $('cursor').textContent = `x ${fixed(x)}  y ${fixed(y)}`;
    if (!press) return;
    if (Math.hypot(e.offsetX - press.x, e.offsetY - press.y) > 5) press.dragged = true;
    if (press.dragged) {
      $('follow').checked = false;
      view.x = press.viewX - (e.offsetX - press.x) / view.scale;
      view.y = press.viewY + (e.offsetY - press.y) / view.scale;
      draw();
    }
  });
  canvas.addEventListener('pointerup', (e) => {
    if (press && !press.dragged) {
      const [x, y] = toWorld(e.offsetX, e.offsetY);
      const aerial = info && info.robot_type === 'aerial';
      drafts.push({x, y, z: aerial ? Number($('height').value) || 0 : 0});
      showDrafts();
    }
    press = null;
  });
  canvas.addEventListener('pointercancel', () => {
    press = null;
  });
  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    zoom(Math.exp(-e.deltaY * 0.0015), e.offsetX, e.offsetY);
  }, {passive: false});
  $('zoom-in').addEventListener('click', () => zoom(1.4));
  $('zoom-out').addEventListener('click', () => zoom(1 / 1.4));
  $('fit').addEventListener('click', () => {
    $('follow').checked = false;
    fit();
  });
  $('follow').addEventListener('change', draw);
  new ResizeObserver(draw).observe(canvas);
  window.matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => {
    colours.clear();
    readMap();
    draw();
  });
}

// -- manual control -----------------------------------------------------------------

function velocity() {
  const frame = info ? info.teleop_frame : 'BODY';
  const sum = [0, 0, 0];
  for (const key of held) {
    const action = PAD[frame][key];
    if (action) action[1].forEach((part, i) => {
      sum[i] += part;
    });
  }
  // The quadrotor's planner flies at its own speed: the command is a direction
  const fraction = frame === 'WORLD' ? 1 : Number($('fraction').value);
  const speed = (info ? info.max_speed : 0) * fraction;
  return {forward: sum[0] * speed, sideways: sum[1] * speed,
          turn: sum[2] * (info ? info.max_turn : 0) * fraction};
}

function hold(key, down) {
  if (down) held.add(key); else held.delete(key);
  const button = $('pad').querySelector(`[data-key="${key}"]`);
  if (button) button.classList.toggle('held', down);
}

function release() {
  for (const key of [...held]) hold(key, false);
}

// Ten commands a second while something is held, then one that says stop.
// Should that one be lost, the gateway stops the robot 0.4 s after the last.
let sending = false;
async function drive() {
  if (!client || sending || (!held.size && !driving)) return;
  const command = velocity();
  driving = held.size > 0;
  sending = true;
  try {
    const reply = await client.call('Teleop', command);
    if (!reply.ok) {
      say(`${t('manual')}: ${note(reply.note)}`, true);
      release();
      driving = false;
    }
  } catch (e) {
    release();
  }
  sending = false;
}

function typing(e) {
  return e.target instanceof HTMLInputElement && e.target.type !== 'range' &&
    e.target.type !== 'checkbox';
}

function padEvents() {
  for (const button of $('pad').querySelectorAll('[data-key]')) {
    const key = button.dataset.key;
    button.addEventListener('pointerdown', (e) => {
      button.setPointerCapture(e.pointerId);
      hold(key, true);
    });
    for (const end of ['pointerup', 'pointercancel', 'lostpointercapture']) {
      button.addEventListener(end, () => hold(key, false));
    }
    button.addEventListener('contextmenu', (e) => e.preventDefault());
  }
  window.addEventListener('keydown', (e) => {
    if (typing(e) || e.ctrlKey || e.metaKey || e.altKey) return;
    if (e.code === 'Space') {
      e.preventDefault();
      if (!e.repeat) stop();
      return;
    }
    const key = ARROWS[e.key] || e.key.toLowerCase();
    if (PAD[info ? info.teleop_frame : 'BODY'][key]) {
      e.preventDefault();
      hold(key, true);
    }
  });
  window.addEventListener('keyup', (e) => {
    hold(ARROWS[e.key] || e.key.toLowerCase(), false);
  });
  // A key released in another window is never heard of here
  window.addEventListener('blur', release);
  document.addEventListener('visibilitychange', release);
  $('fraction').addEventListener('input', showFraction);
  setInterval(drive, 100);
}

// -- start ------------------------------------------------------------------------

function stop() {
  release();
  ask('stopAll', 'Stop');
}

async function main() {
  let saved = null;
  try {
    saved = localStorage.getItem('language');
  } catch (e) {
    // The browser's language then
  }
  setLanguage(saved || (navigator.language.startsWith('zh') ? 'zh' : 'en'));
  $('language').addEventListener('click', () => setLanguage(language === 'zh' ? 'en' : 'zh'));
  mapEvents();
  padEvents();
  $('start').addEventListener('click', () => ask('startMission', 'StartMission'));
  $('stop').addEventListener('click', stop);
  $('pad-stop').addEventListener('click', stop);
  $('send').addEventListener('click', async () => {
    if (await ask('sendWaypoints', 'SendWaypoints', {points: drafts})) {
      drafts.length = 0;
      showDrafts();
    }
  });
  $('undo').addEventListener('click', () => {
    drafts.pop();
    showDrafts();
  });
  $('clear').addEventListener('click', () => {
    drafts.length = 0;
    showDrafts();
  });

  for (;;) {
    try {
      client = await connect();
      break;
    } catch (e) {
      await new Promise((resolve) => setTimeout(resolve, 1000));
    }
  }
  watchState();
  watchCamera();
  readInfo();
  readMap();
  setInterval(readInfo, 2000);
  setInterval(readMap, 10000);
  setInterval(() => {
    showState();
    showCamera();
    draw();
  }, 500);
}

main();
