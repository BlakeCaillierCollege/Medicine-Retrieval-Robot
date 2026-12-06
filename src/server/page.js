// Replace these placeholder dimensions with measured values. SVG units per
// meter keep the robot, obstacle, and scale bar at one spatial scale.
const VIEW_CONFIG = {
  unitsPerMeter: 320,
  bodyWidthM: 0.34,
  bodyLengthM: 0.40,
  wheelWidthM: 0.055,
  wheelLengthM: 0.22,
  wheelGapM: 0.012,
  obstacleWidthM: 0.18,
  obstacleLengthM: 0.065,
  maximumSpeedMps: 0.6,
  maximumArrowLength: 150 // SVG units; speed display, not physical distance.
};

const elements = {
  headingGroup: document.getElementById('robot-heading'),
  body: document.getElementById('robot-body'),
  leftWheel: document.getElementById('left-wheel'),
  rightWheel: document.getElementById('right-wheel'),
  front: document.getElementById('robot-front'),
  arrow: document.getElementById('velocity-indicator'),
  arrowShaft: document.getElementById('velocity-shaft'),
  arrowHead: document.getElementById('velocity-head'),
  obstacle: document.getElementById('obstacle-indicator'),
  obstacleShape: document.getElementById('obstacle-shape'),
  scaleBar: document.getElementById('scale-bar'),
  linearVelocity: document.getElementById('linear-velocity'),
  angularVelocity: document.getElementById('angular-velocity'),
  x: document.getElementById('position-x'),
  y: document.getElementById('position-y'),
  heading: document.getElementById('heading'),
  telemetryStatus: document.getElementById('telemetry-status')
};

function setRect(rect, x, y, width, height, radius = 0) {
  rect.setAttribute('x', x);
  rect.setAttribute('y', y);
  rect.setAttribute('width', width);
  rect.setAttribute('height', height);
  rect.setAttribute('rx', radius);
}

function drawRobotDiagram() {
  const scale = VIEW_CONFIG.unitsPerMeter;
  const bodyWidth = VIEW_CONFIG.bodyWidthM * scale;
  const bodyLength = VIEW_CONFIG.bodyLengthM * scale;
  const wheelWidth = VIEW_CONFIG.wheelWidthM * scale;
  const wheelLength = VIEW_CONFIG.wheelLengthM * scale;
  const wheelGap = VIEW_CONFIG.wheelGapM * scale;
  setRect(elements.body, -bodyWidth / 2, -bodyLength / 2, bodyWidth, bodyLength, 16);
  setRect(elements.leftWheel, -bodyWidth / 2 - wheelGap - wheelWidth,
    -wheelLength / 2, wheelWidth, wheelLength, 4);
  setRect(elements.rightWheel, bodyWidth / 2 + wheelGap,
    -wheelLength / 2, wheelWidth, wheelLength, 4);
  const frontY = -bodyLength / 2 + 15;
  elements.front.setAttribute('x1', -bodyWidth * 0.17);
  elements.front.setAttribute('x2', bodyWidth * 0.17);
  elements.front.setAttribute('y1', frontY);
  elements.front.setAttribute('y2', frontY);
  elements.scaleBar.setAttribute('x2', -322 + 0.1 * scale);
}

function displayTelemetryNumber(element, value) {
  element.textContent = Number.isFinite(value) ? value.toFixed(2) : '—';
}

function drawVelocityArrow(velocity) {
  const { arrow, arrowShaft, arrowHead } = elements;
  if (!Number.isFinite(velocity) || velocity === 0) {
    arrow.setAttribute('visibility', 'hidden');
    return;
  }

  const limit = VIEW_CONFIG.maximumSpeedMps;
  const length = Math.min(Math.abs(velocity) / limit, 1) * VIEW_CONFIG.maximumArrowLength;
  const direction = velocity > 0 ? -1 : 1; // Front points up in local SVG coordinates.
  const bodyEdge = VIEW_CONFIG.bodyLengthM * VIEW_CONFIG.unitsPerMeter / 2;
  const startY = direction * bodyEdge;
  const tipY = direction * (bodyEdge + length);
  const headLength = Math.min(14, length * 0.6);
  const baseY = tipY - direction * headLength;
  const headHalfWidth = Math.min(9, length * 0.35);
  arrowShaft.setAttribute('x1', 0);
  arrowShaft.setAttribute('y1', startY);
  arrowShaft.setAttribute('x2', 0);
  arrowShaft.setAttribute('y2', baseY);
  arrowHead.setAttribute('points', `${-headHalfWidth},${baseY} ${headHalfWidth},${baseY} 0,${tipY}`);
  arrow.classList.toggle('is-limit', Math.abs(velocity) >= limit);
  arrow.removeAttribute('visibility');
}

function drawObstacleIndicator(distance) {
  if (!Number.isFinite(distance) || distance < 0) {
    elements.obstacle.setAttribute('visibility', 'hidden');
    return;
  }
  const scale = VIEW_CONFIG.unitsPerMeter;
  const width = VIEW_CONFIG.obstacleWidthM * scale;
  const length = VIEW_CONFIG.obstacleLengthM * scale;
  // Distance is from the body's front edge to the object's near edge.
  const nearEdgeY = -(VIEW_CONFIG.bodyLengthM / 2 + distance) * scale;
  setRect(elements.obstacleShape, -width / 2, nearEdgeY - length, width, length, 3);
  elements.obstacle.removeAttribute('visibility');
}

// Integration hook: pass a full measured snapshot with numeric linearVelocity
// (m/s), angularVelocity (rad/s), x and y (m), heading (rad), and
// obstacleDistance (m). Use null for obstacleDistance when nothing is detected.
function renderTelemetry(snapshot) {
  const data = snapshot || {};
  displayTelemetryNumber(elements.linearVelocity, data.linearVelocity);
  displayTelemetryNumber(elements.angularVelocity, data.angularVelocity);
  displayTelemetryNumber(elements.x, data.x);
  displayTelemetryNumber(elements.y, data.y);
  displayTelemetryNumber(elements.heading, data.heading);
  const heading = Number.isFinite(data.heading) ? data.heading : 0;
  elements.headingGroup.setAttribute('transform', `rotate(${-heading * 180 / Math.PI})`);
  drawVelocityArrow(data.linearVelocity);
  drawObstacleIndicator(data.obstacleDistance);
}

const directions = {
  w: 'f', ArrowUp: 'f',
  s: 'b', ArrowDown: 'b',
  a: 'l', ArrowLeft: 'l',
  d: 'r', ArrowRight: 'r', 
  ' ': "s",
};
const pressedKeys = new Set();
let controlHandler = null;

// Integration hook: callback receives { direction, pressed, key } for WASD or
// arrow keys. Connect it to your command handler; this page sends nothing.
function setControlHandler(callback) {
  controlHandler = typeof callback === 'function' ? callback : null;
}

function handleKey(event, pressed) {
  const key = event.key.length === 1 ? event.key.toLowerCase() : event.key;
  const direction = directions[key];
  if (!direction) return;
  if (pressed && event.target.closest('input, textarea, select, [contenteditable]')) return;
  event.preventDefault();
  if (pressed === pressedKeys.has(key)) return;
  if (pressed) pressedKeys.add(key);
  else pressedKeys.delete(key);
  if (controlHandler) controlHandler({ direction, pressed, key });
}

let ws = null;
let lastTelemetryAt = 0;

function setTelemetryStatus(label, state = '') {
  elements.telemetryStatus.textContent = label;
  elements.telemetryStatus.className = state ? `telemetry-status is-${state}` : 'telemetry-status';
}

function connectTelemetryWebSocket() {
  const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
  const gateway = `${protocol}//${window.location.host}/telemetry`;
  setTelemetryStatus('Connecting');
  ws = new WebSocket(gateway);

  ws.onopen = () => {
    lastTelemetryAt = Date.now();
    setTelemetryStatus('Waiting for data');
  };

  ws.onmessage = (event) => {
    try {
      const data = JSON.parse(event.data);
      const snapshot = {
        linearVelocity: data.linearVelocity ?? data.lin_vel ?? data.l,
        angularVelocity: data.angularVelocity ?? data.ang_vel ?? data.a,
        x: data.x,
        y: data.y,
        heading: data.heading ?? data.t,
        obstacleDistance: data.obstacleDistance
      };
      if (![snapshot.linearVelocity, snapshot.angularVelocity, snapshot.x,
            snapshot.y, snapshot.heading].every(Number.isFinite)) {
        throw new Error('Incomplete telemetry frame');
      }
      renderTelemetry(snapshot);
      lastTelemetryAt = Date.now();
      setTelemetryStatus('Live', 'live');
    } catch (e) {
      console.error('Invalid telemetry frame:', e, event.data);
      lastTelemetryAt = Date.now();
      setTelemetryStatus('Invalid data', 'disconnected');
    }
  };

  ws.onclose = () => {
    lastTelemetryAt = 0;
    renderTelemetry(null);
    setTelemetryStatus('Disconnected', 'disconnected');
    setTimeout(connectTelemetryWebSocket, 1000);
  };

  ws.onerror = (err) => {
    console.error('WebSocket error:', err);
    ws.close();
  };
}

let latestControl = 'ss';
let sentControl = 'ss';
let controlRequestInFlight = false;

function postVelocityCommand(state, heartbeat = false) {
  if (controlRequestInFlight || (!heartbeat && state === sentControl)) return;
  controlRequestInFlight = true;
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 1000);
  fetch('/command/velocity', {
    method: 'POST',
    body: state,
    signal: controller.signal
  }).then(response => {
    if (!response.ok) throw new Error(`Control request failed: ${response.status}`);
    sentControl = state;
  }).catch(error => {
    console.error(error);
    setTimeout(() => postVelocityCommand(latestControl), 200);
  }).finally(() => {
    clearTimeout(timeout);
    controlRequestInFlight = false;
    if (latestControl !== state) postVelocityCommand(latestControl, true);
  });
}

function sendHeldKeyCommand() {
  const held = (...keys) => keys.some(key => pressedKeys.has(key));
  const forward = held('w', 'ArrowUp');
  const backward = held('s', 'ArrowDown');
  const left = held('a', 'ArrowLeft');
  const right = held('d', 'ArrowRight');
  const stop = held(' ');
  const linear = !stop && forward !== backward ? (forward ? 'f' : 'b') : 's';
  const turn = !stop && left !== right ? (left ? 'l' : 'r') : 's';
  latestControl = linear + turn;
  postVelocityCommand(latestControl);
}

// Initialize the page after all rendering, telemetry, and control functions.
drawRobotDiagram();
renderTelemetry(null);
window.robotInterface = { renderTelemetry, setControlHandler };
setControlHandler(sendHeldKeyCommand);

document.addEventListener('keydown', event => handleKey(event, true));
document.addEventListener('keyup', event => handleKey(event, false));
window.addEventListener('blur', () => {
  const releasedKeys = [...pressedKeys];
  pressedKeys.clear();
  for (const key of releasedKeys) {
    if (controlHandler) controlHandler({ direction: directions[key], pressed: false, key });
  }
});
document.addEventListener('visibilitychange', () => {
  if (document.hidden) {
    pressedKeys.clear();
    if (controlHandler) controlHandler({ direction: 's', pressed: true, key: ' ' });
  }
});

window.addEventListener('load', connectTelemetryWebSocket);
setInterval(() => {
  if (ws?.readyState === WebSocket.OPEN &&
      lastTelemetryAt !== 0 && Date.now() - lastTelemetryAt > 2000) {
    renderTelemetry(null);
    setTelemetryStatus('No data');
  }
}, 1000);

setInterval(() => {
  if (latestControl !== 'ss' || latestControl !== sentControl) {
    postVelocityCommand(latestControl, true);
  }
}, 200);
window.addEventListener('pagehide', () => {
  navigator.sendBeacon('/command/velocity', 'ss');
});
