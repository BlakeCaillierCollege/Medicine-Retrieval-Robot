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
  heading: document.getElementById('heading')
};

function setRect(rect, x, y, width, height, radius = 0) {
  rect.setAttribute('x', x);
  rect.setAttribute('y', y);
  rect.setAttribute('width', width);
  rect.setAttribute('height', height);
  rect.setAttribute('rx', radius);
}

function drawRobot() {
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

function showNumber(element, value) {
  element.textContent = Number.isFinite(value) ? value.toFixed(2) : '—';
}

function drawVelocity(velocity) {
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

function drawObstacle(distance) {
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
  showNumber(elements.linearVelocity, data.linearVelocity);
  showNumber(elements.angularVelocity, data.angularVelocity);
  showNumber(elements.x, data.x);
  showNumber(elements.y, data.y);
  showNumber(elements.heading, data.heading);
  const heading = Number.isFinite(data.heading) ? data.heading : 0;
  elements.headingGroup.setAttribute('transform', `rotate(${-heading * 180 / Math.PI})`);
  drawVelocity(data.linearVelocity);
  drawObstacle(data.obstacleDistance);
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

document.addEventListener('keydown', event => handleKey(event, true));
document.addEventListener('keyup', event => handleKey(event, false));
window.addEventListener('blur', () => {
  for (const key of pressedKeys) {
    if (controlHandler) controlHandler({ direction: directions[key], pressed: false, key });
  }
  pressedKeys.clear();
});

drawRobot();
renderTelemetry(null);
window.robotInterface = { renderTelemetry, setControlHandler };
window.robotInterface.setControlHandler(({ direction, pressed, }) => {
  fetch('/command/velocity', {
    method: 'POST',
    body: pressed ? direction : direction.toUpperCase(),
  });
});
