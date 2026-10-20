import { connect } from './vendor/rclnodejs-web.js';


const XBOT_STATUS = {
  '-2': ['Preview', 'off'],
  '-1': ['Unknown', 'off'],
  0: ['Undetected', 'off'],
  1: ['Discovering', 'wait'],
  2: ['Landed', 'idle'],
  3: ['Idle', 'idle'],
  4: ['Disabled', 'off'],
  5: ['Motion', 'motion'],
  6: ['Wait', 'wait'],
  7: ['Stopping', 'wait'],
  8: ['Obstacle detected', 'error'],
  9: ['Hold position', 'idle'],
  10: ['Stopped', 'off'],
  11: ['Reserved', 'off'],
  12: ['Reserved', 'off'],
  13: ['Reserved', 'off'],
  14: ['Error', 'error'],
  15: ['Uninstalled', 'off'],
};

const PMC_STATUS = {
  '-1': ['Unknown', 'off'],
  0: ['Booting', 'wait'],
  1: ['Inactive', 'off'],
  2: ['Activating', 'wait'],
  3: ['Discovery', 'wait'],
  4: ['Service', 'idle'],
  5: ['Full control', 'motion'],
  6: ['Intelligent control', 'motion'],
  7: ['Deactivating', 'wait'],
  8: ['Error handling', 'error'],
  9: ['Error', 'error'],
};

const STALE_MS = 5000;
const POLL_MS = 1000;

const tableDot = document.getElementById('table-dot');
const tableLabel = document.getElementById('table-status-label');
const tableMeta = document.getElementById('table-meta');
const fleet = document.getElementById('fleet');
const fleetEmpty = document.getElementById('fleet-empty');

let latest = { table: { status: null, xbotCount: null, updatedAt: null }, xbots: [] };

const ros = await connect({
  http: 'http://localhost:9001',
  ws: 'ws://localhost:9000/capability',
});
// ---------------------------------------------------------------------------
// Data source
//
// TODO: wire these up to the already-hosted ROS HTTP API (flextrix_restapi).
// fetchTableStatus() should return { status, xbotCount, updatedAt } sourced
// from flextrix_msgs/msg/PmcStatus.
// fetchXbotStatuses() should return [{ id, status, position: {x, y}, updatedAt }]
// sourced from flextrix_msgs/msg/XbotStatusArray.
// ---------------------------------------------------------------------------

async function onPmcStatus(msg) {
  latest.table = {
    status: msg.status,
    xbotCount: msg.xbot_count,
    updatedAt: Date.now(),
  };
  render();
}
const es = new EventSource('http://localhost:9001/capability/subscribe/pmc_status');
es.addEventListener('message', (event) => {
  const msg = JSON.parse(event.data);
  onPmcStatus(msg);
});


async function onXbotStatus(msg) {
  latest.xbots = msg.xbots.map((bot) => ({
    id: bot.xbot_id,
    status: bot.status,
    position: bot.position.pose.position,
    updatedAt: Date.now(),
  }));
  render();
}
const es2 = new EventSource('http://localhost:9001/capability/subscribe/xbot_status');
es2.addEventListener('message', (event) => {
  const msg = JSON.parse(event.data);
  onXbotStatus(msg);
});


function timeAgo(ts) {
  if (!ts) return 'never';
  const seconds = Math.round((Date.now() - ts) / 1000);
  if (seconds < 1) return 'just now';
  if (seconds < 60) return `${seconds}s ago`;
  const minutes = Math.round(seconds / 60);
  return `${minutes}m ago`;
}

function render() {
  const [label, cls] = PMC_STATUS[latest.table.status] ?? ['No signal', 'off'];
  tableDot.className = `dot ${cls}`;
  tableLabel.textContent = label;

  tableMeta.textContent = latest.table.xbotCount != null
    ? `${latest.table.xbotCount} xbots on table · updated ${timeAgo(latest.table.updatedAt)}`
    : 'Waiting for data…';

  fleet.querySelectorAll('.xbot-card').forEach((el) => el.remove());
  fleetEmpty.hidden = latest.xbots.length > 0;

  for (const bot of latest.xbots) {
    const [label, cls] = XBOT_STATUS[bot.status] ?? ['Unknown', 'off'];
    const stale = Date.now() - bot.updatedAt > STALE_MS;

    const card = document.createElement('article');
    card.className = `xbot-card ${cls}${stale ? ' stale' : ''}`;

    const pos = bot.position;
    const posLine = pos
      ? `<span>x <b>${pos.x.toFixed(2)}</b></span><span>y <b>${pos.y.toFixed(2)}</b></span>`
      : '';

    card.innerHTML = `
      <div class="xbot-card-head">
        <span class="xbot-id">Xbot ${bot.id}</span>
        <span class="xbot-pill"><span class="dot ${cls}"></span>${label}</span>
      </div>
      <div class="xbot-position mono">${posLine}</div>
      <div class="xbot-updated">updated ${timeAgo(bot.updatedAt)}</div>
    `;
    fleet.appendChild(card);
  }
}

setInterval(poll, POLL_MS);
