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

// ---------------------------------------------------------------------------
// Phone order builder
//
// Each card is one phone configuration with a quantity. On submit every
// configuration is expanded into `count` phones and published as a
// flextrix_msgs/msg/Order on /new_order; the configuration number becomes the
// phone's variant_identifier. Hole and fuse values mirror the constants in
// flextrix_msgs/msg/Phone.msg.
// ---------------------------------------------------------------------------

const COLORS = ['black', 'white', 'blue', 'red', 'green', 'yellow'];

const HOLES = [
  ['Top left', '-20,40'],
  ['Top right', '20,40'],
  ['Bottom left', '-20,-40'],
  ['Bottom right', '20,-40'],
];

const FUSES = [
  ['Fuse 1', '0,20'],
  ['Fuse 2', '0,30'],
];

// serial_nr is an int8, so an order can hold at most 127 phones.
const MAX_PHONES = 127;

const orderDialog = document.getElementById('order-dialog');
const orderForm = document.getElementById('order-form');
const orderNrInput = document.getElementById('order-nr');
const orderPhones = document.getElementById('order-phones');
const orderMsg = document.getElementById('order-msg');
const orderSubmitBtn = document.getElementById('order-submit-btn');
const orderTotal = document.getElementById('order-total');

let nextOrderNr = 1;
let configs = [];

function newConfig() {
  return { count: 1, top_color: COLORS[0], bottom_color: COLORS[0], holes: [], fuses: [] };
}

function totalPhones() {
  return configs.reduce((sum, config) => sum + config.count, 0);
}

function renderTotal() {
  const total = totalPhones();
  orderTotal.textContent = `${total} phone${total === 1 ? '' : 's'}`;
  orderTotal.classList.toggle('error', total > MAX_PHONES);
  orderSubmitBtn.disabled = total < 1 || total > MAX_PHONES;
}

function colorSelect(field, phone) {
  const options = COLORS
    .map((c) => `<option value="${c}"${phone[field] === c ? ' selected' : ''}>${c}</option>`)
    .join('');
  return `<select data-field="${field}">${options}</select>`;
}

function checkboxes(field, choices, phone) {
  return choices
    .map(([label, value]) => `
      <label class="check">
        <input type="checkbox" data-field="${field}" value="${value}"${phone[field].includes(value) ? ' checked' : ''} />
        ${label}
      </label>`)
    .join('');
}

function generateIdentifier(holes, fuses, top_color, bottom_color) {
  const holeStr = holes.length > 0 ? `H${holes.join(',')}` : '';
  const fuseStr = fuses.length > 0 ? `F${fuses.join(',')}` : '';
  return `${top_color}-${bottom_color}${holeStr}${fuseStr}`;
}

function renderConfigs() {
  orderPhones.innerHTML = '';
  configs.forEach((phone, i) => {
    const card = document.createElement('fieldset');
    card.className = 'phone-card';
    card.dataset.index = i;
    card.innerHTML = `
      <legend>Configuration ${i + 1}</legend>
      <div class="phone-row">
        <label>Quantity <input type="number" class="qty" data-field="count" min="1" max="${MAX_PHONES}" value="${phone.count}" required /></label>
      </div>
      <div class="phone-row">
        <label>Top cover ${colorSelect('top_color', phone)}</label>
        <label>Bottom cover ${colorSelect('bottom_color', phone)}</label>
      </div>
      <div class="phone-row">
        <span class="phone-label">Holes</span>${checkboxes('holes', HOLES, phone)}
      </div>
      <div class="phone-row">
        <span class="phone-label">Fuses</span>${checkboxes('fuses', FUSES, phone)}
      </div>
      <div class="phone-tools">
        <button type="button" class="btn small danger" data-op="remove"${configs.length === 1 ? ' disabled' : ''}>Remove</button>
      </div>
    `;
    orderPhones.appendChild(card);
  });
  renderTotal();
}

orderPhones.addEventListener('input', (event) => {
  const input = event.target;
  if (input.dataset.field !== 'count') return;
  configs[input.closest('.phone-card').dataset.index].count = Math.max(0, Math.floor(Number(input.value) || 0));
  renderTotal();
});

orderPhones.addEventListener('change', (event) => {
  const input = event.target;
  const phone = configs[input.closest('.phone-card').dataset.index];
  const field = input.dataset.field;
  if (field === 'count') return;
  if (input.type === 'checkbox') {
    phone[field] = phone[field].filter((v) => v !== input.value);
    if (input.checked) phone[field].push(input.value);
  } else {
    phone[field] = input.value;
  }
});

orderPhones.addEventListener('click', (event) => {
  const op = event.target.dataset.op;
  if (!op) return;
  const i = Number(event.target.closest('.phone-card').dataset.index);
  if (op === 'remove') configs.splice(i, 1);
  renderConfigs();
});

document.getElementById('add-phone-btn').addEventListener('click', () => {
  configs.push(newConfig());
  renderConfigs();
});

document.getElementById('new-order-btn').addEventListener('click', () => {
  configs = [newConfig()];
  orderNrInput.value = nextOrderNr;
  orderMsg.textContent = '';
  orderMsg.className = 'order-msg';
  renderConfigs();
  orderDialog.showModal();
});

document.getElementById('order-cancel-btn').addEventListener('click', () => orderDialog.close());

// crypto.randomUUID() only exists in secure contexts (https/localhost)
function randomSerial() {
  return Array.from(crypto.getRandomValues(new Uint8Array(4)), (b) => b.toString(16).padStart(2, '0')).join('');
}

orderForm.addEventListener('submit', async (event) => {
  event.preventDefault();
  const orderNr = Number(orderNrInput.value);
  const order = {
    order_nr: orderNr,
    phones: configs
      .flatMap((config, i) => Array.from({ length: config.count }, () => ({
        variant_identifier: generateIdentifier(config.holes, config.fuses, config.top_color, config.bottom_color),
        top_color: config.top_color,
        bottom_color: config.bottom_color,
        holes: config.holes,
        fuses: config.fuses,
      })))
      .map((phone, i) => ({ serial_nr: randomSerial(), ...phone })),
  };

  orderSubmitBtn.disabled = true;
  try {
    const entry = trackOrder(order);
    const goal = await ros.action('/new_order',
      { order },
      {
        onFeedback: (feedback) => updateOrder(entry, {
          state: feedback.status,
          estTime: feedback.est_time,
          queued: feedback.queue,
          executing: feedback.processing,
          finished: feedback.finished,
        }),
      },
    );
    nextOrderNr = orderNr + 1;
    orderDialog.close();

    goal.result
      .then((result) => updateOrder(entry, {
        state: result.success ? 'done' : 'failed',
        estTime: null,
        message: result.message,
        // a successful order has finished every phone, even if the last feedback lagged behind
        ...(result.success && { queued: [], executing: [], finished: entry.phones.map((p) => p.serial) }),
      }))
      .catch((err) => updateOrder(entry, { state: 'failed', estTime: null, message: err.message }));
  } catch (err) {
    orders.pop();
    renderOrders();
    orderMsg.textContent = `Failed to send order: ${err.message}`;
    orderMsg.className = 'order-msg error';
  } finally {
    renderTotal();
  }
});

// ---------------------------------------------------------------------------
// Order monitor
//
// One card per order submitted from this page, driven by the /new_order
// action feedback (status mirrors the feedback constants in NewOrder.action,
// queue/processing/finished hold phone serial numbers) and its final result.
// Orders are not persisted, so a reload clears the list.
// ---------------------------------------------------------------------------

const ORDER_STATE = {
  sent: ['Sent', 'wait'],
  0: ['Queued', 'wait'],
  1: ['Planning', 'wait'],
  2: ['Executing', 'motion'],
  done: ['Done', 'idle'],
  failed: ['Failed', 'error'],
};

// phone state -> label and the class used for its colour
const PHONE_STATE = {
  queued: ['Queued', 'wait'],
  executing: ['Executing', 'motion'],
  finished: ['Finished', 'idle'],
};

const ordersEl = document.getElementById('orders');
const ordersEmpty = document.getElementById('orders-empty');

const orders = [];

function trackOrder(order) {
  const entry = {
    orderNr: order.order_nr,
    phones: order.phones.map((p) => ({ serial: p.serial_nr, variant: p.variant_identifier })),
    // serial numbers per phone state, every phone starts queued until feedback says otherwise
    queued: order.phones.map((p) => p.serial_nr),
    executing: [],
    finished: [],
    expanded: false,
    state: 'sent',
    estTime: null,
    message: '',
    submittedAt: Date.now(),
    updatedAt: Date.now(),
  };
  orders.push(entry);
  renderOrders();
  return entry;
}

function updateOrder(entry, changes) {
  Object.assign(entry, changes, { updatedAt: Date.now() });
  renderOrders();
}

function phoneState(entry, serial) {
  if (entry.finished.includes(serial)) return 'finished';
  if (entry.executing.includes(serial)) return 'executing';
  return 'queued';
}

function renderOrders() {
  ordersEl.querySelectorAll('.order-card').forEach((el) => el.remove());
  ordersEmpty.hidden = orders.length > 0;

  // newest first
  for (const entry of [...orders].reverse()) {
    const [label, cls] = ORDER_STATE[entry.state] ?? ['Unknown', 'off'];

    const card = document.createElement('article');
    card.className = `order-card ${cls}`;

    const total = entry.phones.length;
    const eta = entry.estTime != null ? `<span>ETA <b>${entry.estTime}s</b></span>` : '';

    const counts = Object.entries(PHONE_STATE)
      .map(([state, [stateLabel, stateCls]]) => `
        <span class="phone-count"><span class="dot ${stateCls}"></span>${stateLabel} <b>${entry[state].length}</b></span>`)
      .join('');

    const bar = Object.entries(PHONE_STATE)
      .map(([state, [, stateCls]]) => `<span class="${stateCls}" style="flex-grow: ${entry[state].length}"></span>`)
      .join('');

    card.innerHTML = `
      <div class="xbot-card-head">
        <span class="xbot-id">Order ${entry.orderNr}</span>
        <span class="xbot-pill"><span class="dot ${cls}"></span>${label}</span>
      </div>
      <div class="xbot-position mono">
        <span><b>${total}</b> phone${total === 1 ? '' : 's'}</span>${eta}
      </div>
      <div class="phone-progress" role="img" aria-label="${entry.finished.length} of ${total} phones finished">${bar}</div>
      <div class="phone-counts">${counts}</div>
      <details class="phone-list"${entry.expanded ? ' open' : ''}>
        <summary>Phones</summary>
        <ul></ul>
      </details>
      <div class="order-card-msg"></div>
      <div class="xbot-updated">updated ${timeAgo(entry.updatedAt)}</div>
    `;

    // serials and variants come from the order form/ROS, so keep them out of innerHTML
    const list = card.querySelector('.phone-list ul');
    for (const phone of entry.phones) {
      const [stateLabel, stateCls] = PHONE_STATE[phoneState(entry, phone.serial)];
      const row = document.createElement('li');
      row.innerHTML = `<span class="mono"></span><span class="phone-variant"></span><span class="xbot-pill"><span class="dot ${stateCls}"></span>${stateLabel}</span>`;
      row.children[0].textContent = phone.serial;
      row.children[1].textContent = phone.variant;
      list.appendChild(row);
    }
    // cards are rebuilt every second, so remember whether the list was open
    card.querySelector('.phone-list').addEventListener('toggle', (event) => {
      entry.expanded = event.target.open;
    });

    card.querySelector('.order-card-msg').textContent = entry.message;
    ordersEl.appendChild(card);
  }
}

// keep the "updated Xs ago" labels ticking between feedback messages
setInterval(renderOrders, POLL_MS);

