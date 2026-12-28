'use strict';

const assert = require('assert');
const fs = require('fs');
const vm = require('vm');

const html = fs.readFileSync('app/controller_app.html', 'utf8');
const bridge = fs.readFileSync('firmware-tx-esp12/firmware-tx-esp12.ino', 'utf8');
const scriptMatch = html.match(/<script>([\s\S]*?)<\/script>/);
assert(scriptMatch, 'controller script must exist');
assert(bridge.includes('decodeLittleEndianU16(payload + i * 2)'));
assert(bridge.includes('type == WStype_BIN && validPhoneFrame(payload, length)'));
assert.strictEqual((bridge.match(/lastPhoneFrameMs = millis\(\)/g) || []).length, 1,
  'only valid binary frames may refresh the phone watchdog');

const listeners = {};
const elements = new Map();
function element(id, dataset) {
  return {
    id,
    dataset: dataset || {},
    style: {},
    textContent: '',
    clientWidth: 220,
    classList: {
      add() {},
      remove() {},
      toggle() {}
    },
    addEventListener(name, handler) {
      listeners[`${id}:${name}`] = handler;
    },
    setPointerCapture() {},
    getBoundingClientRect() {
      return {left: 0, top: 0, width: 220, height: 220};
    }
  };
}
const modeButtons = [1000, 1500, 2000].map((value) =>
  element(`mode-${value}`, {aux2: String(value)}));
const aux2Selector = '[data-aux2]';
const document = {
  getElementById(id) {
    if (!elements.has(id)) elements.set(id, element(id));
    return elements.get(id);
  },
  querySelectorAll(selector) {
    return selector === aux2Selector ? modeButtons : [];
  }
};
const timers = [];
const sockets = [];
class MockWebSocket {
  static OPEN = 1;

  constructor(url) {
    this.url = url;
    this.readyState = MockWebSocket.OPEN;
    this.sent = [];
    sockets.push(this);
  }

  send(value) {
    this.sent.push(value);
  }

  close() {}
}
const window = {
  alert() {},
  setInterval(callback, period) {
    timers.push({callback, period});
  },
  setTimeout() {}
};

vm.runInNewContext(scriptMatch[1], {
  ArrayBuffer,
  DataView,
  Date,
  Math,
  WebSocket: MockWebSocket,
  document,
  window
});

assert.strictEqual(sockets.length, 1);
assert.strictEqual(sockets[0].url, 'ws://192.168.4.1:81/');
assert.strictEqual(timers.length, 1);
assert.strictEqual(timers[0].period, 20);
timers[0].callback();

const frame = sockets[0].sent.find((value) => value instanceof ArrayBuffer);
assert(frame, 'controller must emit a binary frame');
assert.strictEqual(frame.byteLength, 16);
const view = new DataView(frame);
const channels = Array.from({length: 8}, (_, index) =>
  view.getUint16(index * 2, true));
assert.deepStrictEqual(channels, [1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000]);
assert(channels.every((channel) => channel >= 1000 && channel <= 2000));
