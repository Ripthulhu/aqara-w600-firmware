import assert from 'node:assert/strict';
import test from 'node:test';
import {UNKNOWN_POSITION, RECOVERING_POSITION, withReferenceState} from './w600_reference.mjs';

const DEVICE = '0x00124b0000000001';
const OTHER = '0x00124b0000000002';
const CUSTOM = {w600_custom_firmware: true};
const UNKNOWN = {...CUSTOM, position: null, calibrated: 'not_ready', running_state: 'idle', w600_position_report: null};
const marker = {[0x0360]: UNKNOWN_POSITION};
const recovery = {[0x0360]: Math.fround(RECOVERING_POSITION)};
const state = {position: 24, calibrated: 'ready', running_state: 'heat', battery: 90};
const message = (data, ieee = DEVICE, type = 'attributeReport', cluster = 'manuSpecificLumi') =>
  ({cluster, type, device: {ieeeAddr: ieee}, data});

function fixture() {
  return {
    zigbeeModel: ['lumi.airrtc.aeu005'],
    model: 'W600',
    toZigbee: [{key: ['system_mode']}],
    ota: {supported: true},
    fromZigbee: [{cluster: 'manuSpecificLumi', convert: () => ({calibrated: 'ready'})}],
    extend: [{fromZigbee: [
      {cluster: 'manuSpecificLumi', convert: () => ({position: UNKNOWN_POSITION})},
      {cluster: 'manuSpecificLumi', convert: async () => ({running_state: 'heat'})},
    ]}],
  };
}
const converters = (definition) =>
  [...definition.fromZigbee, ...definition.extend.flatMap((part) => part.fromZigbee)];

function session(retained = state) {
  let current = {...retained};
  const native = {fromZigbee: [{convert(model, msg) {
    const result = {};
    if (msg.data[0x0271] !== undefined) {
      result.system_mode = msg.data[0x0271] === 0 ? 'off' : 'heat';
    }
    if (msg.data[0x0360] !== undefined) {
      result.position = msg.data[0x0360];
      result.running_state = result.position > 0 ? 'heat' : 'idle';
    }
    if (msg.data[0x027b] !== undefined) {
      result.calibrated = ['not_ready', 'ready', 'error', 'in_progress'][msg.data[0x027b]];
    }
    return result;
  }}]};
  const wrapped = withReferenceState(native);
  return async (data, type = 'attributeReport', cluster = 'manuSpecificLumi') => {
    const result = await wrapped.fromZigbee[0].convert(null,
      message(data, DEVICE, type, cluster), () => {}, {}, {state: current});
    current = {...current, ...result};
    return current;
  };
}

test('stock positions, calibration errors, and progress retain native output unchanged', async () => {
  const native = {fromZigbee: [{convert: () => state}]};
  const wrapped = withReferenceState(native);
  for (const data of [{}, {[0x027b]: 0}, {[0x027b]: 1}, {[0x027b]: 2}, {[0x027b]: 3},
    ...[0, 17.5, 100, 6553.3, -1, NaN, Infinity, '6553.5', null].map((v) => ({[0x0360]: v}))]) {
    const result = await wrapped.fromZigbee[0].convert(null, message(data), () => {}, {}, {});
    assert.strictEqual(result, state);
  }
});

test('the custom marker activates automatically without an address list', async () => {
  const wrapped = withReferenceState({fromZigbee: [{convert: () => state}]});
  for (const ieee of [DEVICE, OTHER, DEVICE.toUpperCase()]) {
    assert.deepEqual(await wrapped.fromZigbee[0].convert(null, message(marker, ieee), () => {}, {}, {}),
      {...state, ...UNKNOWN});
  }
});

test('the marker on another cluster or without a device identity does not activate', async () => {
  const wrapped = withReferenceState({fromZigbee: [{convert: () => state}]});
  for (const msg of [message(marker, DEVICE, 'attributeReport', 'hvacThermostat'),
    {cluster: 'manuSpecificLumi', data: marker}]) {
    assert.strictEqual(await wrapped.fromZigbee[0].convert(null, msg, () => {}, {}, {}), state);
  }
});

test('custom detection does not affect another stock head', async () => {
  const wrapped = withReferenceState({fromZigbee: [{convert: () => state}]});
  await wrapped.fromZigbee[0].convert(null, message(marker), () => {}, {}, {});
  for (const data of [{[0x027b]: 2}, {[0x027b]: 3}, {[0x0360]: 50}]) {
    assert.strictEqual(await wrapped.fromZigbee[0].convert(null, message(data, OTHER), () => {}, {}, {}), state);
  }
});

test('root and modern-extend converters cannot overwrite the correction in either order', async () => {
  const original = fixture();
  const wrapped = withReferenceState(original);
  for (const reverse of [false, true]) {
    const ordered = converters(wrapped);
    if (reverse) ordered.reverse();
    const msg = message(marker);
    const merged = {};
    for (const converter of ordered) {
      Object.assign(merged, await converter.convert(null, msg, () => {}, {}, {}));
    }
    assert.deepEqual(merged, UNKNOWN);
  }
  assert.notStrictEqual(wrapped.fromZigbee, original.fromZigbee);
  assert.notStrictEqual(wrapped.extend[0], original.extend[0]);
  assert.strictEqual(wrapped.ota, original.ota);
  assert.strictEqual(wrapped.toZigbee, original.toZigbee);
  assert.strictEqual(wrapped.zigbeeModel, original.zigbeeModel);
});

test('published state, callback arguments, and converter context are preserved', async () => {
  const published = [];
  const context = {};
  const msg = message(marker);
  const options = {};
  const meta = {device: {ieeeAddr: DEVICE}};
  const wrapped = withReferenceState({fromZigbee: [{convert(model, received, publish, settings, metadata) {
    assert.strictEqual(this, context);
    assert.equal(model, 'model');
    assert.strictEqual(received, msg);
    assert.strictEqual(settings, options);
    assert.strictEqual(metadata, meta);
    publish({position: UNKNOWN_POSITION, running_state: 'heat'}, 'extra');
    return undefined;
  }}]});
  const result = await wrapped.fromZigbee[0].convert.call(context, 'model', msg,
    (...args) => published.push(args), options, meta);
  assert.deepEqual(result, UNKNOWN);
  assert.deepEqual(published, [[UNKNOWN, 'extra']]);
});

test('real error or progress alongside the marker is preserved', async () => {
  for (const [value, calibrated] of [[2, 'error'], [3, 'in_progress']]) {
    const receive = session();
    assert.deepEqual(await receive({...marker, [0x027b]: value}),
      {...state, ...UNKNOWN, calibrated});
  }
});

test('autonomous recovery revokes position and ignores Ready in its own frame', async () => {
  for (const retained of [state, {...state, ...CUSTOM, w600_position_report: {position: 24, ts: 1}}]) {
    const receive = session(retained);
    for (const data of [recovery, {...recovery, [0x027b]: 1}]) {
      const {w600_recovery_report: token, ...pending} = await receive(data);
      assert.deepEqual(pending, {...state, ...UNKNOWN, calibrated: 'in_progress'});
      assert.equal(token.ieee, DEVICE);
      assert.ok(Math.abs(token.ts - Date.now() / 1000) < 1);
      assert.equal((await receive({[0x0360]: 44})).position, null);
      assert.equal((await receive({[0x027b]: 1}, 'readResponse')).position, null);
      assert.equal((await receive({[0x027b]: 1})).position, 44);
    }
    await receive(recovery);
    await receive({[0x027b]: 1});
    const confirmed = await receive({[0x0360]: 0});
    assert.equal(confirmed.calibrated, 'ready');
    assert.equal(confirmed.position, 0);
    assert.equal(confirmed.w600_position_report.position, 0);
  }
});

test('repeated recovery clears older evidence and a genuine failure wins', async () => {
  for (const failure of [{[0x027b]: 2}, {...recovery, [0x027b]: 2}]) {
    const receive = session();
    await receive(recovery);
    await receive({[0x027b]: 1});
    await receive(recovery);
    assert.equal((await receive({[0x0360]: 30})).position, null);
    assert.deepEqual(await receive(failure), {...state, ...UNKNOWN, calibrated: 'error', w600_recovery_report: null});
    assert.equal((await receive({[0x0360]: 30, [0x027b]: 1})).calibrated, 'error');
    await receive(recovery);
    await receive(marker);
    assert.equal((await receive({[0x0360]: 30, [0x027b]: 1})).calibrated, 'not_ready');
  }
});

test('cached recovery cannot start, reset or resurrect progress', async () => {
  const receive = session();
  assert.deepEqual(await receive(recovery, 'readResponse'), state);
  await receive(marker);
  await receive(recovery, 'readResponse');
  assert.equal((await receive({[0x0360]: 50, [0x027b]: 1})).calibrated, 'not_ready');
  await receive(recovery);
  await receive({[0x027b]: 1});
  await receive({...recovery, [0x027b]: 3}, 'readResponse');
  const done = await receive({[0x0360]: 50});
  assert.equal(done.calibrated, 'ready');
  for (const data of [recovery, {...recovery, [0x027b]: 3}, {...recovery, [0x027b]: 1}]) {
    assert.deepEqual(await receive(data, 'readResponse'), done);
  }
  assert.equal((await receive({[0x0360]: 75})).w600_position_report.position, 75);
});

test('a fresh autonomous marker survives restart, but neither half of completion does', async (t) => {
  let now = 1800000000000;
  t.mock.method(Date, 'now', () => now);
  for (const [first, second] of [[{[0x027b]: 1}, {[0x0360]: 24}], [{[0x0360]: 24}, {[0x027b]: 1}]]) {
    const before = session();
    await before(recovery);
    const snapshot = await before(first);
    now += 59000;
    const after = session(JSON.parse(JSON.stringify(snapshot)));
    const cached = await after({...first, ...second}, 'readResponse');
    assert.deepEqual(cached.w600_recovery_report, snapshot.w600_recovery_report);
    assert.equal(cached.position, null);
    assert.equal((await after(second)).calibrated, 'in_progress');
    const ready = await after(first);
    assert.equal(ready.calibrated, 'ready');
    assert.equal(ready.position, 24);
    assert.equal(ready.w600_recovery_report, null);
  }
});

test('restart refuses expired, future, malformed, mixed or cross-head recovery evidence', async (t) => {
  const now = 1800000000;
  t.mock.method(Date, 'now', () => now * 1000);
  const snapshot = await session()(recovery);
  for (const invalid of [
    {position: 5}, {w600_position_report: {position: 5, ts: now}},
    ...[undefined, null, {}, {ieee: OTHER, ts: now}, {ieee: DEVICE, ts: String(now)},
      {ieee: DEVICE, ts: now + 1}, {ieee: DEVICE, ts: now - 120}]
      .map(w600_recovery_report => ({w600_recovery_report})),
  ]) {
    const after = session({...snapshot, ...invalid});
    const result = await after({[0x027b]: 1, [0x0360]: 50});
    assert.equal(result.position, null);
    assert.equal(result.w600_position_report, null);
    assert.ok(result.w600_recovery_report == null);
  }
});

test('only another direct marker extends recovery; expiry revokes partial completion', async (t) => {
  let now = 1800000000000;
  t.mock.method(Date, 'now', () => now);
  const before = session();
  await before(recovery);
  now += 60000;
  const snapshot = await before(recovery);
  assert.equal(snapshot.w600_recovery_report.ts, now / 1000);
  const after = session(snapshot);
  now += 119000;
  assert.equal((await after({[0x027b]: 1})).w600_recovery_report.ts, snapshot.w600_recovery_report.ts);
  await after(recovery, 'readResponse');
  now += 1000;
  const expired = await after({[0x0360]: 10});
  assert.equal(expired.position, null);
  assert.equal(expired.w600_recovery_report, null);
  assert.equal((await after({[0x027b]: 1, [0x0360]: 10})).position, null);
  await after(recovery);
  assert.equal((await after({[0x027b]: 1, [0x0360]: 10})).position, 10);
});

test('error, lost reference and a new calibration discard the retained recovery token', async () => {
  for (const reset of [marker, {[0x027b]: 2}, {[0x027b]: 0}, {[0x027b]: 3}]) {
    const receive = session();
    await receive(recovery);
    await receive({[0x027b]: 1});
    const snapshot = await receive(reset);
    assert.equal(snapshot.w600_recovery_report, null);
    assert.equal((await receive({[0x0360]: 20})).position, null);
    const after = session(snapshot);
    assert.equal((await after({[0x027b]: 1, [0x0360]: 20})).position, null);
  }
});

test('cached recovery is stripped from native callbacks without dropping unrelated fields', async () => {
  const published = [];
  const converter = withReferenceState({fromZigbee: [{convert(model, msg, publish) {
    publish({position: 6553.4, running_state: 'heat', battery: 95});
    return {position: 6553.4, calibrated: 'in_progress', linkquality: 88};
  }}]}).fromZigbee[0];
  const result = await converter.convert(null, message(recovery, DEVICE, 'readResponse'),
    (value) => published.push(value), {}, {state: {...state, ...CUSTOM}});
  assert.deepEqual(published, [{battery: 95}]);
  assert.deepEqual(result, {linkquality: 88});
});

test('marker latch rejects independent cached Ready and position frames', async () => {
  const receive = session();
  await receive(marker);
  for (const data of [{[0x027b]: 1}, {[0x0360]: 24}, {[0x027b]: 1, [0x0360]: 24}]) {
    assert.deepEqual(await receive(data), {...state, ...UNKNOWN});
  }
});

test('fresh progress plus Ready and position reports clears in either order', async () => {
  for (const reverse of [false, true]) {
    const receive = session();
    await receive(marker);
    await receive({[0x027b]: 3});
    const completion = [{[0x027b]: 1}, {[0x0360]: 37.5}];
    if (reverse) completion.reverse();
    assert.equal((await receive(completion[0])).position, null);
    const {w600_position_report: report, ...confirmed} = await receive(completion[1]);
    assert.deepEqual(confirmed, {...state, ...CUSTOM, position: 37.5, calibrated: 'ready'});
    if (reverse) assert.equal(report, null);
    else assert.equal(report.position, 37.5);
    assert.equal((await receive({[0x0360]: 0})).position, 0);
  }
});

test('cache reads cannot start or finish reference confirmation', async () => {
  const receive = session();
  await receive(marker);
  await receive({[0x027b]: 3}, 'readResponse');
  assert.equal((await receive({[0x027b]: 1, [0x0360]: 10})).position, null);
  await receive({[0x027b]: 3});
  await receive({[0x027b]: 1, [0x0360]: 10}, 'readResponse');
  assert.equal((await receive({})).position, null);
  assert.equal((await receive({[0x027b]: 1, [0x0360]: 10})).position, 10);
});

test('retained custom state survives reload and still requires new calibration reports', async () => {
  for (const calibrated of ['not_ready', 'error', 'in_progress']) {
    const receive = session({...state, ...CUSTOM, position: null, calibrated, running_state: 'idle'});
    assert.equal((await receive({[0x027b]: 1, [0x0360]: 50})).position, null);
    await receive({[0x027b]: 3});
    assert.equal((await receive({[0x027b]: 1, [0x0360]: 50})).position, 50);
  }
  const receive = session({...state, position: null, calibrated: 'not_ready'});
  assert.equal((await receive({[0x027b]: 1, [0x0360]: 50})).position, 50);
});

test('real error interrupts completion and fresh progress resets earlier evidence', async () => {
  const receive = session();
  await receive(marker);
  await receive({[0x027b]: 3});
  await receive({[0x0360]: 20});
  assert.equal((await receive({[0x027b]: 2})).calibrated, 'error');
  assert.equal((await receive({[0x027b]: 1, [0x0360]: 20})).calibrated, 'error');
  await receive({[0x027b]: 3});
  await receive({[0x027b]: 1});
  await receive({[0x027b]: 3});
  assert.equal((await receive({[0x0360]: 20})).position, null);
  assert.equal((await receive({[0x027b]: 1})).position, 20);
});

test('another native cluster cannot overwrite latched state', async () => {
  const receive = session();
  await receive(marker);
  assert.deepEqual(await receive({[0x027b]: 1, [0x0360]: 20}, 'attributeReport', 'hvacThermostat'),
    {...state, ...UNKNOWN});
});

test('successful confirmation respects Off without inventing a heating request', async () => {
  const receive = session({...state, system_mode: 'off'});
  await receive(marker);
  await receive({[0x027b]: 3});
  const confirmed = await receive({[0x027b]: 1, [0x0360]: 50});
  assert.equal(confirmed.calibrated, 'ready');
  assert.equal(confirmed.position, 50);
  assert.equal(confirmed.running_state, 'idle');
});

test('Off stays idle through closing reports, and a new Heat report restores activity', async () => {
  const receive = session({...state, ...CUSTOM, system_mode: 'heat'});
  assert.equal((await receive({[0x0271]: 0})).running_state, 'idle');
  for (const position of [24, 17, 8, 0]) {
    const closed = await receive({[0x0360]: position});
    assert.equal(closed.position, position);
    assert.equal(closed.running_state, 'idle');
  }
  assert.equal((await receive({[0x0271]: 1, [0x0360]: 12})).running_state, 'heat');
});

test('a delayed startup marker requires a new calibration after it arrives', async () => {
  const receive = session({...state, ...CUSTOM});
  await receive({[0x027b]: 3});
  await receive(marker);
  assert.equal((await receive({[0x027b]: 1, [0x0360]: 0})).calibrated, 'not_ready');
  await receive({[0x027b]: 3});
  assert.equal((await receive({[0x027b]: 1, [0x0360]: 0})).calibrated, 'ready');
});

test('only direct position reports stamp evidence, including zero and unchanged values', async (t) => {
  let now = 1800000000123;
  t.mock.method(Date, 'now', () => now);
  const receive = session({...state, ...CUSTOM});
  for (const position of [0, 100, 37.5, 37.5]) {
    now += 5000;
    const proof = {position, ts: now / 1000};
    assert.deepEqual((await receive({[0x0360]: position})).w600_position_report, proof);
    now += 8000;
    assert.deepEqual((await receive({[0x0360]: 0}, 'readResponse')).w600_position_report, proof);
    assert.deepEqual((await receive({[0x0271]: 0})).w600_position_report, proof);
  }
});

test('unrelated frames, cache reads and other endpoints do not publish a report field', async () => {
  const wrapped = withReferenceState({fromZigbee: [{convert: () => ({position: 88})}]});
  const meta = {state: {...state, ...CUSTOM, w600_position_report: {position: 20, ts: 1}}};
  for (const msg of [message({}), message({[0x027b]: 1}), message({[0x0271]: 1}),
    message({[0x0360]: 0}, DEVICE, 'readResponse'),
    message({[0x0360]: 0}, DEVICE, 'attributeReport', 'hvacThermostat'),
    {...message({[0x0360]: 0}), endpoint: {ID: 2}}]) {
    const result = await wrapped.fromZigbee[0].convert(null, msg, () => {}, {}, meta);
    assert.equal('w600_position_report' in result, false);
  }
});

test('reference transitions revoke evidence; progress cannot supply its own completion position', async () => {
  for (const invalid of [marker, {[0x027b]: 0}, {[0x027b]: 2}, {[0x027b]: 3, [0x0360]: 80}]) {
    const receive = session({...state, ...CUSTOM});
    assert.equal((await receive({[0x0360]: 80})).w600_position_report.position, 80);
    assert.equal((await receive(invalid)).w600_position_report, null);
    assert.equal((await receive({[0x027b]: 1})).position, null);
    assert.equal((await receive({[0x0360]: 32}, 'readResponse')).w600_position_report, null);
    await receive({[0x027b]: 3});
    const complete = await receive({[0x027b]: 1, [0x0360]: 0});
    assert.equal(complete.w600_position_report.position, 0);
    assert.equal(complete.calibrated, 'ready');
  }
});

test('invalid input cannot masquerade as an opening or borrow a retained reference', async () => {
  for (const value of [-1, 100.1, '12', null, NaN, Infinity]) {
    const receive = session({...state, ...CUSTOM});
    await receive({[0x0360]: 75});
    assert.equal((await receive({[0x0360]: value})).w600_position_report, null);
  }
  const receive = session({...state, ...CUSTOM, calibrated: 'not_ready'});
  assert.equal((await receive({[0x0360]: 50, [0x027b]: 1})).w600_position_report, null);
});
