// Reserved controller markers, outside the normal valve-position range.
export const UNKNOWN_POSITION = 6553.5;
export const RECOVERING_POSITION = 6553.4;
// Attribute 0x0360 is a Zigbee single-precision float.
const recoveringPosition = value => value === RECOVERING_POSITION || value === Math.fround(RECOVERING_POSITION);
const POSITION_ATTRIBUTE = 0x0360;
const CALIBRATION_ATTRIBUTE = 0x027b;
const MODE_ATTRIBUTE = 0x0271;
// Autonomous progress repeats every minute. Allow one missed marker, not a
// retained in_progress status from a previous attempt or a different head.
const recentRecovery = (token, ieee, now) => token?.ieee === ieee &&
  Number.isFinite(token.ts) && token.ts > 0 && now >= token.ts && now - token.ts < 120;

export function withReferenceState(definition) {
  const references = new Map();
  const frames = new WeakMap();
  const corrections = (msg, meta, raw) => {
    const ieee = (msg.device?.ieeeAddr ?? meta?.device?.ieeeAddr)?.toLowerCase();
    if (!ieee) return undefined;
    if (frames.has(msg)) return frames.get(msg);
    const position = raw[POSITION_ATTRIBUTE];
    const recovering = recoveringPosition(position);
    const validPosition = Number.isFinite(position) && position >= 0 && position <= 100;
    const now = Date.now() / 1000;
    const retained = meta?.state;
    const token = retained?.w600_recovery_report;
    if (!references.has(ieee)) {
      // shortcut: install before OTA so the startup marker establishes custom firmware.
      if (position !== UNKNOWN_POSITION && !recovering && retained?.w600_custom_firmware !== true) {
        return undefined;
      }
      const invalid = ['not_ready', 'error', 'in_progress'].includes(retained?.calibrated);
      const initial = invalid ? {status: retained.calibrated, progress: false} : null;
      if (initial?.status === 'in_progress' && retained.position === null &&
          retained.w600_position_report === null && recentRecovery(token, ieee, now)) {
        // Restore only the marker. Both halves of completion must arrive after restart.
        initial.progress = true;
        initial.recovery = token;
      }
      references.set(ieee, initial);
    }
    let reference = references.get(ieee);
    const hadRecovery = reference?.recovery || token != null;
    if (reference?.recovery && !recentRecovery(reference.recovery, ieee, now)) {
      reference = {status: 'in_progress', progress: false};
    }
    const calibration = raw[CALIBRATION_ATTRIBUTE];
    const report = msg.type === 'attributeReport';
    const progress = calibration === 3 || recovering;
    if (calibration === 2) {
      reference = {status: 'error', progress: false};
    } else if (calibration === 0) {
      reference = {status: 'not_ready', progress: false};
    } else if (progress) {
      if (report) {
        reference = {status: 'in_progress', progress: true};
        if (recovering) reference.recovery = {ieee, ts: now};
      } else if (reference?.status !== 'in_progress') {
        reference = {status: 'in_progress', progress: false};
      }
    } else if (position === UNKNOWN_POSITION) {
      reference = {status: 'not_ready', progress: false};
    }
    let result;
    if (reference) {
      // Cache reads cannot prove completion of a new calibration.
      if (report && reference.progress && !progress) {
        if (calibration === 1) reference.ready = true;
        if (validPosition) reference.position = position;
      }
      if (reference.ready && reference.position !== undefined) {
        result = {position: reference.position, calibrated: 'ready',
          running_state: reference.position > 0 ? 'heat' : 'idle'};
        reference = null;
      } else {
        result = {position: null, calibrated: reference.status, running_state: 'idle'};
      }
    }
    references.set(ieee, reference);
    result = {w600_custom_firmware: true, ...result};
    if (reference?.recovery || hadRecovery) result.w600_recovery_report = reference?.recovery ?? null;
    // The radio can answer reads from its cache. Only stamp a position that
    // arrived in this report; MQTT may re-publish it with later unrelated data.
    if (reference && (calibration !== undefined || POSITION_ATTRIBUTE in raw)) {
      result.w600_position_report = null;
    } else if (report && POSITION_ATTRIBUTE in raw) {
      const ready = result.calibrated === 'ready' || calibration === 1 ||
        (calibration === undefined && meta?.state?.calibrated === 'ready');
      result.w600_position_report = ready && validPosition ? {position: Math.round(position * 10) / 10, ts: now} : null;
    }
    frames.set(msg, result);
    return result;
  };
  const wrap = (converter) => ({
    ...converter,
    async convert(model, msg, publish, options, meta) {
      const raw = msg.cluster === 'manuSpecificLumi' && (msg.endpoint?.ID ?? 1) === 1 ? msg.data ?? {} : {};
      // The radio may retain the recovery marker after the move has finished.
      // A read must neither restart the latch nor leak the marker as an opening.
      const recoveryMarker = recoveringPosition(raw[POSITION_ATTRIBUTE]);
      const correction = recoveryMarker && msg.type !== 'attributeReport' ? undefined : corrections(msg, meta, raw);
      const rawMode = msg.cluster === 'manuSpecificLumi' ? msg.data?.[MODE_ATTRIBUTE] : undefined;
      const normalize = (state) => {
        if (recoveryMarker && !correction && state) {
          const clean = {...state};
          delete clean.position;
          delete clean.running_state;
          delete clean.calibrated;
          return clean;
        }
        if (!correction) return state;
        const off = rawMode === 0 ||
          (rawMode === undefined && (state?.system_mode ?? meta?.state?.system_mode) === 'off');
        // A valve can still report an opening while closing after Off.
        return {...state, ...correction, ...(off && {running_state: 'idle'})};
      };
      const wrappedPublish = (...args) => publish(normalize(args[0]), ...args.slice(1));
      return normalize(await converter.convert.call(this, model, msg, wrappedPublish, options, meta));
    },
  });
  const wrapPart = (part) => ({
    ...part,
    ...(part.fromZigbee && {fromZigbee: part.fromZigbee.map(wrap)}),
  });
  return {
    ...wrapPart(definition),
    ...(definition.extend && {extend: definition.extend.map(wrapPart)}),
  };
}
