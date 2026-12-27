#!/usr/bin/env node
import { createBrowserClock } from '../../autocal/control/primitives/browser_clock.mjs';
import { RrfHttpBridge } from './rrfHttpBridge.js';
import { createSimulatorTransport } from '../shared/simulatorTransport.mjs';

const DEFAULT_COMMAND_ENCODER_TIMEOUT_MS = 5000;

export function createGcodeBridge({
  server = process.env.RRF_SERVER_URL || 'http://localhost:8080',
  wsPort = 8790,
  quiet = false,
  onClientChange = null,
  encoderTimeoutMs = DEFAULT_COMMAND_ENCODER_TIMEOUT_MS,
  driverToAxis = null,
  sim = false,
} = {}) {
  const helpers = createSimulatorTransport({
    wsPort, quiet, onClientChange,
    // A reset world counts encoder angles from a new zero.
    onReset: () => bridge.resetSimulationReference(),
  });
  if (sim && !helpers.wss) throw new Error('Browser simulation collection requires a WebSocket connection');
  // Clock polls must tolerate slow physics frames, just like collector waits.
  const simulationClock = sim ? createBrowserClock(() => helpers.sendEncoderRequest([], 30000), {
    onReset: () => bridge.resetSimulationReference(),
  }) : undefined;
  const encoderResolver = helpers.wss
    ? async ({ axes, timeoutMs }) => {
      const timeout = Number.isFinite(timeoutMs)
        ? Math.max(1, Math.min(timeoutMs, encoderTimeoutMs))
        : encoderTimeoutMs;
      const response = await helpers.sendEncoderRequest(axes, timeout);
      simulationClock?.observe(response.simulationClock);
      if (response && Array.isArray(response.anglesDeg)) {
        return response;
      }
      if (Array.isArray(response?.angles)) {
        return response.angles;
      }
      return [];
    }
    : null;

  const bridge = new RrfHttpBridge({
    baseUrl: server.replace(/\/$/, ''),
    driverToAxis: driverToAxis || undefined,
    remoteSpoolSystem: {
      // Firmware output belongs to the G-code, and the motion session, it was sent in.
      addCommand: (command, { gcode, session } = {}) => {
        if (!command) {
          return;
        }
        helpers.broadcast({ type: 'command', command, gcode, session });
      },
    },
    encoderResolver,
  });

  const sendGcodeLine = async (line, options = {}) => {
    const trimmed = line?.trim?.();
    if (!trimmed) {
      return null;
    }
    // Firmware runs only in a healthy session, never while a reset is outstanding.
    await helpers.motionGuard.ready();
    const context = { gcode: trimmed, session: helpers.motionGuard.session };
    let result;
    try {
      result = await bridge.sendGCode(trimmed, { ...options, context });
      // The injector can time out while the firmware is still executing.
      if (result.reply === 'Error: Command timed out') throw new Error(result.reply);
    } catch (error) {
      // A refused connection is safe for the terminal to start RRF and retry.
      // Otherwise the firmware may already have moved without us seeing it.
      if ((error.cause?.code ?? error.code) === 'ECONNREFUSED'
          || context.session !== helpers.motionGuard.session) throw error;
      helpers.motionGuard.fail(`RRF reply failed: ${error.message}`);
      throw helpers.motionGuard.fault;
    }
    // A fault reported meanwhile means this command's motion did not run as sent.
    helpers.motionGuard.check();
    helpers.broadcast({ type: 'reply', gcode: trimmed, reply: result.reply });
    return result;
  };

  // Stopping real motors must still work after a lost reply has failed the motion session.
  const sendUrgentGcodeLine = sim ? sendGcodeLine : (line, options) => bridge.sendGCode(line, options);

  return {
    bridge,
    ...helpers,
    sendGcodeLine,
    sendUrgentGcodeLine,
    simulationClock,
  };
}
