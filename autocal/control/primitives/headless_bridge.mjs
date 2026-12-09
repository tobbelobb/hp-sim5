// A collector can exit between sweeps; the service keeps the physics world alive.
export async function createHeadlessBridge(url) {
  let timeMs = 0;
  let backend;
  let pending = Promise.resolve();
  async function request(operation, args = {}) {
    const response = await fetch(`${url}/${operation}`, {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(args),
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error);
    timeMs = result.collector_time_s * 1000;
    backend = result.backend;
    if (simulationClock) simulationClock.observedWallMs = Date.now();
    return result;
  }
  let simulationClock;
  await request('status');
  // Every reply carries the service clock at the moment it answered, and the service does not
  // step between answering an encoder read and replying, so now() after a read is that read's time.
  simulationClock = {
    backend, source: 'headless.collectorClock', replyStamped: true, observedWallMs: Date.now(),
    now: () => timeMs,
    sleep: async ms => { await pending; await request('advance', { seconds: ms / 1000 }); },
  };
  return {
    simulationClock,
    sendGcodeLine: async line => { await pending; return (await request('gcode', { line })).result; },
    broadcast: payload => {
      pending = pending.then(() => request('payload', { payload }));
      // Its failure surfaces through the next operation, which it blocks.
      pending.catch(() => {});
    },
    // A failed operation blocks every later one until a reset recovers the session.
    // The reset runs once earlier work settles, failed or not; if it fails too, later
    // operations stay blocked. The service fails the request when hp-sim refuses it.
    resetSimulation: async () => {
      const reset = pending.catch(() => {}).then(async () => {
        const result = await request('payload', { payload: { type: 'reset' } });
        if (!result.replies?.some(message => message.type === 'reset_ack')) {
          throw new Error('Headless hp-sim did not acknowledge the reset');
        }
        return result;
      });
      pending = reset;
      await reset;
    },
    waitForHpSimConnection: async () => (await pending)?.result,
    close() {},
  };
}
