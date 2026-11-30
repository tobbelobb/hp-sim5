// The browser worker protocol around a firmware file player. Players decode into a
// PlaybackPacer sink and know nothing of workers; this adapter turns the sink into
// worker messages (see scheduledCommandFromMessage) and the pacing messages from
// RemoteSpoolSystem into pacer calls.
export function workerSink(scope) {
  return {
    command: (command) => scope.postMessage({ action: 'gcode', command }),
    idle: (steps) => scope.postMessage({ action: 'idle', steps }),
  };
}

export function isWorkerScope(scope) {
  return typeof WorkerGlobalScope !== 'undefined' && scope instanceof WorkerGlobalScope;
}

// player: { pacer, setDt(dt), run(stream, format, options), handleMessage?(data) }.
// formatFor(name, { fetched }) gives the format to play a file as, or null to refuse it.
export function serveFirmwarePlayer(scope, player, { label, formatFor }) {
  const fail = (error) => {
    console.error(`${label} failed:`, error);
    scope.postMessage({ type: 'error', message: error?.message || String(error) });
  };
  // One file at a time: a second file while one plays would share the player's state.
  let playing = false;
  const play = async (stream, format, options) => {
    if (playing) {
      fail(new Error(`${label} is still playing a file`));
      return;
    }
    playing = true;
    try {
      await player.run(stream, format, options);
      scope.postMessage({ type: 'done' });
    } catch (error) {
      fail(error);
    } finally {
      playing = false;
    }
  };
  scope.addEventListener('message', async ({ data = {} }) => {
    const { pacer } = player;
    switch (data.type) {
      case 'filename_upload': {
        const file = data.filename;
        if (!file?.stream) return;
        const format = formatFor(file.name, { fetched: false });
        if (!format) {
          scope.postMessage({ type: 'error', message: `Unsupported file type for ${label}` });
          return;
        }
        await play(file.stream(), format);
        return;
      }
      case 'filename_fetch': {
        if (!data.filename) return;
        let response;
        try {
          response = await fetch(data.filename);
          if (!response.ok || !response.body) throw new Error(`Failed to fetch ${data.filename}`);
        } catch (error) {
          fail(error);
          return;
        }
        await play(response.body, formatFor(data.filename, { fetched: true }), { preserveTiming: data.preserveTiming });
        return;
      }
      case 'set_dt':
        player.setDt(data.dt);
        return;
      case 'set_speed_scale':
        pacer.setSpeedScale(data.value);
        return;
      case 'set_asap_mode':
        pacer.setAsapMode(data.enable);
        return;
      case 'set_fast_mode':
        pacer.setFastMode(data.enable);
        return;
      case 'pause':
        pacer.pause();
        return;
      case 'resume':
        pacer.resume();
        return;
      default:
        player.handleMessage?.(data);
    }
  });
}
