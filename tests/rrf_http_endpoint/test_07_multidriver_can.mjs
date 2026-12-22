import assert from 'node:assert/strict';
import { execFileSync, spawn } from 'node:child_process';
import { once } from 'node:events';
import { createReadStream } from 'node:fs';
import { mkdir, mkdtemp, rm, writeFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { Readable } from 'node:stream';
import { setTimeout as delay } from 'node:timers/promises';
import { fileURLToPath } from 'node:url';

import { RrfHttpBridge } from '../../integrations/rrf/rrfHttpBridge.js';
import { parseRrfMotorAxisMapFromConfigText, STEP_ANGLE_RAD } from '../../integrations/rrf/rrfFirmwareModel.js';
import { FileFormat } from '../../integrations/shared/fileFormatUtils.js';
import { scheduleFirmwareRecording } from '../../integrations/shared/scheduleFirmwareRecording.js';

const repo = fileURLToPath(new URL('../..', import.meta.url));
const simulator = join(repo, 'RRF/build/rrf_simulator');
const python = join(repo, '.venv/bin/python');
execFileSync(python, ['scripts/build_test_artifacts.py', 'rrf'], { cwd: repo, stdio: 'inherit' });
const port = process.env.PORT || 8093;
const config = `
G21
G90
M83
M584 X40.0 Y40.1 Z40.2 E40.3 P3
M669 K0
M92 X80 Y80 Z400 E95.922
M201 X3000 Y3000 Z3000 E3000
M203 X18000 Y18000 Z18000 E18000
M204 P3000 T3000
M566 X300 Y300 Z300 E1200
M569 P40.0 S1
M569 P40.1 S1
M569 P40.2 S1
M569 P40.3 S1
M564 H0 S0
M563 P0 D0
T0
M302 P1
`;
const origin = 'G92 X0 Y0 Z0';
const xyMove = 'G1 X10 Y5 F600';
const zExtrusionMove = 'G1 Z1 E2 F600';
const driverToAxis = parseRrfMotorAxisMapFromConfigText(config);

function near(actual, expected, description, tolerance = 1e-5) {
    assert.ok(Math.abs(actual - expected) < tolerance, `${description}: got ${actual}, expected ${expected}`);
}

// The motor moves in each step.
function checkMoves(commands, zSteps = 0, extrusion = 0) {
    const moves = commands.flatMap(command => (command.type === 'Frame' ? command.commands : [command]))
        .filter(command => command.type === 'Move');
    assert.ok(moves.length > 10, 'the shaped move should span multiple playback buckets');
    const final = moves.at(-1);
    near(final.A / STEP_ANGLE_RAD, 800, 'X steps');
    near(final.B / STEP_ANGLE_RAD, 400, 'Y steps');
    near((final.C ?? 0) / STEP_ANGLE_RAD, zSteps, 'Z steps');
    near(moves.reduce((sum, command) => sum + (command.E ?? 0), 0), extrusion, 'total extrusion in mm');
    // The first bucket ends at tick 1500, during the firmware's acceleration ramp.
    near(moves[0].A / STEP_ANGLE_RAD, 0.429325, 'first X bucket in steps', 0.002);
    return moves;
}

async function playCapture(filename, format, mapping) {
    return scheduleFirmwareRecording(Readable.toWeb(createReadStream(filename)), format, { dt: 0.002, driverToAxis: mapping });
}

const vsd = await mkdtemp(join(tmpdir(), 'rrf-multidriver-'));
let server;
try {
    await mkdir(join(vsd, 'sys'));
    await mkdir(join(vsd, 'gcodes'));
    await writeFile(join(vsd, 'sys/config.g'), config);
    const args = ['--vsd', vsd, '-c', 'sys/config.g'];
    server = spawn(simulator, [...args, '--server', '-p', port], { stdio: 'ignore' });
    const spoolCommands = [];
    const bridge = new RrfHttpBridge({
        baseUrl: `http://127.0.0.1:${port}`,
        driverToAxis,
        remoteSpoolSystem: { addCommand: command => spoolCommands.push(command) },
    });
    for (let attempt = 0; ; attempt += 1) {
        try {
            const response = await bridge.sendGCode('M115', { timeout: 500 });
            assert.match(response.reply, /FIRMWARE_NAME/);
            break;
        } catch (error) {
            if (attempt === 49 || server.exitCode !== null || server.signalCode !== null) throw error;
            await delay(100);
        }
    }
    await writeFile(join(vsd, 'sys/bad.g'), 'G1 X{var.missing}\n');
    assert.match((await bridge.sendGCode('M98 P"bad.g"')).reply, /bad.g line 1.*unknown variable/);
    await bridge.sendGCode('G4 P200');
    await bridge.sendGCode('G4 S{1+1}');
    assert.deepEqual(spoolCommands.splice(0), [{ type: 'Idle', steps: 100 }, { type: 'Idle', steps: 1000 }]);
    await bridge.sendGCode(origin);
    await writeFile(join(vsd, 'gcodes/live.g'), 'G1 X80 F600\n');
    const unsupported = /Live SD printing.*M98.*compile_gcode/;
    assert.match((await bridge.sendGCode('M32 "live.g"')).reply, unsupported);
    assert.doesNotMatch((await bridge.sendGCode('M23 "live.g"')).reply, /Error/);
    assert.match((await bridge.sendGCode('M24')).reply, unsupported);
    assert.match((await bridge.sendGCode('M114')).reply, /X:0\.000/);
    const move = await bridge.sendGCode(xyMove);
    assert.deepEqual(move.motion.map(command => [command.canAddress, command.driver, command.steps]), [
        [40, 0, 800],
        [40, 1, 400],
    ]);
    near(move.motion[0].acceleration, 4.77027862e-10, 'firmware profile', 1e-16);
    checkMoves(spoolCommands);
    const mixedMove = await bridge.sendGCode(zExtrusionMove);
    assert.deepEqual(mixedMove.motion.map(command => [command.driver, command.isExtruder]), [
        [0, false], [1, false], [2, false], [3, true],
    ]);
    near(mixedMove.motion[2].steps, 400, 'Z steps after the empty driver slots');
    checkMoves(spoolCommands, 400, 2);

    // The firmware states every remote driver's direction at the start of each reply, and
    // M569 S adds a row stamped when it runs. A macro that changes direction between moves
    // reverses only the moves that start after the change.
    const directions = (reply) => reply.rawMotionLines.filter(line => line.startsWith('D,'))
        .map(line => line.split(',').slice(1));
    assert.deepEqual(directions(mixedMove).map(([driver, forwards]) => [driver, forwards]),
        [['40.0', '1'], ['40.1', '1'], ['40.2', '1'], ['40.3', '1']]);
    const physicalY = () => spoolCommands.flatMap(command => (command.type === 'Frame' ? command.commands : [command]))
        .filter(command => command.type === 'Move' && command.B !== undefined).at(-1).B / STEP_ANGLE_RAD;
    await writeFile(join(vsd, 'sys/flip.g'), 'G1 Y10 F600\nM400\nM569 P40.1 S0\nG1 Y15 F600\n');
    const flipped = await bridge.sendGCode('M98 P"flip.g"');
    assert.doesNotMatch(flipped.reply, /Error/);
    const yRows = flipped.motion.filter(command => command.driver === 1 && command.steps !== 0);
    assert.deepEqual(yRows.map(command => command.steps), [400, 400], 'the firmware sends logical steps');
    const change = directions(flipped).find(([driver, forwards]) => driver === '40.1' && forwards === '0');
    assert.ok(change, 'M569 S0 inside the macro is reported');
    const firstEnd = yRows[0].whenToExecute + yRows[0].accelTicks + yRows[0].steadyTicks + yRows[0].decelTicks;
    assert.ok(Number(change[2]) >= firstEnd && Number(change[2]) <= yRows[1].whenToExecute,
        `the change at ${change[2]} lies between the moves (${firstEnd}, ${yRows[1].whenToExecute})`);
    near(physicalY(), 400, 'Y turns forwards, then back once reversed');
    const restored = await bridge.sendGCode('M569 P40.1 S1');
    assert.ok(directions(restored).some(([driver, forwards]) => driver === '40.1' && forwards === '1'));
    await bridge.sendGCode('G1 Y5 F600');
    near(physicalY(), -400, 'Y forwards again: back 800 steps from 400');

    await writeFile(join(vsd, 'sys/pulse.g'), 'M569.4 P40.0 T0.05\nG4 P500\nM569.4 P40.0 T0\n');
    const pulse = await bridge.sendGCode('M98 P"pulse.g"');
    assert.equal(pulse.dwellMs, undefined);
    const ticks = pulse.rawMotionLines.filter(line => line.startsWith('T,')).map(line => Number(line.split(',')[3]));
    assert.equal(ticks.length, 2);
    near(ticks[1] - ticks[0], 375000, 'half-second pulse in firmware ticks', 1500);

    // Also exercise the full seven-bit address in a batch capture.
    const highAddressConfig = config.replaceAll('40.', '104.');
    await writeFile(join(vsd, 'sys/config-recording.g'), highAddressConfig);
    await writeFile(join(vsd, 'gcodes/probe.gcode'), `${origin}\n${xyMove}\n${zExtrusionMove}\n`);
    const csvPath = join(vsd, 'probe.csv');
    execFileSync(simulator, ['--vsd', vsd, '-c', 'sys/config-recording.g',
        '--gcode', 'gcodes/probe.gcode', '--can-log', csvPath], { timeout: 15000 });
    execFileSync(python, [join(repo, 'RRF/csv2can.py'), csvPath], { timeout: 5000 });

    const mapping = parseRrfMotorAxisMapFromConfigText(highAddressConfig);
    const csvMoves = checkMoves(await playCapture(csvPath, FileFormat.RRF_CAN, mapping), 400, 2);
    const binaryMoves = checkMoves(await playCapture(join(vsd, 'probe.can'), FileFormat.RRF_CAN_BINARY, mapping), 400, 2);
    assert.equal(binaryMoves.length, csvMoves.length, 'binary playback retains the CSV bucket cadence');
    for (let i = 0; i < csvMoves.length; i += 1) {
        for (const axis of ['A', 'B', 'C', 'E']) {
            near(binaryMoves[i][axis] ?? 0, csvMoves[i][axis] ?? 0, `bucket ${i} axis ${axis}`);
        }
    }
    console.log('PASS: RRF multi-driver HTTP, CSV, and binary playback');
} finally {
    if (server && server.exitCode === null && server.signalCode === null) {
        const exited = once(server, 'exit');
        server.kill();
        await exited;
    }
    await rm(vsd, { recursive: true, force: true });
}
