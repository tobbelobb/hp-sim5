export function parseStage(stage) {
    return { stage };
}

export function readMachineSceneSpec(parsedStage, scenePrimPath = '/World/SlideprinterScene', options = {}) {
    const remote = Boolean(options.remote);
    const normalizedScenePrimPath = typeof scenePrimPath === 'string' && scenePrimPath.length > 0
        ? scenePrimPath
        : '/World/SlideprinterScene';
    const stage = parsedStage?.stage ?? parsedStage;
    return {
        parsedStage: { stage },
        scenePrimPath: normalizedScenePrimPath,
        sceneRoot: remote ? null : stage?.GetPrimAtPath?.(normalizedScenePrimPath) ?? null,
        remote,
    };
}

export function validateMachineSceneSpec(spec) {
    const sceneRootPath = spec.scenePrimPath.endsWith('/')
        ? spec.scenePrimPath.slice(0, -1)
        : spec.scenePrimPath;
    if (!spec.remote && !spec.sceneRoot) {
        return {
            ...spec,
            sceneRootPath,
            valid: false,
            warnings: [`setupScene: Unable to find scene root at ${spec.scenePrimPath}.`],
        };
    }
    const unsupported = spec.remote ? [] : unsupportedJointPaths(spec.sceneRoot, sceneRootPath);
    if (unsupported.length > 0) {
        return {
            ...spec,
            sceneRootPath,
            valid: false,
            warnings: unsupported.map(path => `setupScene: ${path} is a physics joint the simulator does not support. Only CableJoint prims are simulated; remove this joint or model it with cables.`),
        };
    }
    return {
        ...spec,
        sceneRootPath,
        valid: true,
        warnings: [],
    };
}

// Any prim under the scene root that is typed as a joint, or that binds two
// bodies through physics:body0/body1, must be a CableJoint. Other joints would
// otherwise be read and silently left out of the simulation.
const SUPPORTED_JOINT_TYPES = new Set(['CableJoint']);

function unsupportedJointPaths(prim, path, out = []) {
    for (const child of prim?.statements ?? []) {
        if (child.type !== 'definition') continue;
        const childPath = `${path}/${child.name}`;
        const typedAsJoint = /Joint$/.test(child.defType ?? '');
        const bindsBodies = (child.statements ?? []).some(s => s.type === 'declaration' && /^physics:body[01]$/.test(s.reference ?? ''));
        if ((typedAsJoint || bindsBodies) && !SUPPORTED_JOINT_TYPES.has(child.defType)) out.push(childPath);
        unsupportedJointPaths(child, childPath, out);
    }
    return out;
}

export function createSceneReadContext(checkedSpec, options = {}) {
    return {
        stage: checkedSpec.parsedStage.stage,
        sceneRoot: checkedSpec.sceneRoot,
        sceneRootPath: checkedSpec.sceneRootPath,
        options: {
            ...options,
            remote: checkedSpec.remote,
            scenePrimPath: checkedSpec.scenePrimPath,
        },
    };
}
