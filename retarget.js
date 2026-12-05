
import * as T from 'three';
import { BVHLoader } from 'three/addons/loaders/BVHLoader.js';

const clamp = T.MathUtils.clamp;
const radians = T.MathUtils.degToRad;
const unitAxes = {
  x: new T.Vector3(1, 0, 0),
  y: new T.Vector3(0, 1, 0),
  z: new T.Vector3(0, 0, 1),
};
const normalizeName = name => name.toLowerCase().replace(/[^a-z0-9]/g, '');
const percentile = (values, p) => {
  const sorted = [...values].sort((a, b) => a - b);
  return sorted[Math.min(sorted.length - 1, Math.floor(p * sorted.length))];
};
const vec = value => new T.Vector3().fromArray(value);

export function decodeBVH(text, name = '导入动作') {
  if (text.length > 24_000_000) throw new Error('BVH 文件过大，请截取片段后导入（上限 24 MB）。');
  if (!text.includes('HIERARCHY') || !text.includes('MOTION')) throw new Error('文件不是有效的 BVH 动作。');
  const parsed = new BVHLoader().parse(text);
  if (!parsed.clip.duration || parsed.clip.duration > 180) throw new Error('请选择 0–180 秒的动作片段。');
  const bones = parsed.skeleton.bones;
  const find = aliases => bones.find(bone => aliases.includes(normalizeName(bone.name)));
  const left = {
    hip: find(['leftupleg', 'lthigh', 'lfemur', 'leftthigh']),
    knee: find(['leftleg', 'lshin', 'ltibia', 'leftshin']),
    foot: find(['leftfoot', 'lfoot']),
  };
  const right = {
    hip: find(['rightupleg', 'rthigh', 'rfemur', 'rightthigh']),
    knee: find(['rightleg', 'rshin', 'rtibia', 'rightshin']),
    foot: find(['rightfoot', 'rfoot']),
  };
  if ([...Object.values(left), ...Object.values(right)].some(bone => !bone)) {
    throw new Error('未识别左右大腿、小腿和足部。当前支持 CMU、Mixamo 和常见 BVH 命名。');
  }
  const root = bones[0];
  const mixer = new T.AnimationMixer(root);
  mixer.clipAction(parsed.clip).play();
  const fps = 30;
  const count = Math.min(5401, Math.ceil(parsed.clip.duration * fps) + 1);
  const frames = [];
  for (let i = 0; i < count; i++) {
    const time = Math.min(parsed.clip.duration, i / fps);
    mixer.setTime(time);
    root.updateMatrixWorld(true);
    const position = root.getWorldPosition(new T.Vector3());
    const rotation = root.getWorldQuaternion(new T.Quaternion());
    const legs = [left, right].map(leg => Object.fromEntries(
      Object.entries(leg).map(([key, bone]) => [key, bone.getWorldPosition(new T.Vector3()).toArray()])
    ));
    frames.push({
      time, root: position.toArray(), rotation: rotation.toArray(), legs,
      skeleton: bones.map(bone => bone.getWorldPosition(new T.Vector3()).toArray()),
    });
  }
  const floor = percentile(frames.flatMap(frame => frame.legs.map(leg => leg.foot[1])), .03);
  const legLength = percentile(frames.flatMap(frame => frame.legs.map(leg =>
    vec(leg.hip).distanceTo(vec(leg.knee)) + vec(leg.knee).distanceTo(vec(leg.foot))
  )), .5);
  if (!Number.isFinite(legLength) || legLength <= 0) throw new Error('骨架尺寸无效。');
  const initial = vec(frames[0].root);
  for (const frame of frames) {
    for (const point of [frame.root, ...frame.skeleton, ...frame.legs.flatMap(leg => Object.values(leg))]) {
      point[0] -= initial.x;
      point[1] -= floor;
      point[2] -= initial.z;
    }
    frame.contact = frame.legs.map(leg => leg.foot[1] < legLength * .075);
  }
  // Apply a short majority filter to suppress single-frame contact flicker.
  const contacts = frames.map(frame => frame.contact);
  frames.forEach((frame, i) => {
    frame.contact = [0, 1].map(side => {
      let yes = 0, total = 0;
      for (let j = Math.max(0, i - 2); j <= Math.min(frames.length - 1, i + 2); j++) {
        yes += contacts[j][side] ? 1 : 0;
        total++;
      }
      return yes >= total / 2;
    });
  });
  const parents = bones.map(bone => bones.indexOf(bone.parent));
  mixer.stopAllAction();
  mixer.uncacheRoot(root);
  return {name, fps, duration: parsed.clip.duration, frames, legLength, parents,
    jointNames: bones.map(bone => bone.name), format: 'bvh', source: '本地 BVH'};
}

export function inferProfile(model) {
  const names = [];
  model.traverse(node => { if (node.name) names.push(node.name); });
  const find = aliases => names.find(name => aliases.includes(normalizeName(name)));
  const side = letter => {
    const word = letter === 'L' ? 'left' : 'right';
    const short = letter.toLowerCase();
    return {
      hipPitch: {node: find([short + 'hippitch', word + 'hip', word + 'upleg', short + 'thigh']), axis: 'x', min: -65, max: 65},
      knee: {node: find([short + 'kneepitch', word + 'knee', word + 'leg', short + 'shin']), axis: 'x', min: -100, max: 5},
      end: find([short + 'wheelspin', word + 'wheel', word + 'foot', short + 'foot']),
      wheel: {node: find([short + 'wheelspin', word + 'wheel']), axis: 'x'},
      hipRoll: {node: find([short + 'hiproll', word + 'hiproll']), axis: 'z', min: -15, max: 15},
      hipYaw: {node: find([short + 'hipyawdemo', word + 'hipyaw']), axis: 'y', min: -120, max: 120},
    };
  };
  const inferredLegs = [side('L'), side('R')];
  const wheelNode = inferredLegs[0].wheel.node ? model.getObjectByName(inferredLegs[0].wheel.node) : null;
  const wheelRadius = wheelNode ? new T.Box3().setFromObject(wheelNode, true).getSize(new T.Vector3()).y / 2 : 0;
  return {name: '自动识别的机器人', inferred: true, wheelRadius, legs: inferredLegs};
}

export function createAdapter(model, root, suppliedProfile) {
  const profile = suppliedProfile || inferProfile(model);
  if (!Array.isArray(profile.legs) || profile.legs.length !== 2) throw new Error('机器人配置需要 legs 数组，分别描述左右腿。');
  root.updateMatrixWorld(true);
  const inverseRoot = root.matrixWorld.clone().invert();
  const legs = profile.legs.map((config, side) => {
    const hipNode = model.getObjectByName(config.hipPitch?.node);
    const kneeNode = model.getObjectByName(config.knee?.node);
    const end = model.getObjectByName(config.end);
    if (!hipNode || !kneeNode || !end) throw new Error('未能识别完整双腿。请同时导入机器人关节配置 JSON，示例可在页面下载。');
    let ancestor = end.parent;
    while (ancestor && ancestor !== kneeNode) ancestor = ancestor.parent;
    if (!ancestor) throw new Error('末端必须是膝关节的子节点，当前模型缺少可驱动的关节层级。');
    ancestor = kneeNode.parent;
    while (ancestor && ancestor !== hipNode) ancestor = ancestor.parent;
    if (!ancestor) throw new Error('膝关节必须是髋关节的子节点。');
    const variables = ['hipRoll', 'hipPitch', 'knee'].flatMap(role => {
      const joint = config[role];
      if (!joint?.node) return [];
      const node = model.getObjectByName(joint.node);
      if (!node || !unitAxes[joint.axis || 'x']) throw new Error('配置中存在未知节点或关节轴。');
      if (!Number.isFinite(joint.min) || !Number.isFinite(joint.max) || joint.min >= joint.max) throw new Error('请为每个驱动关节提供有效的 min/max 角度。');
      return [{node, role, axis: unitAxes[joint.axis || 'x'], rest: node.quaternion.clone(),
        minimum: radians(joint.min), maximum: radians(joint.max),
        flexDirection: joint.flexDirection ?? -1, value: 0}];
    });
    const wheelNode = config.wheel?.node ? model.getObjectByName(config.wheel.node) : null;
    const yawNode = config.hipYaw?.node ? model.getObjectByName(config.hipYaw.node) : null;
    const hip = hipNode.getWorldPosition(new T.Vector3()).applyMatrix4(inverseRoot);
    const knee = kneeNode.getWorldPosition(new T.Vector3()).applyMatrix4(inverseRoot);
    const foot = end.getWorldPosition(new T.Vector3()).applyMatrix4(inverseRoot);
    return {side, hipNode, kneeNode, end, hip, neutralFoot: foot.clone(), upperLength: hip.distanceTo(knee), lowerLength: knee.distanceTo(foot), length: hip.distanceTo(knee) + knee.distanceTo(foot),
      variables, wheelNode, wheelRest: wheelNode?.quaternion.clone(),
      wheelAxis: unitAxes[config.wheel?.axis || 'x'], yawNode, yawRest: yawNode?.quaternion.clone()};
  });
  const pelvis = legs[0].hip.clone().add(legs[1].hip).multiplyScalar(.5);
  const legLength = (legs[0].length + legs[1].length) / 2;
  const wheelRadius = profile.wheelRadius ?? 0;
  if (!(legLength > .001) || !(wheelRadius >= 0 && wheelRadius < legLength)) throw new Error('模型尺寸或轮径无效。');
  const restRoot = root.quaternion.clone();

  function applyVariables(leg) {
    for (const variable of leg.variables) {
      variable.node.quaternion.copy(variable.rest).multiply(
        new T.Quaternion().setFromAxisAngle(variable.axis, variable.value)
      );
    }
  }
  function solve(leg, target) {
    const sample = () => {
      applyVariables(leg);
      root.updateMatrixWorld(true);
      return leg.end.getWorldPosition(new T.Vector3());
    };
    let residual = 0;
    for (let iteration = 0; iteration < 14; iteration++) {
      const current = sample();
      const error = target.clone().sub(current);
      residual = error.length();
      if (residual < legLength * .002) break;
      const jacobian = leg.variables.map(variable => {
        const before = variable.value;
        variable.value += .0001;
        const derivative = sample().sub(current).multiplyScalar(10000);
        variable.value = before;
        return derivative;
      });
      const normal = new T.Matrix3().set(
        .00008, 0, 0, 0, .00008, 0, 0, 0, .00008
      );
      for (const derivative of jacobian) {
        const d = derivative.toArray(), a = normal.elements;
        for (let col = 0; col < 3; col++) for (let row = 0; row < 3; row++) a[col * 3 + row] += d[row] * d[col];
      }
      const step = error.applyMatrix3(normal.invert());
      leg.variables.forEach((variable, i) => {
        let minimum = variable.minimum, maximum = variable.maximum;
        if (variable.role === 'knee') {
          if (variable.flexDirection < 0) maximum = Math.min(0, maximum);
          else minimum = Math.max(0, minimum);
        }
        variable.value = clamp(variable.value + clamp(jacobian[i].dot(step), -.14, .14),
          Math.max(minimum, variable.frameStart - .07),
          Math.min(maximum, variable.frameStart + .07));
      });
    }
    sample();
    return leg.end.getWorldPosition(new T.Vector3()).distanceTo(target);
  }


  function compile(motion) {
    const scale = legLength / motion.legLength;
    const sourceSide = motion.frames[0].legs[0].hip[0] - motion.frames[0].legs[1].hip[0];
    const robotSide = legs[0].hip.x - legs[1].hip.x;
    const lateralSign = Math.sign(sourceSide * robotSide) || 1;
    const features = motion.frames.map((source, index) => {
      const q = new T.Quaternion().fromArray(source.rotation);
      const sourceHeading = new T.Euler().setFromQuaternion(q, 'YXZ').y;
      const yawInverse = new T.Quaternion().setFromAxisAngle(unitAxes.y, -sourceHeading);
      const prior = motion.frames[Math.max(0, index - 1)];
      const dt = Math.max(1 / motion.fps, source.time - prior.time);
      const speed = vec(source.root).sub(vec(prior.root)).multiplyScalar(scale / dt);
      speed.y = 0;
      speed.x *= lateralSign;
      const legs = source.legs.map(leg => {
        const upper = vec(leg.knee).sub(vec(leg.hip));
        const lower = vec(leg.foot).sub(vec(leg.knee));
        const kneeFlexion = Math.acos(clamp(upper.clone().normalize().dot(lower.clone().normalize()), -1, 1));
        const thigh = upper.applyQuaternion(yawInverse).normalize();
        return {
          flexion: kneeFlexion,
          swing: Math.atan2(-thigh.z, -thigh.y),
          spread: lateralSign * Math.atan2(thigh.x, -thigh.y),
          lift: Math.max(0, leg.foot[1] / motion.legLength),
        };
      });
      return {time: source.time, legs, contact: source.contact, velocity: speed.toArray(), heading: sourceHeading};
    });
    const baseline = features[0];
    const neutralY = Math.min(...legs.map(leg => leg.neutralFoot.y));
    const frames = [];
    const metrics = {
      clippedFrames: 0, unreachableFrames: 0, singleSupportFrames: 0, flightFrames: 0,
      maxError: 0, supportOffsetMax: 0, rollingMismatchFrames: 0, frames: features.length,
    };
    const wheelAngles = [0, 0], previousFeet = [null, null];
    const path = new T.Vector3();
    const velocity = new T.Vector3();
    let heading = 0;
    const smoothed = legs.map(() => ({flexion: .08, swing: 0, spread: 0, lift: 0}));
    for (const leg of legs) for (const variable of leg.variables) variable.value = variable.role === 'knee' ? -.08 : 0;

    for (let index = 0; index < features.length; index++) {
      const task = features[index];
      const dt = index ? Math.max(.001, task.time - features[index - 1].time) : 1 / motion.fps;
      const alpha = 1 - Math.exp(-dt / .13);
      const command = vec(task.velocity).clampLength(0, legLength * 2);
      velocity.lerp(command, alpha);
      path.addScaledVector(velocity, dt);
      if (velocity.length() > .012) {
        const desiredHeading = Math.atan2(velocity.x, velocity.z);
        const difference = Math.atan2(Math.sin(desiredHeading - heading), Math.cos(desiredHeading - heading));
        heading += clamp(difference, -dt * 1.4, dt * 1.4);
      }
      // The robot remains upright. Its body height comes from its own forward kinematics.
      root.quaternion.setFromAxisAngle(unitAxes.y, heading).multiply(restRoot);
      root.position.set(path.x, 0, path.z);
      const contact = [...task.contact];
      if (contact[0] !== contact[1]) metrics.singleSupportFrames++;
      if (!contact[0] && !contact[1]) metrics.flightFrames++;
      // Flight is excluded from this wheel-ground reconstruction.
      const robotContact = contact.some(Boolean) ? contact : [true, true];
      let clipped = false;
      const robotTasks = legs.map((leg, side) => {
        const feature = task.legs[side];
        const knee = leg.variables.find(v => v.role === 'knee');
        const maxFlexion = Math.max(.05, Math.abs(knee.minimum), Math.abs(knee.maximum));
        const requestedFlexion = Math.max(.04, feature.flexion - baseline.legs[side].flexion + .08);
        clipped ||= requestedFlexion > maxFlexion;
        const flexion = maxFlexion * .94 * Math.tanh(requestedFlexion / (maxFlexion * .94));
        const state = smoothed[side];
        const swing = clamp(feature.swing - baseline.legs[side].swing, -.65, .65);
        const spread = clamp((feature.spread - baseline.legs[side].spread) * .4, -.16, .16);
        state.flexion += alpha * (flexion - state.flexion);
        state.swing += alpha * (swing - state.swing);
        state.spread += alpha * (spread - state.spread);
        const maxLift = leg.length * (1 - Math.cos(maxFlexion)) * .7;
        const requestedLift = robotContact[side] ? 0 : feature.lift * legLength;
        clipped ||= requestedLift > maxLift;
        const lift = clamp(requestedLift, 0, maxLift);
        state.lift += alpha * (lift - state.lift);
        // The desired shortening is computed from the actual two link lengths and the allowed knee bend.
        const reach = Math.sqrt(leg.upperLength ** 2 + leg.lowerLength ** 2 +
          2 * leg.upperLength * leg.lowerLength * Math.cos(state.flexion));
        return {reach, state, maximum: maxFlexion, requestedFlexion, requestedLift};
      });
      const supportTasks = robotTasks.filter((_, side) => robotContact[side]);
      const commonShortening = supportTasks.length
        ? supportTasks.reduce((sum, task, i) => sum + legLength - task.reach, 0) / supportTasks.length
        : 0;
      const targetLocal = robotTasks.map((robotTask, side) => {
        const leg = legs[side], {state} = robotTask;
        const target = leg.neutralFoot.clone();
        target.y = neutralY + commonShortening + state.lift;
        const excursion = clamp(state.swing * leg.length * .20, -leg.length * .16, leg.length * .16);
        target.z += excursion;
        const rollJoint = leg.variables.find(v => v.role === 'hipRoll');
        if (rollJoint) {
          const maxSpread = Math.min(Math.abs(rollJoint.minimum), Math.abs(rollJoint.maximum));
          target.x += leg.length * Math.sin(clamp(state.spread, -maxSpread, maxSpread)) * .45;
        }
        return target;
      });
      let maxError = 0;
      legs.forEach((leg, side) => {
        if (leg.yawNode) leg.yawNode.quaternion.copy(leg.yawRest);
        leg.variables.forEach(variable => {variable.frameStart = variable.value;});
        const target = targetLocal[side].clone().applyQuaternion(root.quaternion).add(root.position);
        maxError = Math.max(maxError, solve(leg, target));
        clipped ||= leg.variables.some(v => Math.abs(v.value - v.minimum) < .002 || Math.abs(v.value - v.maximum) < .002);
      });
      root.updateMatrixWorld(true);
      const feet = legs.map(leg => leg.end.getWorldPosition(new T.Vector3()));
      root.position.y += wheelRadius - Math.min(...feet.map(foot => foot.y));
      root.updateMatrixWorld(true);
      const actualFeet = legs.map(leg => leg.end.getWorldPosition(new T.Vector3()));
      const supportIndices = robotContact.map((value, i) => value ? i : -1).filter(i => i >= 0);
      const supportCenter = supportIndices.reduce((v, i) => v.add(actualFeet[i]), new T.Vector3()).divideScalar(supportIndices.length);
      const actualPelvis = pelvis.clone().applyMatrix4(root.matrixWorld);
      metrics.supportOffsetMax = Math.max(metrics.supportOffsetMax,
        Math.hypot(actualPelvis.x - supportCenter.x, actualPelvis.z - supportCenter.z));
      let rollingMismatch = false;
      for (let side = 0; side < 2; side++) {
        if (previousFeet[side] && legs[side].wheelNode && robotContact[side]) {
          const movement = actualFeet[side].clone().sub(previousFeet[side]);
          const axle = legs[side].wheelAxis.clone().applyQuaternion(
            legs[side].wheelNode.getWorldQuaternion(new T.Quaternion())
          );
          axle.y = 0; axle.normalize();
          const rolling = new T.Vector3().crossVectors(axle, unitAxes.y).normalize();
          wheelAngles[side] += movement.dot(rolling) / Math.max(.001, wheelRadius);
          rollingMismatch ||= Math.abs(movement.dot(axle)) / dt > .035;
        }
        previousFeet[side] = actualFeet[side].clone();
      }
      if (rollingMismatch) metrics.rollingMismatchFrames++;
      metrics.maxError = Math.max(metrics.maxError, maxError);
      if (clipped) metrics.clippedFrames++;
      if (maxError > legLength * .04) metrics.unreachableFrames++;
      frames.push({
        time: task.time, position: root.position.toArray(), rotation: root.quaternion.toArray(),
        angles: legs.map(leg => leg.variables.map(v => v.value)), wheels: [...wheelAngles],
        contact: [...robotContact], sourceContact: [...contact], error: maxError,
        feet: actualFeet.map(v => v.toArray()),
        tasks: robotTasks.map(task => ({
          kneeFlexion: task.state.flexion, swing: task.state.swing, footLift: task.state.lift,
          originalFlexion: task.requestedFlexion, originalLift: task.requestedLift,
        })),
      });
    }
    const classification = metrics.rollingMismatchFrames / metrics.frames > .3
      ? '姿态已重建 · 轮地侧滑仍待解决'
      : metrics.flightFrames / metrics.frames > .12
        ? '已重建地面版本 · 腾空部分舍弃'
        : metrics.clippedFrames / metrics.frames > .25 ? '已按关节能力缩减幅度' : '已生成机器人关节动作';
    return {
      motion, frames, duration: motion.duration, metrics, classification,
      profileName: profile.name, scale,
      method: 'motion-features-to-robot-tasks-to-constrained-ik',
      joints: legs.map(leg => leg.variables.map(v => v.node.name)),
      inferred: !!profile.inferred,
    };
  }

  function apply(compiled, time) {
    const frames = compiled.frames;
    const index = Math.min(frames.length - 1, Math.max(0, Math.floor(time * compiled.motion.fps)));
    const a = frames[index], b = frames[Math.min(index + 1, frames.length - 1)];
    const blend = b.time > a.time ? clamp((time - a.time) / (b.time - a.time), 0, 1) : 0;
    root.position.fromArray(a.position).lerp(vec(b.position), blend);
    root.quaternion.fromArray(a.rotation).slerp(new T.Quaternion().fromArray(b.rotation), blend);
    legs.forEach((leg, side) => {
      leg.variables.forEach((v, i) => { v.value = T.MathUtils.lerp(a.angles[side][i], b.angles[side][i], blend); });
      applyVariables(leg);
      if (leg.wheelNode) leg.wheelNode.quaternion.copy(leg.wheelRest).multiply(
        new T.Quaternion().setFromAxisAngle(leg.wheelAxis, T.MathUtils.lerp(a.wheels[side], b.wheels[side], blend))
      );
    });
    root.updateMatrixWorld(true);
    return a;
  }
  return {profile, legs, legLength, pelvis, compile, apply};
}
