
import * as T from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { clone as cloneSkeleton } from 'three/addons/utils/SkeletonUtils.js';
import { decodeBVH, inferProfile, createAdapter, sliceMotion, findGlideSegments } from './retarget.js?v=20261207-compare4';

import { acclaimToBVH } from './asfamc.js?v=20261207-compare4';
import { loadCheckedTrajectory,loadExperimentalTrajectory } from './trajectory.js?v=20261207-compare4';

const $ = id => document.getElementById(id);
const sleepFrame = () => new Promise(resolve => {requestAnimationFrame(resolve);setTimeout(resolve,50);});
const baseProfile = {
  name: 'Roadrunner（髋转向为演示轴）', inferred: false, virtualAxes: true, wheelRadius: .05,
  legs: ['L', 'R'].map(side => ({
    hipRoll: {node: side + '_Hip_roll', axis: 'z', min: -12, max: 12},
    hipPitch: {node: side + '_Hip_pitch', axis: 'x', min: -48, max: 48},
    knee: {node: side + '_Knee_pitch', axis: 'x', min: -52, max: 52, flexDirection: -1},
    hipYaw: {node: side + '_Hip_yaw_demo', axis: 'y', min: -120, max: 120},
    end: side + '_Wheel_spin', wheel: {node: side + '_Wheel_spin', axis: 'x'},
  })),
};

export function installWorkbench(context) {
  const {scene, camera, controls, render, originalRobot, originalModel, resetDrive, setDriveEnabled} = context;
  let currentRoot, adapter, profile = baseProfile;
  let entries = [], selected = null, playing = false, clock = 0, last = 0, raf = 0;
  let libraryMode = false, busy = false, generation = 0;
  const decoded = new Map(), compiled = new Map();
  const humanGeometry = new T.BufferGeometry();
  const human = new T.LineSegments(humanGeometry, new T.LineBasicMaterial({color: 0x00856c}));
  human.frustumCulled = false;
  human.visible = false;
  scene.add(human);
  const footMarks = [0, 1].map(() => {
    const mark = new T.Mesh(new T.CircleGeometry(.055, 24),
      new T.MeshBasicMaterial({color: 0x43617c, transparent: true, opacity: .18, depthWrite: false}));
    mark.rotation.x = -Math.PI / 2;
    mark.visible = false;
    scene.add(mark);
    return mark;
  });

  function notice(message, error = false) {
    $('library-status').textContent = message;
    $('library-status').classList.toggle('error', error);
  }
  function stop() {
    playing = false;
    if (raf) cancelAnimationFrame(raf);
    raf = 0; last = 0;
    $('library-play').textContent = '播放';
  }
  function updateButtons() {
    const entry=entries.find(e=>e.id===$('motion-list').value);
    $('baseline-constraint-control').hidden=!!entry?.referenceUrl;
    $('playback-engine').disabled=busy || !entry?.physicsUrl || profile!==baseProfile;
    for(const mode of ['kinematic','physics']){
      $('variant-'+mode).disabled=busy || !entry?.kinematicUrl || profile!==baseProfile;
      $('variant-'+mode).setAttribute('aria-pressed',String($('playback-engine').value===mode));
    }
    document.querySelectorAll('[data-motion]').forEach(button=>{button.disabled=busy || !adapter || !entries.length;});
    $('compare-new').disabled=$('compare-old').disabled=busy || !adapter || !entries.length || !!entry?.referenceUrl;
    $('enforce-rolling').disabled=!!entry?.referenceUrl || busy;
    $('library-play').disabled = !selected || busy;
    $('library-time').disabled = !selected || busy;
    $('export-motion').disabled = !selected || busy;
    $('batch').disabled = busy || !adapter || !entries.length;
    $('load-motion').disabled = busy || !adapter || !entries.length;
    $('motion-list').disabled = busy || !adapter || !entries.length;
    $('robot-file').disabled = busy;
    $('motion-file').disabled = busy || !adapter;
  }
  function show() {
    libraryMode = true;
    document.querySelector('footer').hidden = true;
    resetDrive();
    originalRobot.visible = false;
    if (currentRoot) currentRoot.visible = true;
    human.visible = !!selected;
    $('workbench').hidden = false;
    document.querySelector('.hint').textContent = '绿色：源动作姿态（路径已对齐） · 实体：机器人约束试算 · 拖拽旋转 / 滚轮缩放';
    document.querySelectorAll('.drive-panel').forEach(panel => {panel.hidden = true;});
    $('nav-library').setAttribute('aria-pressed', 'true');
    $('nav-drive').setAttribute('aria-pressed', 'false');
    setDriveEnabled(false);
    render();
  }
  function hide() {
    libraryMode = false;
    document.querySelector('footer').hidden = false;
    stop();
    if (currentRoot) currentRoot.visible = false;
    human.visible = false;
    footMarks.forEach(mark => {mark.visible = false;});
    originalRobot.visible = true;
    $('workbench').hidden = true;
    document.querySelector('.hint').textContent = '点击地面设定目标 · 拖拽旋转 / 滚轮缩放';
    document.querySelectorAll('.drive-panel').forEach(panel => {panel.hidden = false;});
    $('nav-library').setAttribute('aria-pressed', 'false');
    $('nav-drive').setAttribute('aria-pressed', 'true');
    setDriveEnabled(true);
    resetDrive();
  }

  function configureRobot(model, newProfile) {
    const root = new T.Group();
    model.position.set(0, 0, 0);
    root.add(model);
    scene.add(root);
    let next;
    try { next = createAdapter(model, root, newProfile); }
    catch (error) { scene.remove(root); throw error; }
    stop();
    if (currentRoot) scene.remove(currentRoot);
    currentRoot = root; adapter = next; profile = next.profile;
    currentRoot.visible = libraryMode;
    compiled.clear(); selected = null;
    $('analysis-detail').textContent = '';
    $('batch-results').textContent = '';
    $('support-state').textContent = '—';
    $('library-joints').textContent = '—';
    $('pose-error').textContent = '—';
    refreshOptions();
    human.visible = false;
    footMarks.forEach(mark => {mark.visible = false;});
    $('robot-info').textContent = profile.name + ' · ' +
      adapter.legs.map(leg => leg.variables.length + (leg.yawNode ? 1 : 0)).join(' + ') + ' 个腿部自由度（含配置的转向轴） · ' +
      (profile.inferred ? '名称自动识别，轴向与限位待确认' : '已加载结构配置');
    $('analysis').textContent = '选择动作后自动按结构适配。';
    updateButtons();
  }
  function sourceFrame(time) {
    const motion = selected.motion;
    if(selected.sourceTimes){
      const frames=selected.frames,index=Math.min(frames.length-2,Math.max(0,Math.floor(time*selected.fps)));
      const a=frames[index],b=frames[index+1],u=T.MathUtils.clamp((time-a.time)/Math.max(1e-9,b.time-a.time),0,1);
      time=T.MathUtils.lerp(a.sourceTime||0,b.sourceTime||0,u);
    }
    const index = Math.min(motion.frames.length - 1, Math.max(0, Math.floor(time * motion.fps)));
    const frame = motion.frames[index];
    const next = motion.frames[Math.min(index + 1, motion.frames.length - 1)];
    const mix = next.time > frame.time ? T.MathUtils.clamp((time - frame.time) / (next.time - frame.time), 0, 1) : 0;
    return {frame, next, mix};
  }
  function draw(time) {
    if (!selected || !adapter) return;
    const current = adapter.apply(selected, time);
    const offset = .35;
    currentRoot.position.x += offset;
    current.feet.forEach((point, side) => {
      const mark = footMarks[side];
      mark.position.set(point[0] + offset, .001, point[2]);
      mark.visible = libraryMode;
    });
    const source = sourceFrame(time);
    const vertices = [];
    for (let i = 0; i < selected.motion.parents.length; i++) {
      const parent = selected.motion.parents[i];
      if (parent < 0) continue;
      for (const index of [parent, i]) {
        const point = new T.Vector3().fromArray(source.frame.skeleton[index])
          .lerp(new T.Vector3().fromArray(source.next.skeleton[index]), source.mix);
        const sourceRoot = new T.Vector3().fromArray(source.frame.root)
          .lerp(new T.Vector3().fromArray(source.next.root), source.mix);
        sourceRoot.y = 0;
        point.sub(sourceRoot).applyAxisAngle(new T.Vector3(0,1,0), -(selected.sourceAlignment?.initialHeading || 0));
        point.x *= selected.sourceAlignment?.lateralSign || 1;
        point.multiplyScalar(selected.scale);
        vertices.push(point.x + currentRoot.position.x - offset * 2, point.y, point.z + currentRoot.position.z);
      }
    }
    humanGeometry.setAttribute('position', new T.Float32BufferAttribute(vertices, 3));
    human.visible = libraryMode && $('show-source').checked;
    $('library-time').value = time;
    $('library-clock').textContent = time.toFixed(2) + ' / ' + selected.duration.toFixed(2) + ' s';
    const support = current.sourceContact || current.contact;
    $('support-state').textContent = selected.physicsReport ? (current.contact[0]&&current.contact[1]?'物理接触：双轮':current.contact[0]?'物理接触：左轮':current.contact[1]?'物理接触：右轮':'物理接触：无轮接触') : support[0] && support[1] ? '推断双支撑'
      : support[0] ? '推断左腿支撑' : support[1] ? '推断右腿支撑' : selected.referenceReport?'源数据腾空 · 拟合腾空阶段':'源数据腾空 · 机器人保持接地';
    $('library-joints').textContent = current.angles.map((angles,side) => (side ? '右' : '左') + '腿：髋转向 ' + T.MathUtils.radToDeg(current.steering?.[side] || 0).toFixed(0) + '° / 髋屈伸 ' + T.MathUtils.radToDeg(angles.at(-2)).toFixed(0) + '° / 膝屈伸 ' + T.MathUtils.radToDeg(angles.at(-1)).toFixed(0) + '°').join('；');
    $('pose-error-label').textContent=selected.physicsReport?'关节跟踪误差':'接地任务残差';
    $('pose-error').textContent = selected.physicsReport?T.MathUtils.radToDeg(current.error).toFixed(2)+'°':(current.error * 1000).toFixed(1) + ' mm';
    render();
  }
  function tick(now) {
    if (!playing) return;
    if (last) clock += (now - last) / 1000 * Number($('speed').value);
    last = now;
    if (clock >= selected.duration) {
      clock = selected.duration;
      stop();
    }
    draw(clock);
    if (playing) raf = requestAnimationFrame(tick);
  }
  function play() {
    if (!selected) return;
    if (clock >= selected.duration) clock = 0;
    playing = true; last = 0;
    $('library-play').textContent = '暂停';
    raf = requestAnimationFrame(tick);
  }
  function displayAnalysis(result) {
    const metrics = result.metrics, percent = count => Math.round(100 * count / metrics.frames);
    if(result.physicsReport){
      const p=result.physicsReport;
      $('analysis').textContent=result.classification+'。实际模拟 '+p.durationSimulated.toFixed(2)+' / '+p.durationRequested.toFixed(2)+' s；机身最大倾斜 '+T.MathUtils.radToDeg(p.maxTiltRad).toFixed(1)+'°。';
      $('analysis-detail').textContent='MuJoCo 离线物理仿真回放，网页不再求解物理。只施加关节力矩，机身不固定、不逐帧搬动；平均关节跟踪误差 '+T.MathUtils.radToDeg(p.meanJointTrackingRmseRad).toFixed(2)+'°，电机力矩饱和占比 '+(p.torqueSaturationFraction*100).toFixed(1)+'%。连续双轮离地 '+(p.longestFlightSeconds||0).toFixed(3)+' s，最大双轮离地间隙 '+((p.maxBothWheelClearanceM||0)*1000).toFixed(1)+' mm。短时测试通过也不代表实机平衡；质量、力矩、摩擦均为演示假设。';
      return;
    }
    if(result.referenceReport){
      const p=result.referenceReport;
      if(result.kinematicComparison){
        $('analysis').textContent='A · 本次无物理拟合。'+(p.geometryPassed?'120 Hz 采样几何筛查通过。':'几何仍需优化。')+'最大支撑间隙 '+(p.maxSupportGapM*1000).toFixed(2)+' mm。';
        $('analysis-detail').textContent='原始动作按120 Hz提取特征，按机器人连杆、关节限位和轮子方向重新拟合；不施加重力、力矩或静态重心约束。保留源动作时序与整段连续曲线，人体骨骼角度不直接复制到机器人关节。当前仅为运动学动画，不代表真实平衡。';
        return;
      }
      $('analysis').textContent='复杂动作拟合目标 · 尚未代表稳定物理执行。'+(p.geometryPassed?'采样几何筛查通过。':'仍有接触偏差，请切换物理测试查看执行差异。');
      $('analysis-detail').textContent='按人体轮滑动作的支撑时序和膝屈伸提取任务，再求解机器人关节与重心转移。最小地面间距 '+(p.minFloorGapM*1000).toFixed(2)+' mm。当前机械限位仍为重建假设；单腿滑行与跳跃需要反馈控制，不能以此动画作为平衡证据。';
      return;
    }
    if(result.nativeAudit){
      const data=result.nativeAudit,a=data.after,c=data.playbackCheck||a;
      $('analysis').textContent='当前重建模型检查：地面穿透 '+c.groundPenetrationFrames+' 帧；部件相互穿透 '+c.collisionFrames+' 帧；接地偏差最大 '+(c.supportGapMaxM*1000).toFixed(2)+' mm。';
      $('analysis-detail').textContent='整段平滑拟合，网页直接播放连续曲线。平均侧滑 '+(c.meanLateralSpeedMps*1000).toFixed(2)+' mm/s，峰值 '+(c.maxLateralSpeedMps*1000).toFixed(2)+' mm/s。关节加速度上限实测 '+a.maxJointAcceleration.toFixed(2)+' rad/s²；关节参考跟踪均方根误差 '+T.MathUtils.radToDeg(a.jointTrackingRmseRad).toFixed(1)+'°。检查含24组非相邻部件碰撞对及120Hz中间时刻；轴系、限位和惯量仍为演示假设，未证明主动平衡。';
      return;
    }
    $('analysis').textContent = result.classification + '。幅度压缩或触及限位 ' + percent(metrics.clippedFrames) +
      '%，机器人任务残差较大 ' + percent(metrics.unreachableFrames) + '%，单腿支撑 ' +
      percent(metrics.singleSupportFrames) + '%，腾空 ' + percent(metrics.flightFrames) + '%。';
    $('analysis-detail').textContent = '机器人任务最大残差 ' + (metrics.maxError * 1000).toFixed(1) +
      ' mm；机身参考点偏离支撑中心最大 ' + (metrics.supportOffsetMax * 1000).toFixed(0) +
      ' mm。接地轮平均侧滑 ' + ((metrics.meanLateralSpeed || 0) * 1000).toFixed(2) + ' mm/s；约束导致姿态缩减 ' + percent(metrics.contactLimitedFrames || 0) + '%。机器人路径 ' + (metrics.robotTravel || 0).toFixed(2) + ' m，源动作按腿长缩放后 ' + (metrics.referenceTravel || 0).toFixed(2) + ' m。按模型速度能力放慢 ' + (result.motion.timeScale || 1).toFixed(1) + ' 倍。接地高度最大偏差 ' + ((metrics.supportHeightErrorMax || 0) * 1000).toFixed(1) + ' mm。轮向由足部速度推断，未直接测到鞋轮轴；动力学平衡未验证。';
  }
  function refreshOptions() {
    const current = $('motion-list').value;
    $('motion-list').replaceChildren();
    for (const entry of entries) {
      const option = document.createElement('option');
      option.value = entry.id;
      option.textContent = entry.name + (compiled.has(entry.id) ? compiled.get(entry.id).nativeAudit ? ' · 已校验' : ' · 已试算' : '');
      $('motion-list').append(option);
    }
    if (entries.some(entry => entry.id === current)) $('motion-list').value = current;
  }
  async function decodeEntry(entry) {
    if (decoded.has(entry.id)) return decoded.get(entry.id);
    const response = await fetch(entry.url);
    if (!response.ok) throw new Error('动作文件加载失败：' + response.status);
    let motion = decodeBVH(await response.text(), entry.name,{fps:entry.sampleFps||30});
    if (entry.window) motion = sliceMotion(motion, ...entry.window, entry.name);
    motion.license = entry.license; motion.licenseUrl = entry.licenseUrl;
    motion.source = entry.source; motion.sourceUrl = entry.sourceUrl;
    decoded.set(entry.id, motion);
    return motion;
  }
  async function compileEntry(entry,motion){
    if(profile===baseProfile && entry.referenceUrl)return loadExperimentalTrajectory(entry,motion,adapter,$('playback-engine').value);
    if(profile===baseProfile && entry.id.startsWith('hdm05-') && $('enforce-rolling').checked){
      return loadCheckedTrajectory(entry,motion,adapter);
    }
    const result=adapter.compile(motion,{rollingConstraint:$('enforce-rolling').checked});
    result.classification='实时预览 · 未做完整碰撞检查；'+result.classification;
    return result;
  }
  async function choose(id,keepView=false) {
    if (!id || !entries.some(entry => entry.id === id)) return;
    if (busy || !adapter) return;
    const entry = entries.find(value => value.id === id);
    if (!entry) return;
      if(!entry.physicsUrl)$('playback-engine').value='reference';
    stop(); busy = true; updateButtons();
    const ticket = ++generation;
    try {
      notice('正在读取并按机器人结构适配：' + entry.name);
      await sleepFrame();
      const motion = await decodeEntry(entry);
      if (ticket !== generation) return;
      if (!compiled.has(id)) compiled.set(id, await compileEntry(entry,motion));
      selected = compiled.get(id); clock = 0;
      $('library-time').max = selected.duration;
      displayAnalysis(selected);
      $('source-name').textContent = entry.source + ' · ' + entry.description;
      $('source-link').href = entry.sourceUrl || '#';
      $('source-link').hidden = !entry.sourceUrl;
      refreshOptions();
      $('motion-list').value = id;
        document.querySelectorAll('[data-motion]').forEach(button=>button.setAttribute('aria-pressed',String(button.dataset.motion===id)));
        $('compare-new').setAttribute('aria-pressed',String($('enforce-rolling').checked));
        $('compare-old').setAttribute('aria-pressed',String(!$('enforce-rolling').checked));
      if(!keepView){
      const bounds = new T.Box3();
      for (const frame of selected.frames) bounds.expandByPoint(new T.Vector3().fromArray(frame.position));
      const center = bounds.getCenter(new T.Vector3());
      controls.target.set(center.x, .22, center.z);
      const span = Math.max(.9, bounds.getSize(new T.Vector3()).length() + .6);
      camera.position.set(center.x + span, span * .8, center.z + span * 1.25);
      controls.update();
      }
      notice(selected.physicsReport||selected.referenceReport?selected.classification:selected.nativeAudit ? '已加载整段拟合与MuJoCo几何校验结果 · 主动平衡未验证' : '实时试算完成 · 未做完整碰撞检查',!!selected.physicsReport&&!selected.physicsReport.shortHorizonTrackingPassed);
      document.querySelector('.hint').textContent=selected.physicsReport?'实体：MuJoCo 实际状态回放 · 绿色：人体参考 · 可暂停 / 拖动进度':selected.referenceReport?'实体：整段拟合目标（非物理执行） · 绿色：人体参考':'绿色：源动作姿态 · 实体：机器人拟合 · 拖拽旋转 / 滚轮缩放';
      draw(0);
      play();
    } catch (error) {
      notice(error.message, true);
      if (selected) draw(clock);
    } finally {
      busy = false; updateButtons();
    }
  }
  $('nav-library').addEventListener('click', show);
  document.querySelectorAll('[data-motion]').forEach(button=>button.addEventListener('click',()=>{if(busy)return;if(button.dataset.engine)$('playback-engine').value=button.dataset.engine;compiled.delete(button.dataset.motion);show();choose(button.dataset.motion);}));
  $('playback-engine').addEventListener('change',()=>{if(busy)return;show();compiled.clear();choose($('motion-list').value,true);});
  for(const mode of ['kinematic','physics'])$('variant-'+mode).addEventListener('click',()=>{
    if(busy)return;$('playback-engine').value=mode;show();compiled.clear();choose($('motion-list').value,true);
  });
  for(const [id,checked] of [['compare-new',true],['compare-old',false]])$(id).addEventListener('click',()=>{
    if(busy)return;show();$('enforce-rolling').checked=checked;compiled.clear();choose($('motion-list').value);
  });
  $('nav-drive').addEventListener('click', hide);
  $('enforce-rolling').addEventListener('change', () => {if (busy) return; compiled.clear(); choose($('motion-list').value);});
  $('motion-list').addEventListener('change', () => choose($('motion-list').value));
  $('load-motion').addEventListener('click', () => choose($('motion-list').value));
  $('library-play').addEventListener('click', () => playing ? stop() : play());
  $('library-time').addEventListener('input', () => {
    stop(); clock = Number($('library-time').value); draw(clock);
  });
  $('show-source').addEventListener('change', () => draw(clock));
  $('batch').addEventListener('click', async () => {
    if (busy) return;
    stop(); busy = true; updateButtons();
    const results = [];
    try {
      for (const entry of entries) {
        notice('批量适配 ' + (results.length + 1) + '/' + entries.length + ' · ' + entry.name);
        await sleepFrame();
        try {
          const motion = await decodeEntry(entry);
          if (!compiled.has(entry.id)) compiled.set(entry.id, await compileEntry(entry,motion));
          const result = compiled.get(entry.id);
          results.push({name: entry.name, status: result.classification, metrics: result.metrics});
        } catch (error) { results.push({name: entry.name, error: error.message}); }
      }
      $('batch-results').textContent = results.map(result =>
        result.name + '：' + (result.error || result.status)
      ).join('\n');
      notice('批量完成 · ' + results.filter(result => !result.error).length + '/' + entries.length + ' 个动作完成约束试算');
      refreshOptions();
      if (selected) draw(clock);
    } finally { busy = false; updateButtons(); }
  });
  $('motion-file').addEventListener('change', async event => {
    if (busy) return;
    const added = [], files = [...event.target.files];
    const asf = files.find(file => file.name.toLowerCase().endsWith('.asf'));
    const amcs = files.filter(file => file.name.toLowerCase().endsWith('.amc'));
    const sources = files.filter(file => file.name.toLowerCase().endsWith('.bvh'));
    try {
      if (amcs.length && !asf) throw new Error('导入 AMC 时请同时选择对应 ASF 骨架。');
      for (const file of [...sources, ...amcs]) {
        if (file.size > 24_000_000) throw new Error('文件超过 24 MB。');
        const text = file.name.toLowerCase().endsWith('.amc')
          ? acclaimToBVH(await asf.text(), await file.text(), Number($('source-fps').value)) : await file.text();
        const motion = decodeBVH(text, file.name);
        const id = 'local-' + crypto.randomUUID();
        const entry = {id, name: file.name, source: '本地动作文件', sourceUrl: '',
          description: '来源与轴向需自行核对', category: '导入'};
        decoded.set(id, motion); entries.push(entry); added.push(id);
        for (const candidate of findGlideSegments(motion)) {
          const clipId = id + '-' + candidate.start;
          const name = file.name + ' · 近似平地候选 ' + candidate.start.toFixed(1) + '–' + candidate.end.toFixed(1) + 's';
          decoded.set(clipId, sliceMotion(motion,candidate.start,candidate.end,name));
          entries.push({...entry,id:clipId,name}); added.push(clipId);
        }
      }
    } catch (error) {notice(error.message,true);}
    event.target.value = ''; refreshOptions(); updateButtons();
    if (added.length) await choose(added.length > 1 ? added[1] : added[0]);
  });
  $('robot-file').addEventListener('change', async event => {
    const files = [...event.target.files];
    const glb = files.find(file => file.name.toLowerCase().endsWith('.glb'));
    const settings = files.find(file => file.name.toLowerCase().endsWith('.json'));
    if (!glb) { notice('请选择 GLB，可同时选择关节配置 JSON。', true); return; }
    if (glb.size > 35_000_000) { notice('模型超过 35 MB，请先简化。', true); return; }
    busy = true; updateButtons(); stop();
    try {
      const asset = await new GLTFLoader().parseAsync(await glb.arrayBuffer(), '');
      const config = settings ? JSON.parse(await settings.text()) : inferProfile(asset.scene);
      configureRobot(asset.scene, config);
      notice(config.inferred ? '模型已载入，关节名称自动匹配；轴向和限位是默认假设，请用配置确认。' : '模型与结构配置已载入。');
    } catch (error) { notice(error.message, true); }
    finally { busy = false; event.target.value = ''; updateButtons(); }
  });
  $('restore-robot').addEventListener('click', () => {
    if (busy) return;
    resetDrive();
    const copy = cloneSkeleton(originalModel); copy.position.set(0, 0, 0);
    configureRobot(copy, baseProfile);
    notice('已恢复 Roadrunner；动作可重新自动适配。');
  });
  function download(name, data) {
    const url = URL.createObjectURL(new Blob([JSON.stringify(data, null, 2)], {type: 'application/json'}));
    const link = document.createElement('a'); link.href = url; link.download = name; link.click();
    setTimeout(() => URL.revokeObjectURL(url), 2000);
  }
  $('export-profile').addEventListener('click', () => download('robot-profile.json', profile));
  $('export-motion').addEventListener('click', () => {
    if (!selected) return;
    download('retargeted-motion.json', {
      schema: 'robot-motion-preview/1', robot: profile, source: selected.motion.source,physicsReport:selected.physicsReport,referenceReport:selected.referenceReport,
      sourceUrl: selected.motion.sourceUrl, name: selected.motion.name, duration: selected.duration,
        fps: selected.fps || selected.motion.fps, sourcePlaybackFps: selected.motion.fps, joints: selected.joints, metrics: selected.metrics,
      method: selected.method, steeringJoints: selected.steeringJoints, license: selected.motion.license, licenseUrl: selected.motion.licenseUrl, sourceWindow: selected.motion.slice, validation: selected.validation || 'kinematic-only', curve:selected.curve, jointOrder:selected.jointOrder, audit:selected.nativeAudit?.playbackCheck, frames: selected.frames,
    });
  });

  resetDrive();
  const copy = cloneSkeleton(originalModel); copy.position.set(0, 0, 0);
  configureRobot(copy, baseProfile);
  show();
  fetch('./assets/motions/catalog.json?v=20261207-compare4').then(response => {
    if (!response.ok) throw new Error('动作目录加载失败。');
    return response.json();
  }).then(catalog => {
    entries = catalog; refreshOptions(); updateButtons();
    const requested=new URLSearchParams(location.search).get('motion');
    const requestedEngine=new URLSearchParams(location.search).get('engine');
    if(['reference','physics','kinematic'].includes(requestedEngine))$('playback-engine').value=requestedEngine;
    if (entries.length) choose(entries.some(entry=>entry.id===requested)?requested:entries[0].id);
    else notice('可导入 BVH 或 ASF + AMC 试算。');
  }).catch(error => notice(error.message, true));
}
