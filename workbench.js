
import * as T from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { clone as cloneSkeleton } from 'three/addons/utils/SkeletonUtils.js';
import { decodeBVH, inferProfile, createAdapter } from './retarget.js?v=20261205-skating-source1';

const $ = id => document.getElementById(id);
const sleepFrame = () => new Promise(resolve => requestAnimationFrame(resolve));
const baseProfile = {
  name: 'Roadrunner 演示模型', inferred: false, virtualAxes: true, wheelRadius: .05,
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
    $('pose-error').textContent = '—';
    refreshOptions();
    human.visible = false;
    footMarks.forEach(mark => {mark.visible = false;});
    $('robot-info').textContent = profile.name + ' · ' +
      adapter.legs.map(leg => leg.variables.length).join(' + ') + ' 个腿部关节 · ' +
      (profile.inferred ? '名称自动识别，轴向与限位待确认' : '已加载结构配置');
    $('analysis').textContent = '选择动作后自动按结构适配。';
    updateButtons();
  }
  function sourceFrame(time) {
    const motion = selected.motion;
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
          .lerp(new T.Vector3().fromArray(source.next.skeleton[index]), source.mix)
          .multiplyScalar(selected.scale);
        vertices.push(point.x - .35, point.y, point.z);
      }
    }
    humanGeometry.setAttribute('position', new T.Float32BufferAttribute(vertices, 3));
    human.visible = libraryMode && $('show-source').checked;
    $('library-time').value = time;
    $('library-clock').textContent = time.toFixed(2) + ' / ' + selected.duration.toFixed(2) + ' s';
    const support = current.sourceContact || current.contact;
    $('support-state').textContent = support[0] && support[1] ? '推断双支撑'
      : support[0] ? '推断左腿支撑' : support[1] ? '推断右腿支撑' : '源数据腾空 · 机器人保持接地';
    $('pose-error').textContent = (current.error * 1000).toFixed(1) + ' mm';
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
    $('analysis').textContent = result.classification + '。幅度压缩或触及限位 ' + percent(metrics.clippedFrames) +
      '%，机器人任务残差较大 ' + percent(metrics.unreachableFrames) + '%，单腿支撑 ' +
      percent(metrics.singleSupportFrames) + '%，腾空 ' + percent(metrics.flightFrames) + '%。';
    $('analysis-detail').textContent = '机器人任务最大残差 ' + (metrics.maxError * 1000).toFixed(1) +
      ' mm；机身参考点偏离支撑中心最大 ' + (metrics.supportOffsetMax * 1000).toFixed(0) +
      ' mm。轮侧滑约束待解的帧占 ' + percent(metrics.rollingMismatchFrames || 0) + '%。人体仅提供屈膝、换支撑、抬腿和速度特征；机器人机身和关节由自身连杆与约束重建。动力学平衡未验证。';
  }
  function refreshOptions() {
    const current = $('motion-list').value;
    $('motion-list').replaceChildren();
    for (const entry of entries) {
      const option = document.createElement('option');
      option.value = entry.id;
      option.textContent = entry.name + (compiled.has(entry.id) ? ' · 已重建' : '');
      $('motion-list').append(option);
    }
    if (entries.some(entry => entry.id === current)) $('motion-list').value = current;
  }
  async function decodeEntry(entry) {
    if (decoded.has(entry.id)) return decoded.get(entry.id);
    const response = await fetch(entry.url);
    if (!response.ok) throw new Error('动作文件加载失败：' + response.status);
    const motion = decodeBVH(await response.text(), entry.name);
    motion.source = entry.source; motion.sourceUrl = entry.sourceUrl;
    decoded.set(entry.id, motion);
    return motion;
  }
  async function choose(id) {
    if (!id || !entries.some(entry => entry.id === id)) return;
    if (busy || !adapter) return;
    const entry = entries.find(value => value.id === id);
    if (!entry) return;
    stop(); busy = true; updateButtons();
    const ticket = ++generation;
    try {
      notice('正在读取并按机器人结构适配：' + entry.name);
      await sleepFrame();
      const motion = await decodeEntry(entry);
      if (ticket !== generation) return;
      if (!compiled.has(id)) compiled.set(id, adapter.compile(motion));
      selected = compiled.get(id); clock = 0;
      $('library-time').max = selected.duration;
      displayAnalysis(selected);
      $('source-name').textContent = entry.source + ' · ' + entry.description;
      $('source-link').href = entry.sourceUrl || '#';
      $('source-link').hidden = !entry.sourceUrl;
      refreshOptions();
      $('motion-list').value = id;
      const bounds = new T.Box3();
      for (const frame of selected.frames) bounds.expandByPoint(new T.Vector3().fromArray(frame.position));
      const center = bounds.getCenter(new T.Vector3());
      controls.target.set(center.x, .22, center.z);
      const span = Math.max(.9, bounds.getSize(new T.Vector3()).length() + .6);
      camera.position.set(center.x + span, span * .8, center.z + span * 1.25);
      controls.update();
      notice('适配完成 · 可播放对照，或查看筛查结果');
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
  $('nav-drive').addEventListener('click', hide);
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
          if (!compiled.has(entry.id)) compiled.set(entry.id, adapter.compile(motion));
          const result = compiled.get(entry.id);
          results.push({name: entry.name, status: result.classification, metrics: result.metrics});
        } catch (error) { results.push({name: entry.name, error: error.message}); }
      }
      $('batch-results').textContent = results.map(result =>
        result.name + '：' + (result.error || result.status)
      ).join('\n');
      notice('批量完成 · ' + results.filter(result => !result.error).length + '/' + entries.length + ' 个动作生成预览');
      refreshOptions();
      if (selected) draw(clock);
    } finally { busy = false; updateButtons(); }
  });
  $('motion-file').addEventListener('change', async event => {
    if (busy) return;
    const added = [];
    for (const file of event.target.files) {
      try {
        if (file.size > 24_000_000) throw new Error('文件超过 24 MB。');
        const motion = decodeBVH(await file.text(), file.name);
        const id = 'local-' + crypto.randomUUID();
        decoded.set(id, motion);
        const entry = {id, name: file.name, source: '本地 BVH', sourceUrl: '',
          description: '自动识别骨架与足部支撑', category: '导入'};
        entries.push(entry); added.push(id);
      } catch (error) { notice(file.name + '：' + error.message, true); }
    }
    event.target.value = '';
    refreshOptions();
    if (added.length) await choose(added[0]);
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
      schema: 'robot-motion-preview/1', robot: profile, source: selected.motion.source,
      sourceUrl: selected.motion.sourceUrl, name: selected.motion.name, duration: selected.duration,
      fps: selected.motion.fps, joints: selected.joints, metrics: selected.metrics,
      method: selected.method, validation: 'kinematic-only', frames: selected.frames,
    });
  });

  resetDrive();
  const copy = cloneSkeleton(originalModel); copy.position.set(0, 0, 0);
  configureRobot(copy, baseProfile);
  show();
  fetch('./assets/motions/catalog.json?v=20261205-skating-source1').then(response => {
    if (!response.ok) throw new Error('动作目录加载失败。');
    return response.json();
  }).then(catalog => {
    entries = catalog; refreshOptions(); updateButtons();
    if (entries.length) choose(entries[0].id);
    else notice('已撤下滑板与舞蹈参考。真实轮滑样本已找到；机器人适配仍待验证，可导入 BVH 检查。');
  }).catch(error => notice(error.message, true));
}
