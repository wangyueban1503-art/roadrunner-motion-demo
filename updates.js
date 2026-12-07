const clips=[
  {id:'hdm05-07',name:'转向',description:'重点观察两侧髋转向、膝屈伸和支撑切换。可与旧版逐帧试算对照。'},
  {id:'hdm05-02',name:'直滑',description:'基础滚动参考。人体大幅蹬伸经机器人结构与轮地约束重新求解，幅度会减小。'},
  {id:'hdm05-04',name:'倒滑',description:'向后滑行参考。轮转方向、髋膝运动与机身路径使用共享轨迹。'},
  {id:'hdm05-01',name:'转圈片段',description:'采用原始动捕 23.5–26.5 秒片段；短时侧滑峰值仍较高，保留为后续优化重点。'}
];
async function renderResults(){
  const response=await fetch('assets/motions/processed/validation-summary.json?v=20261207-results2');
  if(!response.ok)throw Error('检查报告暂时无法读取，请刷新重试。');
  const reports=await response.json();
  const host=document.getElementById('result-cards');
  host.innerHTML=clips.map(clip=>{
    const result=reports.find(row=>row.id===clip.id);
    if(!result)throw Error('缺少动作检查报告：'+clip.name);
    const mm=value=>(value*1000).toFixed(2);
    const checked=result.passedGeometryChecks&&result.rollingCheckPassed;
    return `<article class="result-card"><img src="assets/results/${clip.id}-blender-preview.png" alt="${clip.name}动作在 Blender 中的实际模型姿态" loading="lazy" width="800" height="600"><div class="card-body"><div class="card-heading"><h3>${clip.name}</h3><span>${checked?'本轮筛查通过':'仍需优化'}</span></div><p class="card-description">${clip.description}</p><dl class="result-metrics"><div><dt>地面 / 部件穿透帧</dt><dd>${result.groundPenetrationFrames} / ${result.collisionFrames}</dd></div><div><dt>最大支撑间隙</dt><dd>${mm(result.supportGapMaxM)} mm</dd></div><div><dt>平均侧滑速度</dt><dd>${mm(result.meanLateralSpeedMps)} mm/s</dd></div><div><dt>侧滑峰值</dt><dd>${mm(result.maxLateralSpeedMps)} mm/s</dd></div></dl><div class="card-actions"><a class="primary-link" href="index.html?v=20261207-results2&motion=${clip.id}">播放${clip.name} →</a><span>120 Hz · ${result.testedFrames} 个检查时刻</span></div><div class="downloads"><a href="assets/results/Roadrunner-${clip.id}-checked.blend" download>Blender 动画 ↓</a><a href="assets/results/${clip.id}-parameters.npz" download>参数 NPZ ↓</a><a href="assets/motions/processed/${clip.id}.json" download>轨迹与检查 JSON ↓</a></div></div></article>`;
  }).join('');
  document.getElementById('results-status').textContent='已载入四段实际检查结果。截图用于观察模型，完整运动请点击播放。';
}
renderResults().catch(error=>{document.getElementById('results-status').textContent=error.message;});
