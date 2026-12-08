import * as T from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {RobotController} from './controller.mjs?v=0.5.0';
import {EnvironmentManager,ENVIRONMENTS} from './scenes/environment.js';
import {TerrainAdapter} from './terrain.mjs?v=0.5.0';
import {createPoseAdapter} from './pose-adapter.mjs';
const $=id=>document.getElementById(id),host=$('scene'),keys=new Set();
const labels={idle:'待机',start:'启动',stop:'减速恢复',locomotion:'滑行',crouch:'蹲低',single:'来源单支撑片段',jump:'跳跃',prepare:'准备下蹲',takeoff:'起跳',flight:'空中',landing:'落地缓冲',recover:'恢复',enter:'进入',glide:'滑行',hold:'折腿保持',preview:'单段适配预览',alternate:'连续交替滑行',balance:'折腿单轮滑行',ground:'跪坐与起身',leftSupport:'左轮支撑',rightSupport:'右轮支撑',transfer:'换重心',lower:'下降收腿',rest:'触地保持',rise:'起身',abort:'返回站姿'};
let terrain,environment,motor,adapter,camera,controls,renderer,scene,last=0,accumulator=0,uiClock=0,sequence=null,marker;
function clearInput(){keys.clear();if(motor){motor.setIntent({velocity:[0,0],turn:0});motor.paused=true;$('pause').textContent='继续';}}
function manual(){sequence=null;terrain?.cancel();if(motor)motor.target=null;}
function download(){const payload={schema:'robot-interactive-recording/1',units:'meters,radians,seconds',coordinateSystem:'native Z up; web [x,z,-y]',jointOrder:motor.robot.jointOrder,modelHash:motor.robot.modelHash,sourceProvenance:motor.library.provenance,skillSources:[...motor.skillClips.values()].map(c=>({id:c.id,source:c.source})),validation:'runtime kinematic preview; physical balance unverified',frames:terrain.history?.length?terrain.history:motor.history,events:motor.events};const a=document.createElement('a'),url=URL.createObjectURL(new Blob([JSON.stringify(payload)],{type:'application/json'}));a.href=url;a.download='roadrunner-interactive-trajectory.json';a.click();setTimeout(()=>URL.revokeObjectURL(url),1000);}
function resetView(){camera.position.set(1.0,1.0,1.30);controls.target.set(0,.17,0);controls.update();}
function readInput(){
 if(terrain?.clip)return;
 if(sequence){const t=motor.time-sequence.start;while(sequence.index<sequence.steps.length&&sequence.steps[sequence.index].time<=t){const s=sequence.steps[sequence.index++];if(s.intent)motor.setIntent(s.intent);if(s.action)motor.request(s.action);}if(sequence.index===sequence.steps.length)sequence=null;return;}
 const h=(keys.has('KeyD')?1:0)-(keys.has('KeyA')?1:0),f=(keys.has('KeyW')?1:0)-(keys.has('KeyS')?1:0),turn=(keys.has('KeyQ')?1:0)-(keys.has('KeyE')?1:0),speed=Number($('speed').value);
 const forward=new T.Vector3();camera.getWorldDirection(forward);forward.y=0;forward.normalize();const right=new T.Vector3().crossVectors(forward,new T.Vector3(0,1,0));const v=forward.multiplyScalar(f).add(right.multiplyScalar(h));if(v.length()>0)v.normalize().multiplyScalar(speed);
 motor.setIntent({velocity:[v.x,-v.z],turn,crouch:keys.has('KeyC')?1:Number($('crouch').value),stance:$('stance').value,lockFacing:$('lock-facing').checked,manual:!!(h||f||turn)});
}
function refresh(){
 const s=motor.snapshot();$('state').textContent=labels[s.state]||s.state;$('queue').textContent=s.queue.map(x=>labels[x]||x).join(' → ')||'无';
 const modePhases={alternate:['leftSupport','transfer','rightSupport','recover'],balance:['enter','hold','recover'],ground:['lower','rest','rise']};const phases=modePhases[s.state]||motor.graph.actions[s.state]?.map(x=>x.phase)||[s.state==='locomotion'?'start':'idle','glide','recover'];$('phases').replaceChildren(...phases.map(p=>{const e=document.createElement('span');e.textContent=labels[p]||p;e.classList.toggle('current',p===s.phase);return e;}));
 $('position').textContent=`${s.q[0].toFixed(2)} / ${(-s.q[1]).toFixed(2)} m`;$('support').textContent=s.contact.every(Boolean)?'双轮滚动支撑':s.contact.some(Boolean)?'单轮支撑意图':'腾空';$('gap').textContent=(s.metrics.supportGap*1000).toFixed(2)+' mm';$('slip').textContent=(s.metrics.slip*1000).toFixed(1)+' mm/s';$('guard').textContent=s.metrics.guard?'约束限制中':'通过当前采样检查';
 $('ready').textContent=motor.paused?'已暂停':`${labels[s.state]||s.state} · ${labels[s.phase]||s.phase}`;
 if(motor.skill?.mode==='ground'&&s.metrics.shellGap<.0025)$('support').textContent='机壳 + 双轮接地';
 if(motor.skill?.mode==='balance'&&s.contact[0]!==s.contact[1])$('support').textContent=s.contact[0]?'左轮支撑 / 右腿悬空':'右轮支撑 / 左腿悬空';
 for(const button of document.querySelectorAll('[data-action]'))button.classList.toggle('active',motor.skill?.mode===button.dataset.action&&!motor.skill.exiting);
 $('support-side').textContent=motor.foldSide==='right'?'折腿目标：左轮支撑 / 右腿折起':'折腿目标：右轮支撑 / 左腿折起';
 const active=motor.active,match=s.match;if(active){const c=motor.clips.get(active.clip);$('match').textContent=c.name+' · '+active.time.toFixed(2)+' s';}else $('match').textContent='源动作适配待机姿态';
 if(match)$('match-detail').textContent=`候选 ${motor.matcher.frames.length} 帧 · 已查询 ${s.queries} 次 · 姿态代价 ${match.poseCost.toFixed(3)} / 速度 ${match.velocityCost.toFixed(3)} / 路线 ${match.trajectoryCost.toFixed(3)}。切换已进行 ${s.transitions} 次。`;
 marker.visible=!!s.target;if(s.target)marker.position.set(s.target[0],.002,-s.target[1]);
}
function loop(now){
 requestAnimationFrame(loop);if(!motor)return;const dt=last?Math.min(.05,(now-last)/1000):0;last=now;if(!document.hidden){readInput();if(!motor.paused){accumulator+=dt;let n=0;while(accumulator>=1/120&&n<6){terrain.tick(1/120);terrain.history??=[];if(terrain.history.length>=12000)terrain.history.shift();terrain.history.push({t:motor.time,q:[...terrain.q],contact:[...motor.contact],phase:terrain.clip?'terrain:'+motor.phase:motor.phase,status:terrain.status});accumulator-=1/120;n++;}if(n===6)accumulator=Math.min(accumulator,1/120);}adapter.apply(terrain.q);$('terrain-status').textContent=terrain.status;if($('follow').checked){const target=new T.Vector3(terrain.q[0],terrain.q[2]+.20,-terrain.q[1]),delta=target.sub(controls.target).multiplyScalar(1-Math.exp(-dt*3));camera.position.add(delta);controls.target.add(delta);controls.update();}uiClock+=dt;if(uiClock>.10){refresh();uiClock=0;}renderer.render(scene,camera);}
}
async function init(){
 scene=new T.Scene();scene.background=new T.Color(0xdce5eb);scene.fog=new T.Fog(0xdce5eb,4,10);camera=new T.PerspectiveCamera(45,1,.025,20);renderer=new T.WebGLRenderer({antialias:true,powerPreference:'low-power'});renderer.setPixelRatio(Math.min(devicePixelRatio,1.25));renderer.outputColorSpace=T.SRGBColorSpace;host.append(renderer.domElement);
 controls=new OrbitControls(camera,renderer.domElement);controls.enablePan=true;controls.minDistance=.5;controls.maxDistance=6;controls.maxPolarAngle=Math.PI*.49;resetView();
 scene.add(new T.HemisphereLight(0xf8fcff,0x738391,2.4));const light=new T.DirectionalLight(0xfff7e9,2);light.position.set(2,4,1);scene.add(light);
 environment=new EnvironmentManager(scene);await environment.load('flat-ground');
 marker=new T.Mesh(new T.RingGeometry(.035,.048,32),new T.MeshBasicMaterial({color:0x1d6ac1}));marker.rotation.x=-Math.PI/2;marker.visible=false;scene.add(marker);
 const resize=()=>{const {width:w,height:h}=host.getBoundingClientRect();camera.aspect=w/h;camera.updateProjectionMatrix();renderer.setSize(w,h);};new ResizeObserver(resize).observe(host);resize();
 const [robot,library,graph,skills,asset]=await Promise.all([fetch('./controller/robot.json').then(r=>r.json()),fetch('./controller/library.json').then(r=>r.json()),fetch('./controller/action-graph.json').then(r=>r.json()),fetch('./controller/skills.json?v=0.5.0').then(r=>r.json()),new GLTFLoader().loadAsync('./assets/Roadrunner-IROS.glb')]);
 adapter=createPoseAdapter(asset.scene);scene.add(adapter.root);motor=new RobotController(robot,library,graph,skills);terrain=new TerrainAdapter(robot,motor,environment);adapter.apply(motor.q);
 $('inventory').replaceChildren(...[...motor.clips.values()].map(c=>{const p=document.createElement('p');p.textContent=`${c.name} · ${c.source.license}`;return p;}));
 $('clip-preview').replaceChildren(...library.clips.map(c=>{const o=document.createElement('option');o.value=c.id;o.textContent=c.name+(c.id.startsWith('cc0-')?' · 新增':'');return o;}));$('preview').onclick=()=>{manual();keys.clear();motor.preview($('clip-preview').value);motor.paused=false;};
 $('environment').replaceChildren(...ENVIRONMENTS.map(e=>{const o=document.createElement('option');o.value=e.id;o.textContent=e.zh;return o;}));
 async function changeScene(id){motor.paused=true;terrain.reset();await environment.load(id);$('environment').value=id;terrain.previous=null;resetView();}
 $('environment').onchange=async()=>{try{await changeScene($('environment').value);motor.paused=false;}catch(e){$('terrain-status').textContent=e.message;}};
 document.querySelectorAll('[data-terrain]').forEach(b=>b.onclick=async()=>{try{keys.clear();sequence=null;const id=b.dataset.terrain;await changeScene(id.startsWith('stairs')?'flat-ground':id==='forest-slope'?'hilly-terrain':'urban-sidewalk');await terrain.play(id);host.focus({preventScroll:true});}catch(e){$('terrain-status').textContent=e.message;}});
 const ray=new T.Raycaster(),floor=new T.Plane(new T.Vector3(0,1,0),0);let down;
 host.addEventListener('pointerdown',e=>{if(e.button===0){host.focus({preventScroll:true});down={x:e.clientX,y:e.clientY,id:e.pointerId};}});
 host.addEventListener('pointercancel',()=>{down=null;});host.addEventListener('pointerup',e=>{const p=down;down=null;if(!p||p.id!==e.pointerId||Math.hypot(p.x-e.clientX,p.y-e.clientY)>7)return;const b=host.getBoundingClientRect();ray.setFromCamera(new T.Vector2((e.clientX-b.left)/b.width*2-1,1-(e.clientY-b.top)/b.height*2),camera);const hit=ray.intersectObjects(environment._getRaycastTargets(true),true)[0]?.point||ray.ray.intersectPlane(floor,new T.Vector3());if(hit){manual();motor.moveTo(hit.x,-hit.z);motor.paused=false;$('pause').textContent='暂停';}});
 document.addEventListener('keydown',e=>{if(document.activeElement!==host&&!host.contains(document.activeElement))return;if(!['KeyW','KeyA','KeyS','KeyD','KeyQ','KeyE','KeyC','KeyF','KeyT','KeyY','KeyG','Space','KeyR','Escape'].includes(e.code))return;e.preventDefault();if(['KeyW','KeyA','KeyS','KeyD','KeyQ','KeyE','KeyC','Space','KeyR','KeyT','KeyG','Escape'].includes(e.code))terrain.cancel();if(e.code==='KeyF'){if(!e.repeat){$('lock-facing').checked=!$('lock-facing').checked;motor.setIntent({lockFacing:$('lock-facing').checked});}return;}sequence=null;if(['KeyW','KeyA','KeyS','KeyD','KeyQ','KeyE'].includes(e.code))manual();if(!e.repeat){if(e.code==='Space')motor.request('jump');if(e.code==='KeyR')motor.request('alternate');if(e.code==='KeyT')motor.request('balance');if(e.code==='KeyY')motor.swapSupport();if(e.code==='KeyG')motor.request('ground');if(e.code==='Escape')motor.cancel();}keys.add(e.code);motor.paused=false;$('pause').textContent='暂停';});
 document.addEventListener('keyup',e=>keys.delete(e.code));window.addEventListener('blur',clearInput);document.addEventListener('visibilitychange',()=>{if(document.hidden)clearInput();last=0;accumulator=0;});
 document.querySelectorAll('[data-action]').forEach(b=>b.onclick=()=>{manual();motor.request(b.dataset.action);motor.paused=false;host.focus({preventScroll:true});});
 $('swap-support').onclick=()=>{sequence=null;motor.swapSupport();host.focus({preventScroll:true});};
 $('speed').oninput=()=>{$('speed-value').textContent=Number($('speed').value).toFixed(2)+' m/s';};$('crouch').oninput=()=>{sequence=null;};$('stance').onchange=manual;$('lock-facing').onchange=()=>motor.setIntent({lockFacing:$('lock-facing').checked});
 $('cancel').onclick=()=>{manual();keys.clear();$('crouch').value='0';motor.cancel();};$('pause').onclick=()=>{motor.paused=!motor.paused;$('pause').textContent=motor.paused?'继续':'暂停';};$('reset').onclick=()=>{manual();keys.clear();terrain.reset();$('crouch').value='0';$('pause').textContent='暂停';resetView();};$('view').onclick=resetView;$('export').onclick=download;
 $('sequence').onclick=()=>{keys.clear();motor.reset();motor.paused=false;sequence={start:motor.time,index:0,steps:[{time:0,intent:{velocity:[0,-.12]}},{time:2,intent:{crouch:1}},{time:4,intent:{crouch:0}},{time:5,action:'jump'},{time:5.5,action:'single'},{time:14,intent:{velocity:[0,0]}}]};};
 window.motionStudio={terrain,environment,changeScene,motor,adapter,refresh,keys,readInput,renderer,scene,camera};refresh();requestAnimationFrame(loop);
}
init().catch(e=>{console.error(e);$('failure').hidden=false;$('failure').textContent='无法启动：'+e.message;$('ready').textContent='加载失败';});
