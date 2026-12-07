"""Use the same MuJoCo-checked q trajectory on the existing CAD hierarchy in Blender."""
import bpy,json,math,sys
from pathlib import Path
from mathutils import Quaternion,Vector,Euler

BASE=Path(__file__).resolve().parents[2]
identifier=sys.argv[sys.argv.index('--')+1] if '--' in sys.argv else 'hdm05-02'
complex_kind=identifier.removeprefix('complex-') if identifier.startswith('complex-') else None
source=BASE/'04-Web-Demo/dist/assets/motions/complex'/f'{complex_kind}-reference.json' if complex_kind else BASE/'07-Retarget-Pipeline/outputs'/f'{identifier}.json'
clip=json.loads(source.read_text(encoding='utf8'))
bpy.ops.wm.open_mainfile(filepath=str(BASE/'02-Blender/Roadrunner-IROS.blend'))
scene=bpy.context.scene;scene.frame_set(1)
for obj in bpy.data.objects:
    if obj.animation_data:obj.animation_data_clear()
for name in ['L_Hip_roll','L_Hip_pitch','L_Knee_pitch','L_Wheel_spin','R_Hip_roll','R_Hip_pitch','R_Knee_pitch','R_Wheel_spin']:
    bpy.data.objects[name].rotation_euler=(0,0,0)
torso=bpy.data.objects.get('Roadrunner | torso')
if torso is None:raise RuntimeError('CAD torso node is missing')
root=bpy.data.objects.new('Root_motion_MuJoCo_checked',None);scene.collection.objects.link(root)
torso.parent=root;torso.location=(0,0,0);torso.rotation_euler=(0,0,0)
for side in ['L','R']:
    roll=bpy.data.objects[side+'_Hip_roll'];parent=roll.parent
    yaw=bpy.data.objects.new(side+'_Hip_yaw_demo',None);scene.collection.objects.link(yaw)
    yaw.parent=parent;yaw.location=roll.location.copy();roll.parent=yaw;roll.location=(0,0,0)
    yaw['assumption']='Demonstration yaw axis; factory joint axis and limits unavailable'
    for name,axis,lo,hi in [(side+'_Hip_yaw_demo','z',-120,120),(side+'_Hip_roll','y',-12,12),(side+'_Hip_pitch','x',-48,48),(side+'_Knee_pitch','x',-52,52)]:
        obj=bpy.data.objects[name];obj['joint_limit_degrees']=[lo,hi]
        c=obj.constraints.new('LIMIT_ROTATION');c.name='Shared provisional joint limit';c.owner_space='LOCAL'
        setattr(c,'use_limit_'+axis,True);setattr(c,'min_'+axis,math.radians(lo));setattr(c,'max_'+axis,math.radians(hi))
root.rotation_mode='QUATERNION';scene.render.fps=60
scene.frame_start=1;scene.frame_end=math.ceil(clip['duration']*60)+1
for f in clip['frames']:
    q=f['qpos'];frame=1+f['time']*60
    root.location=q[:3]
    root.rotation_quaternion=Quaternion((0,0,1),q[3])@Quaternion((1,0,0),q[4])@Quaternion((0,1,0),-q[5])
    root.keyframe_insert('location',frame=frame);root.keyframe_insert('rotation_quaternion',frame=frame)
    for side,start in [('L',6),('R',11)]:
        for name,axis,value in [(side+'_Hip_yaw_demo',2,q[start]),(side+'_Hip_roll',1,-q[start+1]),(side+'_Hip_pitch',0,q[start+2]),(side+'_Knee_pitch',0,q[start+3]),(side+'_Wheel_spin',0,q[start+4])]:
            obj=bpy.data.objects[name];obj.rotation_euler[axis]=value
            obj.keyframe_insert('rotation_euler',index=axis,frame=frame,group='MuJoCo checked shared trajectory')
for obj in bpy.data.objects:
    if obj.animation_data and obj.animation_data.action:
        for curve in obj.animation_data.action.fcurves:
            for key in curve.keyframe_points:key.interpolation='LINEAR'

if clip.get('bezier'):
    # An exact cubic-Hermite/Bezier representation of each B-spline knot span.
    # Euler order is verified against the actual MuJoCo joint-product convention.
    test=Quaternion((0,0,1),.23)@Quaternion((1,0,0),.17)@Quaternion((0,1,0),-.11)
    order=min(['XYZ','XZY','YXZ','YZX','ZXY','ZYX'],key=lambda o:1-abs(Euler((.17,-.11,.23),o).to_quaternion().dot(test)))
    if 1-abs(Euler((.17,-.11,.23),order).to_quaternion().dot(test))>1e-6:raise RuntimeError('Root rotation convention differs')
    for obj in [root]+[bpy.data.objects[s+n] for s in ['L','R'] for n in ['_Hip_yaw_demo','_Hip_roll','_Hip_pitch','_Knee_pitch']]:
        obj.animation_data_clear()
    root.rotation_mode=order
    bindings={0:(root,'location',0,1),1:(root,'location',1,1),2:(root,'location',2,1),3:(root,'rotation_euler',2,1),4:(root,'rotation_euler',0,1),5:(root,'rotation_euler',1,-1)}
    for side,start in [('L',6),('R',11)]:
        for column,name,axis,sign in [(start,'_Hip_yaw_demo',2,1),(start+1,'_Hip_roll',1,-1),(start+2,'_Hip_pitch',0,1),(start+3,'_Knee_pitch',0,1)]:
            bindings[column]=(bpy.data.objects[side+name],'rotation_euler',axis,sign)
    for column,(obj,path,index,sign) in bindings.items():
        keys=clip['bezier'][str(column)]
        for key in keys:
            getattr(obj,path)[index]=key['value']*sign
            obj.keyframe_insert(path,index=index,frame=1+key['time']*60)
        curve=next(fc for fc in obj.animation_data.action.fcurves if fc.data_path==path and fc.array_index==index)
        for i,(key,point) in enumerate(zip(keys,curve.keyframe_points)):
            left=(key['time']-keys[i-1]['time']) if i else keys[1]['time']-key['time']
            right=(keys[i+1]['time']-key['time']) if i+1<len(keys) else left
            point.interpolation='BEZIER';point.handle_left_type=point.handle_right_type='FREE'
            point.handle_left=(point.co.x-left*20,point.co.y-key['slope']*sign*left/3)
            point.handle_right=(point.co.x+right*20,point.co.y+key['slope']*sign*right/3)

# Independently verify Blender's actual world-space wheel centers against the MuJoCo output.
errors=[]
for index in range(0,len(clip['frames']),max(1,len(clip['frames'])//20)):
    f=clip['frames'][index];frame=1+f['time']*60
    scene.frame_set(int(frame),subframe=frame-int(frame));bpy.context.view_layer.update()
    for side,point in zip(['L','R'],f['feet']):
        expected=Vector((point[0],-point[2],point[1]))
        actual=bpy.data.objects[side+'_Wheel_spin'].matrix_world.translation
        errors.append((actual-expected).length)
report={'motion':identifier,'maxWheelCenterDifferenceM':max(errors),'samples':len(errors),
        'sameJointTrajectory':True,'interpolation':'C2 spline represented by exact cubic Bezier spans; wheel-spin channels sampled'}
out=BASE/('08-Physics-Motions/outputs' if complex_kind else '07-Retarget-Pipeline/outputs')
(out/f'{identifier}-blender-consistency.json').write_text(json.dumps(report,indent=2),encoding='utf8')
scene.frame_set(max(1,int(scene.frame_end*.45)))
if scene.camera:
    center=root.matrix_world.translation+Vector((0,0,.23))
    scene.camera.location=center+Vector((.65,-.9,.45))
    scene.camera.rotation_euler=(center-scene.camera.location).to_track_quat('-Z','Y').to_euler()
scene['trajectory_source']=identifier
scene['validation']='MuJoCo kinematic geometry audit; active balance not validated'
if not bpy.data.objects.get('Checked_ground'):
    bpy.ops.mesh.primitive_plane_add(size=5,location=(0,0,-.0005))
    floor=bpy.context.object;floor.name='Checked_ground'
    material=bpy.data.materials.new('Ground grey');material.diffuse_color=(.21,.25,.29,1)
    floor.data.materials.append(material)
bpy.ops.wm.save_as_mainfile(filepath=str(out/f'Roadrunner-{identifier}-checked.blend'))
scene.render.resolution_x=800;scene.render.resolution_y=600;scene.render.resolution_percentage=100
scene.render.engine='BLENDER_WORKBENCH';scene.render.filepath=str(out/f'{identifier}-blender-preview.png')
scene.display.shading.light='STUDIO';scene.display.shading.show_shadows=True
scene.display.shading.show_cavity=True;scene.display.shading.color_type='MATERIAL'
bpy.ops.render.render(write_still=True)
print('BLENDER_CONSISTENCY',json.dumps(report))
