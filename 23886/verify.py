"""PIP acceptance checks. Run in Blender background mode on a clean copy.
These tests operate only in memory. The deliverable is never overwritten.
"""
import bpy, math, json, tempfile, shutil
from mathutils import Vector, Matrix
from pathlib import Path
file=Path(__file__).resolve().parent/'PIP.blend'
bpy.ops.wm.open_mainfile(filepath=str(file),load_ui=False,use_scripts=False)
sc=bpy.context.scene
r=bpy.data.objects['PIP_RIG']
p=r.pose.bones
stats={}
def require(test,what):
 if not test:raise RuntimeError(what)
def refresh():
 r.update_tag()
 bpy.context.view_layer.update()
def distance(a,b):return (a-b).length
def checkres():
 require(len(bpy.data.libraries)==0 and not bpy.utils.blend_paths(absolute=False),'external paths')
 require(not [im for im in bpy.data.images if im.source=='FILE' and not im.packed_file],'external texture')
checkres()
require(r.type=='ARMATURE' and len(p)==66,'skeleton')
require(sc.frame_start==1 and sc.frame_end==192 and sc.render.fps==24 and sc.render.fps_base==1,'frame range')
require(len(r.data.collections)==9 and sum(b.custom_shape!=None for b in p)>=30,'control widgets')
require(sum(c.type=='IK' and c.chain_count==2 and not c.use_stretch for b in p for c in b.constraints)==4,'no-stretch IK')
require(all(c.is_valid for b in p for c in b.constraints),'constraint targets')
require(len(r.animation_data.action.fcurves)>=50 and r.animation_data.action.use_fake_user,'live animation')
require(all(bpy.data.objects['Sprout | blade.'+s].modifiers['Living hinge'].object==r for s in ('L','R')),'weighted connection')
for s in ('L','R'):
 o=bpy.data.objects['Sprout | blade.'+s]
 require([m.type for m in o.modifiers]==['ARMATURE','SUBSURF'],'live stack')
 require(all(abs(sum(g.weight for g in v.groups)-1)<1e-5 for v in o.data.vertices),'normalized weights')
 require(any(sum(.02<g.weight<.98 for g in v.groups)>=2 for v in o.data.vertices),'joint blend')
drivers=[fc for o in [*bpy.data.objects,*bpy.data.curves,*[m.node_tree for m in bpy.data.materials if m.node_tree]] if o.animation_data for fc in o.animation_data.drivers]
require(len(drivers)==42,'drivers')
stats.update(bones=len(p),widgets=sum(b.custom_shape!=None for b in p),collections=len(r.data.collections),constraints=sum(len(b.constraints) for b in p),drivers=len(drivers),fcurves=len(r.animation_data.action.fcurves),modifiers=sum(len(o.modifiers)for o in bpy.data.objects))
# The contact tests use the actual deform joints, not the animation targets.
def end(part,s):return p['DEF_'+part+'Lower.'+s].tail.copy()
def report(v):return round(v*1000,5)
max_error=plant=peak=0;floor=1;angmax=0;previous={}
boots=[o for o in bpy.data.objects if o.name.startswith('Boot | outsole')]
require(len(boots)==4,'sole pieces')
for f in range(1,194):
 sc.frame_set(f)
 if f==1:
  first=[b.matrix.copy() for b in p];base={s:end('Leg',s) for s in 'LR'}
 if f==193:
  seam=max(abs(m[i][j]-b.matrix[i][j]) for m,b in zip(first,p) for i in range(4) for j in range(4))
  require(seam<1e-5,'loop seam')
  break
 for part,ctrl in [('Arm','Hand'),('Leg','Foot')]:
  for s in 'LR':
   a=end(part,s);target=p['CTRL_'+ctrl+'.IK.'+s].head
   max_error=max(max_error,distance(a,target))
   if part=='Leg':
    if s=='L' or f<=120 or f>=155:plant=max(plant,distance(a,base[s]))
    if s=='R':peak=max(peak,a.z-base[s].z)
 for b in p:
  if b.name.startswith('DEF_'):
   rot=b.matrix.to_quaternion()
   if f>1:
    angle=math.degrees(rot.rotation_difference(previous[b.name]).angle)
    angmax=max(angmax,min(angle,abs(360-angle)))
   previous[b.name]=rot
 for o in boots:
  floor=min(floor,min((o.matrix_world @ Vector(corner)).z for corner in o.bound_box))
 require(all(q.driver.is_valid for q in drivers),'invalid driver on frame '+str(f))
require(max_error<.0001 and plant<.0001,'end effector drift')
require(.179<peak<.181 and floor>=-.00051,'floor or lifted foot')
require(angmax<28,'rotation discontinuity')
stats.update(frames=192,targets=768,max_target_mm=report(max_error),max_plant_mm=report(plant),raised_foot_mm=report(peak),sole_lowest_mm=report(floor),seam=round(seam,7),max_deg_per_frame=round(angmax,3))
# Detach the action on this temporary copy and exercise the exposed handles.
sc.frame_set(1);act=r.animation_data.action;r.animation_data.action=None
refresh()
for s in 'LR':
 for body,eff in [('Arm','Hand'),('Leg','Foot')]:
  control=p['CTRL_'+eff+'.IK.'+s];fk=p['FK_'+body+'Upper.'+s]
  point=end(body,s);control['IK']=0.;refresh()
  require(distance(end(body,s),point)<.00015,'unmatched rest switch')
  fk.rotation_euler.x=.37;refresh()
  require(distance(end(body,s),point)>.05,'FK did not follow')
  control['IK']=1.;refresh()
  require(distance(end(body,s),point)<.00015,'IK regain')
  fk.rotation_euler.x=0;refresh()
h=p['CTRL_Hand.IK.L'];hand=end('Arm','L');right=end('Arm','R')
h.location.z+=.12;refresh()
raise_error=distance(end('Arm','L'),hand+Vector((0,0,.12)))
require(raise_error<.0001 and distance(end('Arm','R'),right)<.0001,'isolated hand raise')
h.location.z-=.12;refresh()
c=p['CTRL_COG'];oldfeet=[end('Leg',s)for s in 'LR'];c.location.z-=.08;refresh()
fixed=max(distance(end('Leg',s),v)for s,v in zip('LR',oldfeet))
require(fixed<.0001,'planted squat')
h.location.z+=.12;refresh()
combined=max([distance(end('Leg',s),v)for s,v in zip('LR',oldfeet)]+[distance(end('Arm','R'),right),distance(end('Arm','L'),hand+Vector((0,0,.12)))])
require(combined<.0001 and abs(c.location.z+.08)<1.e-6,'simultaneous lift and squat')
stats['combined_error_mm']=report(combined)
h.location.z-=.12;refresh()
c.location.z+=.08;refresh()
a=p['DEF_Grip2_2.L'];tip=a.tail.copy();h['Grip']=1;refresh()
travel=distance(tip,a.tail);require(travel>.08,'grip')
h['Grip']=0;refresh()
p['CTRL_Head']['Blink']=1.;refresh()
require(all(abs(bpy.data.objects['Lens.'+s].scale.z-.075)<1e-4 for s in 'LR'),'blink')
p['CTRL_Head']['Blink']=0.;refresh()
def sample():
 ev=bpy.data.objects['Sprout | blade.L'].evaluated_get(bpy.context.evaluated_depsgraph_get())
 return [ev.matrix_world @ v.co for v in ev.data.vertices]
orig=sample();p['Leaf.Tip.L'].rotation_euler.x=.44;refresh()
deform=max(distance(a,b)for a,b in zip(orig,sample()))
require(deform>.05,'live skin')
p['Leaf.Tip.L'].rotation_euler.x=0;refresh()
stats.update(fk_ik_pairs=4,squat_mm=80,squat_drift_mm=report(fixed),hand_raise_mm=120,raise_error_mm=report(raise_error),finger_travel_mm=report(travel),skin_delta_mm=report(deform))
# Test the character without the source scene. Append, rescale, swap a prop and replay the original curves.
bpy.ops.wm.read_factory_settings(use_empty=True)
temp=tempfile.TemporaryDirectory(prefix='pip-verify-')
tmpdir=Path(temp.name)
checkcopy=tmpdir/'append-source.blend'
shutil.copyfile(file,checkcopy)
with bpy.data.libraries.load(str(checkcopy),link=False) as (source,dst):
 dst.collections=['01   PIP | garden courier']
bpy.context.scene.collection.children.link(dst.collections[0]);sc=bpy.context.scene;r=bpy.data.objects['PIP_RIG'];p=r.pose.bones
sc.frame_set(1);refresh()
require(not sc.camera and not [x for x in sc.objects if x.type=='LIGHT'],'studio leaked')
require(sum(b.custom_shape!=None for b in p)==30,'lost control shapes')
require(r.animation_data.action and len(r.animation_data.action.fcurves)==56,'action not appended')
bpy.ops.mesh.primitive_cube_add(size=.3,location=(0,.5,1.441))
new=bpy.context.object;new.name='Verification payload'
holder=p['CTRL_Pack']
new.parent=r;new.parent_type='BONE';new.parent_bone=holder.name
new.matrix_parent_inverse=(holder.matrix @ Matrix.Translation((0,holder.bone.length,0))).inverted()
for ob in sc.objects:
 if ob.parent_bone==holder.name and ob!=new:ob.hide_render=True
refresh()
offset=holder.matrix.inverted() @ r.matrix_world.inverted() @ new.matrix_world.translation
r.location.x=.78;r.scale=(.7,)*3;refresh()
for f in (1,28,79,141,158,193):
 sc.frame_set(f);refresh()
 require(distance(r.matrix_world @ holder.matrix @ offset,new.matrix_world.translation)<.0001,'payload drift')
 require(distance(r.matrix_world @ end('Leg','L'),r.matrix_world @ p['CTRL_Foot.IK.L'].head)<.0001,'scaled foot')
 require(abs(bpy.data.objects['Lens.L'].scale.z-(1-p['CTRL_Head']['Blink']*.925))<.0001,'broken driver after append')
# Blender records the append origin as weak provenance. Check that nothing links to it,
# save only in the temporary folder, remove that origin, reopen and evaluate from scratch.
require(all(not lib.users_id for lib in bpy.data.libraries),'linked library data after append')
require(all(Path(path).name==checkcopy.name for path in bpy.utils.blend_paths(absolute=False)),'unexpected asset')
bpy.ops.wm.save_as_mainfile(filepath=str(tmpdir/'portable.blend'),compress=True)
checkcopy.unlink()
bpy.ops.wm.open_mainfile(filepath=str(tmpdir/'portable.blend'),load_ui=False,use_scripts=False)
sc=bpy.context.scene;r=bpy.data.objects['PIP_RIG'];p=r.pose.bones
require(all(o.library is None and not o.is_missing for o in sc.objects),'linked objects')
require(all(not lib.users_id for lib in bpy.data.libraries),'linked data')
for f in (18,50,141):
 sc.frame_set(f);refresh()
 require(distance(r.matrix_world @ p['CTRL_Pack'].matrix @ offset,bpy.data.objects['Verification payload'].matrix_world.translation)<.0001,'reopened prop')
 require(abs(bpy.data.objects['Lens.R'].scale.z-(1-p['CTRL_Head']['Blink']*.925))<.0001,'post-reopen blink')
 require(distance(end('Leg','R'),p['CTRL_Foot.IK.R'].head)<.0001,'post-reopen IK')
require(not checkcopy.exists(),'append source should be gone')
temp.cleanup()
stats.update(portable_reopen=3)
stats.update(append_replay=6,uniform_scale=.7,original_external_paths=0)
print('PIP_PASS '+json.dumps(stats,sort_keys=True))

