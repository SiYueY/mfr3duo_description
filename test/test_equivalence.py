from pathlib import Path
import numpy as np,mujoco as m,xml.etree.ElementTree as E,json,math
import argparse
p=argparse.ArgumentParser();p.add_argument('--package-root',type=Path,default=Path(__file__).resolve().parents[1]);R=p.parse_args().package_root.resolve()
def origin(e):
 T=np.eye(4);o=e.find('origin')
 if o is None:return T
 x,y,z=map(float,o.get('rpy','0 0 0').split());a,b,c=np.cos([x,y,z]);d,f,g=np.sin([x,y,z])
 T[:3,:3]=[[c*b,c*f*d-g*a,c*f*a+g*d],[g*b,g*f*d+c*a,g*f*a-c*d],[-f,b*d,b*a]]
 T[:3,3]=list(map(float,o.get('xyz','0 0 0').split()));return T
out=[]
for v in ('base','vision_kit','franka_hand'):
 root=E.parse(R/'urdf'/f'mfr3duo_{v}.urdf').getroot();a=m.MjModel.from_xml_path(str(R/'mjcf'/f'scene_{v}.xml'));d=m.MjData(a);joints={j.find('child').get('link'):j for j in root.findall('joint')}
 rng=np.random.default_rng(20261214);mp=mr=mi=mm=0.
 for l in root.findall('link'):
  name=l.get('name');i=l.find('inertial');bid=a.body(name).id
  if i is None:assert a.body_mass[bid]==0;continue
  mass=float(i.find('mass').get('value'));q=origin(i);z={k:float(x) for k,x in i.find('inertia').attrib.items()};I=q[:3,:3]@np.array([[z['ixx'],z['ixy'],z['ixz']],[z['ixy'],z['iyy'],z['iyz']],[z['ixz'],z['iyz'],z['izz']]])@q[:3,:3].T
  r=np.zeros(9);m.mju_quat2Mat(r,a.body_iquat[bid]);r=r.reshape(3,3)
  mi=max(mi,float(np.max(abs(I-r@np.diag(a.body_inertia[bid])@r.T))));mm=max(mm,abs(mass-a.body_mass[bid]));assert np.max(abs(a.body_ipos[bid]-q[:3,3]))<1e-12
 for s in range(100):
  m.mj_resetData(a,d);d.qpos[3]=1;values={}
  for j in joints.values():
   n=j.get('name');t=j.get('type')
   if t=='fixed' or j.find('mimic') is not None:continue
   lim=j.find('limit');lo,hi=(-math.pi,math.pi) if t=='continuous' else (float(lim.get('lower')),float(lim.get('upper')))
   values[n]=rng.uniform(lo,hi)
  for j in joints.values():
   mi0=j.find('mimic')
   if mi0 is not None:values[j.get('name')]=values[mi0.get('joint')]*float(mi0.get('multiplier','1'))+float(mi0.get('offset','0'))
  for n,x in values.items():d.qpos[a.jnt_qposadr[a.joint(n).id]]=x
  m.mj_forward(a,d);cache={'base_link':np.eye(4)}
  def fk(n):
   if n not in cache:
    j=joints[n];h=origin(j);k=np.eye(4);t=j.get('type')
    if t!='fixed':
     ax=np.array(list(map(float,j.find('axis').get('xyz').split())));x=values[j.get('name')]
     if t=='prismatic':k[:3,3]=ax*x
     else:
      u=ax/np.linalg.norm(ax);X=np.array([[0,-u[2],u[1]],[u[2],0,-u[0]],[-u[1],u[0],0]])
      k[:3,:3]=np.eye(3)+math.sin(x)*X+(1-math.cos(x))*(X@X)
    cache[n]=fk(j.find('parent').get('link'))@h@k
   return cache[n]
  for l in root.findall('link'):
   n=l.get('name');T=fk(n);b=d.body(n)
   mp=max(mp,float(np.linalg.norm(b.xpos-T[:3,3])));mr=max(mr,float(np.max(abs(b.xmat.reshape(3,3)-T[:3,:3]))))
 r={'variant':v,'samples':100,'frame_comparisons':100*len(root.findall('link')),'max_translation_m':mp,'max_rotation_matrix_entry_error':mr,'max_inertia_tensor_entry_error_kg_m2':mi,'max_mass_error_kg':mm}
 assert mp<1e-9 and mr<1e-9 and mi<1e-7 and mm<1e-12,r
 out.append(r);print(r,flush=True)
print('PASS:',sum(x['frame_comparisons'] for x in out),'frame comparisons')
