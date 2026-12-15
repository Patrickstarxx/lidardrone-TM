"""Generate SDF 1.6. Link poses are in the model frame; joint anchors are child origins."""
import math
from pathlib import Path
import xml.etree.ElementTree as E

root = Path(__file__).resolve().parent
robot = E.parse(root/'source/Lite3.urdf')
dst = root/'models/lite3'
def add(p, tag, value=None, **attrs):
    node = E.SubElement(p, tag, attrs)
    if value is not None:
        node.text = str(value)
    return node
def fmt(values):
    return ' '.join(f'{v:.10g}' for v in values)
def origin(node):
    o = node.find('origin')
    return ' '.join(o.get(k,'0 0 0') if o is not None else '0 0 0' for k in ('xyz','rpy'))
sdf = E.Element('sdf',version='1.6')
m = add(sdf,'model',name='lite3')
add(m,'static','false')
poses = {'TORSO':(0,0,0,0)}
for j in robot.findall('joint'):
    parent, child = [j.find(k).get('link') for k in ('parent','child')]
    if child.endswith('_LINK'):
        continue
    x,y,z,pitch = poses[parent]
    dx,dy,dz = map(float,j.find('origin').get('xyz').split())
    q = -.65 if 'HipY' in j.get('name') else 1.30 if 'Knee' in j.get('name') else 0.
    poses[child]=(x+math.cos(pitch)*dx+math.sin(pitch)*dz,y+dy,z-math.sin(pitch)*dx+math.cos(pitch)*dz,pitch-q)
    joint=add(m,'joint',name=j.get('name'),type=j.get('type'))
    add(joint,'parent',parent)
    add(joint,'child',child)
    if j.get('type')=='revolute':
        a=add(joint,'axis')
        add(a,'xyz',j.find('axis').get('xyz'))
        lim=add(a,'limit')
        for k,v in j.find('limit').attrib.items():
            add(lim,k,float(v)-q if k in ('lower','upper') else v)
        dyn=add(a,'dynamics')
        add(dyn,'damping',3)
        # Neutralize the nominal load from the floor at the reference posture.
        # Negative spring torque opposes the positive load-induced knee flexion.
        load=11.9376*9.81/4
        moment={'HipX':(-1 if child.startswith(('FL','HL')) else 1)*.09735,
                'HipY':(.21012-.20)*math.sin(.65),
                'Knee':.21012*math.sin(.65)}
        key=j.get('name').split('_')[1]
        # External generalised torque = axis dot (r cross vertical force).
        # HipX is -X, HipY/Knee are -Y; cancel it with spring bias.
        add(dyn,'spring_reference',-load*moment[key]/110)
        add(dyn,'spring_stiffness',110)
        ode=add(add(joint,'physics'),'ode')
        add(ode,'implicit_spring_damper','true')
for link in robot.findall('link'):
    name=link.get('name')
    if name not in poses:
        continue
    l=add(m,'link',name=name)
    x,y,z,pitch=poses[name]
    add(l,'pose',fmt((x,y,z,0,pitch,0)))
    i=link.find('inertial')
    ii=add(l,'inertial')
    add(ii,'pose',origin(i))
    mass=float(i.find('mass').get('value'))
    add(ii,'mass',mass)
    tensor=add(ii,'inertia')
    for k,v in i.find('inertia').attrib.items():
        add(tensor,k,0.4*mass*.022**2 if name.endswith('FOOT') and k in ('ixx','iyy','izz') else v)
    for typ in ('visual','collision'):
        for n,obj in enumerate(link.findall(typ)):
            elem=add(l,typ,name=f'{name}_{typ}_{n}')
            add(elem,'pose',origin(obj))
            shape=obj.find('geometry')[0]
            g=add(add(elem,'geometry'),shape.tag)
            for k,v in shape.attrib.items():
                if k=='filename':
                    add(g,'uri','model://lite3/meshes/'+Path(v).name)
                else:
                    add(g,k,v)
            if typ=='visual':
                mat=add(elem,'material')
                color='0.22 0.24 0.26 1' if name=='TORSO' else '0.47 0.49 0.5 1'
                add(mat,'ambient',color)
                add(mat,'diffuse',color)
E.ElementTree(sdf).write(dst/'model.sdf',encoding='utf-8',xml_declaration=True)
