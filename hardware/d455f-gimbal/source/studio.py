# Blender 5.2 • mm.  Rebuild from part meshes exported in the shared frame.
import bpy as b, bmesh, sys, math, os,json
from mathutils import Vector,Matrix,Euler
from math import pi,sin,cos,radians as R
from pathlib import Path
D=Path(__file__).resolve().parents[1]
P=json.loads((D/'source/design.json').read_text())
F,H=P['axis_y'],P['axis_z']
T=P['adapter_center_thickness']; slope=math.tan(R(P['slope_deg']))
Z=P['adapter_top_above_ground']; L=Vector(P['lidar_xyz_ground'])-Vector((0,0,Z))
b.ops.wm.read_factory_settings(use_empty=True)
def mat(name,color,metal=0,rough=.36):
    m=b.data.materials.new(name)
    m.diffuse_color=(*color,1);m.use_nodes=True
    sh=m.node_tree.nodes.get('Principled BSDF')
    sh.inputs['Base Color'].default_value=m.diffuse_color
    sh.inputs['Metallic'].default_value=metal;sh.inputs['Roughness'].default_value=rough
    return m
lime=mat('01  |  Fern green • PETG',(.129,.545,.177),.11,.30)
leaf=mat('02  |  Frog shell • reference',(.19,.575,.23),.09,.38)
iron=mat('03  |  Graphite • PETG',(.034,.047,.057),.24,.36)
ink=mat('04  |  Elastomer',(.012,.017,.023),.05,.47)
steel=mat('05  |  Titanium',(.36,.435,.48),.82,.28)
alu=mat('06  |  Ceramic silver',(.69,.76,.78),.55,.24)
glass=mat('07  |  Smoked optical window',(.009,.014,.023),.48,.13)
iris=mat('08  |  Lens coating',(.014,.077,.118),.56,.09)
gold=mat('09  |  Brass',(.94,.449,.08),.67,.28)
amber=mat('10  |  Release orange',(1,.25,.032),.27,.28)
floor=mat('11  |  Porcelain',(.84,.88,.9),.02,.66)
slate=mat('12  |  Slab',(.16,.19,.22),.32,.34)
blue=mat('13  |  Scan lower limit',(.03,.46,.77),0,.33)
scenes=[]
def new(title):
    global sc
    sc=b.context.scene if not scenes else b.data.scenes.new(title)
    b.context.window.scene=sc;sc.name=title;scenes.append(sc)
    sc.unit_settings.system='METRIC';sc.unit_settings.scale_length=.001;sc.unit_settings.length_unit='MILLIMETERS'
    sc.render.engine='CYCLES';sc.cycles.device='CPU';sc.cycles.samples=int(os.getenv('SAMPLES','6'))
    sc.cycles.use_denoising=True;sc.cycles.max_bounces=4
    sc.render.use_stamp_filename=False  # Omit the .blend path from PNG metadata.
    sc.render.resolution_percentage=100;sc.render.image_settings.file_format='PNG'
    sc.view_settings.view_transform='AgX'
    sc.view_settings.look='AgX - Medium High Contrast'
    w=sc.world=b.data.worlds.new(title+' light');w.use_nodes=True
    w.node_tree.nodes['Background'].inputs[0].default_value=(.76,.82,.94,1)
    w.node_tree.nodes['Background'].inputs[1].default_value=.83
def group(n):
    global coll
    coll=b.data.collections.new(n);sc.collection.children.link(coll);return coll
def put(o,loc,m=None,parent=None,ang=(0,0,0)):
    for c in list(o.users_collection):c.objects.unlink(o)
    coll.objects.link(o);o.parent=parent;o.location=loc;o.rotation_euler=ang
    if m:o.data.materials.append(m)
    return o
def empty(n,loc=(0,0,0),par=None,ang=(0,0,0)):
    e=b.data.objects.new(n,None);e.empty_display_size=6
    return put(e,loc,None,par,ang)
def bevel(o,r):
    if r:
        w=o.modifiers.new('Edge radius','BEVEL');w.width=r;w.segments=4;w.harden_normals=True
        u=o.modifiers.new('Surface','WEIGHTED_NORMAL');u.keep_sharp=True
    return o
def box(n,loc,dims,m,r=0,par=None,ang=(0,0,0)):
    b.ops.mesh.primitive_cube_add(size=1)
    o=b.context.object;o.name=n;o.data.transform(Matrix.Diagonal((*dims,1)))
    return bevel(put(o,loc,m,par,ang),r)
def cyl(n,loc,r,l,m,axis='Z',par=None,rim=0,N=48):
    b.ops.mesh.primitive_cylinder_add(vertices=N,radius=r,depth=l)
    o=b.context.object;o.name=n
    for p in o.data.polygons:p.use_smooth=len(p.vertices)==4 and N>8
    return bevel(put(o,loc,m,par,{'X':(0,pi/2,0),'Y':(pi/2,0,0),'Z':(0,0,0)}[axis]),rim)
def profile(n,yz,width,m,r=0,par=None,x=0):
    nv=len(yz)
    verts=[(x+s*width/2,y,z) for s in (-1,1) for y,z in yz]
    faces=[list(range(nv))[::-1],list(range(nv,2*nv))]+[(i,(i+1)%nv,(i+1)%nv+nv,i+nv)for i in range(nv)]
    me=b.data.meshes.new(n);me.from_pydata(verts,[],faces);me.update()
    obj=b.data.objects.new(n,me);return bevel(put(obj,(0,0,0),m,par),r)
def cord(n,pts,thick,m,par):
    data=b.data.curves.new(n,'CURVE');data.dimensions='3D';data.resolution_u=16
    s=data.splines.new('BEZIER');s.bezier_points.add(len(pts)-1)
    for co,p in zip(pts,s.bezier_points):
        p.co=co;p.handle_left_type='AUTO';p.handle_right_type='AUTO'
    data.bevel_depth=thick;data.bevel_resolution=4;data.use_fill_caps=True
    return put(b.data.objects.new(n,data),(0,0,0),m,par)
library={}
def part(n,m,parent,shift=(0,0,0),rev=False):
    if n in library:
        o=b.data.objects.new(n,library[n])
        o['source_mm']=n+'.step';o['status']='V0 / check dimensions before fabrication'
        return put(o,shift,None,parent)
    b.ops.wm.stl_import(filepath=str(D/'parts'/(n+'.stl')),use_scene_unit=False)
    o=b.context.object;o.name=n
    if rev:o.data.transform(Matrix.Rotation(R(P['B_pitch_deg']),4,'X') @ Matrix.Translation((0,-F,-H)))
    bm=bmesh.new();bm.from_mesh(o.data)
    for f in bm.faces:f.smooth=True
    for e in bm.edges:e.smooth=e.calc_face_angle(0)<.42
    bm.to_mesh(o.data);bm.free()
    o['source_mm']=n+'.step';o['status']='V0 / check dimensions before fabrication'
    library[n]=o.data;o.data.name=n+"   /   linked master"
    return put(o,shift,m,parent)
def capsule(n,loc,w,d,h,m,par):
    pts=[(s*(w-h)/2+cos(R(t))*h/2,sin(R(t))*h/2) for s,start in [(1,-90),(-1,90)] for t in range(start,start+181,6)]
    o=profile(n,pts,d,m,min(d*.28,1.1),par)
    o.rotation_euler.z=pi/2;o.location=loc
    for f in o.data.polygons:f.use_smooth=len(f.vertices)==4 and f.area<h*d*.15
    return o
def camera(p):
    # Body bounded by the 124 x 29 x 29 fit envelope
    capsule('D455f  |  Silver housing',(0,0,0),124,29,26.8,alu,p)
    capsule('Optical mask',(0,-14.19,0),117.5,1.05,21.7,glass,p)
    # Rounded continuous optical window extruded along y

    for x,r in [(-47.5,6.5),(-22,8.1),(11.5,6.25),(47.5,6.5)]:
        for d,rr,mm in [(-14.8,r,iron),(-14.92,r*.88,steel),(-15.04,r*.825,ink),(-15.16,r*.69,glass),(-15.27,r*.5,iris),(-15.35,r*.30,glass)]:
            cyl('Optics',(x,d,0),rr,.18,mm,'Y',p,.05)
        cyl('Catchlight',(x-1.15,-15.48,1.6),.6,.1,alu,'Y',p)
    cyl('Activity LED',(25,-14.82,0),.85,.18,lime,'Y',p)
    for x in (-47.5,47.5):
        cyl('M4 | rear head',(x,22.1,0),3.85,3.2,steel,'Y',p,.55)
        cyl('Hex socket',(x,23.72,0),1.65,.05,ink,'Y',p,0,6)
    box('USB-C boot | mock',(-37,0,-16.65),(11,9,8),iron,1.8,p)
    cyl('USB-C strain relief',(-37,0,-22),3.5,4,ink,'Z',p,.5)
def riser(root,h,explode):
    lo,hi=P['lower_thickness'],P['upper_thickness']
    space=29 if explode else 0
    group('R  /  LIFT  +'+str(h)+' mm   •   exchange both columns')
    stack=empty('LIFT '+str(h)+' mm', (0,0,space),root)
    part('R1_Foot',lime,stack)
    part('R2_Cap',iron,stack,(0,0,h-hi+space*2))
    for x in P['column_centers']:
        pillar=part('R'+str(h)+'_Column',iron,stack,(x,0,lo+space))
        pillar['net_lift_mm']=h;pillar['body_height_mm']=h-lo-hi
        for dx,y in P['column_bolts']:
            for t in [-1,1]:
                z=1.9 if t==-1 else h-1.9+space*2
                cyl('R   /  M4 flush',(x+dx,y,z),4,2.85,steel,'Z',stack,.34)
                cyl('Socket',(x+dx,y,z+t*1.43),1.65,.12,ink,'Z',stack,0,6)
                z=lo+space+3.5 if t==-1 else h-hi+space-3.5
                cyl('M4 insert    /    post',(x+dx,y,z),2.77,6.9,gold,'Z',stack,.12)
    for s in [-1,1]:
        for t in [-1,1]:
            x=s*P['head_pitch_x']/2;y=t*P['head_pitch_y']/2
            cyl('M4 shoulder',(x,y,4.62),4,2.84,steel,'Z',stack,.42)
            cyl('Hex socket',(x,y,6.07),1.7,.08,ink,'Z',stack,0,6)
            cyl('Top insert',(x,y,h-3.55+space*2),2.78,7,gold,'Z',stack,.1)
            cyl('Thread',(x,y,h-.03+space*2),1.95,.1,ink,'Z',stack)
    if not explode:
        cord('USB-C  /   left tunnel',[(-37,-10,h-9),(-37,-10,h*.5),(-37,-10,-13)],2.15,ink,stack)
def assembly(k,loc=(0,0,0),explode=False,lift=0):
    group(k+'  /  00   Vehicle interface')
    root=empty(k+'   |   mount frame',loc)
    a=P[k+'_pitch_deg'];hgap=40 if explode else 0;cgap=54 if explode else 0
    part('00_Slope_shoe',iron,root)
    for s in (-1,1):
        x=s*P['vehicle_slot_pitch']/2
        cyl('M5 vehicle pad',(x,0,-2.65),4.95,3.9,steel,'Z',root,.65)
        cyl('Socket',(x,0,-.68),2,.1,ink,'Z',root,0,6)
        for t in (-1,1):
            X=s*P['head_pitch_x']/2;Y=t*P['head_pitch_y']/2
            cyl('M4 brass insert',(X,Y,-3.55),2.78,7,gold,'Z',root,.1)
            cyl('M4 thread',(X,Y,-.03),1.95,.1,iron,'Z',root)
    if lift: riser(root,lift,explode)
    hgap+=lift+(87 if explode and lift else 0)
    group(k+'  /  01   Head • removable')
    master=empty(k+'  |  head',(0,0,hgap),root)
    part('A1_Fixed_head' if k=='A' else 'B1_Fork',lime,master)
    for s in (-1,1):
        for t in (-1,1):
            x=s*P['head_pitch_x']/2;y=t*P['head_pitch_y']/2
            z=4.6+(10 if explode else 0)
            cyl('M4 flange',(x,y,z),4,2.8,iron,'Z',master,.55)
            cyl('M4 socket',(x,y,z+1.4),1.6,.08,ink,'Z',master,0,6)
            cyl('M4 barrel',(x,y,z-6.4),1.98,10,steel,'Z',master)
    group(k+'  /  02   Camera & carrier')
    pivot=empty(k+'   |   PITCH   •   rotate X  (−25° … 0°)' if k=='B' else 'A   |   fixed pitch',(0,F,H+cgap),master,(-R(a),0,0))
    pivot.lock_location=(True,)*3;pivot.lock_rotation=(k=='A',True,True);pivot.lock_scale=(True,)*3
    if k=='B':
        constraint=pivot.constraints.new('LIMIT_ROTATION')
        constraint.owner_space='LOCAL';constraint.use_limit_x=True;constraint.min_x=-R(25);constraint.max_x=0
        part('B2_Tilt_carrier',iron,pivot,rev=True)
        for s in (-1,1):
            cyl('M5 nut',(s*68.25,0,0),4.61,4,steel,'X',pivot,.1,6)
            cyl('Friction shim',(s*74.3,0,0),8.2,.6,iron,'X',pivot,.12)
            x=18 if explode else 0
            cyl('M5 pin',(s*(73.6+x),F,H),2.48,18,steel,'X',master)
            cyl('M5 indexing washer',(s*(83.32+x),F,H),7.9,1.44,amber,'X',master,.28)
            cyl('M5 clamp',(s*(85.55+x),F,H),6.5,3.1,iron,'X',master,.7)
            cyl('Hex socket',(s*(87.12+x),F,H),2.4,.10,ink,'X',master,0,6)
    cam=empty(k+'   |   D455f envelope',(0,-55 if explode else 0,0),pivot)
    camera(cam)
    if not explode:
        cord('USB • routing concept',[(-37,0,-23),(-37,0,-29),(-37,1.8,-38),(-37,6,-49)],2.15,ink,pivot)
    if lift and not explode:
        # Replace the cable's last control point with its own module inlet.
        c=coll.objects[-1]
        if c.type=='CURVE':
            pt=c.data.splines[0].bezier_points[-1]
            pt.co=Matrix.Rotation(R(a),3,'X') @ Vector((-37,-10-F,-9-H))
    return root
def studio(target,view,span,pixels,ground):
    group('Studio  /  CPU • orthographic')
    aim=Vector(target)
    def orient(o):o.rotation_euler=(aim-o.location).to_track_quat('-Z','Y').to_euler()
    c=b.data.cameras.new('Studio ortho');cam=put(b.data.objects.new('Studio camera',c),aim+Vector(view).normalized()*span*2.3)
    orient(cam);sc.camera=cam;c.type='ORTHO';c.ortho_scale=span;c.clip_start=.2;c.clip_end=25000
    sc.render.resolution_x,sc.render.resolution_y=pixels
    for lab,vec,powr,size,col in [('Key',(-.52,-.75,1.1),15,.9,(1,.96,.91)),('Rim',(.42,.63,.72),12,.62,(.84,.93,1)),('Fill',(.85,-.5,.36),5,.7,(.95,1,1))]:
        d=b.data.lights.new(lab,'AREA');d.energy=powr*span**2*.31;d.shape='DISK';d.size=size*span;d.color=col
        lamp=put(b.data.objects.new(lab,d),aim+Vector(vec)*span);orient(lamp)
    box('Studio ground',(0,0,ground-3),(7500,7500,6),floor)
    for o in coll.objects:o.hide_set(True)
def wheel(par,x,y,i):
    p=empty('Wheel '+str(i),(x,y,-Z+84),par)
    s=1 if x>0 else -1
    cyl('Tire',(0,0,0),78,48,ink,'X',p,7)
    cyl('Hub',(s*19,0,0),55,21,iron,'X',p,4)
    cyl('Ring',(s*29,0,0),48,4,steel,'X',p,1.3)
    cyl('Drive plate',(s*31,0,0),42,4,iron,'X',p,1.3)
    for j in range(18):
        phi=j*pi/9
        box('Roller',(0,75*cos(phi),75*sin(phi)),(47,18,22),ink,7,p,(phi,.29*s,0))
        if j%3==0:cyl('Lug',(s*34,30*cos(phi),30*sin(phi)),3.8,3,steel,'X',p,.4,6)
    cyl('Cap',(s*33,0,0),17,8,slate,'X',p,2)
    cyl('Axle',(s*38,0,0),7,5,steel,'X',p,1)
    for i in [-1,1]:
        box('Suspension arm',(-s*58,i*26,38),(133,17,17),steel,3,p,(0,s*.61,0))
def car(delta=0):
    group('REFERENCE  /  Photo-based body  •  not for fabrication')
    chassis=empty('Estimated shell  |  only mounting plane is a design datum')
    ytop=(L.z-61+T)/slope
    profile('Hood • 18 degree nominal',[(-77,-59),(458,-59),(458,L.z-61),(ytop,L.z-61),(-77,-T-77*slope)],408,leaf,12,chassis)
    box('Front rail',(0,189,-72),(422,548,27),iron,5,chassis)
    box('Front trim',(0,189,-87),(418,544,5),steel,2,chassis)
    box('Chassis',(0,191,-107),(326,517,47),iron,7,chassis)
    box('Bottom pan',(0,191,-153),(288,415,65),slate,14,chassis)
    box('Front service tab',(0,-87,-66),(42,12,53),iron,4,chassis)
    for x in [-1,1]:
        for y in [115,205,295,385]:box('Vent',(x*204,y,-8),(2,43,32),iron,.9,chassis)
        for j,y in enumerate([0,190,380]):wheel(chassis,x*213,y,j)
        for y in [-41,140,330]:cyl('Retainer',(x*166,y,min(L.z-61,-T+y*slope)),4,2,iron,'Z',chassis,.6)
    origin=L+Vector((0,0,delta))
    if delta:
        cyl('OPTION ONLY   /   LiDAR datum extension',(L.x,L.y,L.z-61+delta/2),27,delta,iron,'Z',chassis,3)
        box('OPTION ONLY   /   pedestal foot',(L.x,L.y,L.z-57),(78,78,8),lime,3,chassis)
    lidar=empty('MID-360 scan reference',origin,chassis)
    box('Lidar pedestal',(0,0,-55),(73,73,12),iron,3,lidar)
    for j in range(11):
        box('Cast fin',(0,0,-47+j*2.55),(64,64,1.7),steel,.75,lidar)
    box('Heat spreader',(0,0,-33),(59,59,31),slate,5,lidar)
    cyl('Sensor collar',(0,0,-17),31,6,alu,'Z',lidar,1.8)
    b.ops.mesh.primitive_uv_sphere_add(segments=48,ring_count=24,radius=27)
    o=put(b.context.object,(0,0,-12),glass,lidar);o.name='MID-360 • optical dome';o.scale.z=.87
    for f in o.data.polygons:f.use_smooth=True
    for x in (-174,174):
        cyl('Antenna shoe',(x,362,L.z-57),17,8,iron,'Z',chassis,2)
        cyl('Post',(x,362,L.z+2),3.2,108,iron,'Z',chassis,.8)
        cyl('Antenna',(x,362,L.z+78),11,65,ink,'Z',chassis,3)
    box('Electronics panel',(41,333,L.z-55),(150,113,12),iron,5,chassis)
    box('Panel insert',(41,333,L.z-48),(132,97,2),slate,.9,chassis)
    # toggle in outliner. Wire guides, not physical surfaces
    guide=group('GUIDE  /  MID-360   •   toggle eye for −7° and +52°')
    for angle in (P['lidar_lower_deg'],P['lidar_upper_deg']):
        data=b.data.curves.new('Ray envelope','CURVE');data.dimensions='3D';data.bevel_depth=.42;data.bevel_resolution=0
        def poly(pts):
            s=data.splines.new('POLY');s.points.add(len(pts)-1)
            for p,pt in zip(pts,s.points):pt.co=(*p,1)
        def xyz(r,u):return (r*cos(u),r*sin(u),r*math.tan(R(angle)))
        for r in [100,200,300,400]:poly([xyz(r,i*pi/72) for i in range(145)])
        for i in range(36):poly([(0,0,0),xyz(400,i*pi/18)])
        o=put(b.data.objects.new('Scan edge   '+str(angle)+' deg',data),origin,blue);o.hide_render=True;o.hide_set(True)
def bundle(height,delta):
    # Finite ray sample. Only the bracket, camera proxy and their hardware participate.
    from mathutils.bvhtree import BVHTree
    b.context.view_layer.update()
    deps=b.context.evaluated_depsgraph_get()
    faces=[];verts=[]
    for ob in list(sc.objects):
        if ob.type!='MESH' or ob.users_collection[0].name.startswith(('REFERENCE','GUIDE','Studio')):continue
        ev=ob.evaluated_get(deps)
        mesh=ev.to_mesh()
        offset=len(verts)
        verts.extend([ev.matrix_world @ v.co for v in mesh.vertices])
        faces.extend([[i+offset for i in f.vertices] for f in mesh.polygons])
        ev.to_mesh_clear()
    tree=BVHTree.FromPolygons(verts,faces)
    base=L+Vector((0,0,delta));num=0;sample=0
    group('MID-360   /   sample rays    •    orange = intersects')
    for elev in [-7,-4,0,4,8,12,16,20,24]:
        for yaw in range(6,45,2):
            vec=Vector((sin(R(yaw))*cos(R(elev)),-cos(R(yaw))*cos(R(elev)),sin(R(elev))))
            dst=tree.ray_cast(base,vec,430)[0];sample+=1
            hit=dst is not None
            if hit:num+=1
            if yaw not in [10,18,26,34] or elev not in [-7,0,8,16,24]:continue
            end=dst if hit else base+vec*405
            cord('Blocked' if hit else 'Sample', [base+vec*28,end],.82 if hit else .42,amber if hit else blue,None)
            if hit:
                b.ops.mesh.primitive_uv_sphere_add(segments=16,ring_count=10,radius=2.25)
                put(b.context.object,end,amber)
    print('RAY SAMPLE',sc.name,num,sample)
    sc['hits']=num;sc['rays']=sample
    (D/'checks'/('rays-'+str(delta)+'.json')).write_text(json.dumps(dict(camera_lift=height,scanner_shift=delta,sampled_rays=sample,hit_rays=num,scope='camera + mounts only, selected front azimuths 6-44 deg, elevations -7 to 24 deg, not coverage or percentage'),indent=2))
def build():
    new('01   /   B     •     0  |  +80  |  +150 mm')
    for x,h in [(-218,0),(0,80),(218,150)]:assembly('B',(x,.24*x,0),lift=h)
    studio((0,0,84),(.24,-1,.285),702,(1840,865),-29)
    for i,(k,h) in enumerate([('B',80),('B',150),('A',80),('A',150)],2):
        new(f'{i:02}   /   {k} +{h}     •     Vehicle')
        car();assembly(k,lift=h)
        studio((0,193,-77),(.69,-1,.54),1095,(1400,1140),-Z)
    for i,delta in enumerate([0,80],6):
        new(f'{i:02}   /   B +80    •    '+('Scanner at datum' if not delta else 'Study only   /   Scanner +80'))
        car(delta);assembly('B',lift=80);bundle(80,delta)
        studio((-60,126,99+delta*.44),(1,-.17,.26),570,(1340,850),-Z)
    new('08   /   B +80     •     Exploded')
    assembly('B',explode=True,lift=80)
    studio((0,-5,154),(.56,-1,.34),502,(1220,1430),-29)
    new('09   /   A     •     0  |  +80  |  +150 mm')
    for x,h in [(-218,0),(0,80),(218,150)]:assembly('A',(x,.24*x,0),lift=h)
    studio((0,0,84),(.24,-1,.285),702,(1840,865),-29)
    b.context.window.scene=scenes[0]
    for screen in b.data.screens:
        for a in screen.areas:
            # Blender writes the entire directory buffer, including bytes after
            # the first NUL. Overwrite it before setting a relative directory.
            for space in a.spaces:
                if space.type == 'FILE_BROWSER' and space.params:
                    space.params.directory = b'/' * 1023
                    space.params.directory = b'//'
            if a.type=='VIEW_3D':
                v=a.spaces.active
                v.overlay.show_overlays=False;v.clip_end=30000;v.clip_start=.1
                v.shading.type='SOLID';v.shading.color_type='MATERIAL';v.shading.light='STUDIO'
                v.shading.show_cavity=True;v.shading.cavity_type='WORLD'
                v.region_3d.view_distance=550;v.region_3d.view_location=(0,0,85)
                v.region_3d.view_rotation=scenes[0].camera.rotation_euler.to_quaternion()
                v.region_3d.view_perspective='CAMERA'
    for o in b.data.objects:o.select_set(False) if o.name in b.context.view_layer.objects else None
    for path in ['design.json','solids.py','studio.py']:
        text=b.data.texts.new(path);text.write((D/'source'/path).read_text())
    if (D/'README.md').exists():b.data.texts.new('00 • 接口说明').write((D/'README.md').read_text())
    b.context.preferences.filepaths.save_version=0
    b.ops.wm.save_as_mainfile(filepath=str(D/'Frogbot_F02.blend'),compress=True)
    for i,name in enumerate(['B-heights','B80-car','B150-car','A80-car','A150-car','scan-actual-position','scan-alternative','B80-exploded','A-heights']):
        if str(i+1) not in os.getenv('VIEWS','123456789'):continue
        s=scenes[i];b.context.window.scene=s;s.render.filepath=str(D/'views'/(name+'.png'))
        s.render.resolution_percentage=int(os.getenv('SCALE','100'))
        b.ops.render.render(write_still=True,scene=s.name)
build()
