# SPDX-License-Identifier: GPL-3.0-or-later
# Loads the visual meshes of the AgiBot G2 (Apache-2.0, Genie Sim) into a VTK renderer.
import vtk,os,re,math,numpy as np,xml.etree.ElementTree as ET
R=os.path.expanduser(os.environ.get("GENIE_SIM","~/git/genie_sim"))+"/source/geniesim_ros/src/ros_ws/src/genie_sim_robot_model/"
NS={"c":"http://www.collada.org/2005/11/COLLADASchema"}
def rpy(v):
    r,p,y=v;cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]])
def T(o):
    m=np.eye(4)
    if o is not None:
        f=lambda k:[float(x) for x in o.get(k,"0 0 0").split()]
        m[:3,:3]=rpy(f("rpy"));m[:3,3]=f("xyz")
    return m
def rot(a,q):
    a=np.array(a)/np.linalg.norm(a);K=np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]]);m=np.eye(4);m[:3,:3]=np.eye(3)+math.sin(q)*K+(1-math.cos(q))*K@K;return m
def dae(f):
    t=re.sub(r'xmlns="[^"]+"','',open(f,errors="replace").read(),count=1);d=ET.fromstring(t);col={}
    eff={e.get("id"):e for e in d.iter("effect")}
    for m in d.iter("material"):
        e=eff[m.find("instance_effect").get("url")[1:]];c=e.find(".//diffuse/color");col[m.get("id")]=[float(x) for x in c.text.split()][:3] if c is not None else [.8]*3
    u=d.find("asset/unit");s=float(u.get("meter",1)) if u is not None else 1
    tr={}
    def walk(n,M):
        for x in n:
            v=[float(k) for k in x.text.split()] if x.text and x.tag in("matrix","translate","rotate","scale") else None
            if v is None:continue
            m=np.eye(4)
            if x.tag=="matrix":m=np.array(v).reshape(4,4)
            elif x.tag=="translate":m[:3,3]=v
            elif x.tag=="scale":m[[0,1,2],[0,1,2]]=v
            elif any(v[:3]):m=rot(v[:3],math.radians(v[3]))
            M=M@m
        for g in n.findall("instance_geometry"):tr[g.get("url")[1:]]=M
        for k in n.findall("node"):walk(k,M)
    for n in d.findall(".//visual_scene/node"):walk(n,np.eye(4))
    for g in d.iter("geometry"):
        src={x.get("id"):np.array(x.find("float_array").text.split(),float).reshape(-1,3) for x in g.iter("source") if x.find("float_array") is not None and int(x.find("float_array").get("count"))%3==0 and "POSITION" in x.get("id").upper()}
        if not src:src={x.get("id"):np.array(x.find("float_array").text.split(),float).reshape(-1,3) for x in list(g.iter("source"))[:1]}
        P=list(src.values())[0];M=tr.get(g.get("id"),np.eye(4));P=(P@M[:3,:3].T+M[:3,3])*s
        for t in list(g.iter("triangles"))+list(g.iter("polylist")):
            st=max(int(i.get("offset")) for i in t.findall("input"))+1
            I=np.array(t.find("p").text.split(),int).reshape(-1,st)[:,0].reshape(-1,3)
            yield P,I,col.get(t.get("material"),[.8]*3)
def poly(P,I):
    p=vtk.vtkPoints();[p.InsertNextPoint(*x) for x in P];c=vtk.vtkCellArray()
    for t in I:
        c.InsertNextCell(3);[c.InsertCellPoint(int(k)) for k in t]
    d=vtk.vtkPolyData();d.SetPoints(p);d.SetPolys(c);n=vtk.vtkPolyDataNormals();n.SetInputData(d);n.SetFeatureAngle(40);n.SplittingOn();n.Update();return n.GetOutput()
def robot(ren,q,base=np.eye(4)):
    d=ET.parse(R+"urdf/genie_g2_crs_omnipicker.urdf").getroot();ch={}
    for j in d.findall("joint"):ch.setdefault(j.find("parent").get("link"),[]).append(j)
    L={l.get("name"):l for l in d.findall("link")};root=(set(L)-{j.find("child").get("link") for j in d.findall("joint")}).pop();pos={}
    def go(l,M):
        pos[l]=M
        for v in L[l].findall("visual"):
            m=v.find("geometry/mesh")
            if m is None:continue
            f=re.sub(r"^(package://genie_sim_robot_model|file://\$\(find genie_sim_robot_model\))/",R,m.get("filename"));N=M@T(v.find("origin"))
            for P,I,c in dae(f):
                P=P@N[:3,:3].T+N[:3,3];mp=vtk.vtkPolyDataMapper();mp.SetInputData(poly(P,I));mp.ScalarVisibilityOff();a=vtk.vtkActor();a.SetMapper(mp);p=a.GetProperty();c=np.clip(np.array(c)*1.12,.1,.96);p.SetColor(*c);p.SetAmbient(.35);p.SetDiffuse(.7);p.SetSpecular(.15);p.SetSpecularPower(25);p.SetInterpolationToPhong();ren.AddActor(a)
        for j in ch.get(l,[]):
            X=M@T(j.find("origin"));n=j.get("name")
            if n in q and j.get("type")!="fixed":
                ax=[float(x) for x in j.find("axis").get("xyz").split()];X=X@(rot(ax,math.radians(q[n])))
            go(j.find("child").get("link"),X)
    go(root,base);return pos
