# SPDX-License-Identifier: GPL-3.0-or-later
# Renders the pictures of the website: python3 tools/scene.py hero|ct|or|tr|hand|over -> s_<name>.png
# Room model: Siemens-Healthineers/HOSPITAL-CONTROLLER (GPL-3.0-or-later), robot: Genie Sim (Apache-2.0).
import sys
import numpy as np,math
from robot import robot
import vtk,os,glob,math
M=os.path.expanduser(os.environ.get("HOSPITAL_CONTROLLER","~/git/HOSPITAL-CONTROLLER"))+"/src/hospital_description/meshes/visual/"
S=""
ren=vtk.vtkRenderer();ren.SetBackground(1,1,1)
def add(n,off=(0,0,0)):
    r=vtk.vtkGLTFReader();r.SetFileName(M+n+".gltf");r.Update()
    it=r.GetOutput().NewIterator();it.InitTraversal();c=0
    while not it.IsDoneWithTraversal():
        d=it.GetCurrentDataObject();m=vtk.vtkPolyDataMapper();m.SetInputData(d);m.ScalarVisibilityOff();a=vtk.vtkActor();a.SetMapper(m);a.SetPosition(*off)
        ACT.append((n,c,a,d.GetBounds(),d.GetNumberOfPolys()));ren.AddActor(a);c+=1;it.GoToNextItem()
ACT=[]
for f in sorted(glob.glob(M+"*.gltf")):
    n=os.path.basename(f)[:-5]
    if n in("Ceilingp","Door_01","Door_02","Door_03","Door_04","Door_05","Door_06","Door_07","Door_Angio","Door_Ct","Door_lab","entranceDoor_left","entranceDoor_right"):continue
    add(n)

C={0:(.93,.95,.95),1:(.80,.72,.62),2:(.75,.8,.8),3:(.2,.27,.36),4:(.90,.93,.92),5:(.2,.27,.36)}
def at(x,y,deg,z=0):
    m=np.eye(4);a=math.radians(deg);m[:2,:2]=[[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]];m[:3,3]=(x,y,z);return m
def style(trolley=None):
    for n,c,a,b,k in ACT:
        p=a.GetProperty();p.SetInterpolationToPhong();p.SetAmbient(.45);p.SetDiffuse(.62);p.SetSpecular(.04)
        if n=="hospital_bed":p.SetColor(.12,.36,.68)
        elif n.startswith("ct_"):p.SetColor(.97,.98,.98)
        elif n=="room_static":p.SetColor(*C[c])
        elif n=="trolly":
            p.SetColor(.36,.47,.62)
            if trolley:a.SetPosition(*trolley[:3]);a.SetOrientation(0,0,trolley[3])
            else:a.VisibilityOff()
        else:a.VisibilityOff()
        if (n,c)==("room_static",1):a.VisibilityOff()
    f=vtk.vtkCubeSource();f.SetBounds(1,15,1,12,-.12,-.005);m=vtk.vtkPolyDataMapper();m.SetInputConnection(f.GetOutputPort());a=vtk.vtkActor();a.SetMapper(m);a.GetProperty().SetColor(.86,.80,.71);a.GetProperty().SetAmbient(.5);a.GetProperty().SetDiffuse(.5);ren.AddActor(a)
def shot(name,pos,foc,ang,size=(1440,900)):
    w=vtk.vtkRenderWindow();w.SetOffScreenRendering(1);w.SetMultiSamples(8);w.SetSize(*size);w.AddRenderer(ren)
    vtk.vtkLightKit().AddLightsToRenderer(ren)
    ss=vtk.vtkSSAOPass();ss.SetRadius(.4);ss.SetBias(.01);ss.SetKernelSize(128);ss.BlurOn();ss.SetDelegatePass(vtk.vtkRenderStepsPass());ren.SetPass(ss)
    c=ren.GetActiveCamera();c.SetFocalPoint(*foc);c.SetPosition(*pos);c.SetViewUp(0,0,1);c.SetViewAngle(ang);ren.ResetCameraClippingRange()
    w.Render();g=vtk.vtkWindowToImageFilter();g.SetInput(w);g.ReadFrontBufferOff();x=vtk.vtkPNGWriter();x.SetFileName(S+name+".png");x.SetInputConnection(g.GetOutputPort());x.Write()
def pose(waist=(0,0,20),l=(0,-45,0,-75,0,-55,0),r=(0,-45,0,-75,0,-55,0),head=0):
    q={f"idx0{i+1}_body_joint{i+1}":v for i,v in enumerate(waist)};q["idx13_head_joint3"]=head
    for i in range(7):q[f"idx2{i+1}_arm_l_joint{i+1}"]=l[i];q[f"idx6{i+1}_arm_r_joint{i+1}"]=r[i]
    return q
J={
 "hero":dict(rob=at(12.7,6.5,25),q=pose(),cam=((14.75,7.75,1.6),(12.3,6.15,.88),50)),
 "ct":dict(rob=at(4.6,8.85,75),q=pose(),cam=((7.2,8.15,1.9),(4.0,9.75,.8),46)),
 "or":dict(rob=at(3.3,2.1,90),q=pose(waist=(0,0,30),head=20),cam=((6.0,1.5,2.0),(3.4,2.55,.82),46)),
 "tr":dict(rob=at(9.0,7.6,-90),q=pose(),tr=(9.0,6.62,0,0),cam=((10.25,4.6,1.7),(8.95,7.1,.8),48)),
 "hand":dict(rob=at(3.3,2.1,90),q=pose(waist=(0,0,12),head=10),cam=((4.7,4.1,1.6),(3.25,2.6,1.15),38)),
 "over":dict(rob=at(12.6,6.4,-40),q=pose(),cam=((17.5,-7.5,18.5),(8,6.0,-.3),36)),
}
if __name__=="__main__":
    k=sys.argv[1];j=J[k];style(j.get("tr"));print(k,{n:np.round(v[:3,3],2).tolist() for n,v in robot(ren,j["q"],j["rob"]).items() if n in("gripper_l_base_link","head_link3")});shot("s_"+k,*j["cam"],size=(1440,1035) if k=="over" else (1440,900))
