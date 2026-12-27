# SPDX-License-Identifier: GPL-3.0-or-later
# Front and rear view of the G2 with its projected sensor positions -> sen_*.png, sens.json; then sensor_figure.py
import sys
import vtk,numpy as np,json
from robot import robot,dae,R
# centres of the lidar domes on top of the base
top=np.vstack([P[np.unique(I)] for P,I,c in dae(R+"robots/genie/g2/meshes/G2/base_link.dae")]);top=top[top[:,2]>.325]
F=top[top[:,0]>0];B=top[top[:,0]<0];mid=lambda A:((A.min(0)+A.max(0))/2)
q={"idx03_body_joint3":8}
for s in("2","6"):
    k="l" if s=="2" else "r"
    q.update({f"idx{s}2_arm_{k}_joint2":-45,f"idx{s}4_arm_{k}_joint4":-75,f"idx{s}6_arm_{k}_joint6":-55})
W,H=1100,1400
def view(name,cam,foc,want):
    ren=vtk.vtkRenderer();ren.SetBackground(1,1,1);pos=robot(ren,q)
    vtk.vtkLightKit().AddLightsToRenderer(ren)
    w=vtk.vtkRenderWindow();w.SetOffScreenRendering(1);w.SetMultiSamples(8);w.SetAlphaBitPlanes(1);w.SetSize(W,H);w.AddRenderer(ren)
    c=ren.GetActiveCamera();c.SetFocalPoint(*foc);c.SetPosition(*cam);c.SetViewUp(0,0,1);c.SetViewAngle(18.6);ren.ResetCameraClippingRange()
    w.Render();g=vtk.vtkWindowToImageFilter();g.SetInput(w);g.SetInputBufferTypeToRGBA();g.ReadFrontBufferOff();x=vtk.vtkPNGWriter();x.SetFileName(f"sen_{name}.png");x.SetInputConnection(g.GetOutputPort());x.Write()
    pt={"rgbd":("head_link3",(.10175,.02807,.10738)),"stereo_l":("head_link3",(.08777,.03376,-.04148)),"stereo_r":("head_link3",(.088,-.028,-.04466)),"fe_l":("head_link3",(.04679,.07897,.00139)),"fe_r":("head_link3",(.04679,-.07896,.00139)),"fe_b":("head_link3",(-.08333,0,.07544)),
        "wr_l":("gripper_l_base_link",(-.0898,-.00116,.0607)),"wr_r":("gripper_r_base_link",(.0898,.00116,.0607)),"li_f":("base_link",(.1672,.2095,.3286)),"li_b":("base_link",(-.2356,-.1973,.3311))}
    out={}
    for n in want:
        l,p=pt[n];v=pos[l]@np.r_[p,1];ren.SetWorldPoint(*v[:3],1);ren.WorldToDisplay();d=ren.GetDisplayPoint();out[n]=[round(d[0]),round(H-d[1])]
    return out
r={"front":view("front",(5.2,3.0,1.7),(.12,0,.83),["rgbd","stereo_l","stereo_r","fe_l","wr_l","wr_r","li_f"]),"back":view("back",(-5.2,-3.0,1.9),(.08,0,.83),["fe_b","fe_r","li_b","wr_r"])}
print(np.round(mid(F),3),np.round(mid(B),3));print(r);json.dump(r,open("sens.json","w"))
