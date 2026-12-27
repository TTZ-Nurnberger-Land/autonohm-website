# SPDX-License-Identifier: GPL-3.0-or-later
# Draws assets/g2-sensors.svg from the files of sensor_views.py
import json,base64,cv2,os
S="";r=json.load(open(S+"sens.json"));k=.66
X={"front":300,"back":880};Y=20;W,H=1720,1010
CR={"front":(0,1000),"back":(242,1100)}
def img(n):
    i=cv2.imread(S+f"sen_{n}.png",-1).astype(float);a=i[...,3:]/255;i=(i[...,:3]*a+255*(1-a)).astype("uint8")[:,CR[n][0]:CR[n][1]];ok,b=cv2.imencode(".jpg",cv2.resize(i,None,fx=1,fy=1),[1,90]);return base64.b64encode(b).decode()
def P(v,n):x,y=r[v][n];return X[v]+x*k,Y+y*k
o=f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" font-family="Segoe UI,Roboto,Helvetica,Arial,sans-serif"><title>Sensors of the AgiBot G2</title><rect width="{W}" height="{H}" fill="#fff"/>'
for v in X:o+=f'<image x="{X[v]+CR[v][0]*k:.1f}" y="{Y}" width="{(CR[v][1]-CR[v][0])*k:.1f}" height="{1400*k}" href="data:image/jpeg;base64,{img(v)}"/>'
L=[("RGB-D camera","front",["rgbd"],"l",P("front","rgbd")[1]),("Stereo camera","front",["stereo_r","stereo_l"],"l",P("front","stereo_l")[1]),("Wrist RGB-D cameras","front",["wr_r","wr_l"],"l",218),
("Fisheye camera, left","front",["fe_l"],"m",60),("3D lidar, front","front",["li_f"],"m",660),
("Fisheye camera, rear","back",["fe_b"],"r",50),("Fisheye camera, right","back",["fe_r"],"r",P("back","fe_r")[1]),("3D lidar, rear","back",["li_b"],"r",690)]
lines=dots=text=""
for t,v,pts,side,y in L:
    q=[P(v,n) for n in pts]
    if side=="l":tx,a,x0,x1=40,"start",40,325
    elif side=="m":tx,a,x0,x1=770,"start",1030,770
    else:tx,a,x0,x1=1680,"end",1680,1400
    text+=f'<text x="{tx}" y="{y-12}" text-anchor="{a}">{t}</text>'
    lines+=f'<path d="M{x0} {y}H{x1}'+"".join((f"L{x:.1f} {yy:.1f}" if i==0 else f"M{x1} {y}L{x:.1f} {yy:.1f}") for i,(x,yy) in enumerate(q))+'"/>'
    dots+="".join(f'<circle cx="{x:.1f}" cy="{yy:.1f}" r="8"/>' for x,yy in q)
ux,uy=X["front"]+330*k,Y+1195*k   # somewhere on the base: the exact places are not known, therefore a ring
text+=f'<text x="40" y="{uy-12:.0f}">Ultrasonic sensors, in the base</text>'
lines+=f'<path d="M40 {uy:.1f}H{ux-9:.1f}"/>'
ring=f'<circle cx="{ux:.1f}" cy="{uy:.1f}" r="9" fill="none" stroke="#d9480f" stroke-width="3"/>'
o+=f'<g fill="none" stroke="#fff" stroke-width="5" stroke-opacity=".75">{lines}</g><g fill="none" stroke="#d9480f" stroke-width="2">{lines}</g><g fill="#d9480f" stroke="#fff" stroke-width="3">{dots}</g>{ring}<g font-size="27" font-weight="600" fill="#17302e">{text}</g>'
o+=f'<g font-size="23" fill="#4c6260" text-anchor="middle"><text x="{X["front"]+585*k}" y="990">Front</text><text x="{X["back"]+520*k}" y="990">Rear</text></g></svg>'
open(S+"g2-sensors.svg","w").write(o)
