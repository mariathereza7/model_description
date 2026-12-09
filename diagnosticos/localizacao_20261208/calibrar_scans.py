from pathlib import Path
import math,json,numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt,map_coordinates
from scipy.optimize import minimize
im=np.asarray(Image.open('mapas/mapeamento_20261208_135821/mapa.pgm'));h,w=im.shape;dist=np.minimum(distance_transform_edt(~(im<60))*.05,1.5);results=[]
for name in ['HOME','RACK_A','RACK_B','PACK_A','AUDIT','PACK_B','RACK_C']:
 z=np.load(Path(__file__).parent / ('scan_ponto_' + name + '.npz'));r=z['ranges'];a=z['angle_min']+np.arange(len(r))*z['angle_increment'];idx=np.flatnonzero(np.isfinite(r)&(r>=.12)&(r<=7))[::5];x=.12+r[idx]*np.cos(a[idx]);y=r[idx]*np.sin(a[idx]);wx,wy,wt=float(z['world_x']),float(z['world_y']),float(z['world_yaw']);theta=-.145;cx,sy=math.cos(theta),math.sin(theta);mx=1.584+cx*wx-sy*wy;my=2.464+sy*wx+cx*wy;mt=theta+wt
 def score(p):
  x0,y0,t=p;cc,ss=np.cos(t),np.sin(t);px=x0+cc*x-ss*y;py=y0+ss*x+cc*y;v=map_coordinates(dist,[h-1-(py+8.82)/.05,(px+5.92)/.05],order=1,mode='constant',cval=1.5);return float(np.mean(np.minimum(v,.8)))
 opts=[]
 for dx,dy,da in [(0,0,0),(.2,0,0),(-.2,0,0),(0,.2,0),(0,-.2,0),(0,0,.12),(0,0,-.12)]:
  o=minimize(score,[mx+dx,my+dy,mt+da],method='Nelder-Mead',options={'maxiter':250});opts.append(o)
 o=min(opts,key=lambda p:p.fun);m1,m2,ma=o.x;ta=math.atan2(math.sin(ma-wt),math.cos(ma-wt));cc,ss=math.cos(ta),math.sin(ta);tx=m1-(cc*wx-ss*wy);ty=m2-(ss*wx+cc*wy);v={'station':name,'world':[wx,wy,wt],'scan_pose_map':[m1,m2,ma],'T_map_world':[tx,ty,ta],'distancia_media_truncada_m':o.fun,'rays':len(idx)};results.append(v);print(name,'map←world',*[round(k,3) for k in (tx,ty,ta)],'residuo',round(o.fun,3))
open('/tmp/calibracao_scan_98.json','w').write(json.dumps(results,indent=2))
