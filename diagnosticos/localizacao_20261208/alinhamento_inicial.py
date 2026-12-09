import numpy as np,math
from scipy.ndimage import distance_transform_edt
from PIL import Image
from scipy.optimize import minimize
im=np.asarray(Image.open('mapas/mapeamento_20261208_135821/mapa.pgm'));h,w=im.shape
occ=im<60;free=im>240;dist=np.minimum(distance_transform_edt(~occ)*.05,1.5)
s=np.load('/tmp/scan_home_localizacao.npz');r=s['ranges'];a=s['angle_min']+np.arange(len(r))*s['angle_increment'];valid=np.isfinite(r)&(r>=.12)&(r<=7.0); idx=np.flatnonzero(valid)[::5]; px=.12+r[idx]*np.cos(a[idx]);py=r[idx]*np.sin(a[idx]);print('rays',len(idx))
ys,xs=np.where(free[::4,::4]);ys=ys*4;xs=xs*4;stride=np.arange(0,len(xs),1);xs=xs[stride];ys=ys[stride]; candidates=[]
for ang in np.linspace(-math.pi,math.pi,36,endpoint=False):
 c,sn=np.cos(ang),np.sin(ang);dx=(c*px-sn*py)/.05;dy=-(sn*px+c*py)/.05; score=np.zeros(len(xs))
 for xx,yy in zip(dx,dy):
  x=np.rint(xs+xx).astype(int);y=np.rint(ys+yy).astype(int);valid=(x>=0)&(x<w)&(y>=0)&(y<h);sample=np.full(len(xs),1.5);sample[valid]=dist[y[valid],x[valid]];score+=sample
 inds=np.argpartition(score,min(30,len(score)-1))[:30]
 for i in inds:candidates.append((score[i]/len(px),xs[i],ys[i],ang))
candidates.sort();chosen=[]
for score,x,y,angle in candidates:
 if all(math.hypot(x-X,y-Y)>20 or abs(math.atan2(math.sin(angle-A),math.cos(angle-A)))>.6 for _,X,Y,A in chosen):
  chosen.append((score,x,y,angle))
 if len(chosen)>=8:break
for score,x,y,angle in chosen:print('score=',round(score,3),'map=',round(-5.92+x*.05,3),round(-8.82+(h-1-y)*.05,3),'yaw=',round(angle,3))
from scipy.ndimage import map_coordinates
best=chosen[0];_,x,y,ang=best

def objective(p):
 x,y,theta=p;c,s=np.cos(theta),np.sin(theta);xx=x+(c*px-s*py)/.05;yy=y-(s*px+c*py)/.05
 return np.mean(map_coordinates(dist,[yy,xx],order=1,mode='constant',cval=1.5))
o=minimize(objective,[x,y,ang],method='Nelder-Mead',options={'maxiter':500,'xatol':1e-4});x,y,angle=o.x
print('REFINED',round(-5.92+x*.05,4),round(-8.82+(h-1-y)*.05,4),round(angle,5),'mean_dist_m',round(o.fun,4))
