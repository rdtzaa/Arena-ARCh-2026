import sys, os, numpy as np, cv2
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_arena as B
ply, props_dir, out_dir, scratch = sys.argv[1:5]
z = np.load(os.path.join(out_dir,'models/arch_arena/meshes/heightgrid_10cm.npy'))
# hillshade
dzdy, dzdx = np.gradient(z, B.RES)
n = np.stack([-dzdx,-dzdy,np.ones_like(z)],-1); n/=np.linalg.norm(n,axis=-1,keepdims=True)
L = np.array([-0.5,0.5,0.7]); L/=np.linalg.norm(L)
hs = np.clip(n@L,0,1); h = np.clip((z+0.4)/1.6,0,1)
img = (np.stack([hs*(0.5+0.5*h)]*3,-1)*255).astype(np.uint8)
img = cv2.flip(img,0)
cv2.imwrite(os.path.join(scratch,'hillshade.png'), img)
# prop overlays
cloud = B.load_ply(ply); props = B.load_props(props_dir)
import re
w = open(os.path.join(out_dir,'worlds/arch_arena.world')).read()
tiles=[]
for name,prop in props.items():
    m = re.search(r'<name>%s</name>.*?<pose>([^<]+)</pose>'%name, w, re.S)
    x,y,zz,_,_,yaw = map(float,m.group(1).split())
    S=6.0; res=0.025; N=int(S/res)
    t=np.zeros((N,N,3),np.uint8)
    p=cloud[(abs(cloud[:,0]-x)<S/2)&(abs(cloud[:,1]-y)<S/2)]
    g=np.median(p[:,2]); p=p[p[:,2]>g+0.12]
    def put(xy,col):
        c=((xy[:,0]-x+S/2)/res).astype(int); r=((S/2-(xy[:,1]-y))/res).astype(int)
        k=(c>=0)&(c<N)&(r>=0)&(r<N); t[r[k],c[k]]=col
    sp=prop['pts']; sp=sp[(sp[:,2]>0.12)&(sp[:,2]<2.9)]
    put(B.rot(sp[:,:2],yaw)+[x,y],(0,0,255))
    put(p[:,:2],(0,255,0))
    cv2.putText(t,name,(4,16),0,0.5,(255,255,255),1); tiles.append(t)
cv2.imwrite(os.path.join(scratch,'props_overlay.png'), np.hstack(tiles))
