import sys,types,math
sys.stdout.reconfigure(encoding="utf-8"); sys.dont_write_bytecode=True
sys.modules["libcamera"]=types.SimpleNamespace(Transform=None); sys.modules["picamera2"]=types.SimpleNamespace(Picamera2=None)
sys.path[:0]=["tools/pi","tools","."]
import cube_view as v, auto_grab as g
from manipulator import config; from manipulator.arm import Arm; from manipulator.maestro import Maestro
cfg=config.load("auto_grab")
TILT,ERR=35.5,0
def run(name,cb=1620,cr=311.,cz=148.,cube=20.,sign=1,hold_us=1150,hand=True,dead=None,gone=False,verbose=False,pause=None,blink=False,drop=None):
    arm=Arm.from_config(Maestro("X"),config.load("arm_sg90"),dry_run=True); arm.sync_from_hardware()
    p=g.Pilot(cfg,arm); adv=v.Advice(); T,A=math.radians(TILT),0
    q=[]; now=100.; s=None; st=-9; last=""; held=None; hist=[]; tw=None; J=arm.joints; opened=None
    while now<100+240:
        n=round(now*100)
        if n%4==0 and not(dead and now>100+dead):
            r,z=arm.tool_point(); b=J["base"].target_us
            if held is None and abs(z-cz)<14 and cr-r<1: cr=r+1
            inj=-2<cr-r<6 and abs(z+10-cz)<8 and abs((cb-b)*0.00105*cr)<6
            if held is None and inj and J["grip"].target_us<=hold_us: held=(cr-r,cz-z)
            if held and J["grip"].target_us>hold_us+60: opened=(p.text,now); held=None; gone=True
            if held: cr,cz,cb=r+held[0],z+held[1],b
            ang=(cb-b)*0.00105*sign; X=cr*math.sin(ang); D=max(.1,cr*math.cos(ang)-r)+5; dn=z-cz+13+ERR
            Z=max(3.,D*math.cos(T)+dn*math.sin(T)); w=1284*18/Z; cx=648+1284*X/Z
            yy=lambda X_,d_:486+1284*(d_*math.cos(T)-X_*math.sin(T))/max(3.,X_*math.cos(T)+d_*math.sin(T))
            x0,x1=max(0,cx-w/2),min(1296,cx+w/2); y0,y1=max(0,yy(D,dn)),min(972,yy(D,dn+18)); c=None
            if not gone and math.cos(ang)>0.2 and x1-x0>50 and y1-y0>20:
                cut=", ".join(k for k,f in(("слева",x0<=3),("сверху",y0<=3),("справа",x1>=1293),("снизу",y1>=969)) if f)
                c=dict(cut=cut,x=int(x0),y=int(y0),w=int(x1-x0),h=int(y1-y0),cx=int((x0+x1)/2))
            if held: c=dict(cut="снизу",x=190,y=532,w=886,h=440,cx=633)
            lit=120 if held or c and c["w"]>250 and c["y"]<650 else 14
            if held and drop and p.text.startswith(drop): held=None; cz-=40; opened=("выпал",now); drop=None
            if held and blink and (n//4)%5: c=None
            ra,li,fo,t=adv.update(c)
            if p.text.startswith("не подносите") and tw is None: tw=now
            near=hand and tw and (4<now-tw<5 or now-tw>8)
            if p.text.startswith("проверяю") and hold_us==100 and n%20==0: print("   пусто:",round(now-100,2),c,lit,round(z))
            q.append((now,dict(found=c is not None,cmd=t,ratio=ra,lift=li,lux=lit,thumb=[[150 if near and x>5 else 80 for x in range(16)] for _ in range(12)],**(dict(dx=c["cx"]-648,w=c["w"],cut=c["cut"],box=[c["x"],c["y"],c["w"],c["h"]]) if c else {}))))
        while q and q[0][0]<=now-0.1: st,s=q.pop(0); st+=0.05
        cmd={} if (pause and pause<now-100<pause+3) or not s else p.update(now,0.01,s,st)
        if p.text.split(",")[0]!=last: last=p.text.split(",")[0]; hist.append(f"{now-100:.0f}с {last}")
        if not cmd: arm.stop()
        arm.step(cmd,0.01); now+=0.01
        if p.phase in("done","fault"): break
    r,z=arm.tool_point()
    print(f"[{name}] {p.phase}: {p.text!r} t={now-100:.0f}с base={J['base'].target_us:.0f} z={z:.0f} (2/3={p.top_z*2/3:.0f}) grip={J['grip'].target_us:.0f} ждал с {tw and tw-100:.0f} открыл {opened and round(opened[1]-100,1)}" if tw else f"[{name}] {p.phase}: {p.text!r} t={now-100:.0f}с grip={J['grip'].target_us:.0f}")
    if verbose: print("   "," → ".join(hist))
    return
run("кубик справа",verbose=True); run("кубик слева",cb=900); run("прямо",cb=1520,cr=290.)
run("пауза 3 с",pause=12); run("нет кубика",gone=True); run("знак базы неверен",sign=-1); run("камера умерла",dead=8); run("не сжать",hold_us=100,verbose=True); run("без руки",hand=False)

run("в губках мигает",blink=True,verbose=True); run("выпал в пути",drop="везу",verbose=True); run("выпал на подъёме",drop="проверяю",verbose=True)

run("за упором на 5 мм",cb=2624,cr=290.,verbose=True); run("за упором на 15 мм",cb=2660,cr=290.,verbose=True)
