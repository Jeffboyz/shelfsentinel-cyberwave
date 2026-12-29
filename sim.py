#!/usr/bin/env python3
"""ShelfSentinel: uncertainty-aware warehouse AGV digital twin.

Original, dependency-free simulation: differential-drive kinematics with
acceleration limits and wheel slip, noisy odometry + beacon ranging fused by
a Kalman filter, A* planning on an inflated occupancy grid, pure-pursuit
tracking, a predictive braking safety shield, dynamic human/forklift
obstacles, replanning, payload/battery model and replayable JSON logs.
No hardware and no external service are required. An optional Cyberwave
adapter (cyberwave_adapter.py) mirrors pose to a Cyberwave twin when the
user supplies their own API key; it is never required to run this sim.
"""
from __future__ import annotations
import argparse, heapq, json, math, random, statistics
from dataclasses import dataclass, field, asdict

W, H = 30, 20  # metres / grid cells
SHELVES = [(5,4,4,2),(5,10,4,2),(5,16,4,2),(13,4,4,2),(13,10,4,2),(13,16,4,2),
           (21,4,4,2),(21,10,4,2),(21,16,4,2)]
PICKS = [(11.5,5.0),(19.5,11.0),(11.5,17.0)]
DOCK = (1.8,1.8)
BEACONS = [(0.5,0.5),(29.5,0.5),(0.5,19.5),(29.5,19.5),(15,0.5),(15,19.5)]

def blocked(x,y,inflate=0.8):
    if x<0.6 or y<0.6 or x>W-0.6 or y>H-0.6: return True
    return any(sx-inflate<=x<=sx+sw+inflate and sy-inflate<=y<=sy+sh+inflate
               for sx,sy,sw,sh in SHELVES)

def astar(start,goal,extra=()):
    """A* on 0.5 m grid; extra = dynamic obstacle discs (x,y,r)."""
    step=0.5
    def node(p): return (round(p[0]/step),round(p[1]/step))
    s,g=node(start),node(goal)
    def free(n):
        x,y=n[0]*step,n[1]*step
        if blocked(x,y): return False
        return all((x-ex)**2+(y-ey)**2>(er+0.55)**2 for ex,ey,er in extra)
    if not free(g):  # nudge goal to nearest free cell
        cand=[(g[0]+dx,g[1]+dy) for dx in range(-4,5) for dy in range(-4,5) if free((g[0]+dx,g[1]+dy))]
        if not cand: return []
        g=min(cand,key=lambda n:(n[0]-g[0])**2+(n[1]-g[1])**2)
    openh=[(0,s)]; came={s:None}; cost={s:0.0}
    while openh:
        _,n=heapq.heappop(openh)
        if n==g: break
        for dx,dy in [(1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)]:
            m=(n[0]+dx,n[1]+dy)
            if not free(m): continue
            c=cost[n]+step*math.hypot(dx,dy)
            if m not in cost or c<cost[m]:
                cost[m]=c; came[m]=n
                h=step*math.hypot(m[0]-g[0],m[1]-g[1])
                heapq.heappush(openh,(c+h,m))
    if g not in came: return []
    path=[]; n=g
    while n: path.append((n[0]*step,n[1]*step)); n=came[n]
    return list(reversed(path))

def wrap(a):
    while a>math.pi: a-=2*math.pi
    while a<-math.pi: a+=2*math.pi
    return a

@dataclass
class Human:
    x:float; y:float; wp:list; i:int=0; speed:float=0.9; r:float=0.35; kind:str="human"; vx:float=0.0; vy:float=0.0
    def step(self,dt):
        tx,ty=self.wp[self.i]; dx,dy=tx-self.x,ty-self.y; d=math.hypot(dx,dy)
        if d<0.2: self.i=(self.i+1)%len(self.wp); self.vx=self.vy=0.0; return
        self.vx,self.vy=dx/d*self.speed,dy/d*self.speed
        self.x+=self.vx*dt; self.y+=self.vy*dt

@dataclass
class Result:
    seed:int; shield:bool; success:bool; picks:int; time_s:float; distance_m:float
    collisions:int; near_misses:int; replans:int; shield_stops:int
    loc_rmse_m:float; min_clearance_m:float; energy_wh:float; battery_pct:float
    path_efficiency:float; frames:list=field(default_factory=list,repr=False)

def run(seed=7,shield=True,record=False,max_t=240.0,chaos=1.0):
    rng=random.Random(seed)
    x,y,th=DOCK[0],DOCK[1],0.4; v=om=0.0
    # Kalman estimate (x,y,theta) + diagonal covariance
    ex,ey,eth=x,y,th; P=[0.01,0.01,0.01]
    humans=[Human(11,2,[(11,2),(11,18),(19,18),(19,2)],speed=0.85*chaos),
            Human(19,18,[(19,18),(19,2),(11,2),(11,18)],speed=1.05*chaos,kind="forklift"),
            Human(2,14,[(2,14),(27,14),(27,8),(2,8)],speed=0.7*chaos)]
    for h in humans:  # seed-dependent phase so scenarios are genuinely varied
        for _ in range(rng.randrange(0,300)): h.step(0.1)
    goals=PICKS+[DOCK]; gi=0; picks=0; payload=0.0; battery=100.0
    path=astar((x,y),goals[0]); pi=0
    planned=sum(math.hypot(b[0]-a[0],b[1]-a[1]) for a,b in zip(path,path[1:]))
    dt=0.1; t=0.0; dist=0.0; coll=near=replans=stops=0; errs=[]; minclr=9.9
    blocked_for=0.0; was_stopped=False; frames=[]; last_near=-9; last_coll=-9; best_goal=9e9; stall=0.0
    while t<max_t and gi<len(goals):
        goal=goals[gi]
        if math.hypot(x-goal[0],y-goal[1])<0.65:
            if gi<3: picks+=1; payload+=8.0
            gi+=1
            if gi>=len(goals): break
            path=astar((x,y),goals[gi]); pi=0
            planned+=sum(math.hypot(b[0]-a[0],b[1]-a[1]) for a,b in zip(path,path[1:]))
            continue
        # --- sensing: noisy odometry prediction + beacon range updates ---
        slip=1.0-(0.25 if rng.random()<0.01 else 0.0)  # occasional wheel-slip event
        v_true=v*slip
        x+=v_true*math.cos(th)*dt; y+=v_true*math.sin(th)*dt; th=wrap(th+om*dt)
        dist+=abs(v_true)*dt
        ex+=(v+rng.gauss(0,0.03))*math.cos(eth)*dt
        ey+=(v+rng.gauss(0,0.03))*math.sin(eth)*dt
        eth=wrap(eth+(om+rng.gauss(0,0.02))*dt)
        P=[p+0.0008 for p in P]
        if int(t*10)%5==0:  # beacon fix at 2 Hz, with dropouts
            for bx,by in BEACONS:
                if rng.random()<0.15: continue
                true_r=math.hypot(x-bx,y-by); meas=true_r+rng.gauss(0,0.08)
                pred=math.hypot(ex-bx,ey-by)
                if pred<1e-6: continue
                # scalar Kalman update along range direction
                gx,gy=(ex-bx)/pred,(ey-by)/pred
                S=gx*gx*P[0]+gy*gy*P[1]+0.08**2
                kx,ky=P[0]*gx/S,P[1]*gy/S; innov=meas-pred
                ex+=kx*innov; ey+=ky*innov
                P[0]*=(1-kx*gx); P[1]*=(1-ky*gy)
        errs.append(math.hypot(ex-x,ey-y))
        # --- dynamic obstacles + clearance (people yield, forklift does not) ---
        for h in humans:
            d_h=math.hypot(h.x-x,h.y-y)
            # pedestrians step aside; forklift safety scanner brakes for the AGV
            if (h.kind=="human" and d_h<1.35) or (h.kind=="forklift" and d_h<2.1):
                h.vx=h.vy=0.0; continue  # pedestrian pauses for the AGV, as in a real aisle
            h.step(dt)
        clr=min(math.hypot(x-h.x,y-h.y)-h.r-0.35 for h in humans)
        shelf_clr=min(max(sx-x,0,x-(sx+sw))**2+max(sy-y,0,y-(sy+sh))**2 for sx,sy,sw,sh in SHELVES)**0.5-0.35
        clr=min(clr,shelf_clr); minclr=min(minclr,clr)
        if clr<0 and t-last_coll>2: coll+=1; last_coll=t
        if 0<=clr<0.45 and t-last_near>2: near+=1; last_near=t
        # --- pure pursuit on estimated pose ---
        if path:  # advance to nearest point in a forward window (no circling a missed waypoint)
            window=range(pi,min(len(path),pi+25))
            pi=min(window,key=lambda i:math.hypot(path[i][0]-ex,path[i][1]-ey))
            look=path[-1]; acc=0.0
            for j in range(pi,len(path)-1):
                acc+=math.hypot(path[j+1][0]-path[j][0],path[j+1][1]-path[j][1])
                if acc>=0.85: look=path[j+1]; break
        else: look=goal
        alpha=wrap(math.atan2(look[1]-ey,look[0]-ex)-eth)
        vmax=1.15/(1+payload/60)
        v_des=vmax*max(0.15,math.cos(alpha)) if abs(alpha)<1.2 else 0.0
        om_des=max(-1.4,min(1.4,2.2*alpha))
        # --- predictive safety shield: braking-distance envelope ahead ---
        shield_hit=False
        if shield:
            brake=v*v/(2*1.6)+0.55  # stopping distance + margin
            rvx,rvy=v*math.cos(th),v*math.sin(th)
            for h in humans:
                dx,dy=h.x-x,h.y-y
                ahead=dx*math.cos(th)+dy*math.sin(th)
                side=abs(-dx*math.sin(th)+dy*math.cos(th))
                # closest point of approach over next 2.5 s (relative motion)
                wx,wy=h.vx-rvx,h.vy-rvy; ww=wx*wx+wy*wy
                tc=max(0.0,min(2.5,-(dx*wx+dy*wy)/ww)) if ww>1e-6 else 0.0
                cpa=math.hypot(dx+wx*tc,dy+wy*tc)
                if (ahead>-0.3 and cpa<0.9 and (ahead<brake+h.r+0.8 or tc<1.2)) or (0<ahead<1.7 and side<0.85):
                    v_des=0.0; shield_hit=True
            if shelf_clr<0.18: v_des=min(v_des,0.25)
        if shield_hit and v>0.05 and not was_stopped: stops+=1
        was_stopped=shield_hit
        # replan around a persistent blocker instead of waiting forever
        if shield_hit and v<0.05:
            blocked_for+=dt
            if blocked_for>2.5:
                extra=[(h.x,h.y,h.r+0.4) for h in humans]
                new=astar((x,y),goal,extra)
                if len(new)>2: path,pi=new,0; replans+=1
                blocked_for=0.0
        else: blocked_for=0.0
        gd=math.hypot(x-goal[0],y-goal[1])
        if gd<best_goal-0.3: best_goal=gd; stall=0.0
        else:
            stall+=dt
            if stall>14 and not shield_hit:
                new=astar((x,y),goal,[(h.x,h.y,h.r+0.4) for h in humans])
                if len(new)>2: path,pi=new,0; replans+=1
                stall=0.0; best_goal=gd
        # --- actuation with accel limits (heavier payload = slower) ---
        amax=1.6/(1+payload/40)
        v+=max(-amax*dt,min(amax*dt,v_des-v))
        om+=max(-3*dt,min(3*dt,om_des-om))
        battery-=dt*(0.012+0.02*abs(v)*(1+payload/30))
        if record and int(t*10)%2==0:
            frames.append({"t":round(t,1),"x":round(x,3),"y":round(y,3),"th":round(th,3),
                "ex":round(ex,3),"ey":round(ey,3),"v":round(v,3),"goal":gi,"picks":picks,
                "battery":round(battery,2),"clearance":round(clr,3),"shield":shield_hit,
                "humans":[[round(h.x,2),round(h.y,2),h.kind] for h in humans],
                "path":[[round(a,2),round(b,2)] for a,b in path[pi:pi+40]]})
        t+=dt
        if battery<=0: break
    success=(gi>=len(goals) and picks==3 and coll==0)
    return Result(seed,shield,success,picks,round(t,1),round(dist,2),coll,near,replans,stops,
        round(statistics.sqrt(statistics.mean(e*e for e in errs)) if errs else 0,4),
        round(minclr,3),round(100-battery,3),round(battery,2),
        round(planned/dist,3) if dist else 0,frames)

def benchmark(n=30):
    out={}
    for shield in (True,False):
        rs=[run(seed=100+i,shield=shield) for i in range(n)]
        out["shield" if shield else "baseline_no_shield"]={
            "episodes":n,"success_rate":round(statistics.mean(r.success for r in rs),3),
            "collisions_total":sum(r.collisions for r in rs),
            "near_misses_total":sum(r.near_misses for r in rs),
            "mean_time_s":round(statistics.mean(r.time_s for r in rs),1),
            "mean_loc_rmse_m":round(statistics.mean(r.loc_rmse_m for r in rs),4),
            "mean_min_clearance_m":round(statistics.mean(r.min_clearance_m for r in rs),3),
            "mean_replans":round(statistics.mean(r.replans for r in rs),2),
            "mean_shield_stops":round(statistics.mean(r.shield_stops for r in rs),2)}
    return out

if __name__=="__main__":
    ap=argparse.ArgumentParser(); ap.add_argument("--seed",type=int,default=7)
    ap.add_argument("--benchmark",type=int,default=0); ap.add_argument("--record",default="")
    a=ap.parse_args()
    if a.benchmark:
        print(json.dumps(benchmark(a.benchmark),indent=2))
    else:
        r=run(seed=a.seed,record=bool(a.record))
        if a.record:
            json.dump({"shelves":SHELVES,"picks":PICKS,"dock":DOCK,"beacons":BEACONS,
                       "result":{k:v for k,v in asdict(r).items() if k!="frames"},
                       "frames":r.frames},open(a.record,"w"))
        print(json.dumps({k:v for k,v in asdict(r).items() if k!="frames"},indent=2))
