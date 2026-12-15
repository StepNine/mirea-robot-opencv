//State = [x y theta v omega F_left F_right].
function p = robot_parameters()
    p=struct("m",12,"J",0.65,"track",0.36,"radius",0.28,"wheel",0.075,...
      "bv",1.2,"bw",0.12,"tau",0.08,"fmax",8,"vmax",1.2,...
      "amax",0.6,"bmax",0.8,"alphamax",2,"wmax",1.3,...
      "safe",0.15,"dt",0.1,"horizon",3,"max_time",32);
endfunction

function y=clip(x,lo,hi)
    y=min(max(x,lo),hi);
endfunction

function cases=robot_scenarios()
    z=[0 0 0 0 0 0 0];g=[8 0];
    cases=list(...
      struct("name","head_on","s",z,"goal",g,"obs",[6 0 -0.45 0 0 0 0.28]),...
      struct("name","cross_accel","s",z,"goal",g,"obs",[3.4 -1.5 0 0.12 0 0.12 0.28]),...
      struct("name","static","s",z,"goal",g,"obs",[3.5 0 0 0 0 0 0.28]),...
      struct("name","multiple","s",z,"goal",g,"obs",[3.1 -2.5 0 0.38 0 0.03 0.28;5 1.2 -0.2 0 0 0 0.28]),...
      struct("name","empty","s",z,"goal",g,"obs",zeros(0,7)),...
      struct("name","unavoidable","s",[0 0 0 1.2 0 0.72 0.72],"goal",g,"obs",[0.59 0 0 0 0 0 0.28]));
endfunction

function xy=obstacle_position(obs,t)
    if size(obs,1)==0 then xy=zeros(0,2);return;end
    xy=obs(:,1:2)+obs(:,3:4)*t+obs(:,5:6)*(0.5*t*t);
endfunction

function xy=obstacle_forecast(obs,t,dt,mode)
    if size(obs,1)==0 then xy=zeros(0,2);return;end
    xy=obstacle_position(obs,t)+(obs(:,3:4)+obs(:,5:6)*t)*dt;
    if mode=="ca" then xy=xy+obs(:,5:6)*(0.5*dt*dt);end
endfunction

function ds=plant_rhs(s,vt,wt,p)
    v=s(:,4);w=s(:,5);fl=s(:,6);fr=s(:,7);
    a=clip(2*(vt-v),-p.bmax,p.amax);
    al=clip(3*(wt-w),-p.alphamax,p.alphamax);
    total=p.m*a+p.bv*v;
    diff=2*(p.J*al+p.bw*w)/p.track;
    lc=clip((total-diff)/2,-p.fmax,p.fmax);
    rc=clip((total+diff)/2,-p.fmax,p.fmax);
    ds=[v.*cos(s(:,3)),v.*sin(s(:,3)),w,...
      (fl+fr-p.bv*v)/p.m,...
      ((fr-fl)*p.track/2-p.bw*w)/p.J,...
      (lc-fl)/p.tau,(rc-fr)/p.tau];
endfunction

function s=plant_step(s,vt,wt,dt,p)
    n=ceil(dt/0.025);h=dt/n;
    for j=1:n
      k1=plant_rhs(s,vt,wt,p);
      k2=plant_rhs(s+h*k1/2,vt,wt,p);
      k3=plant_rhs(s+h*k2/2,vt,wt,p);
      k4=plant_rhs(s+h*k3,vt,wt,p);
      s=s+h*(k1+2*k2+2*k3+k4)/6;
    end
endfunction

function d=swept_distance(r0,r1)
    dr=r1-r0;
    q=clip(-sum(r0.*dr,"c")./max(sum(dr.*dr,"c"),1d-20),0,1);
    d=sqrt(sum((r0+[q q].*dr).^2,"c"));
endfunction

function [vt,wt,bad]=choose_control(s,goal,obs,t,mode,p)
    delta=goal-s(1:2);distance=norm(delta);
    err=atan(sin(atan(delta(2),delta(1))-s(3)),cos(atan(delta(2),delta(1))-s(3)));
    desired_w=clip(2*err,-p.wmax,p.wmax);
    target_v=min(p.vmax,sqrt(2*0.65*distance));
    vs=[];ws=[];
    for vref=[0 0.45 0.85 target_v]
      vs=[vs;ones(11,1)*vref];ws=[ws;linspace(-p.wmax,p.wmax,11)'];
    end
    vs=[vs;target_v;min(0.45,distance/3);0];ws=[ws;desired_w;desired_w;0];
    n=size(vs,1);states=ones(n,1)*s;
    valid=ones(n,1)==1;mingap=ones(n,1)*100;cost=zeros(n,1);
    prev=obstacle_forecast(obs,t,0,mode);
    for k=1:30
      old=states;states=plant_step(states,vs,ws,0.1,p);
      xy=obstacle_forecast(obs,t,k*0.1,mode);
      for j=1:size(obs,1)
        d=swept_distance(old(:,1:2)-ones(n,1)*prev(j,:),states(:,1:2)-ones(n,1)*xy(j,:));
        gap=d-p.radius-obs(j,7);
        valid=valid & (gap>=p.safe+0.02);mingap=min(mingap,gap);
      end
      cost=cost+0.012*states(:,5).^2+0.004*(vs-states(:,4)).^2;
      prev=xy;
    end
    cost=cost+3*sqrt(sum((states(:,1:2)-ones(n,1)*goal).^2,"c"))+0.08*ws.^2+0.02./max(mingap,0.005);
    if or(valid) then
      cost(find(~valid))=%inf;[unused,idx]=min(cost);
      vt=vs(idx);wt=ws(idx);bad=%f;
    else
      vt=0;wt=0;bad=%t;
    end
endfunction

function g=clearance(s,obs,t,p)
    g=100;
    xy=obstacle_position(obs,t);
    for j=1:size(obs,1)
      g=min(g,norm(s(1:2)-xy(j,:))-p.radius-obs(j,7));
    end
endfunction

function [log,meta]=run_scenario(c,mode,p)
    s=c.s;log=[];mingap=100;infeasible=0;collision=%f;arrived=%f;
    for k=0:round(p.max_time/p.dt)
      t=k*p.dt;gap=clearance(s,c.obs,t,p);mingap=min(mingap,gap);
      collision=collision | gap<=0;
      if norm(s(1:2)-c.goal)<0.18 & abs(s(4))<0.15 then
        arrived=%t;log=[log;t s 0 0 gap 0];break;
      end
      [vt,wt,bad]=choose_control(s,c.goal,c.obs,t,mode,p);
      infeasible=infeasible+bool2s(bad);
      log=[log;t s vt wt gap bool2s(bad)];
      if collision | k==round(p.max_time/p.dt) then break;end
      for j=1:10
        s=plant_step(s,vt,wt,0.01,p);
        g=clearance(s,c.obs,t+j*0.01,p);mingap=min(mingap,g);
        if g<=0 then
          collision=%t;log=[log;t+j*0.01 s vt wt g bool2s(bad)];break;
        end
      end
      if collision then break;end
    end
    meta=struct("name",c.name,"arrived",arrived,"collision",collision,...
      "min_clearance",mingap,"time",log($,1),"infeasible",infeasible);
endfunction
