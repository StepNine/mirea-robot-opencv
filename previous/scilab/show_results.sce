// Opens native Scilab plots from numerical results.
here=get_absolute_file_path("show_results.sce");
exec(here+"robot_core.sci",-1);p=robot_parameters();cases=robot_scenarios();
scf(1);clf();
for i=1:4
 c=cases(i);d=csvRead(here+"../results/scilab_"+c.name+".csv");
 subplot(2,2,i);plot(d(:,2),d(:,3),"b-");
 for j=1:size(c.obs,1)
  t=d(:,1);xy=ones(size(t,1),1)*c.obs(j,1:2)+t*c.obs(j,3:4)+(t.^2)*c.obs(j,5:6)/2;
  plot(xy(:,1),xy(:,2),"r--");
 end
 plot(c.goal(1),c.goal(2),"g+");xgrid();
 xtitle(c.name,"x, m","y, m");a=gca();a.isoview="on";
end
scf(2);clf();d=csvRead(here+"../results/scilab_head_on.csv");
subplot(2,2,1);plot(d(:,1),d(:,5));xgrid();xtitle("Linear speed","t, s","v, m/s");
subplot(2,2,2);plot(d(:,1),d(:,6));xgrid();xtitle("Angular speed","t, s","omega, rad/s");
subplot(2,2,3);plot(d(:,1),d(:,7:8));xgrid();xtitle("Drive forces","t, s","F, N");
subplot(2,2,4);plot(d(:,1),d(:,11));plot(d(:,1),ones(d(:,1))*p.safe,"r--");xgrid();xtitle("Body clearance","t, s","gap, m");
