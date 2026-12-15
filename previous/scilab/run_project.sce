// In Scilab: exec('/absolute/path/to/scilab/run_project.sce', -1)
here=get_absolute_file_path("run_project.sce");
exec(here+"robot_core.sci",-1);
p=robot_parameters();cases=robot_scenarios();
out=here+"../results/";
summary=["scenario,arrived,collision,min_clearance_m,time_s,infeasible_steps"];
for i=1:length(cases)
    c=cases(i);mprintf("Running %s ...\n",c.name);
    [data,m]=run_scenario(c,"ca",p);
    csvWrite(data,out+"scilab_"+c.name+".csv",",",".","%.12g");
    summary($+1)=msprintf("%s,%d,%d,%.10g,%.10g,%d",m.name,bool2s(m.arrived),bool2s(m.collision),m.min_clearance,m.time,m.infeasible);
    mprintf("  arrived=%d collision=%d clearance=%.4f time=%.2f infeasible=%d\n",bool2s(m.arrived),bool2s(m.collision),m.min_clearance,m.time,m.infeasible);
end
mputl(summary,out+"scilab_summary.csv");
mprintf("DONE: results saved to %s\n",out);
