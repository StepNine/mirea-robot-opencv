// Builds an editable native Xcos diagram and executes its physical plant.
here=get_absolute_file_path("build_xcos.sce");
loadXcosLibs();

function b=place(b,xy,sz,label)
 b.graphics.orig=xy;b.graphics.sz=sz;b.graphics.id=label;
 b.graphics.style=b.gui+";displayedLabel="+label;
endfunction
function b=step2(t,force,xy,label)
 b=STEP_FUNCTION("define");
 inner=b.model.rpar;z=inner.objs(1);
 z.model.out=2;z.model.rpar=[0;0;force;force];z.model.firing=t;
 z.graphics.exprs=[string(t);"[0;0]";sci2exp([force;force])];
 inner.objs(1)=z;
 b.model.rpar=inner;b.model.out=2;
 b=place(b,xy,[65 45],label);
endfunction
function b=stateblock(A,B,C,xy,label)
 b=CLSS("define");D=zeros(size(C,1),size(B,2));
 b.model.in=size(B,2);b.model.out=size(C,1);
 b.model.state=zeros(size(A,1),1);
 b.model.rpar=[A(:);B(:);C(:);D(:)];
 b.graphics.exprs=[sci2exp(A);sci2exp(B);sci2exp(C);sci2exp(D);sci2exp(zeros(size(A,1),1))];
 b=place(b,xy,[135 65],label);
endfunction
function d=wire(d,src,sp,dst,dp)
 idx=length(d.objs)+1;
 a=d.objs(src);b=d.objs(dst);
 a.graphics.pout(sp)=idx;b.graphics.pin(dp)=idx;
 xx=[a.graphics.orig(1)+a.graphics.sz(1);b.graphics.orig(1)];
 yy=[a.graphics.orig(2)+a.graphics.sz(2)/2;b.graphics.orig(2)+b.graphics.sz(2)/2];
 d.objs(src)=a;d.objs(dst)=b;
 d.objs(idx)=scicos_link(xx=xx,yy=yy,from=[src sp 0],to=[dst dp 1]);
endfunction

scs_m=scicos_diagram();scs_m.props.title="Robot drive dynamics";
scs_m.props.tf=8;scs_m.props.tol=[1d-8;1d-8;1d-10;0.01;0;1;0.01];
scs_m.objs(1)=step2(1,3.6,[30 200],"Force on at 1 s");
scs_m.objs(2)=step2(3,-3.6,[30 80],"Force off at 3 s");
b=SUMMATION("define");b.model.in=[2;2];b.model.in2=[1;1];b.model.intyp=1;
b.model.out=2;b.model.out2=1;b.model.rpar=[];b.model.ipar=[1;1];
b.graphics.exprs=["1";"[1;1]";"0"];
b.graphics.pin=[0;0];b=place(b,[160 170],[40 40],"Sum");scs_m.objs(3)=b;
scs_m.objs(4)=stateblock(-eye(2,2)/0.08,eye(2,2)/0.08,eye(2,2),[250 155],"Two drives tau 0.08 s");
A=[-0.1 0 0 0;0 -0.12/0.65 0 0;1 0 0 0;0 1 0 0];
B=[1/12 1/12;-0.18/0.65 0.18/0.65;0 0;0 0];
scs_m.objs(5)=stateblock(A,B,eye(4,4),[450 155],"Body v omega x theta");
b=TOWS_c("define");
varname="drive_trace";b.model.ipar=[20000;length(varname);ascii(varname)'];
b.graphics.exprs=["20000";varname;"0"];
b=place(b,[700 200],[95 45],"Save drive_trace");scs_m.objs(6)=b;
// A discrete clock records the state at 100 Hz in batch and interactive modes.
b=SampleCLK("define");
b.model.rpar=[0.01;0];b.graphics.exprs=["0.01";"0"];
b=place(b,[712.5 310],[70 40],"100 Hz");scs_m.objs(7)=b;
scs_m=wire(scs_m,1,1,3,1);scs_m=wire(scs_m,2,1,3,2);
scs_m=wire(scs_m,3,1,4,1);scs_m=wire(scs_m,4,1,5,1);
scs_m=wire(scs_m,5,1,6,1);
idx=length(scs_m.objs)+1;
b=scs_m.objs(6);b.graphics.pein=idx;scs_m.objs(6)=b;
b=scs_m.objs(7);b.graphics.peout=idx;scs_m.objs(7)=b;
scs_m.objs(idx)=scicos_link(xx=[747.5;747.5],yy=[310;245],ct=[5 -1],from=[7 1 0],to=[6 1 1]);
save(here+"drive_model.cos","scs_m");
// Open the saved diagram interactively with load("drive_model.cos"); xcos(scs_m).
Info=scicos_simulate(scs_m,list(),struct(),"nw");
csvWrite([drive_trace.time drive_trace.values],here+"../results/xcos_drive.csv",",",".","%.12g");
mprintf("XCOS_OK: %d samples, maximum v %.6f m/s\n",size(drive_trace.time,1),max(drive_trace.values(:,1)));
