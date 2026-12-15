// Scilab 2027.0.0. Figures from the recorded simulation. Run from a writable checkout.
// Scilab 2027.0.0. Export figures from existing Gazebo and Xcos recordings.
base = get_absolute_file_path("semester-plots.sce");

function f = plain_figure(id)
    f = scf(id);
    clf(f);
    f.visible = "off";
    f.background = color("white");
    f.axes_size = [1320, 630];
endfunction

function a = finish_axes(xtext, ytext, bounds)
    a = gca();
    a.axes_visible = ["on", "on", "off"];
    a.font_size = 4;
    a.margins = [0.115, 0.05, 0.072, 0.14];
    a.x_label.text = xtext;
    a.x_label.font_size = 5;
    a.y_label.text = ytext;
    a.y_label.font_size = 5;
    a.box = "off";
    a.auto_scale = "off";
    a.data_bounds = bounds;
    a.sub_ticks = [0, 0, 0];
    muted_grid = addcolor([0.85,0.87,0.89]);
    a.grid = [muted_grid,muted_grid];
endfunction

function t = tick_values(locations, labels)
    t = tlist(["ticks", "locations", "labels"], locations, labels);
endfunction

function draw_line(xs, ys, ink, thickness, style)
    xpoly(xs, ys);
    e = gce();
    e.foreground = ink;
    e.thickness = thickness;
    e.line_style = style;
endfunction

function direction_tip(x, y, angle, length_px, ink)
    // The head uses the same coordinate scale as the trajectory.
    alpha = angle;
    width = length_px * 0.47;
    rear = [x,y] - length_px*[cos(alpha),sin(alpha)];
    normal = [-sin(alpha),cos(alpha)] * width;
    xfpoly([x,rear(1)+normal(1),rear(1)-normal(1)], ...
           [y,rear(2)+normal(2),rear(2)-normal(2)]);
    p = gce();
    p.background = ink;
    p.foreground = ink;
endfunction

function put_label(x, y, value, ink, size)
    xstring(x, y, value);
    p = gce();
    p.font_size = size;
    p.font_foreground = ink;
endfunction

function values = reads(name, trailing_header)
    select name
    case "odom" then source = "../data/final-circle/evaluation.csv";
    case "markers" then source = "../data/final-marker-circle/evaluation.csv";
    case "fault-speed" then
        raw = csvRead(base+"../data/final-drop/control.csv", ",", ".", "string", [], [], [], 1);
        values = [strtod(raw(:,1)),strtod(raw(:,8))];
        return;
    else
        source = "../data/series-"+name+"-2/evaluation.csv";
    end
    values = csvRead(base+source, ",", ".", "double", [], [], [], trailing_header);
endfunction

function path = planned(name)
    t = linspace(0,1,241)';
    a = 2*%pi*t;
    select name
      case "line" then path = [1.38*t,0*t];
      case "circle" then path = [0.46*sin(a),0.46*(1-cos(a))];
      case "rectangle" then path = [0,0;1,0;1,0.55;0,0.55;0,0];
      case "s_curve" then path = [1.38*t,0.15*sin(a).^3];
      case "eight" then path = [0.60*sin(a),0.27*sin(2*a)];
    end
endfunction

f = plain_figure(1);
f.axes_size=[1300,570];
navy=addcolor([0.15,0.29,0.39]);
brown=addcolor([0.60,0.31,0.19]);
slate=addcolor([0.38,0.41,0.44]);
for j=1:2
    subplot(1,2,j);
    a=finish_axes("x, м","y, м",[-0.64,-0.18;0.64,1.15]);
    a.font_size=3;
    a.margins=[0.18,0.085,0.16,0.2];
    a.isoview="on";
    a.x_ticks=tick_values([-0.5,0,0.5],["-0,5","0","0,5"]);
    a.y_ticks=tick_values([0,0.4,0.8],["0","0,4","0,8"]);
    input_names=["odom","markers"];
    labels=["Колёсная одометрия","Камерная локализация"];
    a.title.text=labels(j);
    a.title.font_size=5;
    d=reads(input_names(j),1);
    ref=planned("circle");
    draw_line(ref(:,1)',ref(:,2)',slate,1.5,2);
    draw_line(d(:,2)',d(:,3)',navy,3,1);
    plot(0,0,"ko");
    plot(d($,2),d($,3),"r+");
end
xs2png(f.figure_id,base+"localization-comparison.png");

f=plain_figure(2);
f.axes_size=[1500,660];
navy=addcolor([0.15,0.29,0.39]);
slate=addcolor([0.38,0.41,0.44]);
route_names=["line","circle","rectangle","s_curve","eight"];
route_titles=["Прямая","Окружность","Прямоугольник","S-кривая","Восьмёрка"];
limits=[-0.07,-0.20,1.46,0.20;-0.56,-0.08,0.57,1.00;-0.11,-0.13,1.13,0.67;-0.09,-0.25,1.46,0.26;-0.73,-0.32,0.73,0.32];
for j=1:5
    subplot(2,3,j);
    a=finish_axes("x, м","y, м",[limits(j,1:2);limits(j,3:4)]);
    a.font_size=2;
    a.margins=[0.2,0.10,0.23,0.22];
    a.isoview="on";
    a.title.text=route_titles(j);
    a.title.font_size=4;
    data=reads(route_names(j),1);
    ref=planned(route_names(j));
    draw_line(ref(:,1)',ref(:,2)',slate,1.7,2);
    draw_line(data(:,2)',data(:,3)',navy,2.7,1);
end
subplot(2,3,6);
a=gca();
a.axes_visible=["off","off","off"];
a.auto_scale="off";
a.data_bounds=[0,0;1,1];
draw_line([0.09,0.32],[0.61,0.61],slate,1.9,2);
draw_line([0.09,0.32],[0.37,0.37],navy,2.7,1);
put_label(0.38,0.58,"Заданный путь",slate,3.2);
put_label(0.38,0.34,"Координаты Gazebo",navy,3.2);
xs2png(f.figure_id,base+"five-routes.png");

f=plain_figure(3);
f.axes_size=[1300,615];
navy=addcolor([0.15,0.29,0.39]);
brown=addcolor([0.60,0.31,0.19]);
slate=addcolor([0.38,0.41,0.44]);
a=finish_axes("Время симуляции, с","Команда скорости, м/с",[2.55,0;4.62,0.178]);
a.x_ticks=tick_values([2.6,3,3.5,4,4.5],["2,6","3","3,5","4","4,5"]);
a.y_ticks=tick_values([0,0.05,0.10,0.15],["0","0,05","0,10","0,15"]);
d=reads("fault-speed",0);
recent=find(d(:,1)>=2.55 & d(:,1)<=3);
end_point=d($,1);
draw_line(d(recent,1)',d(recent,2)',navy,3,1);
draw_line([3,end_point],[d(recent($),2),d(recent($),2)],slate,2.5,2);
draw_line([end_point,end_point,4.62],[d(recent($),2),0,0],brown,3,1);
draw_line([3,3],[0,d(recent($),2)],slate,1.7,2);
put_label(2.7,0.15,"Последний кадр",navy,3.7);
put_label(4.04,0.067,"FAULT",brown,4);
put_label(3.15,0.102,"1,01 с без нового кадра",slate,3.5);
xs2png(f.figure_id,base+"camera-fault.png");
exit;
