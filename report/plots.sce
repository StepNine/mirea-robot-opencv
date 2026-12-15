// Scilab 2027.0.0. Export figures from existing Gazebo and Xcos recordings.
base = get_absolute_file_path("plots.sce");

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

drive = csvRead(base + "../previous/results/xcos_drive.csv");
f = plain_figure(1);
navy = addcolor([0.15,0.29,0.39]);
amber = addcolor([0.55,0.29,0.19]);
slate = addcolor([0.38,0.41,0.44]);
a = finish_axes("Время, с", "Скорость, м/с", [0,0; 8,1.27]);
a.x_ticks = tick_values(0:8, string(0:8));
a.y_ticks = tick_values([0,0.2,0.4,0.6,0.8,1,1.2], ["0","0,2","0,4","0,6","0,8","1","1,2"]);
draw_line([3,3],[0,1.05],slate,1.5,2);
draw_line(drive(:,1)',drive(:,2)',navy,3.5,1);
[peak,i] = max(drive(:,2));
p = drive(i,1);
draw_line([3.91,p+0.06],[1.16,peak+0.012],amber,1.5,1);
direction_tip(p+0.06,peak+0.012,atan((peak+0.012-1.16),p+0.06-3.91),0.074,amber);
put_label(4.0,1.12,"Пик 1,073 м/с",navy,4);
put_label(3.09,0.08,"Снятие усилия",slate,3);
xs2png(f.figure_id, base + "scilab-drive.png");

d = csvRead(base + "../data/release-bypass-1/evaluation.csv", ",", ".", "double", [], [], [], 1);
f = plain_figure(2);
navy = addcolor([0.15,0.29,0.39]);
amber = addcolor([0.55,0.29,0.19]);
box = addcolor([0.92,0.81,0.72]);
slate = addcolor([0.38,0.41,0.44]);
a = finish_axes("Продольная координата, м", "Поперечная координата, м", [-0.09,-0.28; 1.98,0.58]);
a.x_ticks = tick_values([0,0.5,1,1.5,1.9],["0","0,5","1","1,5","1,9"]);
a.y_ticks = tick_values([-0.2,0,0.2,0.4],["-0,2","0","0,2","0,4"]);
a.isoview = "on";
xfrect(0.89,0.11,0.22,0.22);
obstacle = gce();
obstacle.background = box;
obstacle.foreground = amber;
obstacle.thickness = 1.8;
draw_line([0,1.86],[0,0],slate,1.8,2);
draw_line(d(:,2)',d(:,3)',navy,3.7,1);
for x = [0.36,1.20,1.68]
    [delta,k] = min(abs(d(:,2)-x));
    left = max(1,k-7);
    right = min(size(d,1),k+7);
    alpha = atan(d(right,3)-d(left,3),d(right,2)-d(left,2));
    direction_tip(d(k,2),d(k,3),alpha,0.046,navy);
end
for x = [0,1.86]
    xfarc(x-0.013,0.013,0.026,0.026,0,64*360);
    mark = gce();
    mark.background = navy;
    mark.foreground = navy;
end
put_label(-0.035,-0.087,"Старт",navy,3.5);
put_label(1.77,-0.087,"Цель",navy,3.5);
put_label(0.915,-0.178,"Коробка",amber,3.5);
xs2png(f.figure_id, base + "scilab-bypass.png");

gap = csvRead(base + "../previous/results/scilab_cross_accel.csv");
f = plain_figure(3);
navy = addcolor([0.15,0.29,0.39]);
amber = addcolor([0.55,0.29,0.19]);
a = finish_axes("Время, с", "Расчётный зазор, м", [2.0,0.0; 6.5,2.12]);
a.clip_state = "clipgrf";
a.x_ticks = tick_values([2,3,4,5,6],["2","3","4","5","6"]);
a.y_ticks = tick_values([0,0.5,1,1.5,2],["0","0,5","1","1,5","2"]);
draw_line([2,6.5],[0.17,0.17],amber,1.7,2);
focus = find(gap(:,1)>=2 & gap(:,1)<=6.5);
draw_line(gap(focus,1)',gap(focus,11)',navy,3.4,1);
[v,i] = min(gap(:,11));
p = gap(i,1);
draw_line([p, p+0.56],[v,0.57],amber,1.3,1);
put_label(p+0.60,0.52,"Минимум 0,172 м",navy,4);
put_label(4.98,0.03,"Порог допуска 0,17 м",amber,3.5);
xs2png(f.figure_id, base + "scilab-clearance.png");
exit;
