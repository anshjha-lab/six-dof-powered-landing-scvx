function generate_landing_animation(rocket, options)
%GENERATE_LANDING_ANIMATION Export a solved landing trajectory as a 1080p MP4.
% generate_landing_animation(rocket, filename="descent.mp4", fps=30, playback_speed=1)
% rocket contains X_final, U_final, tof_final, problem, DU, MU, TU from the run.
arguments
    rocket (1,1) struct
    options.filename (1,1) string = fullfile(fileparts(fileparts(mfilename('fullpath'))),'outputs','landing_animation.mp4')
    options.fps (1,1) double {mustBeFinite,mustBePositive} = 30
    options.playback_speed (1,1) double {mustBeFinite,mustBePositive} = 1
end

X = full(rocket.X_final);
U = full(rocket.U_final);
p = rocket.problem;
N = size(X,2);
duration_s = rocket.tof_final * rocket.TU;
assert(N >= 2 && size(X,1)==14 && isequal(size(U),[3 N]) && duration_s>0, ...
    'Expected a solved 14-by-N state, 3-by-N thrust and positive flight time.');
nodeTime = linspace(0,duration_s,N).';
frameTime = (0:options.playback_speed/options.fps:duration_s).';
if frameTime(end) < duration_s
    frameTime(end+1) = duration_s;
end
% Inertial data use Up-East-North. MATLAB plot coordinates use East-North-Up.
position = X(2:4,:).' * rocket.DU;
velocity = interp1(nodeTime,X(5:7,:).',frameTime) * rocket.DU/rocket.TU;
r = interp1(nodeTime,position,frameTime);
thrust = interp1(nodeTime,U.',frameTime);
omega = interp1(nodeTime,X(12:14,:).',frameTime)/rocket.TU;
q = X(8:11,:);
qNorm = vecnorm(q);
assert(all(qNorm > 0),'Cannot animate a zero quaternion.');
q = q ./ qNorm;
for k = 2:N
    if dot(q(:,k-1),q(:,k)) < 0
        q(:,k) = -q(:,k);
    end
end
% Interpolate along the short quaternion arc and restore unit length.
quat = interp1(nodeTime,q.',frameTime);
quat = quat ./ vecnorm(quat,2,2);

bg = '#0B0F19'; panel = '#131A2A'; border = '#232E47';
ink = '#E4EEF7'; muted = '#A4B4C9'; cyan = '#00E5FF';
amber = '#FFB300'; green = '#00E676'; red = '#FF3D00';
fig = figure('Visible','off','Color',bg,'Units','pixels','Position',[50 50 1440 810], ...
    'MenuBar','none','ToolBar','none','NumberTitle','off','Name','Landing telemetry');
closeFigure = onCleanup(@() close(fig));
set(fig,'PaperUnits','inches','PaperSize',[16 9],'PaperPositionMode','manual','PaperPosition',[0 0 16 9], ...
    'InvertHardcopy','off','DefaultAxesFontName','Arial','DefaultTextFontName','Arial');
main = axes(fig,'Position',[.045 .095 .605 .82]);
map = axes(fig,'Position',[.704 .675 .265 .24]);
for ax = [main map]
    hold(ax,'on'); grid(ax,'on'); view(ax,35,20); daspect(ax,[1 1 1]);
    set(ax,'Color',panel,'XColor',muted,'YColor',muted,'ZColor',muted, ...
        'GridColor',muted,'GridAlpha',.16,'Box','on','FontSize',9);
end
title(main,'Rocket attitude','Color',ink,'FontSize',16);
xlabel(main,'East (m)'); ylabel(main,'North (m)'); zlabel(main,'Up (m)');
title(map,'Full descent','Color',ink,'FontSize',13);
map.XTickLabel = []; map.YTickLabel = []; map.ZTickLabel = [];
plot3(map,position(:,2),position(:,3),position(:,1),'Color',cyan,'LineWidth',1.5);
plot3(map,0,0,0,'s','Color',green,'MarkerSize',6);
halo = scatter3(map,0,0,0,110,'filled','MarkerFaceColor',cyan,'MarkerFaceAlpha',.2);
marker = plot3(map,0,0,0,'o','MarkerSize',5,'MarkerFaceColor',cyan,'Color',ink);
extent = [position(:,[2 3 1]);0 0 0];
padding = max(5,.08*max(max(extent)-min(extent)));
bounds = [min(extent)-padding; max(extent)+padding];
xlim(map,bounds(:,1).'); ylim(map,bounds(:,2).'); zlim(map,bounds(:,3).');

range = max(vecnorm(position(:,2:3),2,2)) + 90;
patch(main,range*[-1 1 1 -1],range*[-1 -1 1 1],[0 0 0 0], ...
    [.19 .24 .30],'FaceAlpha',.55,'EdgeColor','none');
plot3(main,0,0,0,'s','MarkerSize',12,'Color',green);
angle = linspace(0,2*pi,81);
surf(main,[zeros(size(angle)); range*cos(angle)], ...
    [zeros(size(angle)); range*sin(angle)], ...
    [zeros(size(angle)); range*tan(p.gamma_gs)*ones(size(angle))], ...
    'FaceColor',amber,'FaceAlpha',.08,'EdgeColor',amber,'EdgeAlpha',.12);
[body,plume,shape] = rocket3dModel(main);
light(main,'Position',[1 -1 2],'Style','infinite');
trail = gobjects(18,1);
for j = 1:numel(trail)
    trail(j) = plot3(main,nan,nan,nan,'LineWidth',2, ...
        'Color',[.075 .10 .165] + j/numel(trail)*[-.075 .798 .835]);
end

controls = dashboardPanel(fig,[.686 .325 .30 .29],panel,border);
telemetry = dashboardPanel(fig,[.686 .035 .30 .258],panel,border);
label(controls,.045,.88,'Controls and kinematics',ink,13);
label(telemetry,.045,.86,'Inertial telemetry',ink,13);
label(controls,.045,.74,'Throttle',muted,11);
rectangle(controls,'Position',[.055 .14 .070 .48],'FaceColor',bg,'EdgeColor',border);
bar = patch(controls,[.055 .125 .125 .055],[.14 .14 .14 .14], ...
    [1 0.702 0],'EdgeColor','none');
for f = [p.T_min/p.T_max 1]
    y = .14+.48*f;
    plot(controls,[.049 .135],[y y],'Color',ink);
    label(controls,.145,y,sprintf('%.0f%%',100*f),muted,10);
end
throttleText = number(controls,.045,.045);
angleLimit = rad2deg([p.theta_max p.delta_max p.omega_max/rocket.TU]);
names = {'Tilt','Gimbal','Angular rate'};
angleText = gobjects(3,1);
for j=1:3
    y = .69-(j-1)*.19;
    label(controls,.36,y,names{j},muted,12);
    angleText(j) = number(controls,.67,y);
end
status = label(controls,.36,.10,'',green,12);
met = number(telemetry,.045,.65);
header = number(telemetry,.045,.46);
header.String = sprintf('%10s%9s %9s %9s','','Up','East','North');
header.Color = muted;
posText = number(telemetry,.045,.29);
velText = number(telemetry,.045,.12);

outputFolder = fileparts(options.filename);
if strlength(outputFolder) == 0
    outputFolder = ".";
end
if ~isfolder(outputFolder)
    mkdir(outputFolder);
end
temporaryFile = string(tempname(outputFolder)) + ".mp4";
writer = VideoWriter(char(temporaryFile),'MPEG-4');
writer.FrameRate = options.fps; writer.Quality = 85;
open(writer);
closeVideo = onCleanup(@() close(writer));
for i = 1:numel(frameTime)
    t = frameTime(i);
    center = r(i,[2 3 1]);
    NB = Quaternians2DCM(quat(i,:).').';
    body.Matrix = [NB([2 3 1],:) center.'; 0 0 0 1];
    xlim(main,center(1)+[-45 45]); ylim(main,center(2)+[-45 45]);
    zlim(main,center(3)+[-45 45]);
    set([halo marker],'XData',center(1),'YData',center(2),'ZData',center(3));
    tail = interp1(nodeTime,position,max(0,linspace(t-3,t,numel(trail)+1)).');
    for j=1:numel(trail)
        set(trail(j),'XData',tail(j:j+1,2),'YData',tail(j:j+1,3),'ZData',tail(j:j+1,1));
    end

    u = thrust(i,:).'; mag = norm(u); throttle = mag/p.T_max;
    fill = min(1,max(0,throttle));
    if mag > 0
        exhaust = -u/mag;
        % The gimbal cone is about body +x, so body +z spans the nozzle rim.
        side = cross(exhaust,[0;0;1]); side = side/norm(side);
        rim = shape.nozzle + shape.radius*(side*cos(shape.angle) + cross(exhaust,side)*sin(shape.angle));
        tip = repmat(shape.nozzle + shape.maxLength*fill*exhaust,1,numel(shape.angle));
        set(plume,'XData',[rim(1,:);tip(1,:)],'YData',[rim(2,:);tip(2,:)], ...
            'ZData',[rim(3,:);tip(3,:)],'FaceColor',[1 .35+.35*fill .04], ...
            'FaceAlpha',.35+.55*fill,'Visible','on');
    else
        plume.Visible = 'off';
    end
    tilt = acosd(max(-1,min(1,NB(1,1))));
    gimbal = atan2d(norm(u(2:3)),u(1));
    values = [tilt gimbal rad2deg(norm(omega(i,:)))];
    units = ["deg","deg","deg/s"];
    for j=1:3
        angleText(j).String = sprintf('%6.2f %s',values(j),units(j));
    end
    bar.YData = [.14 .14 .14+.48*fill .14+.48*fill];
    throttleText.String = sprintf('%5.1f%%',100*throttle);
    % Positive fractions give remaining headroom; zero is the limit.
    minFrac = p.T_min/p.T_max;
    slack = min([(angleLimit-values)./max(angleLimit,eps), ...
        (throttle-minFrac)/max(1-minFrac,eps), (1-throttle)/max(1-minFrac,eps)]);
    % Treat small numerical deviations in physical units as near the limit.
    angleTolerance = [0.01 0.01 rad2deg(1e-3)];
    thrustTolerance = 0.01/100;
    exceeded = any(values > angleLimit + angleTolerance) || ...
        throttle < minFrac - thrustTolerance || throttle > 1 + thrustTolerance;
    if exceeded
        status.String = 'Limit exceeded'; status.Color = red;
    elseif slack <= .10
        status.String = 'Near limit'; status.Color = amber;
    else
        status.String = 'Nominal'; status.Color = green;
    end
    met.String = sprintf('MET  %8.2f s',t);
    posText.String = sprintf('r (m)     %9.2f %9.2f %9.2f',r(i,:));
    velText.String = sprintf('v (m/s)   %9.2f %9.2f %9.2f',velocity(i,:));
    rgb = print(fig,'-RGBImage','-r120');
    assert(isequal(size(rgb),[1080 1920 3]),'Unexpected video frame dimensions.');
    writeVideo(writer,rgb);
end
for j=1:round(1.5*options.fps)
    writeVideo(writer,rgb);
end
clear closeVideo
[success, message] = movefile(temporaryFile,options.filename,'f');
if ~success
    error('Could not replace "%s": %s\nThe completed video is saved at "%s". Close any video player using the destination and retry the move.', ...
        options.filename,message,temporaryFile);
end
end

function ax = dashboardPanel(fig,rect,color,edge)
ax = axes(fig,'Position',rect,'Color',color,'XLim',[0 1],'YLim',[0 1], ...
    'XTick',[],'YTick',[],'Box','on','XColor',edge,'YColor',edge);
hold(ax,'on');
end

function h = label(ax,x,y,str,color,fontSize)
h = text(ax,x,y,str,'Color',color,'FontSize',fontSize,'Interpreter','none');
end

function h = number(ax,x,y)
h = label(ax,x,y,'','#E4EEF7',12);
h.FontName = 'Consolas';
end
