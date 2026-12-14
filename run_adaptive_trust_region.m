%RUN_ADAPTIVE_TRUST_REGION Solve powered landing with adaptive trust updates.
% Edit the vehicle, boundary-condition, and optimization blocks below.
clc; clear; close all;

projectFolder = fileparts(mfilename('fullpath'));
addpath(fullfile(projectFolder, 'dynamics'));
addpath(fullfile(projectFolder, 'optimization'));
addpath(fullfile(projectFolder, 'plotting'));
addpath(fullfile(projectFolder, 'checks'));

% Initial Conditions and Successive Convexification Settings
% Rocket and Body Constraints
DU = 9.81; % Distance scale (m); gravity is set independently in problem.N_g
MU = 10000; % Mass scale (kg)
TU = 1; % Time scale (s)
Isp_s = 282;
wetMass_kg = 30000;
dryMass_kg = 22000;
maxThrust_N = 800000; % 800 KN
minThrottle = 0.40; % 0.40 => 320 kN

problem.N_g = [-9.81; 0; 0] /(DU/TU^2); % Body gravity vector
problem.alpha_mdot = 1/(Isp_s*9.81) *(DU/TU); % 1/(Isp*g0)
problem.m_wet = wetMass_kg /MU;
problem.m_dry = dryMass_kg /MU;
problem.T_max = maxThrust_N /(MU*DU/TU^2);
problem.T_min = minThrottle*problem.T_max;

problem.delta_max = deg2rad(7);
problem.theta_max = deg2rad(90);
problem.gamma_gs = deg2rad(20);
problem.omega_max = deg2rad(90)/TU;
problem.J_B = diag([100000, 4000000, 4000000]/(MU*DU^2));
problem.r_T = [-14;0;0] /DU;

% Boundary Conditions
problem.N_r_0 = [200;150;150] /DU;
problem.N_v_0 = [-50;40;10]  /(DU/TU); % Example initial velocity; edit the state vectors for the scenario.

problem.N_r_f = -problem.r_T; % Fixed
problem.N_v_f = [0;0;0] /(DU/TU); % Fixed
problem.q_BN_0 = [1; 0; 0; 0];
problem.q_BN_f = [1; 0; 0; 0]; % Fixed
problem.B_omega_0 = [0;deg2rad(10);deg2rad(20)]/TU; % Fixed
problem.B_omega_f = [0;0;0]/TU; % Fixed

problem.tof_guess = 30; % Initial flight-time estimate (in scaled time units)

problem.X0 = [problem.m_wet; problem.N_r_0; problem.N_v_0; problem.q_BN_0; problem.B_omega_0];
problem.Xf = [problem.m_dry; problem.N_r_f; problem.N_v_f; problem.q_BN_f; problem.B_omega_f];

% Optimization Settings
optimization.max_iter = 30;
optimization.nodes = 50;
optimization.weights_nu = 1e3;
optimization.nu_tol = 1e-10;
optimization.predicted_cost_change_precision = 1e-1;
optimization.rho0 = 0.04;
optimization.rho1 = 0.25;
optimization.rho2 = 0.75;
optimization.alpha = 1.5;
optimization.beta = 1.5;

optimization.trustMode = "scalar"; % Switch to "scalar" or "componentwise".

% Radius used when trustMode is "scalar".
optimization.scalarTrustRadius = 50;

% Radii used when trustMode is "componentwise".
Trust_radius_mass = 4000/MU;
Trust_radius_pos = [20; 10; 10]/DU;
Trust_radius_vel = [10; 5; 5]/(DU/TU);
Trust_radius_quaternions = [0.7; 0.7; 0.1; 0.1];
Trust_radius_omega = [deg2rad(0.1); deg2rad(1); deg2rad(1)]/TU;
optimization.Trust_radius_states = [Trust_radius_mass; Trust_radius_pos; Trust_radius_vel; Trust_radius_quaternions; Trust_radius_omega];
optimization.Trust_radius_control = [500000; 50000; 50000]/(MU*DU/TU^2);
optimization.Trust_radius = [optimization.Trust_radius_states; optimization.Trust_radius_control];
optimization.Trust_radius_tof = 10;
optimization.Trust_radius_min = 1e-6;



% Run Successive Convexification Loop
[X_final, U_final, tof_final, X_hat_end, A_bar, B_bar, C_bar, Sigma_bar, z_bar] = ...
    runSCvx_AdaptiveTrust(problem, optimization);

% Nonlinear propagation checks
NLCheck = checkNonlinear(full(X_final), full(U_final), tof_final, problem, DU, MU, TU);
rocket = struct('X_final',X_final,'U_final',U_final,'tof_final',tof_final,'problem',problem,'DU',DU,'MU',MU,'TU',TU);


%% Figures and animation
% Convert sparse matrix to full matrices
X_plot = full(X_final);
U_plot = full(U_final);
N = size(X_plot, 2);
time = linspace(0, tof_final, N);

up = DU*X_plot(2,:); % Up-East-North are (2,3,4)
east = DU*X_plot(3,:);
north = DU*X_plot(4,:);
thrust = MU*DU*vecnorm(U_plot, 2, 1);
rate = rad2deg(vecnorm(X_plot(12:14,:), 2, 1));
tilt = zeros(1,N);
bodyUp = zeros(2,N);
thrustEU = zeros(2,N);
bodyNorth = zeros(1,N);
thrustNorth = zeros(1,N);

for k = 1:N
    q = X_plot(8:11,k);
    q = q/norm(q);
    NB = Quaternians2DCM(q)';
    bodyAxis = NB*[1;0;0];
    thrustAxis = NB*U_plot(:,k);
    bodyUp(:,k) = bodyAxis(1:2);  % [Up; East]
    thrustEU(:,k) = -thrustAxis(1:2); % [Up; East] % Negative to show ignition direction (anti-Thrust)

    bodyNorth(k) = bodyAxis(3);
    thrustNorth(k) = -thrustAxis(3); % Anti-thrust
    tilt(k) = rad2deg(acos(max(-1,min(1,bodyAxis(1)))));
end

figure
hold on; grid on; axis equal;
layout = tiledlayout(1,2,'TileSpacing','compact','Padding','compact');

nexttile(layout,1); % Left: East–Up
hold on; grid on; axis equal;
% Glide-slope cone construction
coneHalfWidth = 1.0*max(abs(east));
coneHeight = coneHalfWidth*tan(problem.gamma_gs);
cone = patch([-coneHalfWidth, 0, coneHalfWidth], ...
                   [coneHeight, 0, coneHeight], [1, 0.78, 0.53], ...
                   'FaceAlpha',0.25,'EdgeColor',[0.95, 0.55, 0.20], ...
                   'LineWidth',1.2);

plot(east,up,'.','Color',[0 0.55 0],'MarkerSize',15);
bodyLength = 0.08*max([max(east)-min(east),max(up)-min(up)]);

for k = 1:2:N % Every 2nd node gets plotted
    plot(east(k)+bodyLength*[0 bodyUp(2,k)], ...
         up(k)+bodyLength*[0 bodyUp(1,k)],'b-','LineWidth',1);

    plot(east(k)+bodyLength*[0 thrustEU(2,k)/problem.T_max], ...
         up(k)+bodyLength*[0 thrustEU(1,k)/problem.T_max], ...
         'r-','LineWidth',1.5);
end

bodyLegend = plot(nan,nan,'b-','LineWidth',3);
thrustLegend = plot(nan,nan,'r-','LineWidth',3);
rocketLegend = plot(nan,nan,'go','MarkerFaceColor','g','MarkerSize',8);
xlabel('East position (m)'); ylabel('Up position (m)');

title('East–Up trajectory and attitude');
legend([rocketLegend,bodyLegend,thrustLegend,cone], {'Rocket position','Body +Up axis', ...
    'Anti-Thrust vector', 'Glide-slope boundary'}, ...
       'Location','best');
allEast = [east, east+bodyLength*bodyUp(2,:), ...
           east+bodyLength*thrustEU(2,:)/problem.T_max, ...
           -coneHalfWidth, coneHalfWidth];
allUp = [up, up+bodyLength*bodyUp(1,:), ...
         up+bodyLength*thrustEU(1,:)/problem.T_max, 0, coneHeight];
padding = 0.05*max([max(allEast)-min(allEast), max(allUp)-min(allUp)]);
xlim([min(allEast)-padding, max(allEast)+padding]);
ylim([min(allUp)-padding, max(allUp)+padding]);
axis manual;


nexttile(layout,2); % Right: North–Up
hold on; grid on; axis equal;
coneNU = patch([-coneHalfWidth, 0, coneHalfWidth], ...
    [coneHeight, 0, coneHeight], [1, 0.78, 0.53], ...
    'FaceAlpha',0.25,'EdgeColor',[0.95, 0.55, 0.20], ...
    'LineWidth',1.2);

rocketLegendNU = plot(north,up,'.','Color',[0 0.55 0],'MarkerSize',15);

for k = 1:2:N
    plot(north(k)+bodyLength*[0 bodyNorth(k)], ...
        up(k)+bodyLength*[0 bodyUp(1,k)],'b-','LineWidth',1);

    plot(north(k)+bodyLength*[0 thrustNorth(k)/problem.T_max], ...
        up(k)+bodyLength*[0 thrustEU(1,k)/problem.T_max], ...
        'r-','LineWidth',1.5);
end

bodyLegendNU = plot(nan,nan,'b-','LineWidth',3);
thrustLegendNU = plot(nan,nan,'r-','LineWidth',3);

xlabel('North position (m)');
ylabel('Up position (m)');
title('North–Up trajectory and attitude');
legend([rocketLegendNU,bodyLegendNU,thrustLegendNU,coneNU], ...
    {'Rocket position','Body +Up axis','Anti-Thrust vector', ...
    'Glide-slope boundary'},'Location','best');

allNorth = [north, north+bodyLength*bodyNorth, ...
    north+bodyLength*thrustNorth/problem.T_max, ...
    -coneHalfWidth, coneHalfWidth];
xlim([min(allNorth)-padding, max(allNorth)+padding]);
ylim([min(allUp)-padding, max(allUp)+padding]);
axis manual;


% Rocket tilt angle history
figure;
clf; hold on; grid on;
plot(time,tilt,'b-','LineWidth',1.5);
yline(rad2deg(problem.theta_max),'r-','Upper bound','LineWidth',1.5);
xlabel('Time (s)'); ylabel('Tilt (deg)'); title('Tilt angle');

% Thrust magnitude history
figure;
clf; hold on; grid on;
plot(time,thrust,'b-','LineWidth',1.5);
yline(MU*DU*problem.T_min,'r-','Lower bound','LineWidth',1.5);
yline(MU*DU*problem.T_max,'r-','Upper bound','LineWidth',1.5);
xlabel('Time (s)'); ylabel('Thrust magnitude (N)'); title('Thrust magnitude');

% Angular velocity magnitude history
figure;
clf; hold on; grid on;
plot(time,rate,'b-','LineWidth',1.5);
yline(rad2deg(problem.omega_max),'r-','Upper bound','LineWidth',1.5);
xlabel('Time (s)'); ylabel('Angular-rate magnitude (deg/s)');
title('Body angular rate');

% Inertial velocity history
figure;
clf; hold on; grid on;
plot(time,DU*X_plot(5:7,:)' ,'LineWidth',1.5);
xlabel('Time (s)'); ylabel('Velocity (m/s)'); title('Inertial velocity');
legend('Up','East','North','Location','best');

% Mass history
figure;
clf; grid on;
plot(time,MU*X_plot(1,:),'b-','LineWidth',1.5);
xlabel('Time (s)'); ylabel('Mass (kg)'); title('Vehicle mass');

% 3D animation: plot axes are [East; North; Up], state axes are [Up; East; North].
P = [0 1 0; 0 0 1; 1 0 0];
north = DU*X_plot(4,:);
groundMargin = 110;
coneRadius = 1.1*max(abs([east,north]));
coneHeight3D = coneRadius*tan(problem.gamma_gs);
groundEast = [min(min(east),-coneRadius)-groundMargin, ...
              max(max(east),coneRadius)+groundMargin];
groundNorth = [min(min(north),-coneRadius)-groundMargin, ...
               max(max(north),coneRadius)+groundMargin];
groundX = [groundEast; groundEast];
groundY = [groundNorth(1), groundNorth(1); groundNorth(2), groundNorth(2)];
groundZ = zeros(2);
animationFigure = figure;
layout = tiledlayout(animationFigure,1,2,'TileSpacing','compact','Padding','compact');
axOverview = nexttile(layout,1);
hold(axOverview,'on'); grid(axOverview,'on'); axis(axOverview,'equal');
surf(axOverview,groundX,groundY,groundZ,'FaceColor',[0.6 0.6 0.6], ...
    'FaceAlpha',0.3,'EdgeColor','none');
coneAngle = linspace(0,2*pi,65);
surf(axOverview,[zeros(1,65); coneRadius*cos(coneAngle)], ...
    [zeros(1,65); coneRadius*sin(coneAngle)], ...
    [zeros(1,65); coneHeight3D*ones(1,65)], ...
    'FaceColor',[1 0.88 0.48],'FaceAlpha',0.10, ...
    'EdgeColor','none');
plot3(axOverview,east,north,up,'-','Color',[0 0.55 0],'LineWidth',2);
plot3(axOverview,east,north,up,'.','Color',[0 0.55 0],'MarkerSize',10);
directionLength = 0.035*max([max(east)-min(east), ...
    max(north)-min(north), max(up)-min(up)]);
for j = 1:2:N
    qDirection = X_plot(8:11,j);
    qDirection = qDirection/norm(qDirection);
    bodyToWorld = P*Quaternians2DCM(qDirection)';
    startPoint = [east(j); north(j); up(j)];
    bodyEnd = startPoint + directionLength*bodyToWorld*[1;0;0];
    exhaustEnd = startPoint - directionLength*bodyToWorld*U_plot(:,j)/problem.T_max;
    plot3(axOverview,[startPoint(1),bodyEnd(1)], ...
        [startPoint(2),bodyEnd(2)],[startPoint(3),bodyEnd(3)], ...
        'b-','LineWidth',1.8);
    plot3(axOverview,[startPoint(1),exhaustEnd(1)], ...
        [startPoint(2),exhaustEnd(2)],[startPoint(3),exhaustEnd(3)], ...
        'r-','LineWidth',1.8);
end
positionMarker = plot3(axOverview,nan,nan,nan,'go', ...
    'MarkerFaceColor','g','MarkerSize',8);
xlabel(axOverview,'East (m)'); ylabel(axOverview,'North (m)');
zlabel(axOverview,'Up (m)'); title(axOverview,'Full descent');
view(axOverview,35,20);
overviewPadding = 0.08*max([max(east)-min(east),max(north)-min(north),max(up)-min(up)]);
xlim(axOverview,[min(min(east),-coneRadius)-overviewPadding, ...
                 max(max(east),coneRadius)+overviewPadding]);
ylim(axOverview,[min(min(north),-coneRadius)-overviewPadding, ...
                 max(max(north),coneRadius)+overviewPadding]);
zlim(axOverview,[min(0,min(up))-overviewPadding, ...
                 max(max(up),coneHeight3D)+overviewPadding]);
axis(axOverview,'manual');

axClose = nexttile(layout,2);
hold(axClose,'on'); grid(axClose,'on'); axis(axClose,'equal');
surf(axClose,groundX,groundY,groundZ,'FaceColor',[0.6 0.6 0.6], ...
    'FaceAlpha',0.3,'EdgeColor','none');
plot3(axClose,east,north,up,'-','Color',[0 0.55 0],'LineWidth',2);
[rocketTransform, plume, plumeShape] = rocket3dModel(axClose);
xlabel(axClose,'East (m)'); ylabel(axClose,'North (m)');
zlabel(axClose,'Up (m)'); view(axClose,35,20);
% Match the drawn nozzle offset to the physical thrust-point offset.
displayScale = DU*abs(problem.r_T(1))/abs(plumeShape.nozzle(1));
closeWindow = groundMargin; % Fixed view width in metres, centered on the rocket.

drawnow; % Let tiledlayout place the attitude view before adding its gauge.
closePosition = axClose.Position;
axThrottle = axes('Parent',animationFigure,'Units','normalized', ...
    'Position',[closePosition(1)+0.79*closePosition(3), ...
                closePosition(2)+0.59*closePosition(4), ...
                0.18*closePosition(3), 0.34*closePosition(4)], ...
    'Color','none');
hold(axThrottle,'on');
patch(axThrottle,[0.55 0.78 0.78 0.55],[0 0 100 100], ...
    [0.08 0.12 0.22],'EdgeColor',[0.12 0.20 0.35],'LineWidth',0.8);
throttleBar = patch(axThrottle,[0.55 0.78 0.78 0.55],[0 0 0 0], ...
    [0 0 0.5],'EdgeColor','none');
minThrottle = 100*problem.T_min/problem.T_max;
plot(axThrottle,[0.51 0.82],[minThrottle minThrottle],'-', ...
    'Color',[0.12 0.20 0.35],'LineWidth',1);
for tick = 0:10:100
    if mod(tick,20) == 0
        plot(axThrottle,[0.49 0.55],[tick tick],'-', ...
            'Color',[0.18 0.26 0.40],'LineWidth',0.9);
        text(axThrottle,0.47,tick,sprintf('%d%%',tick), ...
            'HorizontalAlignment','right','VerticalAlignment','middle', ...
            'FontSize',8,'FontWeight','bold','Color',[0.10 0.16 0.27]);
    else
        plot(axThrottle,[0.52 0.55],[tick tick],'-', ...
            'Color',[0.18 0.26 0.40],'LineWidth',0.6);
    end
end
throttleValue = text(axThrottle,0.66,110,'0%','HorizontalAlignment','center', ...
    'FontSize',8,'FontWeight','bold','Color',[0.10 0.16 0.27]);
xlim(axThrottle,[0.25 0.9]); ylim(axThrottle,[-5 115]);
axis(axThrottle,'off');
throttleColors = jet(256);

for k = 1:N
    q = X_plot(8:11,k);
    q = q/norm(q);
    transform = eye(4);
    transform(1:3,1:3) = displayScale*P*Quaternians2DCM(q)';
    position = P*(DU*X_plot(2:4,k));
    transform(1:3,4) = position;
    rocketTransform.Matrix = transform;
    set(positionMarker,'XData',position(1),'YData',position(2),'ZData',position(3));
    xlim(axClose,position(1)+[-closeWindow closeWindow]);
    ylim(axClose,position(2)+[-closeWindow closeWindow]);
    zlim(axClose,position(3)+[-closeWindow closeWindow]);
    thrustMagnitude = norm(U_plot(:,k));
    throttleFraction = max(0,min(1,thrustMagnitude/problem.T_max));
    colorIndex = 1 + round(255*throttleFraction);
    throttleColor = throttleColors(colorIndex,:);
    set(throttleBar,'YData',[0 0 100*throttleFraction 100*throttleFraction], ...
        'FaceColor',throttleColor);
    set(throttleValue,'String',sprintf('%.0f%%',100*throttleFraction));
    set(plume,'FaceColor',throttleColor);
    if thrustMagnitude > 0
        plumeDirection = -U_plot(:,k)/thrustMagnitude;
        side1 = cross(plumeDirection,[0;0;1]);
        if norm(side1) < 1e-10
            side1 = cross(plumeDirection,[0;1;0]);
        end
        side1 = side1/norm(side1);
        side2 = cross(plumeDirection,side1);
        rim = plumeShape.nozzle + plumeShape.radius*( ...
            side1*cos(plumeShape.angle) + side2*sin(plumeShape.angle));
        tip = plumeShape.nozzle + ...
            plumeShape.maxLength*(thrustMagnitude/problem.T_max)*plumeDirection;
        set(plume,'XData',[rim(1,:); repmat(tip(1),1,numel(plumeShape.angle))], ...
                  'YData',[rim(2,:); repmat(tip(2),1,numel(plumeShape.angle))], ...
                  'ZData',[rim(3,:); repmat(tip(3),1,numel(plumeShape.angle))]);
        set(plume,'Visible','on');
    else
        set(plume,'Visible','off');
    end
    title(axClose,sprintf('Rocket attitude, t = %.2f s',time(k)));
    drawnow;
    pause(0.30);
end
