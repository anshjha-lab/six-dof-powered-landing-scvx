function check = checkNonlinear(X, U, tof, problem, DU, MU, TU)
    nodes = size(X,2);
    samplesPerInterval = 25; % Per arc discretization points
    nodeTime = linspace(0,tof,nodes);
    sampleCount = (nodes-1)*samplesPerInterval + 1;
    time = zeros(1,sampleCount);
    states = zeros(14,sampleCount);
    controls = zeros(3,sampleCount);
    odeOptions = odeset('RelTol',1e-13,'AbsTol',1e-13);
    x = X(:,1);

    % Start the integrator at each node and propagate its state forward.
    for k = 1:nodes-1
        intervalTime = linspace(nodeTime(k),nodeTime(k+1),samplesPerInterval+1);
        dt = nodeTime(k+1)-nodeTime(k);
        du = U(:,k+1)-U(:,k);
        thrustAt = @(t) U(:,k) + du*((t-nodeTime(k))/dt);
        [~, path] = ode45(@(t,y) landingDynamics(y,thrustAt(t),problem),intervalTime,x,odeOptions);
        x = path(end,:).';
        indices = (k-1)*samplesPerInterval + (1:samplesPerInterval+1);
        time(indices) = intervalTime;
        states(:,indices) = path.';
        controls(:,indices) = thrustAt(intervalTime);
    end

    nodeStates = states(:,1:samplesPerInterval:end);
    dX = nodeStates-X;
    quantity = ["Mass (kg)"; "Position (m)"; "Velocity (m/s)"; ...
        "Attitude (deg)"; "Angular rate (deg/s)"];
    maxNodeError = [MU*max(abs(dX(1,:))); DU*max(vecnorm(dX(2:4,:))); ...
        (DU/TU)*max(vecnorm(dX(5:7,:))); max(attitudeError(nodeStates(8:11,:),X(8:11,:))); ...
        rad2deg(max(vecnorm(dX(12:14,:))))/TU];
    terminalError = [NaN; DU*norm(x(2:4)-problem.Xf(2:4)); ...
        (DU/TU)*norm(x(5:7)-problem.Xf(5:7)); attitudeError(x(8:11),problem.Xf(8:11)); ...
        rad2deg(norm(x(12:14)-problem.Xf(12:14)))/TU];
    check.errors = table(quantity,maxNodeError,terminalError);
    check.terminalPositionError = DU*(x(2:4)-problem.Xf(2:4));
    check.terminalVelocityError = (DU/TU)*(x(5:7)-problem.Xf(5:7));
    check.terminalMassMargin = MU*(x(1)-problem.m_dry);
    check.quaternionNormError = max(abs(vecnorm(states(8:11,:))-1));

    q = states(8:11,:)./vecnorm(states(8:11,:));
    tilt = 2*asin(min(1,vecnorm(q(3:4,:))));
    gimbal = atan2(vecnorm(controls(2:3,:)),controls(1,:));
    % Positive margins are feasible. Include nodes in the sampled path checks.
    sampledMargins = [MU*(states(1,:)-problem.m_dry); ...
        DU*(states(2,:)-tan(problem.gamma_gs)*vecnorm(states(3:4,:))); ...
        rad2deg(tilt); ...
        rad2deg(vecnorm(states(12:14,:)))/TU; ...
        rad2deg(gimbal); ...
        (vecnorm(controls)-problem.T_max)*MU*DU/TU^2];

    minRows = [1, 2];
    allRows = 1:size(sampledMargins,1);
    maxRows = setdiff(allRows, minRows);
    vals = zeros(size(sampledMargins,1),1);
    colIdx = zeros(size(sampledMargins,1),1);
    [vals(minRows), colIdx(minRows)] = min(sampledMargins(minRows,:),[],2);
    [vals(maxRows), colIdx(maxRows)] = max(sampledMargins(maxRows,:),[],2);
    marginTime = reshape(TU*time(colIdx),[],1);

    % Table headings
    constraint = ["Mass above dry mass(kg)"; "Min altitude above Glide-Slope Surface (m)"; "Max Tilt (deg)"; ...
        "Max Angular rate (deg/s)"; "Max Gimbal (deg)"; "Thrust above Max Thrust limit (N)"];

    % Minimize the norm of the linear thrust on each interval analytically.
    u0 = U(:,1:end-1);
    du = diff(U,1,2);
    duSquared = sum(du.^2,1);
    fraction = zeros(1,nodes-1);
    changing = duSquared > 0;
    fraction(changing) = -sum(u0(:,changing).*du(:,changing),1)./duSquared(changing);
    fraction = max(0,min(1,fraction));
    [minThrust, interval] = min(vecnorm(u0+du.*fraction));
    constraint(end+1,1) = "Minimum thrust below limit, between nodes (N)";
    vals(end+1,1) = (minThrust-problem.T_min)*MU*DU/TU^2;
    marginTime(end+1,1) = TU*(nodeTime(interval)+fraction(interval)*diff(nodeTime(interval:interval+1)));

    % Table
    check.margins = table(constraint,vals,marginTime, ...
        'VariableNames',{'Constraint','Values','Time_s'});
    check.minThrustInterval = interval;
    check.nodeStates = nodeStates;
    check.sampleStates = states;
    check.sampleTime_s = TU*time;

    fprintf('\nContinuous nonlinear propagation results\n');
    disp(check.errors);
    fprintf('Touchdown position error [up east north] (m): %+.3e %+.3e %+.3e\n', check.terminalPositionError);
    fprintf('Touchdown velocity error [up east north] (m/s): %+.3e %+.3e %+.3e\n', check.terminalVelocityError);
    fprintf('Touchdown dry mass margin: %.3e kg. Peak quaternion norm error: %.3e\n', ...
        check.terminalMassMargin,check.quaternionNormError);
    fprintf('Path margins (sampled except exact minimum thrust at interval %d)\n',interval);
    disp(check.margins);
end


function degrees = attitudeError(q, reference)
    q = q./vecnorm(q);
    reference = reference./vecnorm(reference);
    flip = sum(q.*reference,1) < 0;
    q(:,flip) = -q(:,flip);
    degrees = rad2deg(4*atan2(vecnorm(q-reference),vecnorm(q+reference)));
end
