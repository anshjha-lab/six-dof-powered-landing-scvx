function [X_final, U_final, tof_final, X_hat_end, A_bar, B_bar, C_bar, Sigma_bar, z_bar] = ...
                                                runSCvx_AdaptiveTrust(problem, optimization)
%RUNSCVX Full code to run discretized and linearized optimization problem

    if ~isfield(optimization,'trustMode')
        optimization.trustMode = "componentwise";
    end

    optimization.trustMode = string(optimization.trustMode);

    switch optimization.trustMode
        case "componentwise"
            optimization.Trust_radius = optimization.Trust_radius(:);
            fprintf('Componentwise trust: %d x %d radius vector, time radius %.3e\n', ...
                size(optimization.Trust_radius,1), size(optimization.Trust_radius,2), ...
                optimization.Trust_radius_tof);
        case "scalar"
            fprintf('Scalar trust: 1 x 1 radius %.3e\n',optimization.scalarTrustRadius);
    end

    nodes = optimization.nodes;
    K = 0:1:nodes-1;

    % ------ Initialization of problem ---------
    alpha1 = (nodes - K)/(nodes);
    alpha2 = K/(nodes);

    m_k = alpha1*problem.m_wet + alpha2*problem.m_dry;
    N_r_k = alpha1.*problem.N_r_0 + alpha2.*problem.N_r_f;
    N_v_k = alpha1.*problem.N_v_0 + alpha2.*problem.N_v_f;
    q_BN_k = repmat([1; 0;0;0],1, nodes);
    B_omega_k = repmat(zeros(3,1),1,nodes);

    X_ref = [ m_k; N_r_k; N_v_k; q_BN_k; B_omega_k];
    U_ref = -m_k .* problem.N_g;
    sigma_ref = problem.tof_guess;

    % ------ Solve for A_bar to z_bar for iter 0 ---------

    tau = K/(nodes-1);

    X_hat_end = zeros(nodes-1, 14); % Reference nonlinear trajectory
    A_bar = zeros(14,14,nodes-1);
    B_bar = zeros(14,3,nodes-1);
    C_bar = zeros(14,3,nodes-1);
    Sigma_bar = zeros(14,1,nodes-1);
    z_bar = zeros(14,1,nodes-1);

    for k = 1:(nodes-1)
        t_now = tau(k); t_next = tau(k+1);
        U_now = U_ref(:,k); U_next = U_ref(:,k+1);
        STM = eye(14); STM_B = zeros(14,3); STM_C = zeros(14,3); STM_Sigma = zeros(14,1); STM_z = zeros(14,1);
        STM = STM(:); STM_B = STM_B(:); STM_C = STM_C(:); STM_Sigma = STM_Sigma(:); STM_z = STM_z(:);

        y0 = [X_ref(:,k); STM; STM_B; STM_C; STM_Sigma; STM_z];

        [~,history] = ode45(@(t,y) AugmentedDynamics(t,y,sigma_ref, t_now, t_next, U_now, U_next, problem), ...
            [t_now, t_next], y0);
        X_hat_end(k,:) = history(end,1:14);
        A_bar(:,:,k) = reshape(history(end,15:14+14*14),14,14);
        B_bar(:,:,k) = reshape(history(end,14*15+1:14*18),14,3);
        C_bar(:,:,k) = reshape(history(end,14*18+1:14*21),14,3);
        Sigma_bar(:,:,k) = reshape(history(end,14*21+1:14*22),14,1);
        z_bar(:,:,k) = reshape(history(end,14*22+1:14*23),14,1);
    end

    % ------ Successive Convexification Loop  ---------

    converged = false;
    iter = 1;

    while iter <= optimization.max_iter

        % Solve convex Discrete-Time Fixed-Final-Time Problem
        [X_update, U_update, sigma_update, Nu_vec] = ...
            solveSCvx_AdaptiveTrust(problem, X_ref, U_ref, sigma_ref, A_bar, B_bar, C_bar, Sigma_bar, z_bar, optimization);

        referenceDefect = X_ref(:,2:nodes) - X_hat_end.'; % Linear prediction - nonlinear arc end
        referenceCost = sigma_ref + optimization.weights_nu * norm(referenceDefect(:),1);
        fprintf('reference Nonlinear Cost: %.2e\n',referenceCost);
        predictedCost = sigma_update + optimization.weights_nu* norm(Nu_vec,1);
        fprintf('Linearized Cost: %.2e\n',predictedCost);

        % Check of how correct the linearization matches with nonlinear
        % dynamics
        updatedDefect = zeros(14,nodes-1);

        for k = 1:nodes-1
            t0 = tau(k);
            t1 = tau(k+1);
            u0 = U_update(:,k);
            u1 = U_update(:,k+1);

            [~, path] = ode45(@(t,x) sigma_update * landingDynamics(x,u0 + (t-t0)/(t1-t0)*(u1-u0), problem), ...
                [t0,t1], X_update(:,k));

            updatedDefect(:,k) = X_update(:,k+1) - path(end,:).';
        end

        [largestDefect, defectIndex] = max(abs(updatedDefect(:)));
        [defectState, defectInterval] = ind2sub(size(updatedDefect), defectIndex);
        fprintf('weight %.1e, reference defect L1 %.3e, candidate defect L1 %.3e, virtual control L1 %.3e\n', ...
            optimization.weights_nu, norm(referenceDefect(:),1), ...
            norm(updatedDefect(:),1), norm(Nu_vec,1));
        fprintf('largest nonlinear defect: %.3e at state %d, interval %d\n', ...
            largestDefect, defectState, defectInterval);

        trueNonlinearCost = sigma_update + optimization.weights_nu * norm(updatedDefect(:),1);
        fprintf('True Nonlinear Cost of Updates: %.2e\n',trueNonlinearCost);

        predicted_cost_change = referenceCost - predictedCost;
        actual_cost_change = referenceCost - trueNonlinearCost;

        rho = actual_cost_change/predicted_cost_change;

        fprintf('cost reduction: predicted %.3e, actual %.3e\n', predicted_cost_change, actual_cost_change);
        fprintf('Rho value: %.2e\n', rho);

        dX = full(X_update - X_ref);
        dU = full(U_update - U_ref);
        fprintf('dm %.2e  dr %.2e  dv %.2e  dq %.2e  dw %.2e  du %.2e\n', ...
            norm(dX(1,:)), norm(dX(2:4,:),'fro'), norm(dX(5:7,:),'fro'), ...
            norm(dX(8:11,:),'fro'), norm(dX(12:14,:),'fro'), norm(dU,'fro'));

        switch optimization.trustMode
            case "componentwise"
                % Each radius bounds one component at every node.
                componentStep = abs([dX; dU]);
                trustSlack = optimization.Trust_radius - componentStep;
                [minSlack, limitingIndex] = min(trustSlack(:));
                [limitingComponent, limitingNode] = ind2sub(size(trustSlack), limitingIndex);
                fprintf('trust: min slack %.3e at component %d, node %d (used %.3e / radius %.3e)\n', ...
                    minSlack, limitingComponent, limitingNode, ...
                    componentStep(limitingComponent,limitingNode), optimization.Trust_radius(limitingComponent));
                fprintf('time trust: used %.3e / radius %.3e\n', ...
                    abs(sigma_update-sigma_ref), optimization.Trust_radius_tof);

                groupNames = {'mass', 'position', 'velocity', 'quaternion', 'rate', 'control'};
                groupRows = {1, 2:4, 5:7, 8:11, 12:14, 15:17};
                for group = 1:numel(groupRows)
                    rows = groupRows{group};
                    peakFraction = max(componentStep(rows,:) ./ optimization.Trust_radius(rows), [], 'all');
                    fprintf('  %-10s peak radius use %6.1f%%', groupNames{group}, 100*peakFraction);
                    if group < 6
                        fprintf(', defect L1 %.3e\n', sum(abs(updatedDefect(rows,:)), 'all'));
                    else
                        fprintf('\n');
                    end
                end
            case "scalar"
                stateUse = norm(dX,1);
                controlUse = norm(dU,1);
                timeUse = abs(sigma_update-sigma_ref);
                usedRadius = stateUse + controlUse + timeUse;
                fprintf(['scalar trust: X %.3e + U %.3e + time %.3e = %.3e ' ...
                    '/ %.3e, slack %+.3e\n'], stateUse, controlUse, timeUse, ...
                    usedRadius, optimization.scalarTrustRadius, optimization.scalarTrustRadius-usedRadius);
        end

        [peakChange, peakNode] = max(vecnorm(dU,2,1));
        fprintf('iter %d: peak du %.3f at node %d\n', iter, peakChange, peakNode);

        if rho < optimization.rho0
            if optimization.trustMode == "scalar"
                currentRadius = optimization.scalarTrustRadius;
                optimization.scalarTrustRadius = max(optimization.scalarTrustRadius/optimization.alpha, ...
                    optimization.Trust_radius_min);
                if optimization.scalarTrustRadius >= currentRadius
                    error('SCvx:ScalarTrustStall', ...
                        'Scalar trust stalled at iteration %d: rejected at minimum radius %.3e.', ...
                        iter,currentRadius);
                end
                fprintf('iter %2d: rejected, next scalar radius %.3e\n',iter,optimization.scalarTrustRadius);
            else
                optimization.Trust_radius = optimization.Trust_radius/optimization.alpha;
                optimization.Trust_radius_tof = optimization.Trust_radius_tof/optimization.alpha;
            end
            continue;
        else
            % Update X_ref, U_ref, sigma_ref
            X_ref = X_update; U_ref = U_update; sigma_ref = sigma_update;

            % Trust radius decision
            if rho < optimization.rho1
                radiusAction = "shrink";
            elseif rho >= optimization.rho2
                radiusAction = "expand";
            else
                radiusAction = "hold";
            end

            % Trust radius action based on the decision
            if optimization.trustMode == "scalar"
                switch radiusAction
                    case "shrink"
                        optimization.scalarTrustRadius = max(optimization.scalarTrustRadius/optimization.alpha, ...
                            optimization.Trust_radius_min);
                    case "expand"
                        optimization.scalarTrustRadius = optimization.scalarTrustRadius*optimization.beta;
                end
                fprintf('iter %2d: tof %.6f, next scalar radius %.3e (%s), Nu %.3e\n', ...
                    iter, sigma_update, optimization.scalarTrustRadius, radiusAction, norm(Nu_vec,1));

            else
                switch radiusAction
                    case "shrink"
                        optimization.Trust_radius = optimization.Trust_radius/optimization.alpha;
                        optimization.Trust_radius_tof = optimization.Trust_radius_tof/optimization.alpha;

                    case "expand"
                        optimization.Trust_radius = optimization.Trust_radius*optimization.beta;
                        optimization.Trust_radius_tof = optimization.Trust_radius_tof*optimization.beta;
                end

                optimization.Trust_radius = max(optimization.Trust_radius, optimization.Trust_radius_min);
                fprintf('iter %2d: tof %.6f, next radius vector L2 %.3e, Nu %.3e\n', ...
                    iter, sigma_update, norm(optimization.Trust_radius,2), norm(Nu_vec,1));
            end
        end

        % Converged?
        if norm(predicted_cost_change) < optimization.predicted_cost_change_precision && norm(Nu_vec,1) < optimization.nu_tol
            converged = true;
            break

        else % Update Matrices to solve SCvx again
            for k = 1:(nodes-1)
                t_now = tau(k); t_next = tau(k+1);
                U_now = U_ref(:,k); U_next = U_ref(:,k+1);
                STM = eye(14); STM_B = zeros(14,3); STM_C = zeros(14,3); STM_Sigma = zeros(14,1); STM_z = zeros(14,1);
                STM = STM(:); STM_B = STM_B(:); STM_C = STM_C(:); STM_Sigma = STM_Sigma(:); STM_z = STM_z(:);

                y0 = [X_ref(:,k); STM; STM_B; STM_C; STM_Sigma; STM_z];

                [~,history] = ode45(@(t,y) AugmentedDynamics(t,y,sigma_ref, t_now, t_next, U_now, U_next, problem), ...
                    [t_now, t_next], y0);
                X_hat_end(k,:) = history(end,1:14);
                A_bar(:,:,k) = reshape(history(end,15:14+14*14),14,14);
                B_bar(:,:,k) = reshape(history(end,14*15+1:14*18),14,3);
                C_bar(:,:,k) = reshape(history(end,14*18+1:14*21),14,3);
                Sigma_bar(:,:,k) = reshape(history(end,14*21+1:14*22),14,1);
                z_bar(:,:,k) = reshape(history(end,14*22+1:14*23),14,1);
            end
        end

        iter = iter + 1;
    end

    % ------ Successive Convexification Loop End ---------

    if ~converged
        if optimization.trustMode == "scalar"
            radiusSize = optimization.scalarTrustRadius;
        else
            radiusSize = norm(optimization.Trust_radius,2);
        end
        error('SCvx did not converge after %d iterations (trust %.3e, virtual control %.3e). No plots were generated.', ...
            optimization.max_iter, radiusSize, norm(Nu_vec,1));
    end

    X_final = X_ref;
    U_final = U_ref;
    tof_final = sigma_ref;

    % Check on Control to see if U goes below threshold in between nodes
    minThrustMargin = Inf;
    minThrustInterval = 0;
    for k = 1:(nodes-1)
        u0 = full(U_final(:,k));
        direction = full(U_final(:,k+1)) - u0; % Change in U vector
        directionSquared = direction.'*direction;
        if directionSquared > 0
            fraction = max(0, min(1, -(u0.'*direction)/directionSquared));
        else
            fraction = 0;
        end
        margin = norm(u0 + fraction*direction) - problem.T_min;
        if margin < minThrustMargin
            minThrustMargin = margin;
            minThrustInterval = k;
        end
    end
    fprintf('Minimum between-node thrust margin: %.3e (interval %d)\n', ...
        minThrustMargin, minThrustInterval);
end



function dy = AugmentedDynamics(t,y,sigma, t_now, t_next, u_now, u_next, problem)
    alpha_k = (t_next - t)/(t_next - t_now);
    beta_k = (t - t_now)/(t_next - t_now);
    u = alpha_k*u_now + beta_k * u_next;

    x = y(1:14);
    STM = reshape(y(15:14+14*14),14,14);
    STM_B = reshape(y(14*15+1 : 14*18),14,3);
    STM_C = reshape(y(14*18+1 : 14*21),14,3);
    STM_Sigma = reshape(y(14*21+1 : 14*22),14,1);
    STM_z = reshape(y(14*22+1 : 14*23),14,1);

    dx = sigma*landingDynamics(x, u, problem);
    [A, B] = dynamicsJacobians(x, u, problem);
    A_tau = sigma*A; B_tau = sigma*B;
    dPhi = A_tau*STM;
    dPhi_B = B_tau*alpha_k + A_tau*STM_B;
    dPhi_C = B_tau*beta_k + A_tau*STM_C;
    dPhi_Sigma = landingDynamics(x, u, problem) + A_tau*STM_Sigma;
    dPhi_z = -A_tau*x - B_tau*u  + A_tau*STM_z;


    dPhi = dPhi(:); dPhi_B = dPhi_B(:); dPhi_C = dPhi_C(:); dPhi_Sigma = dPhi_Sigma(:); dPhi_z = dPhi_z(:);
    dy = [dx; dPhi; dPhi_B; dPhi_C; dPhi_Sigma; dPhi_z];
end

function [X_update, U_update, sigma_update, Nu_vec] = solveSCvx_AdaptiveTrust(problem, X_ref, U_ref, sigma_ref, A_bar, B_bar, C_bar, Sigma_bar, z_bar, optimization)

    N = optimization.nodes;
    H_23 = [0 0;1 0;0 1];
    H_q = [ 0 0 1 0;
            0 0 0 1];
    for k = 1:N
        B_g(k,:) = U_ref(:,k)'/norm(U_ref(:,k));
    end

    %-------------------- CVX solve ------------------------
    cvx_begin quiet
    variables X(14,N) U(3,N) Nu(14,(N-1)) tof(1,1)  % Decision Variables

    minimize(tof + optimization.weights_nu * norm(Nu(:),1));

    subject to
    0 <= tof; %TOF LB

    % Boundary Constraints
    X(1:7,1) == problem.X0(1:7);
    X(12:14,1) == problem.X0(12:14); % Quaternions are omitted
    X(2:14,end) == problem.Xf(2:14); % Mass is omitted
    U(2,end) == 0;
    U(3, end) == 0;


    X(1,1:N-1) >= X(1,2:N); % Mass can only reduce
    X(1,end) >= problem.m_dry; % Mass lower limit enforced at end

    for k = 1:N

        tan(problem.gamma_gs)*norm(H_23'*X(2:4,k)) <= X(2,k); % Glide-slope cone angle
        norm(H_q*X(8:11,k)) <= sqrt((1 - cos(problem.theta_max))/2); % Tilt angle constraints
        norm(X(12:14,k)) <= problem.omega_max; % Rotation stabilization constraint

        problem.T_min <= B_g(k,:)*U(:,k); % Linearized T_min constraint
        norm(U(:,k)) <= problem.T_max; % T_max constraint
        cos(problem.delta_max)*norm(U(:,k)) <= U(1,k); % Thruster angle constraint
    end

    delta_X = X - X_ref;
    delta_U = U - U_ref;
    delta_sigma = tof - sigma_ref;

    switch optimization.trustMode
        case "componentwise"
            for k = 1:N
                abs(delta_X(:,k)) <= optimization.Trust_radius(1:14);
                abs(delta_U(:,k)) <= optimization.Trust_radius(15:17);
            end
            abs(delta_sigma) <= optimization.Trust_radius_tof;
        case "scalar"
            norm(delta_X, 1) + norm(delta_U, 1) + abs(delta_sigma) <= optimization.scalarTrustRadius;
    end

    for k = 1:N-1
        X(:,k+1) == A_bar(:,:,k)*X(:,k) + B_bar(:,:,k)*U(:,k) ...
            + C_bar(:,:,k)*U(:,k+1) + Sigma_bar(:,:,k)*tof + z_bar(:,:,k) + Nu(:,k); % Dynamics Propagation
    end

    cvx_end

    %-------------------- CVX solve end ------------------------

    if ~strcmp(cvx_status,'Solved') && ~strcmp(cvx_status,'Inaccurate/Solved')
        error('SCvx convex subproblem failed: CVX status %s. No plots were generated.', cvx_status);
    end

    fprintf('\nCVX status: %s\n', cvx_status);

    X_update = X;
    U_update = U;
    sigma_update = tof;
    Nu_vec = Nu(:);
end
