function [A,B] = dynamicsJacobians(x,u,problem)
%DYNAMICSJACOBIAN Calculates Jacobians del f/ del x and del f/del u
% x (14x1): [m; N_r; N_v; q_BN; B_omega]
% u (3x1)
    m = x(1);
    q_BN = x(8:11); % q_BN(1) is the scalar part for the quaternion
    B_omega = x(12:14);

    BN = Quaternians2DCM(q_BN);
    Omega = [0          -B_omega(1)  -B_omega(2)  -B_omega(3);
            B_omega(1)   0            B_omega(3)  -B_omega(2);
            B_omega(2)  -B_omega(3)    0           B_omega(1);
            B_omega(3)   B_omega(2)  -B_omega(1)   0];

    q0 = q_BN(1); q1 = q_BN(2); q2 = q_BN(3); q3 = q_BN(4);
    dBNdq.zero = [0     2*q3  -2*q2;
                  -2*q3  0      2*q1;
                  2*q2   -2*q1  0];
    dBNdq.one = [0     2*q2  2*q3;
                2*q2  -4*q1  2*q0;
                2*q3   -2*q0  -4*q1];
    dBNdq.two = [-4*q2 2*q1  -2*q0;
                2*q1    0      2*q3;
                2*q0   2*q3  -4*q2];
    dBNdq.three = [-4*q3 2*q0  2*q1;
                    -2*q0 -4*q3 2*q2;
                    2*q1   2*q2  0];


    partialSkew.one    = [0   0   0;
                       0   0   -1;
                       0   1   0];
    partialSkew.two    = [0   0   1;
                       0   0   0;
                       -1  0   0];
    partialSkew.three = [0   -1   0;
                      1   0   0;
                      0  0   0];

    partialOmega.one = [0 -1 0 0;
                        1 0 0 0;
                        0 0 0 1;
                        0 0 -1 0];

    partialOmega.two = [0 0 -1 0;
                        0 0 0 -1;
                        1 0 0 0;
                        0 1 0 0];

    partialOmega.three = [0 0 0 -1;
                        0 0 1 0;
                        0 -1 0 0;
                        1 0 0 0];

    A = zeros(14);
    A(2:4,5:7) = eye(3);
    A(5:7,1) = -BN'*u/m^2;
    A(5:7,8:11) = 1/m * [dBNdq.zero'*u, dBNdq.one'*u, dBNdq.two'*u, dBNdq.three'*u];
    A(8:11,8:11) = 1/2 * Omega;
    A(8:11, 12:14) = 1/2*[partialOmega.one*q_BN, partialOmega.two*q_BN, partialOmega.three*q_BN] ;
    A(12:14,12:14) = -(problem.J_B\ ([partialSkew.one*problem.J_B*B_omega, ...
                                      partialSkew.two*problem.J_B*B_omega,...
                                      partialSkew.three*problem.J_B*B_omega] + skew(B_omega)*problem.J_B));

    B = zeros(14,3);
    B(1,:) = -problem.alpha_mdot * u'/norm(u);
    B(5:7,:) = BN'*eye(3)/m;
    B(12:14,:) = problem.J_B\skew(problem.r_T);
end
