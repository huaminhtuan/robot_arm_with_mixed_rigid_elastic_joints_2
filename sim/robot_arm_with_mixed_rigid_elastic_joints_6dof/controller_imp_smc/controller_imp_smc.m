function [v_control, thetad_k, sigma_1, sigma_2, wd] = controller_imp_smc(...
    q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
    we, rd_k, rddot_k, rddotdot_k, t_k)

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % System parameters
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Number of joints
    config_set_number_of_joints;

    % Load system parameters
    estimate_system_parameters;
    config_soft_joints;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % 
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    persistent t_k_1 thetad_k_1 thetaddot_k_1 thetaddotdot_k_1 we_k_1 wedot_k_1 pe_k_1 pedot_k_1;
    if isempty(t_k_1) || isempty(thetad_k_1) || isempty(thetaddot_k_1) || isempty(thetaddotdot_k_1)...
        || isempty(we_k_1) || isempty(wedot_k_1) || isempty(pe_k_1) || isempty(pedot_k_1)
        t_k_1 = 0;
        thetad_k_1 = zeros(number_of_elastic_joint,1);
        thetaddot_k_1 = zeros(number_of_elastic_joint,1);
        thetaddotdot_k_1 = zeros(number_of_elastic_joint,1);
        we_k_1 = zeros(3,1);
        wedot_k_1 = zeros(3,1);
        pe_k_1 = zeros(3,1);
        pedot_k_1 = zeros(3,1); 
    end

    delta_t = t_k - t_k_1;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Substitution
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    estimated_dynamic_matrices;

    mu_di_mr_hat = zeros(number_of_joint, number_of_joint);
    mu_di_me_hat = zeros(number_of_elastic_joint, number_of_elastic_joint);
    k=1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 0 % rigid joints
            mu_di_mr_hat(i,i) = mu_di_mr_hat_{i};
        else % elastic joints
            mu_di_me_hat(k,k) = mu_di_me_hat_{k};
            k = k+1;
        end
    end

    H0_ee = [[  sin(q_k(6))*(cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) + cos(q_k(6))*(sin(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - cos(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))), cos(q_k(6))*(cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - sin(q_k(6))*(sin(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - cos(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))), - cos(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - sin(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3))), l2*cos(q_k(1))*cos(q_k(2)) - l4*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3))) + l5*sin(q_k(6))*(cos(q_k(4))*sin(q_k(1)) - sin(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) + l5*cos(q_k(6))*(sin(q_k(5))*(sin(q_k(1))*sin(q_k(4)) + cos(q_k(4))*(cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) + cos(q_k(1))*cos(q_k(3))*sin(q_k(2)))) - cos(q_k(5))*(cos(q_k(1))*cos(q_k(2))*cos(q_k(3)) - cos(q_k(1))*sin(q_k(2))*sin(q_k(3)))) - l3*cos(q_k(1))*cos(q_k(2))*sin(q_k(3)) - l3*cos(q_k(1))*cos(q_k(3))*sin(q_k(2))]
             [- sin(q_k(6))*(cos(q_k(1))*cos(q_k(4)) + sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - cos(q_k(6))*(sin(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - cos(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))), sin(q_k(6))*(sin(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - cos(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))) - cos(q_k(6))*(cos(q_k(1))*cos(q_k(4)) + sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))),   cos(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) + sin(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1))), l4*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1))) + l2*cos(q_k(2))*sin(q_k(1)) - l5*sin(q_k(6))*(cos(q_k(1))*cos(q_k(4)) + sin(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - l5*cos(q_k(6))*(sin(q_k(5))*(cos(q_k(1))*sin(q_k(4)) - cos(q_k(4))*(cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) + cos(q_k(3))*sin(q_k(1))*sin(q_k(2)))) - cos(q_k(5))*(sin(q_k(1))*sin(q_k(2))*sin(q_k(3)) - cos(q_k(2))*cos(q_k(3))*sin(q_k(1)))) - l3*cos(q_k(2))*sin(q_k(1))*sin(q_k(3)) - l3*cos(q_k(3))*sin(q_k(1))*sin(q_k(2))]
             [                                                                                                                                                               cos(q_k(2) + q_k(3))*sin(q_k(4))*sin(q_k(6)) - cos(q_k(6))*(sin(q_k(2) + q_k(3))*cos(q_k(5)) + cos(q_k(2) + q_k(3))*cos(q_k(4))*sin(q_k(5))),                                                                                                                                                              sin(q_k(6))*(sin(q_k(2) + q_k(3))*cos(q_k(5)) + cos(q_k(2) + q_k(3))*cos(q_k(4))*sin(q_k(5))) + cos(q_k(2) + q_k(3))*cos(q_k(6))*sin(q_k(4)),                                                                                                     cos(q_k(2) + q_k(3))*cos(q_k(4))*cos(q_k(5)) - sin(q_k(2) + q_k(3))*sin(q_k(5)),                                                                                                                                                  l0 + l1 + l3*cos(q_k(2) + q_k(3)) - l4*sin(q_k(2) + q_k(3)) + l2*sin(q_k(2)) - (l5*cos(q_k(2) + q_k(3))*cos(q_k(4) + q_k(6)))/2 + (l5*cos(q_k(4) - q_k(6))*cos(q_k(2) + q_k(3)))/2 - l5*sin(q_k(2) + q_k(3))*cos(q_k(5))*cos(q_k(6)) + (l5*sin(q_k(4) - q_k(5))*cos(q_k(2) + q_k(3))*cos(q_k(6)))/2 - (l5*cos(q_k(2) + q_k(3))*sin(q_k(4) + q_k(5))*cos(q_k(6)))/2]
             [                                                                                                                                                                                                                                                          0,                                                                                                                                                                                                                                                         0,                                                                                                                                                       0,                                                                                                                                                                                                                                                                                                                                                                                                       1]];

    % Determinant of geometric Jacobian
    dim = size(Je);
    if dim(1) == dim(2) % Je is square
        Je_det = det(Je);
    else % Je is not square
        temp = Je*transpose(Je);
        Je_det = det(temp);
    end

    if Je_det ~= 0
        dim = size(Je);
        if dim(1) == dim(2) % Je is square
            Je_inv = inv(Je);
        else % Je is not square
            temp = Je*transpose(Je);
            Je_inv = transpose(Je)*inv(temp);
        end
    else
        % Je_inv
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Controller parameters
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Desired dynamic matrices
    % Dd = diag([30 30 20]);
    Kd = diag([50 50 60]);
    Dd = diag([1 1 1]);
    % Kd = diag([1 1 1]);

    Dd_inv =  inv(Dd);

    % Inversion of estimated torque coefficient matrices
    K_tr_hat_inv = zeros(number_of_joint, number_of_joint);
    for i=1:number_of_joint
        if is_soft_joint(i) == 0 % rigid joints
            K_tr_hat_inv(i,i) = 0.01;
        else % elastic joints
            K_tr_hat_inv(i,i) = 0.001;
        end
    end

    K_te_hat_inv = zeros(number_of_elastic_joint, number_of_elastic_joint);
    k = 1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 1 % elastic joints
            K_te_hat_inv(k,k) = 0.01;
            k = k+1;
        end
    end

    % Control parameters for joint side
    alpha1 = 3;
    alpha2 = 5;

    % Control parameters for elastic joint's motor side
    alpha3 = 2;
    alpha4 = 4;
    Gamma = diag([1 1 1]);

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Calculate necessary quantities
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Desired position and orientation      
    pd_k = rd_k(1:3,4);
    pddot_k = rddot_k(1:3,4);
    pddotdot_k = rddotdot_k(1:3,4);

    % External force/torque
    pe_k = H0_ee(1:3,end);
    if t_k>0
        if t_k ~= t_k_1
            pedot_k = (pe_k - pe_k_1)./delta_t;
        else
            pedot_k = pedot_k_1;
        end
    else
        pedot_k = zeros(3,1);
    end

    % Desired force/torque
    wd = Dd*(pedot_k-pddot_k) + Kd*(pe_k-pd_k);

    % Equivalent external force torque
    we_k = we(1:3,1);
    if t_k>0
        if t_k ~= t_k_1
            wedot_k = (we_k - we_k_1)./delta_t;
        else
            wedot_k = wedot_k_1;
        end
    else
        wedot_k = zeros(3,1);
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Joint side
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Sliding variable
    sigma_1 = wd - we_k;

    % u1
    sigma1_norm2 = norm(sigma_1,2);
    if sigma1_norm2 == 0
        u1 = zeros(3,1);
    else
        u1 = - (alpha2/sigma1_norm2)*sigma_1;
    end

    % u0
    sigma1_norm1 = norm(sigma_1,1);
    u0 = Je_inv*(pddotdot_k - Jedot*qdot_k...
     + Dd_inv*(wedot_k - Kd*(pedot_k-pddot_k) - alpha1*sigma1_norm1*sign(sigma_1) + u1));

    % uq
    xi_hat = S_hat*thetadotdot_k + C_hat*qdot_k + C1_hat*thetadot_k + G_hat + mu_di_mr_hat*qdot_k;
    uq = K_tr_hat_inv*(M_hat*u0 + xi_hat - transpose(Je)*we_k);

    % Desired motor positions of the elastic joints
    thetad_k = zeros(number_of_elastic_joint, 1);
    k = 1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 1 % elastic joints
            delta_d = uq(i)/K_hat_{k};
            if delta_d > 0.523599
                thetad_k(k) = q_k(i) + 0.523599;
            elseif delta_d < -0.523599
                thetad_k(k) = q_k(i) - 0.523599;
            else
                thetad_k(k) = delta_d + q_k(i);
            end
            k = k+1;
        end
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Motor side
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % thetaddot, thetaddotdot
    if t_k>0
        if t_k ~= t_k_1
            thetaddot_k = (thetad_k - thetad_k_1)./delta_t;
            thetaddotdot_k = (thetaddot_k - thetaddot_k_1)./delta_t;
        else
            thetaddot_k = thetaddot_k_1;
            thetaddotdot_k = thetaddotdot_k_1;
        end
    else
        thetaddot_k = zeros(number_of_elastic_joint,1);
        thetaddotdot_k = zeros(number_of_elastic_joint,1);
    end

    % Calculate error
    ethetad_k = theta_k - thetad_k;
    ethetaddot_k = thetadot_k - thetaddot_k;
    ethetaddotdot_k = thetadotdot_k - thetaddotdot_k;

    % Sliding variable
    sigma_2 = ethetaddot_k + Gamma*ethetad_k;

    % u3
    sigma2_norm2 = norm(sigma_2,2);
    if sigma2_norm2 == 0
        u3 = zeros(number_of_elastic_joint,1);
    else
        u3 = - (alpha4/sigma2_norm2)*sigma_2;
    end

    % u2
    sigma2_norm1 = norm(sigma_2,1);
    u2 = thetaddotdot_k - Gamma*ethetaddot_k - alpha3*sigma2_norm1*sign(sigma_2) + u3;

    % vce
    qe_k = zeros(number_of_elastic_joint, 1);

    k=1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 1 % elastic joints
            qe_k(k) = q_k(i);
            k = k+1;
        end
    end

    vce = K_te_hat_inv*(transpose(S_hat)*qdotdot_k + B_hat*u2 +...
     C2_hat*qdot_k + K_hat*(theta_k-qe_k) + mu_di_me_hat*thetadot_k);

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Motor torques
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    v_control = zeros(number_of_joint,1);
    k=1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 0 % rigid joints
            v_control(i) = uq(i);
        else % elastic joints
            v_control(i) = vce(k);
            k = k+1;
        end
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Prepare for the next loop
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    t_k_1 = t_k;
    thetad_k_1 = thetad_k;
    thetaddot_k_1 = thetaddot_k;
    thetaddotdot_k_1 = thetaddotdot_k;
    we_k_1 = we_k;
    wedot_k_1 = wedot_k;
    pe_k_1 = pe_k;
    pedot_k_1 = pedot_k;
end