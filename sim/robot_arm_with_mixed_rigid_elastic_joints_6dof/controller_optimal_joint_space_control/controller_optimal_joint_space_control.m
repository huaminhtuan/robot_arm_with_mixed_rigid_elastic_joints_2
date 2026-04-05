function [v_control, thetad_k] =...
    controller_optimal_joint_space_control(...
    q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k, dyn_mat)

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % System parameters
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Number of joints
    config_set_number_of_joints;
    config_soft_joints;

    % Load system parameters
    estimate_system_parameters;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % 
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    persistent t_k_1;
    if isempty(t_k_1)
        t_k_1 = 0;
    end

    delta_t = t_k - t_k_1;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Controller parameters
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Controller gains
    Mpd = diag([100 100 100]);
    Dpd = diag([100000 100000 100000]);
    Kpd = diag([200000 200000 300000]);

    % Inversion of estimated torque coefficient matrices
    K_tr_hat_inv = zeros(number_of_joint, number_of_joint);
    for i=1:number_of_joint
        if is_soft_joint(i) == 0 % rigid joints
            K_tr_hat_inv(i,i) = 0.01;
        else % elastic joints
            K_tr_hat_inv(i,i) = 0.0001;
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

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Substitution
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Joint side
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Motor side
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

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
end