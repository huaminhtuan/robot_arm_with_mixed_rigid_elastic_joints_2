%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% This function is used for calculating dynamics of the robot
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [qdotdot_k, thetadotdot_k, consig_sat, tau_m] = dynamics_newton_euler(...
    dyn_mat, q_k, qdot_k, theta_k, thetadot_k, consig_type, consig, we)
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % System parameters
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Number of joints
    config_set_number_of_joints;

    % Load system parameters
    config_system_parameters;
    config_soft_joints;

    for i=1:number_of_joint
        dyn_mat.rOCi_{i} = double(dyn_mat.rOCi_{i});
        dyn_mat.r_Oip1_Ci_{i} = double(dyn_mat.r_Oip1_Ci_{i});
        dyn_mat.r_Oi_Oip1_{i} = double(dyn_mat.r_Oi_Oip1_{i});
        dyn_mat.m_{i} = double(dyn_mat.m_{i});
        dyn_mat.Ibari_{i} = double(dyn_mat.Ibari_{i});
        dyn_mat.Imzz_{i} = double(dyn_mat.Imzz_{i});
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Check inputs
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    sz = size(q_k);
    if (sz(1)~=number_of_joint) || (sz(2)~=1)
        error("size of the q_k vector not matched");
    end

    sz = size(qdot_k);
    if (sz(1)~=number_of_joint) || (sz(2)~=1)
        error("size of the qdot_k vector not matched");
    end

    sz = size(theta_k);
    if (sz(1)~=number_of_elastic_joint) || (sz(2)~=1)
        error("size of the theta_k vector not matched");
    end

    sz = size(thetadot_k);
    if (sz(1)~=number_of_elastic_joint) || (sz(2)~=1)
        error("size of the thetadot_k vector not matched");
    end

    sz = size(consig);
    if (sz(1)~=number_of_joint) || (sz(2)~=1)
        error("size of the consig vector not matched");
    end

    sz = size(we);
    if (sz(1)~=6) || (sz(2)~=1)
        error("size of the wrench vector not matched");
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % consig_sat
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    if consig_type == ControlSignalType.Torque
        config_limit_motor_torques;
        tau_m = consig;
    elseif consig_type == ControlSignalType.Voltage
        config_limit_motor_voltages;
        motor_speed = zeros(number_of_joint, 1);
        k = 1;
        for i=1:number_of_joint
            if is_soft_joint(i) == 1 % elastic joints
                motor_speed(i) = thetadot_k(k);
                k = k+1;
            else % rigid joints
                motor_speed(i) = qdot_k(i);
            end
        end
        tau_m = Kt*consig - Ke*motor_speed;
    end

    consig_sat = consig;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Homogeneous matrices
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    config_dne_homogeneous_matrices;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % qdotdot, thetadotdot
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    config_limit_positions;

    % Friction
    tau_fric_l = mu_l*qdot_k;
    tau_fric_m = zeros(number_of_joint,1);
    k = 1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 0 % rigid joints
            tau_fric_m(i) = mu_m_{i}*qdot_k(i);
        else % elastic joints
            tau_fric_m(i) = mu_m_{i}*thetadot_k(k);
            k = k+1;
        end
    end

    Rip1_i_ = cell(1, number_of_joint);
    for i=1:number_of_joint
        Rip1_i_{i} = transpose(H0_{i+1}(1:3,1:3))*H0_{i}(1:3,1:3);
    end

    zip1_ = cell(1, number_of_joint);
    for i=1:number_of_joint
        zip1_{i} = transpose(H0_{motor_coordinate_frame(i)+1}(1:3,1:3))*H0_M{i}(1:3,1:3)*zMim_{i};
    end

    param = cell(1, 4);
    param{1} = H0_;
    param{2} = H0_M;
    param{3} = Rip1_i_;
    param{4} = zip1_;

    T = zeros(number_of_joint+number_of_elastic_joint, 1);
    [tau_, f_b_ip1_, tau_b_ip1_] = newton_euler_recursive_algorithm(dyn_mat,...
                    q_k, qdot_k, zeros(number_of_joint,1),...
                    theta_k, thetadot_k, zeros(number_of_elastic_joint,1),...
            param, we(1:3,1), we(4:6,1), [0;0;-g], [0;0;0], [0;0;0], [0;0;0], [0;0;0]);
    k = 1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 0 % rigid joints
            T(i) = tau_m(i) - tau_{i} - tau_fric_l(i) - tau_fric_m(i);
        else % elastic joints
            T(i) = double(K_{k}*nle_{k}*(theta_k(k) - nle_{k}*q_k(i)))...
                   - transpose(tau_b_ip1_{i})*Rip1_i_{i}*[0;0;1]  - tau_fric_l(i);
            T(number_of_joint + k) = tau_m(i) - tau_{i} - tau_fric_m(i);
            k = k+1;
        end
    end

    A = zeros(number_of_joint+number_of_elastic_joint,...
              number_of_joint+number_of_elastic_joint);
    I = eye(number_of_joint+number_of_elastic_joint);

    for j=1:number_of_joint+number_of_elastic_joint
        [tau_, f_b_ip1_, tau_b_ip1_] = newton_euler_recursive_algorithm(dyn_mat,...
                    q_k, zeros(number_of_joint,1), I(1:number_of_joint,j),...
                    theta_k, zeros(number_of_elastic_joint,1),...
                    I(number_of_joint+1:number_of_joint+number_of_elastic_joint,j),...
            param, [0;0;0], [0;0;0], [0;0;0], [0;0;0], [0;0;0], [0;0;0], [0;0;0]);

        k = 1;
        for i=1:number_of_joint
            if is_soft_joint(i) == 0 % rigid joints
                A(i,j) = tau_{i};
            else % elastic joints
                A(i,j) = transpose(tau_b_ip1_{i})*Rip1_i_{i}*[0;0;1];
                A(number_of_joint + k,j) = tau_{i} - double(K_{k}*nle_{k}*(theta_k(k) - nle_{k}*q_k(i)));
                k = k+1;
            end
        end
    end

    acc = inv(A)*T;
    qdotdot_k = acc(1:number_of_joint,1);
    thetadotdot_k = ...
    acc((number_of_joint+1):(number_of_joint+number_of_elastic_joint),1);
end

function [tau_, f_b_ip1_, tau_b_ip1_] =...
    newton_euler_recursive_algorithm(dyn_mat, q, qdot, qdotdot, theta, thetadot, thetadotdot,...
        param, f_e, tau_e, g_0, O0_0, omega_0_0, omegadot_0_0, POdotdot_0_0)
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % System parameters
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Number of joints
    config_set_number_of_joints;

    % Load system parameters
    config_system_parameters;
    config_soft_joints;
    H0_ = param{1};
    H0_M = param{2};
    Rip1_i_ = param{3};
    zip1_ = param{4};

    rOCi_ = dyn_mat.rOCi_;
    r_Oip1_Ci_ = dyn_mat.r_Oip1_Ci_;
    r_Oi_Oip1_ = dyn_mat.r_Oi_Oip1_;
    m_ = dyn_mat.m_;
    Ibari_ = dyn_mat.Ibari_;
    Imzz_ = dyn_mat.Imzz_;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Initial conditions
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    r_O0_O1 = transpose(H0_{1}(1:3,1:3))*(H0_{1}(1:3,3) - O0_0);

    omega_1_0 = transpose(H0_{1}(1:3,1:3))*omega_0_0;
    omegadot_1_0 = transpose(H0_{1}(1:3,1:3))*omegadot_0_0;
    POdotdot_1_0 = transpose(H0_{1}(1:3,1:3))*POdotdot_0_0;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Inverse dynamics
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    %----------------------------------------------------------------------
    % Forward recursion
    %----------------------------------------------------------------------
    omega_ip1_ = cell(1, number_of_joint);
    omegadot_ip1_ = cell(1, number_of_joint);
    POdotdot_ip1_ = cell(1, number_of_joint);
    PCdotdot_ip1_ = cell(1, number_of_joint);
    omegadot_m_ip1_ = cell(1, number_of_joint);

    % Angular velocities, angular accelerations of links, linear velocities
    % of the origin of frames
    for i=1:number_of_joint
        if i==1
            omega_i_im1 = omega_1_0;
            omegadot_i_im1 = omegadot_1_0;
            POdotdot_i_im1 = POdotdot_1_0;
            r_Oim1_Oi = r_O0_O1;
        else
            omega_i_im1 = omega_ip1_{i-1};
            omegadot_i_im1 = omegadot_ip1_{i-1};
            POdotdot_i_im1 = POdotdot_ip1_{i-1};
            r_Oim1_Oi = r_Oi_Oip1_{i-1};
        end

        omega_ip1_{i} = Rip1_i_{i}*(omega_i_im1 + qdot(i)*[0;0;1]);
        % cross(omega_i_im1,[0;0;1]) = [omega_i_im1(2); -omega_i_im1(1); 0]
        omegadot_ip1_{i} = Rip1_i_{i}*(omegadot_i_im1 + qdotdot(i)*[0;0;1] + qdot(i)*[omega_i_im1(2); -omega_i_im1(1); 0]);
        POdotdot_ip1_{i} = Rip1_i_{i}*(POdotdot_i_im1 + cross(omegadot_i_im1,r_Oim1_Oi) + cross(omega_i_im1,cross(omega_i_im1,r_Oim1_Oi)));
        PCdotdot_ip1_{i} = POdotdot_ip1_{i} + cross(omegadot_ip1_{i},rOCi_{i}) + cross(omega_ip1_{i},cross(omega_ip1_{i},rOCi_{i}));
    end

    % Angular accelerations of the motors
    k = 1;
    for i=1:number_of_joint
        if motor_coordinate_frame(i)==0
            omega_ip1_i = omega_1_0;
            omegadot_ip1_i = omegadot_1_0;
        else
            omega_ip1_i = omega_ip1_{motor_coordinate_frame(i)};
            omegadot_ip1_i = omegadot_ip1_{motor_coordinate_frame(i)};
        end

        if is_soft_joint(i) == 1 % elastic joints
            omegadot_m_ip1_{i} = double(omegadot_ip1_i...
                + nm_{i}*thetadotdot(k)*zip1_{i} + nm_{i}*thetadot(k)*cross(omega_ip1_i,zip1_{i}));
            k = k+1;
        else % rigid joints
            omegadot_m_ip1_{i} = double(omegadot_ip1_i...
                + nm_{i}*qdotdot(i)*zip1_{i} + nm_{i}*qdot(i)*cross(omega_ip1_i,zip1_{i}));
        end
    end

    %----------------------------------------------------------------------
    % Backward recursion
    %----------------------------------------------------------------------
    f_b_ip1_ = cell(1, number_of_joint);
    tau_b_ip1_ = cell(1, number_of_joint);

    for i=number_of_joint:-1:1
        if i==number_of_joint
            f_b_ip1_ip1 = transpose(H0_{number_of_joint+1}(1:3,1:3))*f_e;
            tau_b_ip1_ip1 = transpose(H0_{number_of_joint+1}(1:3,1:3))*tau_e;
        else
            Rip1_ip2 = transpose(Rip1_i_{i+1});
            f_b_ip1_ip1 = Rip1_ip2*f_b_ip1_{i+1};
            tau_b_ip1_ip1 = Rip1_ip2*tau_b_ip1_{i+1};
        end

        % Force
        f_b_ip1_{i} = double(f_b_ip1_ip1...
          + m_{i}*(PCdotdot_ip1_{i}-transpose(H0_{i+1}(1:3,1:3))*g_0));

        % Torque
        tau_b_ip1_{i} = double(tau_b_ip1_ip1 - cross(f_b_ip1_{i},rOCi_{i})...
          + cross(f_b_ip1_ip1,r_Oip1_Ci_{i}) + Ibari_{i}*omegadot_ip1_{i}...
          + cross(omega_ip1_{i}, Ibari_{i}*omega_ip1_{i}));

        k = 1;
        for j=1:number_of_joint
            if motor_coordinate_frame(j)==i
                omega_i = omega_ip1_{i};

                if is_soft_joint(j) == 1 % elastic joints
                    tau_b_ip1_{i} = double(tau_b_ip1_{i}...
                      + nm_{j}*thetadotdot(k)*Imzz_{j}*zip1_{j}...
                      + nm_{j}*thetadot(k)*Imzz_{j}*cross(omega_i,zip1_{j}));
                    k = k+1;
                else % rigid joints
                    tau_b_ip1_{i} = double(tau_b_ip1_{i}...
                      + nm_{j}*qdotdot(j)*Imzz_{j}*zip1_{j}...
                      + nm_{j}*qdot(j)*Imzz_{j}*cross(omega_i,zip1_{j}));
                end
            end
        end
    end

    %----------------------------------------------------------------------
    % Generalised torque
    %----------------------------------------------------------------------
    tau_ = cell(1, number_of_joint);

    k = 1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 1 % elastic joints
            tau_{i} = double(K_{k}*nle_{k}*(theta(k) - nle_{k}*q(i))...
                      + nm_{i}*Imzz_{i}*transpose(omegadot_m_ip1_{i})*zip1_{i});
            k = k+1;
        else % rigid joints
            tau_{i} = double(transpose(tau_b_ip1_{i})*Rip1_i_{i}*[0;0;1]...
                      + nm_{i}*Imzz_{i}*transpose(omegadot_m_ip1_{i})*zip1_{i});
        end
    end
end