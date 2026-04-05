%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% This function is used for calculating dynamics of the robot
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [qdotdot_k, thetadotdot_k, consig_sat, tau_m, T, Ug, Ue] = dynamics_lagrange(...
    q_k, qdot_k, theta_k, thetadot_k, consig_type, consig, we)
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % System parameters
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Number of joints
    config_set_number_of_joints;

    % Load system parameters
    config_system_parameters;
    config_soft_joints;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Check inputs
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    sz = size(q_k);
    if (sz(1)~=number_of_joint) || (sz(2)~=1)
        error("size of the q_k vector not matched");
        return;
    end

    sz = size(qdot_k);
    if (sz(1)~=number_of_joint) || (sz(2)~=1)
        error("size of the qdot_k vector not matched");
        return;
    end

    sz = size(theta_k);
    if (sz(1)~=number_of_elastic_joint) || (sz(2)~=1)
        error("size of the theta_k vector not matched");
        return;
    end

    sz = size(thetadot_k);
    if (sz(1)~=number_of_elastic_joint) || (sz(2)~=1)
        error("size of the thetadot_k vector not matched");
        return;
    end

    sz = size(consig);
    if (sz(1)~=number_of_joint) || (sz(2)~=1)
        error("size of the consig vector not matched");
        return;
    end

    sz = size(we);
    if (sz(1)~=6) || (sz(2)~=1)
        error("size of the wrench vector not matched");
        return;
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Ueq, Uetheta
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    qe = zeros(number_of_elastic_joint, 1);
    
    k = 1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 1 % elastic joints
            qe(k) = q_k(i);
            k = k+1;
        end
    end
    Uetheta = K*nle*(theta_k-nle*qe);

    Ueq = zeros(number_of_joint, 1);
    k = 1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 1 % elastic joints
            Ueq(i) = K_{k}*nle_{k}*(nle_{k}*qe(k)-theta_k(k));
            k = k+1;
        else % rigid joints
            Ueq(i) = 0;
        end
    end

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % tau_mr, tau_me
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

    tau_me = zeros(number_of_elastic_joint, 1);
    tau_mr = zeros(number_of_joint, 1);
    k = 1;
    for i=1:number_of_joint
        if is_soft_joint(i) == 1 % elastic joints
            tau_me(k) = tau_m(i);
            k = k+1;
        else % rigid joints
            tau_mr(i) = tau_m(i);
        end
    end

    consig_sat = consig;

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % qdotdot_k, thetadotdot_k
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    dynamic_matrices;

    tau_fric_m = zeros(number_of_elastic_joint, 1);
    tau_fric_l = zeros(number_of_joint, 1);
    k = 1;
    for i=1:number_of_joint
        tau_fric_l(i) = mu_l_{i}*qdot_k(i);
        if is_soft_joint(i) == 1 % elastic joints
            tau_fric_m(k) = mu_m_{i}*thetadot_k(k);
            k = k+1;
        else % rigid joints
            tau_fric_l(i) = tau_fric_l(i) + mu_m_{i}*qdot_k(i);
        end
    end

    % Calculate qdotdot_k, thetadotdot_k
    T1 = tau_mr + transpose([Jve0; Jwe0])*we - tau_fric_l...
         - C*qdot_k - C1*thetadot_k - G - Ueq;
    T2 = tau_me - tau_fric_m - C2*qdot_k - Uetheta;

    temp = [M             S
            transpose(S)  B];
    acc = inv(temp)*[T1; T2];
    qdotdot_k = acc(1:number_of_joint,1);
    thetadotdot_k =...
    acc((number_of_joint+1):(number_of_joint+number_of_elastic_joint),1);

    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    % Calculate energy
    %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
    Jvci_ = cell(1, number_of_joint);
    Jvci_{1} = [[0, 0, 0]
                [0, 0, 0]
                [0, 0, 0]];

    Jvci_{2} = [[          0,    0, 0]
                [          0, 1/10, 0]
                [-cos(q_k(2))/10,    0, 0]];

    Jvci_{3} = [[                                 0, cos(q_k(3))/5 - 31/2000, -31/2000]
                [cos(q_k(2))/5 - (31*cos(q_k(2) + q_k(3)))/2000,                   0,        0]
                [                                 0,          -sin(q_k(3))/5,        0]];

    Pdotc_ip1_ = cell(1, number_of_joint);
    for i=1:number_of_joint
        Pdotc_ip1_{i} = Jvci_{i}*qdot_k;
    end

    Jwci_ = cell(1, number_of_joint);
    Jwci_{1} = [[0, 0, 0]
                [1, 0, 0]
                [0, 0, 0]];

    Jwci_{2} = [[sin(q_k(2)), 0, 0]
                [cos(q_k(2)), 0, 0]
                [      0, 1, 0]];

    Jwci_{3} = [[ cos(q_k(2) + q_k(3)),  0,  0]
                [            0, -1, -1]
                [-sin(q_k(2) + q_k(3)),  0,  0]];

    wdot_ip1_ = cell(1, number_of_joint);
    for i=1:number_of_joint
        wdot_ip1_{i} = Jwci_{i}*qdot_k;
    end

    zm_ = cell(1, number_of_joint);
    zm_{1} = [0
              0
              1];

    zm_{2} = [                    0
                                  0
              cos(q_k(1))^2 + sin(q_k(1))^2];

    zm_{3} = [                    0
                                  0
              cos(q_k(1))^2 + sin(q_k(1))^2];

    m_ = cell(1, number_of_joint);
    m_{1} = 4.5000;
    m_{2} = 1.5000;
    m_{3} = 1;

    Ibari_ = cell(1, number_of_joint);
    Ibari_{1} = [[840641/2000000,               0,      0]
                 [             0, 1040641/2000000,      0]
                 [             0,               0, 51/125]];
 
    Ibari_{2} = [[7/20, 3/20, 1/10]
                 [3/20,  2/5,  1/5]
                 [1/10,  1/5, 3/10]];
 
    Ibari_{3} = [[  3/10, 3/20, 13/100]
                 [  3/20,  1/4,    1/5]
                 [13/100,  1/5,    1/4]];

    Imzz_ = cell(1, number_of_joint);
    Imzz_{1} = 0.0040;
    Imzz_{2} = 0.0040;
    Imzz_{3} = 0.0040;

    Pc_0_ = cell(1, number_of_joint);
    Pc_0_{1} = [   0
                   0
                4/25];

    Pc_0_{2} = [ (cos(q_k(1))*cos(q_k(2)))/10
                 (cos(q_k(2))*sin(q_k(1)))/10
                sin(q_k(2))/10 + 153/1000];

    Pc_0_{3} = [(67*sin(q_k(2) + q_k(3))*cos(q_k(1)))/2500 - cos(q_k(1))*((67*sin(q_k(2) + q_k(3)))/2500 - cos(q_k(2))/5) - (31*cos(q_k(2) + q_k(3))*cos(q_k(1)))/2000
                (67*sin(q_k(2) + q_k(3))*sin(q_k(1)))/2500 - sin(q_k(1))*((67*sin(q_k(2) + q_k(3)))/2500 - cos(q_k(2))/5) - (31*cos(q_k(2) + q_k(3))*sin(q_k(1)))/2000
                                                                                 sin(q_k(2))/5 - (31*sin(q_k(2) + q_k(3)))/2000 + 153/1000];

    T = 0;
    Ug = 0;
    Ue = 0;
    k = 1;
    g0 = [0;0;-g];
    for i=1:number_of_joint
        Ti = 0.5*m_{i}*transpose(Pdotc_ip1_{i})*Pdotc_ip1_{i} +...
             0.5*transpose(wdot_ip1_{i})*Ibari_{i}*wdot_ip1_{i};

        for j=1:number_of_joint
            if motor_coordinate_frame(j) == i
                if is_soft_joint(i)
                    Ti = Ti + nm_{j}*Imzz_{j}*thetadot_k(k)*transpose(zm_{j})*wdot_ip1_{i} +...
                              0.5*nm_{j}*nm_{j}*Imzz_{j}*thetadot_k(k)*thetadot_k(k);
                else
                    Ti = Ti + nm_{j}*Imzz_{j}*qdot_k(j)*transpose(zm_{j})*wdot_ip1_{i} +...
                              0.5*nm_{j}*nm_{j}*Imzz_{j}*qdot_k(j)*qdot_k(j);
                end
            end
        end
        T = T + Ti;

        Ug = Ug + (-m_{i}*transpose(g0)*Pc_0_{i});

        if is_soft_joint(i)
            Ue = Ue + 0.5*K_{k}*(theta_k(k)-q_k(i))*(theta_k(k)-q_k(i));
            k=k+1;
        end
    end
end