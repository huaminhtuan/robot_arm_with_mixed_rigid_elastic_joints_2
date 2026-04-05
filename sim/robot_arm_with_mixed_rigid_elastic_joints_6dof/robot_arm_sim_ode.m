%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Global variables
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
global number_of_joint number_of_elastic_joint;
config_set_number_of_joints;
config_soft_joints;

global consig_plot f_e_plot tau_e_plot rd_plot thetad_plot qdotdot_plot thetadotdot_plot Tsampling;
global err_rd_plot err_theta_plot;
% global TK_plot Ug_plot Ue_plot E_plot;
% global obstable_enable;
consig_plot = [];
f_e_plot = [];
tau_e_plot = [];
rd_plot = [];
thetad_plot = [];
qdotdot_plot = [];
thetadotdot_plot = [];
err_rd_plot = [];
err_theta_plot = [];
% TK_plot = [];
% Ug_plot = [];
% Ue_plot = [];
% E_plot = [];

global pe_plot;
pe_plot = [];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Define constants and load dynamic matrices
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
Tfinal = 3;
Tsampling = 0.0001;
Tspan = 0:Tsampling:Tfinal; % Time span

% Type of controllers
global con_type consig_type;
% List of available controllers:
% AdaptiveInverseDynamicsPositionController
% AdaptiveRobust2LoopControl
% AdaptiveCartesianPositionControl
% CartesianSpaceControlAndJointSpaceControl
% ImpCtrlSecondOrderSlidingModeControl
% ImpCtrlSlidingModeControl
% ImpCtrlRo
% IntCtrlRo
con_type = ControllerType.ImpCtrlSlidingModeControl;

% Type of desired signals
global rd_type

% Show/hide obstacles
% obstable_enable = false;

% Array for plotting special variables
global con_output_plot;
con_output_plot = {};

switch con_type
    case ControllerType.AdaptiveInverseDynamicsPositionController
    case ControllerType.AdaptiveRobust2LoopControl
        con_output_plot = cell(7,1);
        con_output_plot{1} = []; % uq_ct
        con_output_plot{2} = []; % uq_ro
        con_output_plot{3} = []; % uq_tr
        con_output_plot{4} = []; % utheta_ct
        con_output_plot{5} = []; % utheta_ro
        con_output_plot{6} = []; % utheta_tr
        con_output_plot{7} = []; % PHI
    case ControllerType.AdaptiveCartesianPositionControl
        con_output_plot{1} = []; % q_d_dot
        con_output_plot{2} = []; % q_d_dotdot
    case ControllerType.CartesianSpaceControlAndJointSpaceControl
        con_output_plot{1} = []; % qd
        con_output_plot{2} = []; % was_inside_the_ball
        con_output_plot{3} = []; % is_collision_detected
        con_output_plot{4} = []; % collision_point
        con_output_plot{5} = []; % pd
    case ControllerType.ImpCtrlSecondOrderSlidingModeControl
        con_output_plot = cell(5,1);
        con_output_plot{1} = []; % sigma_1
        con_output_plot{2} = []; % sigmadot_1
        con_output_plot{3} = []; % sigma_2
        con_output_plot{4} = []; % sigmadot_2
        con_output_plot{5} = []; % wd
    case ControllerType.ImpCtrlSlidingModeControl
        con_output_plot = cell(3,1);
        con_output_plot{1} = []; % sigma_1
        con_output_plot{2} = []; % sigma_2
        con_output_plot{3} = []; % wd
    case ControllerType.ImpCtrlRo
        con_output_plot = cell(12,1);
        con_output_plot{1} = []; % wd
        con_output_plot{2} = []; % epdot
        con_output_plot{3} = []; % epdotdot
        con_output_plot{4} = []; % u1
    case ControllerType.IntCtrlRo
        con_output_plot = cell(9,1);
        con_output_plot{1} = []; % wd
        con_output_plot{2} = []; % u1
        con_output_plot{3} = []; % ep_dot
        con_output_plot{4} = []; % ep_dotdot
        con_output_plot{5} = []; % eo
        con_output_plot{6} = []; % eo_dot
        con_output_plot{7} = []; % eo_dotdot
        con_output_plot{8} = []; % delta_q
        con_output_plot{9} = []; % qd
    otherwise
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Initialization
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Initialize controllers
switch con_type
    case ControllerType.AdaptiveInverseDynamicsPositionController
        consig_type = ControlSignalType.Torque;
        rd_type = DesiredSignalType.JointSpace;
    case ControllerType.AdaptiveRobust2LoopControl
        consig_type = ControlSignalType.Voltage;
        rd_type = DesiredSignalType.JointSpace;
    case ControllerType.AdaptiveCartesianPositionControl
        consig_type = ControlSignalType.Voltage;
        rd_type = DesiredSignalType.OperationalSpace;
    case ControllerType.CartesianSpaceControlAndJointSpaceControl
        consig_type = ControlSignalType.Voltage;
        rd_type = DesiredSignalType.OperationalSpace;
    case ControllerType.ImpCtrlSecondOrderSlidingModeControl
        consig_type = ControlSignalType.Voltage;
        rd_type = DesiredSignalType.OperationalSpace;
    case ControllerType.ImpCtrlSlidingModeControl
        consig_type = ControlSignalType.Voltage;
        rd_type = DesiredSignalType.OperationalSpace;
    case ControllerType.ImpCtrlRo
        consig_type = ControlSignalType.Voltage;
        rd_type = DesiredSignalType.OperationalSpace;
    case ControllerType.IntCtrlRo
        consig_type = ControlSignalType.Voltage;
        rd_type = DesiredSignalType.OperationalSpace;
    otherwise
end

q = [0; 0; -25*pi/180; 0; 0; 0];
qdot = [0; 0; 0; 0; 0; 0];
theta = [0; 0; 0];
k = 1;
for i=1:number_of_joint
    if is_soft_joint(i) == 1 % elastic joints
        theta(k) = q(i);
        k = k+1;
    else % rigid joints
    end
end
thetadot = [0; 0; 0];

% Initial postition and orientation
% pos = [-0.0012
%         0
%         0.2764];
%
% ori = [-0.9063 0       0.4226
%         0      -1.0000 0
%         0.4226 0       0.9063];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Array of State Variables
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
statevar = [q; theta; qdot; thetadot];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Invoking ode
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
tic
% options = odeset('RelTol', 1e-3, 'AbsTol', 1e-6);
% [T, qT] = ode45(@(T, qT)simProcess(T, qT), Tspan, statevar, options);

T = [];
qT = [];
for t=Tspan
    T = [T; t];
    qT = [qT; transpose(statevar)];
    [statevar, statevardot] = simProcess(t, statevar);
    statevar = statevar + statevardot*Tsampling;
end

simTime=toc;disp(['simulation time: ', num2str(simTime)]);

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Ploting
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp('Plotting');
plotting;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% RMS error
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% s = size(qT);
% err = 0;
% for j=1:number_of_joint
%     for i=1:s(1)
%         temp = (0.5*sin((2*pi/4)*T(i)) - qT(i, j))^2;
%         err = err + temp;
%     end
%     err = double(sqrt(err/s(1)));
%     disp(['RMS error of joint ', num2str(j), ': ', num2str(err)]);
% end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Simulation Process
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [statevar, statevardot] = simProcess(t, statevar)
    global number_of_joint number_of_elastic_joint;
    global consig_plot f_e_plot tau_e_plot rd_plot thetad_plot qdotdot_plot thetadotdot_plot con_type consig_type rd_type Tsampling;
    global err_rd_plot err_theta_plot;
    global con_output_plot;
    global pe_plot;
    global obstable_enable;

    % Number of paramters in the operational space
    config_set_number_of_param_op_spa;

    persistent ctr_ticks consig rd_k_1 rddot_k_1 rddotdot_k_1 thetad_k err_theta con_output t_k_1;
    if isempty(ctr_ticks) || isempty(consig) ||...
     isempty(rd_k_1) || isempty(rddot_k_1) || isempty(rddotdot_k_1) ||...
     isempty(thetad_k) || isempty(err_theta) || isempty(t_k_1)
        consig = zeros(number_of_joint,1);
        ctr_ticks = 0;
        switch rd_type
            case DesiredSignalType.JointSpace
                rd_k_1 = zeros(number_of_joint,1);
                rddot_k_1 = zeros(number_of_joint,1);
                rddotdot_k_1 = zeros(number_of_joint,1);
            case DesiredSignalType.OperationalSpace
                rd_k_1 = zeros(3,4);
                rddot_k_1 = zeros(3,4);
                rddotdot_k_1 = zeros(3,4);
            otherwise
        end
        thetad_k = zeros(number_of_elastic_joint,1);
        err_theta = zeros(number_of_elastic_joint,1);
        con_output = {}; % create empty cell
        t_k_1 = 0;
    end

    % Recover coordinates and velocities, and compute acclerations
    q = statevar(1:number_of_joint,1);
    theta = statevar((number_of_joint+1):(number_of_joint+number_of_elastic_joint),1);
    qdot = statevar((number_of_joint+number_of_elastic_joint+1):(2*number_of_joint+number_of_elastic_joint),1);
    thetadot = statevar((2*number_of_joint+number_of_elastic_joint+1):(2*number_of_joint+2*number_of_elastic_joint),1);

    % Calculate position and orientation of the end-effector of the robot
    [pe, oe] = kinematics(q);

    % Limit the velocities
    config_limit_velocities;
    % Limit the angular positions
    config_limit_deviation;
    config_limit_positions;

    if(~isempty(qdotdot_plot))
        qdotdot = transpose(qdotdot_plot(end,:));
    else
        qdotdot = zeros(number_of_joint,1);
    end
    if(~isempty(thetadotdot_plot))
        thetadotdot = transpose(thetadotdot_plot(end,:));
    else
        thetadotdot = zeros(number_of_elastic_joint,1);
    end

    we = [0;0;0;0;0;0];
    if obstable_enable==true
        obs_dist = -0.15;
        if pe(1,1)< obs_dist
            we(1,1) = -200000*(pe(1,1)-obs_dist);
        end
    end

    % Desired signals
    switch rd_type
        case DesiredSignalType.JointSpace
            rd_k = [0.5*sin((2*pi/2)*t)
                    0.5*sin((2*pi/2)*t)
                    0.5*sin((2*pi/2)*t)
                    0.5*sin((2*pi/2)*t)
                    0.5*sin((2*pi/2)*t)
                    0.5*sin((2*pi/2)*t)];
            % rd_k = [0.5; 0.5; 0.5; 0.5; 0.5; 0.5];
        case DesiredSignalType.OperationalSpace
            % 0,-pi/4,pi
            % od_k = [-0.7071         0    0.7071
            %               0   -1.0000         0
            %          0.7071         0    0.7071];

            % 0,0,pi
            od_k = [-1.0000         0         0
                          0   -1.0000         0
                          0         0   1.0000];

            pd_k = [-0.2; 0; 0.2];
            rd_k = [od_k, pd_k];
        otherwise
    end

    % Calculate rddot_k and rddotdot_k
    if t>0
        if t ~= t_k_1
            delta_t = t - t_k_1;
            rddot_k = (rd_k - rd_k_1)./delta_t;
            rddotdot_k = (rddot_k - rddot_k_1)./delta_t;
        else
            rddot_k = rddot_k_1;
            rddotdot_k = rddotdot_k_1;
        end
    else
        switch rd_type
            case DesiredSignalType.JointSpace
                rddot_k = zeros(number_of_joint,1);
                rddotdot_k = zeros(number_of_joint,1);
            case DesiredSignalType.OperationalSpace
                rddot_k = zeros(3,4);
                rddotdot_k = zeros(3,4);
            otherwise
        end
    end
    rd_k_1 = rd_k;
    rddot_k_1 = rddot_k;
    rddotdot_k_1 = rddotdot_k;
    t_k_1 = t;

    % Calculate control signal and dynamic equations
    ctr_ticks = ctr_ticks + 1;
    if ctr_ticks >= 0.001/Tsampling % 1ms
        ctr_ticks = 0;
        [consig, con_output] = controller(con_type, q, qdot, qdotdot, theta, thetadot, thetadotdot, we, rd_k, rddot_k, rddotdot_k, t);
    end
    
    [qdotdot, thetadotdot, consig_sat, tau_m] = dynamics_lagrange(q, qdot, theta, thetadot, consig_type, consig, we);
    % [qdotdot, thetadotdot, consig_sat, tau_m] = dynamics_newton_euler(q, qdot, theta, thetadot, consig_type, consig, we);

    % Limit the accelerations
    config_limit_accelerations;

    switch rd_type
        case DesiredSignalType.JointSpace
            err_rd = rd_k - q;
        case DesiredSignalType.OperationalSpace
            err_rd = rd_k(1:3,4) - pe;
            eR = transpose(od_k)*oe;
        otherwise
    end

    is_con_output_empty = isempty(con_output);
    if ~is_con_output_empty
        thetad_k = con_output{1};
        err_theta = thetad_k - theta;
    end

    clc;
    switch rd_type
        case DesiredSignalType.JointSpace
            disp(['eqd: [', num2str(err_rd(:).'), ']']);
            disp(['qd: [', num2str(rd_k(:).'), ']']);
        case DesiredSignalType.OperationalSpace
            disp(['exd: [', num2str(err_rd(:).'), ']']);
            disp(['pd: [', num2str(rd_k(1:3,4).'), ']']);
            disp(['pe: [', num2str(pe(:).'), ']']);
        otherwise
    end
    disp(['q: [', num2str(q(:).'), ']']);
    disp(['qdot: [', num2str(qdot(:).'), ']']);
    disp(['qdotdot: [', num2str(qdotdot(:).'), ']']);
    disp(['ethetad: [', num2str(err_theta(:).'), ']']);
    disp(['thetad: [', num2str(thetad_k(:).'), ']']);
    disp(['theta: [', num2str(theta(:).'), ']']);
    disp(['thetadot: [', num2str(thetadot(:).'), ']']);
    disp(['thetadotdot: [', num2str(thetadotdot(:).'), ']']);
    disp(['tau_m: [', num2str(tau_m(:).'), ']']);
    disp(['consig_sat: [', num2str(consig_sat(:).'), ']']);
    disp(['consig: [', num2str(consig(:).'), ']']);
    disp(['we: [', num2str(we(:).'), ']']);
    % Display simulation time
    disp(['time: ', num2str(t)]);

    % Display debugging variables
    switch con_type
        case ControllerType.AdaptiveInverseDynamicsPositionController
        case ControllerType.AdaptiveRobust2LoopControl
            disp(' ');
            if ~is_con_output_empty
                disp(['uq_ct: [', num2str(con_output{2}(:).'), ']']);
                disp(['uq_ro: [', num2str(con_output{3}(:).'), ']']);
                disp(['uq_tr: [', num2str(con_output{4}(:).'), ']']);
                disp(['utheta_ct: [', num2str(con_output{5}(:).'), ']']);
                disp(['utheta_ro: [', num2str(con_output{6}(:).'), ']']);
                disp(['utheta_tr: [', num2str(con_output{7}(:).'), ']']);
            end
        case ControllerType.AdaptiveCartesianPositionControl
            disp(' ');
            if ~is_con_output_empty
                disp(['q_d_dot: [', num2str(con_output{2}(:).'), ']']);
                disp(['q_d_dotdot: [', num2str(con_output{3}(:).'), ']']);
            end
        case ControllerType.CartesianSpaceControlAndJointSpaceControl
            disp(' ');
            if ~is_con_output_empty
                disp(['qd: [', num2str(con_output{2}(:).'), ']']);
                disp(['was_inside_the_ball: [', num2str(con_output{3}), ']']);
                disp(['is_collision_detected: [', num2str(con_output{4}), ']']);
                disp(['collision_point: [', num2str(con_output{5}(:).'), ']']);
                disp(['pd: [', num2str(con_output{6}(:).'), ']']);
            end
        case ControllerType.ImpCtrlSecondOrderSlidingModeControl
            disp(' ');
            if ~is_con_output_empty
                disp(['wd: [', num2str(con_output{6}(:).'), ']']);
                disp(['sigma_1: [', num2str(con_output{2}(:).'), ']']);
                disp(['sigmadot_1: [', num2str(con_output{3}(:).'), ']']);
                disp(['sigma_2: [', num2str(con_output{4}(:).'), ']']);
                disp(['sigmadot_2: [', num2str(con_output{5}(:).'), ']']);
            end
        case ControllerType.ImpCtrlSlidingModeControl
            disp(' ');
            if ~is_con_output_empty
                disp(['wd: [', num2str(con_output{4}(:).'), ']']);
                disp(['sigma_1: [', num2str(con_output{2}(:).'), ']']);
                disp(['sigma_2: [', num2str(con_output{3}(:).'), ']']);
            end
        case ControllerType.ImpCtrlRo
            disp(' ');
            if ~is_con_output_empty
                disp(['fd: [', num2str(con_output{2}.'), ']']);
                disp(['epdot: [', num2str(con_output{3}(:).'), ']']);
                disp(['epdotdot: [', num2str(con_output{4}(:).'), ']']);
                disp(['u1: [', num2str(con_output{5}(:).'), ']']);
            end
        case ControllerType.IntCtrlRo
            disp(' ');
            if ~is_con_output_empty
                disp(['wd: [', num2str(con_output{2}(:).'), ']']);
                disp(['u1: [', num2str(con_output{3}(:).'), ']']);
                disp(['ep_dot: [', num2str(con_output{4}(:).'), ']']);
                disp(['ep_dotdot: [', num2str(con_output{5}(:).'), ']']);
                disp('Rd^T*Re:');
                disp(eR);
                disp(['eo: [', num2str(con_output{6}(:).'), ']']);
                disp(['eo_dot: [', num2str(con_output{7}(:).'), ']']);
                disp(['eo_dotdot: [', num2str(con_output{8}(:).'), ']']);
                disp(['delta_q: [', num2str(con_output{9}(:).'), ']']);
                disp(['qd: [', num2str(con_output{10}(:).'), ']']);
            end
        otherwise
    end

    % state variables and time derivative of state variables
    statevar = [q; theta; qdot; thetadot];
    statevardot = [qdot; thetadot; qdotdot; thetadotdot];

    % Save variables for ploting
    consig_plot = [consig_plot; transpose(consig_sat)];
    f_e_plot = [f_e_plot; transpose(we(1:3,1))];
    tau_e_plot = [tau_e_plot; transpose(we(4:6,1))];
    switch rd_type
        case DesiredSignalType.JointSpace
            rd_plot = [rd_plot; transpose(rd_k)];
        case DesiredSignalType.OperationalSpace
            rd_plot = [rd_plot; transpose(rd_k(1:3,4))];
        otherwise
    end
    qdotdot_plot = [qdotdot_plot; transpose(qdotdot)];
    thetadotdot_plot = [thetadotdot_plot; transpose(thetadotdot)];
            
    err_rd_plot = [err_rd_plot; transpose(err_rd)];

    thetad_plot = [thetad_plot; transpose(thetad_k)];
    err_theta_plot = [err_theta_plot; transpose(err_theta)];

    pe_plot = [pe_plot; transpose(pe)];

    % TK_plot = [TK_plot; TK];
    % Ug_plot = [Ug_plot; Ug];
    % Ue_plot = [Ue_plot; Ue];
    % E_plot = [E_plot; (TK + Ug + Ue)];

    switch con_type
        case ControllerType.AdaptiveInverseDynamicsPositionController
        case ControllerType.AdaptiveRobust2LoopControl
            if ~is_con_output_empty
                con_output_plot{1} = [con_output_plot{1}; transpose(con_output{2})]; % uq_ct
                con_output_plot{2} = [con_output_plot{2}; transpose(con_output{3})]; % uq_ro
                con_output_plot{3} = [con_output_plot{3}; transpose(con_output{4})]; % uq_tr
                con_output_plot{4} = [con_output_plot{4}; transpose(con_output{5})]; % utheta_ct
                con_output_plot{5} = [con_output_plot{5}; transpose(con_output{6})]; % utheta_ro
                con_output_plot{6} = [con_output_plot{6}; transpose(con_output{7})]; % utheta_tr
                con_output_plot{7} = [con_output_plot{7}; transpose(con_output{8})]; % PHI
            end
        case ControllerType.AdaptiveCartesianPositionControl
            if ~is_con_output_empty
                con_output_plot{1} = [con_output_plot{1}; transpose(con_output{2})]; % q_d_dot
                con_output_plot{2} = [con_output_plot{2}; transpose(con_output{3})]; % q_d_dotdot
            end
        case ControllerType.CartesianSpaceControlAndJointSpaceControl
            if ~is_con_output_empty
                con_output_plot{1} = [con_output_plot{1}; transpose(con_output{2})]; % qd
                con_output_plot{2} = [con_output_plot{2}; transpose(con_output{3})]; % was_inside_the_ball
                con_output_plot{3} = [con_output_plot{3}; transpose(con_output{4})]; % is_collision_detected
                con_output_plot{4} = [con_output_plot{4}; transpose(con_output{5})]; % collision_point
                con_output_plot{5} = [con_output_plot{5}; transpose(con_output{6})]; % pd
            end
        case ControllerType.ImpCtrlSecondOrderSlidingModeControl
            if ~is_con_output_empty
                con_output_plot{1} = [con_output_plot{1}; transpose(con_output{2})]; % sigma_1
                con_output_plot{2} = [con_output_plot{2}; transpose(con_output{3})]; % sigmadot_1
                con_output_plot{3} = [con_output_plot{3}; transpose(con_output{4})]; % sigma_2
                con_output_plot{4} = [con_output_plot{4}; transpose(con_output{5})]; % sigmadot_2
                con_output_plot{5} = [con_output_plot{5}; transpose(con_output{6})]; % wd
            end
        case ControllerType.ImpCtrlSlidingModeControl
            if ~is_con_output_empty
                con_output_plot{1} = [con_output_plot{1}; transpose(con_output{2})]; % sigma_1
                con_output_plot{2} = [con_output_plot{2}; transpose(con_output{3})]; % sigma_2
                con_output_plot{3} = [con_output_plot{3}; transpose(con_output{4})]; % wd
            end
        case ControllerType.ImpCtrlRo
            if ~is_con_output_empty
                con_output_plot{1} = [con_output_plot{1}; transpose(con_output{2})]; % wd
                con_output_plot{2} = [con_output_plot{2}; transpose(con_output{3})]; % epdot
                con_output_plot{3} = [con_output_plot{3}; transpose(con_output{4})]; % epdotdot
            end
        case ControllerType.IntCtrlRo
            if ~is_con_output_empty
                con_output_plot{1} = [con_output_plot{1}; transpose(con_output{2})]; % wd
                con_output_plot{2} = [con_output_plot{2}; transpose(con_output{3})]; % u1
                con_output_plot{3} = [con_output_plot{3}; transpose(con_output{4})]; % ep_dot
                con_output_plot{4} = [con_output_plot{4}; transpose(con_output{5})]; % ep_dotdot
                con_output_plot{5} = [con_output_plot{5}; transpose(con_output{6})]; % eo
                con_output_plot{6} = [con_output_plot{6}; transpose(con_output{7})]; % eo_dot
                con_output_plot{7} = [con_output_plot{7}; transpose(con_output{8})]; % eo_dotdot
                con_output_plot{8} = [con_output_plot{8}; transpose(con_output{9})]; % delta_q
                con_output_plot{9} = [con_output_plot{9}; transpose(con_output{10})]; % qd
            end
        otherwise
    end
end