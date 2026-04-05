%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Global variables
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
global number_of_joint number_of_elastic_joint;
config_set_number_of_joints;
config_soft_joints;

global consig_plot f_e_plot tau_e_plot rd_plot thetad_plot qdotdot_plot thetadotdot_plot Tsampling;
global err_rd_plot err_theta_plot;
global TK_plot Ug_plot Ue_plot E_plot E_change_plot;
consig_plot = [];
f_e_plot = [];
tau_e_plot = [];
rd_plot = [];
thetad_plot = [];
qdotdot_plot = [];
thetadotdot_plot = [];
err_rd_plot = [];
err_theta_plot = [];
TK_plot = [];
Ug_plot = [];
Ue_plot = [];
E_plot = [];
E_change_plot = [];

global pe_plot;
pe_plot = [];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Define constants and load dynamic matrices
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
Tfinal = 5;
Tsampling = 0.0001;
Tspan = 0:Tsampling:Tfinal; % Time span

% Type of controllers
global con_type consig_type;
% List of available controllers:
% InverseDynamicsPositionController
% AdaptiveInverseDynamicsPositionController
con_type = ControllerType.InverseDynamicsPositionController;

% Type of desired signals
global rd_type

% Array for plotting special variables
global con_output_plot;
con_output_plot = {};

switch con_type
    case ControllerType.InverseDynamicsPositionController
    case ControllerType.AdaptiveInverseDynamicsPositionController
    otherwise
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Initialization
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Initialize controllers
switch con_type
    case ControllerType.InverseDynamicsPositionController
        consig_type = ControlSignalType.Torque;
        rd_type = DesiredSignalType.JointSpace;
    case ControllerType.AdaptiveInverseDynamicsPositionController
        consig_type = ControlSignalType.Torque;
        rd_type = DesiredSignalType.JointSpace;
    otherwise
end

q = [pi/2; pi/2; pi/2];
qdot = [0; 0; 0];
k = 1;
for i=1:number_of_joint
    if is_soft_joint(i) == 1 % elastic joints
        theta(k) = q(i);
        k = k+1;
    else % rigid joints
    end
end
thetadot = 0;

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
% plotting;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% RMS error
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
s = size(qT);
err = 0;
for j=1:number_of_joint
    for i=1:s(1)
        temp = (0.5*sin((2*pi/4)*T(i)) - qT(i, j))^2;
        err = err + temp;
    end
    err = double(sqrt(err/s(1)));
    disp(['RMS error of joint ', num2str(j), ': ', num2str(err)]);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Simulation Process
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [statevar, statevardot] = simProcess(t, statevar)
    global number_of_joint number_of_elastic_joint;
    global consig_plot f_e_plot tau_e_plot rd_plot thetad_plot qdotdot_plot thetadotdot_plot con_type consig_type rd_type Tsampling;
    global err_rd_plot err_theta_plot;
    global con_output_plot;
    global pe_plot;
    global TK_plot Ug_plot Ue_plot E_plot E_change_plot;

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
                rd_k_1 = zeros(number_of_par_ana,1);
                rddot_k_1 = zeros(number_of_par_ana,1);
                rddotdot_k_1 = zeros(number_of_par_ana,1);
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
    pe = kinematics(q);
    pe = pe(1:number_of_par_ana,1);

    % Limit the velocities
    % config_limit_velocities;
    % Limit the angular positions
    % config_limit_deviation;
    % config_limit_positions;

    if(~isempty(qdotdot_plot))
        qdotdot = transpose(qdotdot_plot(end,:));
    else
        qdotdot = zeros(number_of_joint,1);
    end
    if(~isempty(thetadotdot_plot))
        thetadotdot = transpose(thetadotdot_plot(end-number_of_elastic_joint+1:end));
    else
        thetadotdot = zeros(number_of_elastic_joint,1);
    end

    we = [0;0;0;0;0;0];

    % Desired signals
    switch rd_type
        case DesiredSignalType.JointSpace
            rd_k = [0.5*sin((2*pi/2)*t)
                    0.5*sin((2*pi/2)*t)
                    0.5*sin((2*pi/2)*t)];
            % rd_k = [0.5; 0.5; 0.5];
        case DesiredSignalType.OperationalSpace
            rd_k = [-0.1; 0; 0.1];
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
                rddot_k = zeros(number_of_par_ana,1);
                rddotdot_k = zeros(number_of_par_ana,1);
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
    [qdotdot, thetadotdot, consig_sat, tau_m, TK, Ug, Ue] = dynamics_lagrange(q, qdot, theta, thetadot, consig_type, consig, we);
    % [qdotdot, thetadotdot, consig_sat, tau_m] = dynamics_newton_euler(q, qdot, theta, thetadot, consig_type, consig, we);

    % Limit the accelerations
    % config_limit_accelerations;

    switch rd_type
        case DesiredSignalType.JointSpace
            err_rd = rd_k - q;
        case DesiredSignalType.OperationalSpace
            err_rd = rd_k - xe;
        otherwise
    end

    is_con_output_empty = isempty(con_output);
    if ~is_con_output_empty
        thetad_k = con_output{end};
        err_theta = thetad_k - theta;
    end

    clc;
    switch rd_type
        case DesiredSignalType.JointSpace
            disp(['eqd: [', num2str(err_rd(:).'), ']']);
            disp(['qd: [', num2str(rd_k(:).'), ']']);
        case DesiredSignalType.OperationalSpace
            disp(['exd: [', num2str(err_rd(:).'), ']']);
            disp(['pd: [', num2str(rd_k(:).'), ']']);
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
        case ControllerType.InverseDynamicsPositionController
        case ControllerType.AdaptiveInverseDynamicsPositionController
        otherwise
    end

    % state variables and time derivative of state variables
    statevar = [q; theta; qdot; thetadot];
    statevardot = [qdot; thetadot; qdotdot; thetadotdot];

    % Save variables for ploting
    consig_plot = [consig_plot; transpose(consig_sat)];
    f_e_plot = [f_e_plot; transpose(we(1:3,1))];
    tau_e_plot = [tau_e_plot; transpose(we(4:6,1))];
    rd_plot = [rd_plot; transpose(rd_k)];
    qdotdot_plot = [qdotdot_plot; transpose(qdotdot)];
    thetadotdot_plot = [thetadotdot_plot; transpose(thetadotdot)];
            
    err_rd_plot = [err_rd_plot; transpose(err_rd)];

    thetad_plot = [thetad_plot; transpose(thetad_k)];
    err_theta_plot = [err_theta_plot; transpose(err_theta)];

    pe_plot = [pe_plot; transpose(pe)];

    TK_plot = [TK_plot; TK];
    Ug_plot = [Ug_plot; Ug];
    Ue_plot = [Ue_plot; Ue];
    E = TK + Ug + Ue;
    E_plot = [E_plot; E];

    persistent E0;
    if isempty(E0)
        if t==0
            E0 = TK + Ug + Ue;
        end
    end

    E_change = log10((abs(E-E0))/E0);
    E_change_plot = [E_change_plot; E_change];

    switch con_type
        case ControllerType.InverseDynamicsPositionController
        case ControllerType.AdaptiveInverseDynamicsPositionController
        otherwise
    end
end