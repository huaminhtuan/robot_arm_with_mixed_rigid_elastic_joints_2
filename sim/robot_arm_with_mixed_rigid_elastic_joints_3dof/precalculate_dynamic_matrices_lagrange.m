clc; clear all;
pause(0.5)

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Symbolic variables
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
tic;

% Number of joints
config_set_number_of_joints;

syms q [number_of_joint 1];
syms qdot [number_of_joint 1];
syms theta [number_of_elastic_joint 1];
syms thetadot [number_of_elastic_joint 1];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% System parameters
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Load system parameters
config_system_parameters;
config_system_kinematics;
config_soft_joints;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Jacobian matrices for the links
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Jacobian matrix for the translational movement of the links
% represented in frame 0
Jvl0_ = cell(1, number_of_joint);
for i=1:number_of_joint
    for k = 1:number_of_joint
        Jvl0_{i} = [Jvl0_{i} diff(Pl0_{i}, q(k))];
    end
    try
        Jvl0_{i} = simplify(Jvl0_{i}, 'Steps', 10);
    catch e
        fprintf(2,'%s\n',e.identifier);
        fprintf(2,'(Jvl0_{%d} matrix) %s\n', i ,e.message);
    end
end

% Jacobian matrix for the rotational movement of the links
% represented in frame i+1
Jwli_ = cell(1, number_of_joint);
for i=1:number_of_joint
    for k = 1:i
        Jwli_{i} = [Jwli_{i} H0_{k}(1:3,3)];
    end

    if i < number_of_joint % if not the last joint
        for k = (i+1):number_of_joint
            Jwli_{i} = [Jwli_{i} zeros(3,1)];
        end
    end

    Jwli_{i} = transpose(H0_{i+1}(1:3,1:3))*Jwli_{i};
    try
        Jwli_{i} = simplify(Jwli_{i}, 'Steps', 10);
    catch e
        fprintf(2,'%s\n',e.identifier);
        fprintf(2,'(Jwli_{%d} matrix) %s\n', i, e.message);
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Jacobian matrices for the motors
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Jacobian matrix for the translational movement of the motors
% represented in frame 0
Jvm0_ = cell(1, number_of_joint);
for i=1:number_of_joint
    for k = 1:number_of_joint
        Jvm0_{i} = [Jvm0_{i} diff(Pm0_{i}, q(k))];
    end
    try
        Jvm0_{i} = simplify(Jvm0_{i}, 'Steps', 10);
    catch e
        fprintf(2,'%s\n',e.identifier);
        fprintf(2,'(Jvm0_{%d} matrix) %s\n', i, e.message);
    end
end

% Jacobian matrix for the rotational movement of the motors
% represented in frame Mi
JwmMi_ = cell(1, number_of_joint);
for i=1:number_of_joint
    for k = 1:motor_coordinate_frame(i)
        JwmMi_{i} = [JwmMi_{i} H0_{k}(1:3,3)];
    end

    if motor_coordinate_frame(i)...
            < number_of_joint % if not the last joint 
        for k = (motor_coordinate_frame(i)+1):number_of_joint
            JwmMi_{i} = [JwmMi_{i} zeros(3,1)];
        end 
    end

    JwmMi_{i} = transpose(H0_M{i}(1:3,1:3))*JwmMi_{i};

    if is_soft_joint(i) == 0 % rigid joints
        JwmMi_{i}(:,i) = JwmMi_{i}(:,i) + zMim_{i}*nm_{i};
    end

    try
        JwmMi_{i} = simplify(JwmMi_{i}, 'Steps', 10);
    catch e
        fprintf(2,'%s\n',e.identifier);
        fprintf(2,'(JwmMi_{%d} matrix) %s\n', i, e.message);
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Mass matrices
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Links
M_l = sym(zeros(number_of_joint, number_of_joint));
for i=1:number_of_joint
    M_l = M_l + ml_{i}*transpose(Jvl0_{i})*Jvl0_{i}...
        + transpose(Jwli_{i})*Il_{i}*Jwli_{i};
end

% Motors
M_m = sym(zeros(number_of_joint, number_of_joint));
for i=1:number_of_joint
    M_m = M_m + mm_{i}*transpose(Jvm0_{i})*Jvm0_{i}...
        + transpose(JwmMi_{i})*Im_{i}*JwmMi_{i};
end

% Total
try
    M = simplify(M_l + M_m, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(M matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Inertia matrix B of the motors (reflected through the reduction ratios)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
B = sym(zeros(number_of_elastic_joint, number_of_elastic_joint));
k = 1;
for i=1:number_of_joint
    if is_soft_joint(i) == 1 % elastic joints
        B(k,k) = (nm_{i}^2)*Im_{i}(3,3);
        k = k+1;
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Inertial coupling matrix S
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
S = sym(zeros(number_of_joint, number_of_elastic_joint));
k = 1;
for i=1:number_of_joint
    if is_soft_joint(i) == 1 % elastic joints
        S(:,k) = nm_{i}*(Im_{i}(3,3))*transpose(JwmMi_{i})*zMim_{i};
        k = k+1;
    end
end

try
    S = simplify(S, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(S matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Coupling matrix C
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Mdot_q
Mdot_q_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Mdot_q_{i} = diff(M, q(i));
    try
        Mdot_q_{i} = simplify(Mdot_q_{i}, 'Steps', 10);
    catch e
        fprintf(2,'%s\n',e.identifier);
        fprintf(2,'(Mdot_q_{%d} matrix) %s\n', i, e.message);
    end
end

% Mdot
Mdot = sym(zeros(number_of_joint, number_of_joint));
for i=1:number_of_joint
    Mdot = Mdot + Mdot_q_{i}*qdot(i);
end

% C = Mdot(q) - (1/2)*qdot^T*(aMdot(q)/aq)
% C = Mdot;
% for i=1:number_of_joint
%     C(i,:) = C(i,:) - (1/2)*transpose(qdot)*(Mdot_q_{i});
% end

% try
%     C = simplify(C, 'Steps', 10);
% catch e
%     fprintf(2,'%s\n',e.identifier);
%     fprintf(2,'(C matrix) %s\n',e.message);
% end

% Calculate C matrix using Christoffel symbols of the first type
C = (1/2)*Mdot;
for i=1:number_of_joint
    for j=1:number_of_joint
        for k=1:number_of_joint
            C(i,j) = C(i,j) + (1/2)*(Mdot_q_{j}(i,k) - Mdot_q_{i}(j,k))*qdot(k);
        end
    end
end

try
    C = simplify(C, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(C matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Coupling matrix C1
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Sdot_q
Sdot_q_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Sdot_q_{i} = diff(S, q(i));
end

% Sdot
Sdot = zeros(number_of_joint, number_of_elastic_joint);
Sdot = sym(Sdot);
for i=1:number_of_joint
    Sdot = Sdot + Sdot_q_{i}*qdot(i);
end

% C1 = Sdot(q) - qdot^T*(aSdot(q)/aq)
C1 = Sdot;
for i=1:number_of_joint
    C1(i,:) = C1(i,:) - transpose(qdot)*(Sdot_q_{i});
end

try
    C1 = simplify(C1, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(C1 matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Coupling matrix  C2
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% C2 = Sdot(q)^T
C2 = transpose(Sdot);

try
    C2 = simplify(C2, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(C2 matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Gravity vector G
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
grav = [0;0;-g];
G = sym(zeros(number_of_joint, 1));
for i=1:number_of_joint
    G = G - ml_{i}*transpose(Jvl0_{i})*grav -...
     mm_{i}*transpose(Jvm0_{i})*grav;
end

try
    G = simplify(G, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(G matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Jacobian of the end-effector
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Jacobian matrix for the translational movement of the end-effector
% represented in frame 0
Pe0 = H0_{number_of_joint+1}(1:3,4);
Jve0 = [];
for i = 1:number_of_joint
    Jve0 = [Jve0 diff(Pe0, q(i))];
end
try
    Jve0 = simplify(Jve0, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(Jve0 matrix) %s\n', e.message);
end

% Jacobian matrix for the rotational movement of the end-effector
% represented in frame 0
Jwe0 = [];
for i = 1:number_of_joint
    Jwe0 = [Jwe0 H0_{i}(1:3,3)];
end

try
    Jwe0 = simplify(Jwe0, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(Jwe0 matrix) %s\n', e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Save the matrices
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
delete 'dynamic_matrices.mat';
save('dynamic_matrices', 'M', 'B', 'S', 'C', 'C1', 'C2', 'G', 'Jve0', 'Jwe0',...
    'Jvl0_', 'Jwli_', 'Jvm0_', 'JwmMi_', 'Mdot_q_', 'Mdot', 'Sdot_q_', 'Sdot');
toc