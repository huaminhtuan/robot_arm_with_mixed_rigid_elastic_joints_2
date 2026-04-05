clc; clear all;
pause(0.5)

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Symbolic variables
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
tic;

% Number of joints
config_set_number_of_joints;

% Number of paramters in the operational space
config_set_number_of_param_op_spa;

syms q [number_of_joint 1];
syms qdot [number_of_joint 1];
syms qdotdot [number_of_joint 1];
syms theta [number_of_elastic_joint 1];
syms thetadot [number_of_elastic_joint 1];
syms thetadotdot [number_of_elastic_joint 1];

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% System parameters
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Load system parameters
estimate_system_parameters;
config_system_kinematics;
config_soft_joints;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Dynamic parameters
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp("Dynamic parameters");
% Concentrated mass of the augumented link
m_ = cell(1, number_of_joint);
for i=1:number_of_joint
    m_{i} = ml_hat_{i};
    for k=1:number_of_joint
        if motor_coordinate_frame(k) == i
            m_{i} = m_{i} + mm_hat_{k};
        end
    end
end

% Express position vectors in frame i+1
Pl_ip1_{i} = cell(1, number_of_joint);
Pm_ip1_{i} = cell(1, number_of_joint);
PO_ip1_{i} = cell(1, number_of_joint);
for i=1:number_of_joint
    Pl_ip1_{i} = transpose(H0_{i+1}(1:3,1:3))*Pl0_{i};
    Pm_ip1_{i} = transpose(H0_{motor_coordinate_frame(i)+1}(1:3,1:3))*Pm0_{i};
    PO_ip1_{i} = transpose(H0_{i+1}(1:3,1:3))*PO0_{i};
    try
        Pl_ip1_{i} = simplify(Pl_ip1_{i});
    end

    try
        Pm_ip1_{i} = simplify(Pm_ip1_{i});
    end

    try
        PO_ip1_{i} = simplify(PO_ip1_{i});
    end
end

Pc_ip1_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Pc_ip1_{i} = (ml_hat_{i}/m_{i})*Pl_ip1_{i};
    for k=1:number_of_joint
        if motor_coordinate_frame(k) == i
            Pc_ip1_{i} = Pc_ip1_{i} + (mm_hat_{k}/m_{i})*Pm_ip1_{k};
        end
    end

    try
        Pc_ip1_{i} = simplify(Pc_ip1_{i});
    end
end

% Kinematic vectors 
rcli_ = cell(1, number_of_joint);
rcmi_ = cell(1, number_of_joint);
rOCi_ = cell(1, number_of_joint);
mrOC_ = cell(1, number_of_joint);
r_Oip1_Ci_ = cell(1, number_of_joint);
r_Oi_Oip1_ = cell(1, number_of_joint);

for i=1:number_of_joint
    rcli_{i} = Pl_ip1_{i} - Pc_ip1_{i};
    try
        rcli_{i} = simplify(rcli_{i});
    end

    if motor_coordinate_frame(i) == 0
        rcmi_{i} = zeros(3,1);
    else
        rcmi_{i} = Pm_ip1_{i} - Pc_ip1_{motor_coordinate_frame(i)};
        try
            rcmi_{i} = simplify(rcmi_{i});
        end
    end

    rOCi_{i} = Pc_ip1_{i} - PO_ip1_{i};
    try
        rOCi_{i} = simplify(rOCi_{i});
    end

    mrOC_{i} = m_{i}*rOCi_{i};
    try
        mrOC_{i} = simplify(mrOC_{i});
    end

    if i==number_of_joint
        r_Oip1_Ci_{i} = Pc_ip1_{i} - transpose(H0_{i+1}(1:3,1:3))*PO0_{i+1};
        r_Oi_Oip1_{i} = transpose(H0_{i+1}(1:3,1:3))*PO0_{i+1} - PO_ip1_{i};
    else
        Rip1_ip2 = transpose(H0_{i+1}(1:3,1:3))*H0_{i+2}(1:3,1:3);
        r_Oip1_Ci_{i} = Pc_ip1_{i} - Rip1_ip2*PO_ip1_{i+1};
        r_Oi_Oip1_{i} = Rip1_ip2*PO_ip1_{i+1} - PO_ip1_{i};
    end
    try
        r_Oip1_Ci_{i} = simplify(r_Oip1_Ci_{i});
    end

    try
        r_Oi_Oip1_{i} = simplify(r_Oi_Oip1_{i});
    end
end

% Inertia tensor of the augumented link
Ibari_ = cell(1, number_of_joint);
IbarOi_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Srli = [ 0           -rcli_{i}(3)  rcli_{i}(2)
             rcli_{i}(3)  0           -rcli_{i}(1)
            -rcli_{i}(2)  rcli_{i}(1)  0];

    Ibarli = ml_hat_{i}*transpose(Srli)*Srli + Il_hat_{i};

    Ibarmi = zeros(3, 3);
    for k=1:number_of_joint
        if motor_coordinate_frame(k) == i
            Srmk = [ 0           -rcmi_{k}(3)  rcmi_{k}(2)
                     rcmi_{k}(3)  0           -rcmi_{k}(1)
                    -rcmi_{k}(2)  rcmi_{k}(1)  0];
            RMk_ip1 = transpose(H0_M{k}(1:3,1:3))*H0_{i+1}(1:3,1:3);

            Ibarmi = Ibarmi + mm_hat_{k}*transpose(Srmk)*Srmk + transpose(RMk_ip1)*Im_hat_{k}*RMk_ip1;
        end
    end

    Ibari_{i} = Ibarli + Ibarmi;
    try
        Ibari_{i} = simplify(Ibari_{i});
    end

    Sroci = [           0 -rOCi_{i}(3)  rOCi_{i}(2)
              rOCi_{i}(3)            0 -rOCi_{i}(1)
             -rOCi_{i}(2)  rOCi_{i}(1)            0];
    IbarOi_{i} = m_{i}*transpose(Sroci)*Sroci + Ibari_{i};
    try
        IbarOi_{i} = simplify(IbarOi_{i});
    end
end

% Inertia of motors
Imzz_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Imzz_{i} = Im_hat_{i}(3, 3);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Jacobian matrices
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp("Jacobian matrices");
% Jacobian matrix for the translational movement of origin of frame i
% represented in frame i+1
JvOi_ = cell(1, number_of_joint);
for i=1:number_of_joint
    for k = 1:number_of_joint
        JvOi_{i} = [JvOi_{i} diff(PO0_{i}, q(k))];
    end

    JvOi_{i} = transpose(H0_{i+1}(1:3,1:3))*JvOi_{i};

    try
        JvOi_{i} = simplify(JvOi_{i}, 'Steps', 10);
    catch e
        fprintf(2,'%s\n',e.identifier);
        fprintf(2,'(JvOi_{%d} matrix) %s\n', i ,e.message);
    end
end

% Jacobian matrix for the rotational movement of origin of frame i
% represented in frame i+1
JwOi_ = cell(1, number_of_joint);
for i=1:number_of_joint
    for k = 1:i
        JwOi_{i} = [JwOi_{i} H0_{k}(1:3,3)];
    end

    if i < number_of_joint % if not the last joint
        for k = (i+1):number_of_joint
            JwOi_{i} = [JwOi_{i} zeros(3,1)];
        end
    end

    JwOi_{i} = transpose(H0_{i+1}(1:3,1:3))*JwOi_{i};
    try
        JwOi_{i} = simplify(JwOi_{i}, 'Steps', 10);
    catch e
        fprintf(2,'%s\n',e.identifier);
        fprintf(2,'(JwOi_{%d} matrix) %s\n', i, e.message);
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Inertia matrices
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp("Inertia matrices");
M_hat = sym(zeros(number_of_joint, number_of_joint));
MJ_hat = sym(zeros(number_of_joint, number_of_joint));
Mc_hat = sym(zeros(number_of_joint, number_of_joint));
MC_hat = sym(zeros(number_of_joint, number_of_joint));
MI_hat = sym(zeros(number_of_joint, number_of_joint));
for i=1:number_of_joint
    Smr = [        0    -mrOC_{i}(3)  mrOC_{i}(2)
            mrOC_{i}(3)            0 -mrOC_{i}(1)
           -mrOC_{i}(2)  mrOC_{i}(1)            0];

    IOi = [IbarOi_{i}(1,1) IbarOi_{i}(1,2) IbarOi_{i}(1,3)
           IbarOi_{i}(2,1) IbarOi_{i}(2,2) IbarOi_{i}(2,3)
           IbarOi_{i}(3,1) IbarOi_{i}(2,3) IbarOi_{i}(3, 3)];
    MJ_hat = MJ_hat + m_(i)*transpose(JvOi_{i})*JvOi_{i} - transpose(JvOi_{i})*Smr*JwOi_{i}...
        - transpose(transpose(JvOi_{i})*Smr*JwOi_{i}) + transpose(JwOi_{i})*IOi*JwOi_{i};

    if is_soft_joint(i) == 0 % rigid joints
        if motor_coordinate_frame(i) ~= 0
            zim = transpose(H0_{motor_coordinate_frame(i)+1}(1:3,1:3))*H0_M{i}(1:3,1:3)*zMim_{i};
            Mc_hat(i,:) = nm_{i}*Imzz_{i}*transpose(zim)*JwOi_{motor_coordinate_frame(i)};
        end

        MI_hat(i,i) = (nm_{i}^2)*Imzz_{i};
    end
end

try
    MJ_hat = simplify(MJ_hat, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(MJ_hat matrix) %s\n',e.message);
end

try
    Mc_hat = simplify(Mc_hat, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(Mc_hat matrix) %s\n',e.message);
end

try
    MI_hat = simplify(MI_hat, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(MI_hat matrix) %s\n',e.message);
end

MC_hat = Mc_hat + transpose(Mc_hat);
MJC_hat = MJ_hat + MC_hat;
M_hat = MJ_hat + MC_hat + MI_hat;
try
    M_hat = simplify(M_hat, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(M_hat matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Inertia matrix B_hat of the motors (reflected through the reduction ratios)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp("B_hat");
B_hat = sym(zeros(number_of_elastic_joint, number_of_elastic_joint));
k = 1;
for i=1:number_of_joint
    if is_soft_joint(i) == 1 % elastic joints
        B_hat(k,k) = (nm_{i}^2)*Imzz_{i};
        k = k+1;
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Inertial coupling matrix S_hat
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp("S_hat");
S_hat = sym(zeros(number_of_joint, number_of_elastic_joint));
k = 1;
for i=1:number_of_joint
    if is_soft_joint(i) == 1 % elastic joints
        if motor_coordinate_frame(i) ~= 0
            zim = transpose(H0_{motor_coordinate_frame(i)+1}(1:3,1:3))*H0_M{i}(1:3,1:3)*zMim_{i};
            S_hat(:,k) = nm_{i}*Imzz_{i}*transpose(JwOi_{motor_coordinate_frame(i)})*zim;
        end
        k = k+1;
    end
end

try
    S_hat = simplify(S_hat, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(S_hat matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Coupling matrix C_hat
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp("C_hat");
% Mdot_q
Mdot_q_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Mdot_q_{i} = diff(M_hat, q(i));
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

% C_hat = Mdot(q) - (1/2)*qdot^T*(aMdot(q)/aq)
% C_hat = Mdot;
% for i=1:number_of_joint
%     C_hat(i,:) = C_hat(i,:) - (1/2)*transpose(qdot)*(Mdot_q_{i});
% end

% try
%     C_hat = simplify(C_hat, 'Steps', 10);
% catch e
%     fprintf(2,'%s\n',e.identifier);
%     fprintf(2,'(C_hat matrix) %s\n',e.message);
% end

% Calculate C_hat matrix using Christoffel symbols of the first type
C_hat = (1/2)*Mdot;
for i=1:number_of_joint
    for j=1:number_of_joint
        for k=1:number_of_joint
            C_hat(i,j) = C_hat(i,j) + (1/2)*(Mdot_q_{j}(i,k) - Mdot_q_{i}(j,k))*qdot(k);
        end
    end
end

try
    C_hat = simplify(C_hat, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(C_hat matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Coupling matrix C1_hat
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp("C1_hat");
% Sdot_q
Sdot_q_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Sdot_q_{i} = diff(S_hat, q(i));
end

% Sdot
Sdot = zeros(number_of_joint, number_of_elastic_joint);
Sdot = sym(Sdot);
for i=1:number_of_joint
    Sdot = Sdot + Sdot_q_{i}*qdot(i);
end

% C1_hat = Sdot(q) - qdot^T*(aSdot(q)/aq)
C1_hat = Sdot;
for i=1:number_of_joint
    C1_hat(i,:) = C1_hat(i,:) - transpose(qdot)*(Sdot_q_{i});
end

try
    C1_hat = simplify(C1_hat, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(C1_hat matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Coupling matrix C2_hat
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp("C2_hat");
% C2_hat = Sdot(q)^T
C2_hat = transpose(Sdot);

try
    C2_hat = simplify(C2_hat, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(C2_hat matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Gravity vector G_hat
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp("G_hat");
grav_0 = [0;0;-g];
G_hat = sym(zeros(number_of_joint, 1));

for i=1:number_of_joint
    Smr = [        0    -mrOC_{i}(3)  mrOC_{i}(2)
            mrOC_{i}(3)            0 -mrOC_{i}(1)
           -mrOC_{i}(2)  mrOC_{i}(1)            0];
    G_hat = G_hat - (m_(i)*transpose(JvOi_{i}) - transpose(JwOi_{i})*transpose(Smr))*transpose(H0_{i+1}(1:3,1:3))*grav_0;
end

try
    G_hat = simplify(G_hat, 'Steps', 10);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(G_hat matrix) %s\n',e.message);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Jacobian of the end-effector
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
disp("Je");
% Jacobian matrix for the translational movement of the end-effector
% represented in frame 0
Pe0 = H0_{number_of_joint+1}(1:3,4);
Jve0 = [];
for i = 1:number_of_joint
    Jve0 = [Jve0 diff(Pe0, q(i))];
end
try
    Jve0 = simplify(Jve0, 'Steps', 50);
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
    Jwe0 = simplify(Jwe0, 'Steps', 50);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(Jwe0 matrix) %s\n', e.message);
end

% Geometric Jacobian
Je = [Jve0];

% Derivative of geometric Jacobian
% Jedot_q
disp("Jedot");
Jedot_q_ = cell(1, number_of_joint);
for i=1:number_of_joint
    Jedot_q_{i} = diff(Je, q(i));
    try
        Jedot_q_{i} = simplify(Jedot_q_{i}, 'Steps', 10);
    catch e
        fprintf(2,'%s\n',e.identifier);
        fprintf(2,'(Jedot_q_{%d} matrix) %s\n', i, e.message);
    end
end

% Jedot
Jedot = sym(zeros(3, number_of_joint));
for i=1:number_of_joint
    Jedot = Jedot + Jedot_q_{i}*qdot(i);
end
try
    Jedot = simplify(Jedot, 'Steps', 50);
catch e
    fprintf(2,'%s\n',e.identifier);
    fprintf(2,'(Jedot matrix) %s\n', e.message);
end


% % Transformation matrix
% disp("Ta");
% Ta = eye(number_of_par_geo,number_of_par_ana);
% Ta_inv = eye(number_of_par_ana,number_of_par_geo);

% % Analytical Jacobian
% disp("Ja");
% Ja = Ta_inv*Je;

% % Derivative of analytical Jacobian
% % Jadot_q
% disp("Jadot");
% Jadot_q_ = cell(1, number_of_joint);
% for i=1:number_of_joint
%     Jadot_q_{i} = diff(Ja, q(i));
%     try
%         Jadot_q_{i} = simplify(Jadot_q_{i}, 'Steps', 10);
%     catch e
%         fprintf(2,'%s\n',e.identifier);
%         fprintf(2,'(Jadot_q_{%d} matrix) %s\n', i, e.message);
%     end
% end

% % Jadot
% Jadot = sym(zeros(number_of_par_ana, number_of_joint));
% for i=1:number_of_joint
%     Jadot = Jadot + Jadot_q_{i}*qdot(i);
% end
% try
%     Jadot = simplify(Jadot, 'Steps', 50);
% catch e
%     fprintf(2,'%s\n',e.identifier);
%     fprintf(2,'(Jadot matrix) %s\n', e.message);
% end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Save the matrices
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
filename = 'controller_imp_smc/estimated_dynamic_matrices.mat';
delete(filename);
save(filename,...
    'M_hat', 'MJ_hat', 'MC_hat', 'MJC_hat', 'MI_hat', 'B_hat', 'S_hat', 'C_hat', 'C1_hat', 'C2_hat', 'G_hat',...
    'Imzz_', 'Je', 'Jedot');

filename = 'controller_imp_smc/estimated_dynamic_matrices.m';
delete(filename);

file = fopen(filename, 'wt');

fprintf(file, strcat('M_hat = zeros(', num2str(number_of_joint), ',', num2str(number_of_joint), ');\n'));
for i=1:number_of_joint
    for j=1:number_of_joint
        fprintf(file, strcat('M_hat(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(M_hat(i,j)));
    end
end

fprintf(file, '\n');

fprintf(file, strcat('S_hat = zeros(', num2str(number_of_joint), ',', num2str(number_of_elastic_joint), ');\n'));
for i=1:number_of_joint
    for j=1:number_of_elastic_joint
        fprintf(file, strcat('S_hat(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(S_hat(i,j)));
    end
end

fprintf(file, '\n');

fprintf(file, strcat('B_hat = zeros(', num2str(number_of_elastic_joint), ',', num2str(number_of_elastic_joint), ');\n'));
for i=1:number_of_elastic_joint
    fprintf(file, strcat('B_hat(', num2str(i), ',', num2str(i), ')', ' = %s;\n'), char(B_hat(i,i)));
end

fprintf(file, '\n');

fprintf(file, strcat('C_hat = zeros(', num2str(number_of_joint), ',', num2str(number_of_joint), ');\n'));
for i=1:number_of_joint
    for j=1:number_of_joint
        fprintf(file, strcat('C_hat(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(C_hat(i,j)));
    end
end

fprintf(file, '\n');

fprintf(file, strcat('C1_hat = zeros(', num2str(number_of_joint), ',', num2str(number_of_elastic_joint), ');\n'));
for i=1:number_of_joint
    for j=1:number_of_elastic_joint
        fprintf(file, strcat('C1_hat(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(C1_hat(i,j)));
    end
end

fprintf(file, '\n');

fprintf(file, strcat('C2_hat = zeros(', num2str(number_of_elastic_joint), ',', num2str(number_of_joint), ');\n'));
for i=1:number_of_elastic_joint
    for j=1:number_of_joint
        fprintf(file, strcat('C2_hat(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(C2_hat(i,j)));
    end
end

fprintf(file, '\n');

fprintf(file, strcat('G_hat = zeros(', num2str(number_of_joint), ', 1);\n'));
for i=1:number_of_joint
    fprintf(file, strcat('G_hat(', num2str(i), ', 1) = %s;\n'), char(G_hat(i,1)));
end

fprintf(file, '\n');

fprintf(file, strcat('Je = zeros(', num2str(3), ',', num2str(number_of_joint), ');\n'));
for i=1:3
    for j=1:number_of_joint
        fprintf(file, strcat('Je(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(Je(i,j)));
    end
end

fprintf(file, '\n');

fprintf(file, strcat('Jedot = zeros(', num2str(3), ',', num2str(number_of_joint), ');\n'));
for i=1:3
    for j=1:number_of_joint
        fprintf(file, strcat('Jedot(', num2str(i), ',', num2str(j), ')', ' = %s;\n'), char(Jedot(i,j)));
    end
end

fclose(file);

file = fopen(filename,'r');
f=fread(file,'*char')';
fclose(file);

for i=1:number_of_joint
    f = regexprep(f, strcat('q', num2str(i)), strcat('q_k(', num2str(i), ')'));
    f = regexprep(f, strcat('qdot', num2str(i)), strcat('qdot_k(', num2str(i), ')'));
end

file  = fopen(filename,'w');
fprintf(file,'%s',f);
fclose(file);

toc