clear all; clc; close all;
% Clean the storage matrices
file = fopen('controller_inverse_dyn_pos_control/current_stiffness_storage.m', 'wt');
fprintf(file, num2str(100));
fclose(file);

delete 'rms_storage.mat';
delete 'energy_storage.mat';
rms_error = [];
rms_torque = [];
rms_elas_ene = [];
rms_kin_ene = [];
save('controller_inverse_dyn_pos_control/rms_storage.mat', 'rms_error', 'rms_torque');
save('controller_inverse_dyn_pos_control/energy_storage.mat', 'rms_elas_ene', 'rms_kin_ene');

while(true)
    % load data
    clear all;
    current_stiffness = load('controller_inverse_dyn_pos_control/current_stiffness_storage.m');
    load(strcat('controller_inverse_dyn_pos_control/test_data/test_inverse_dyn_stiff_ERR_', num2str(current_stiffness), '.mat'));
    load('controller_inverse_dyn_pos_control/rms_storage.mat');
    load('controller_inverse_dyn_pos_control/energy_storage.mat');

    % RMS error
    s = size(qT);
    err = zeros(number_of_joint, 1);
    for j=1:number_of_joint
        for i=1:s(1)
            err(j,1) = err(j,1) + (0.5*sin((2*pi/4)*T(i)) - qT(i, j))^2;
        end
        err(j,1) = double(sqrt(err(j,1)/s(1)));
    end

    rms_error = [rms_error [stiffness; err]];

    % RMS torque
    s = size(consig_plot);
    torque = zeros(number_of_joint, 1);
    for j=1:number_of_joint
        for i=1:s(1)
            torque(j,1) = torque(j,1) + consig_plot(i,j)^2;
        end
        torque(j,1) = double(sqrt(torque(j,1)/s(1)));
    end

    rms_torque = [rms_torque [stiffness; torque]];

    % elastic potential energy
    s = size(Ue_plot);
    elas_ene = 0;
    for i=1:s(1)
        elas_ene = elas_ene + Ue_plot(i,1)^2;
    end
    elas_ene = double(sqrt(elas_ene/s(1)));

    rms_elas_ene = [rms_elas_ene [stiffness; elas_ene]];

    % kinetic energy
    s = size(TK_plot);
    kin_ene = 0;
    for i=1:s(1)
        kin_ene = kin_ene + TK_plot(i,1)^2;
    end
    kin_ene = double(sqrt(kin_ene/s(1)));

    rms_kin_ene = [rms_kin_ene [stiffness; kin_ene]];

    % prepare for the next loop
    save('controller_inverse_dyn_pos_control/rms_storage.mat', 'rms_error', 'rms_torque');
    save('controller_inverse_dyn_pos_control/energy_storage.mat', 'rms_elas_ene', 'rms_kin_ene');
    if(stiffness<1000)
        stiffness = stiffness + 50;
        file = fopen('controller_inverse_dyn_pos_control/current_stiffness_storage.m', 'wt');
        fprintf(file, num2str(stiffness));
        fclose(file);
    else
        break;
    end
end

figure('WindowState', 'maximized');
plot(rms_error(1,:), rms_error(2,:));
grid on;
hold on;
plot(rms_error(1,:), rms_error(3,:));
hold on;
plot(rms_error(1,:), rms_error(4,:));
hold on;
xlabel('Stiffness (Nm/rad)');
ylabel('RMS Error (rad)');
legend(strcat('$e_{q_{', num2str(1), '}}$'),...
       strcat('$e_{q_{', num2str(2), '}}$'),...
       strcat('$e_{q_{', num2str(3), '}}$'),...
       'Interpreter','latex','FontSize',12);

figure('WindowState', 'maximized');
plot(rms_torque(1,:), rms_torque(2,:));
grid on;
hold on;
plot(rms_torque(1,:), rms_torque(3,:));
hold on;
plot(rms_torque(1,:), rms_torque(4,:));
hold on;
xlabel('Stiffness (Nm/rad)');
ylabel('RMS Torque (Nm)');
legend(strcat('$\tau_{rms_{', num2str(1), '}}$'),...
       strcat('$\tau_{rms_{', num2str(2), '}}$'),...
       strcat('$\tau_{rms_{', num2str(3), '}}$'),...
       'Interpreter','latex','FontSize',12);

% clear all;
% load('controller_inverse_dyn_pos_control/energy_storage_RRE.mat')
% figure('WindowState', 'maximized');
% plot(rms_kin_ene(1,:), rms_kin_ene(2,:));
% grid on;
% hold on;
% clear all;
% load('controller_inverse_dyn_pos_control/energy_storage_RER.mat')
% plot(rms_kin_ene(1,:), rms_kin_ene(2,:));
% hold on;
% clear all;
% load('controller_inverse_dyn_pos_control/energy_storage_ERR.mat')
% plot(rms_kin_ene(1,:), rms_kin_ene(2,:));
% xlabel('Stiffness (Nm/rad)');
% ylabel('Energy');
% legend('kinetic energy, RRE',...
%        'kinetic energy, RER',...
%        'kinetic energy, ERR',...
%        'Interpreter','latex','FontSize',12);

% clear all;
% load('controller_inverse_dyn_pos_control/energy_storage_RRE.mat')
% figure('WindowState', 'maximized');
% plot(rms_elas_ene(1,:), rms_elas_ene(2,:));
% grid on;
% hold on;
% clear all;
% load('controller_inverse_dyn_pos_control/energy_storage_RER.mat')
% plot(rms_elas_ene(1,:), rms_elas_ene(2,:));
% hold on;
% clear all;
% load('controller_inverse_dyn_pos_control/energy_storage_ERR.mat')
% plot(rms_elas_ene(1,:), rms_elas_ene(2,:));
% xlabel('Stiffness (Nm/rad)');
% ylabel('Energy');
% legend('pot.ene elasticity, RRE',...
%        'pot.ene elasticity, RER',...
%        'pot.ene elasticity, ERR',...
%        'Interpreter','latex','FontSize',12);