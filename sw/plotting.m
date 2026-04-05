close all;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Input prefix and folder
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
is_saved = 'n';
% is_saved = input('Save? (y/n): ', 's');
if strcmp(is_saved, 'y')
    prefix = input('Prefix: ', 's');
    save_folder = input('Folder to save: ', 's');

    save_dir = strcat('../../project/img/exp/', save_folder);
    if ~exist(save_dir, 'dir')
       mkdir(save_dir);
    end

    save_dir_and_prefix = strcat('../../project/img/exp/', save_folder, '/', prefix);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Constants
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
number_of_joint = 6;
number_of_elastic_joint = 3;
total_num_joint = number_of_joint+number_of_elastic_joint;
estimate_system_parameters;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting pe and pd
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
s = size(q_plot);
Tfinal = s(1)*0.02;
T = 0:(Tfinal/(s(1)-1)):Tfinal;

pe_plot = [];
pedot_plot = [];
pedotdot_plot = [];

for i=1:s(1)
    pe = [l2*cos(q_plot(i,1))*cos(q_plot(i,2)) - l4*(cos(q_plot(i,1))*cos(q_plot(i,2))*cos(q_plot(i,3)) - cos(q_plot(i,1))*sin(q_plot(i,2))*sin(q_plot(i,3))) + l5*sin(q_plot(i,6))*(cos(q_plot(i,4))*sin(q_plot(i,1)) - sin(q_plot(i,4))*(cos(q_plot(i,1))*cos(q_plot(i,2))*sin(q_plot(i,3)) + cos(q_plot(i,1))*cos(q_plot(i,3))*sin(q_plot(i,2)))) + l5*cos(q_plot(i,6))*(sin(q_plot(i,5))*(sin(q_plot(i,1))*sin(q_plot(i,4)) + cos(q_plot(i,4))*(cos(q_plot(i,1))*cos(q_plot(i,2))*sin(q_plot(i,3)) + cos(q_plot(i,1))*cos(q_plot(i,3))*sin(q_plot(i,2)))) - cos(q_plot(i,5))*(cos(q_plot(i,1))*cos(q_plot(i,2))*cos(q_plot(i,3)) - cos(q_plot(i,1))*sin(q_plot(i,2))*sin(q_plot(i,3)))) - l3*cos(q_plot(i,1))*cos(q_plot(i,2))*sin(q_plot(i,3)) - l3*cos(q_plot(i,1))*cos(q_plot(i,3))*sin(q_plot(i,2))
          l4*(sin(q_plot(i,1))*sin(q_plot(i,2))*sin(q_plot(i,3)) - cos(q_plot(i,2))*cos(q_plot(i,3))*sin(q_plot(i,1))) + l2*cos(q_plot(i,2))*sin(q_plot(i,1)) - l5*sin(q_plot(i,6))*(cos(q_plot(i,1))*cos(q_plot(i,4)) + sin(q_plot(i,4))*(cos(q_plot(i,2))*sin(q_plot(i,1))*sin(q_plot(i,3)) + cos(q_plot(i,3))*sin(q_plot(i,1))*sin(q_plot(i,2)))) - l5*cos(q_plot(i,6))*(sin(q_plot(i,5))*(cos(q_plot(i,1))*sin(q_plot(i,4)) - cos(q_plot(i,4))*(cos(q_plot(i,2))*sin(q_plot(i,1))*sin(q_plot(i,3)) + cos(q_plot(i,3))*sin(q_plot(i,1))*sin(q_plot(i,2)))) - cos(q_plot(i,5))*(sin(q_plot(i,1))*sin(q_plot(i,2))*sin(q_plot(i,3)) - cos(q_plot(i,2))*cos(q_plot(i,3))*sin(q_plot(i,1)))) - l3*cos(q_plot(i,2))*sin(q_plot(i,1))*sin(q_plot(i,3)) - l3*cos(q_plot(i,3))*sin(q_plot(i,1))*sin(q_plot(i,2))
                                                                                                                                                           l0 + l1 + l3*cos(q_plot(i,2) + q_plot(i,3)) - l4*sin(q_plot(i,2) + q_plot(i,3)) + l2*sin(q_plot(i,2)) - (l5*cos(q_plot(i,2) + q_plot(i,3))*cos(q_plot(i,4) + q_plot(i,6)))/2 + (l5*cos(q_plot(i,4) - q_plot(i,6))*cos(q_plot(i,2) + q_plot(i,3)))/2 - l5*sin(q_plot(i,2) + q_plot(i,3))*cos(q_plot(i,5))*cos(q_plot(i,6)) + (l5*sin(q_plot(i,4) - q_plot(i,5))*cos(q_plot(i,2) + q_plot(i,3))*cos(q_plot(i,6)))/2 - (l5*cos(q_plot(i,2) + q_plot(i,3))*sin(q_plot(i,4) + q_plot(i,5))*cos(q_plot(i,6)))/2];

    if i==1
        pedot = [0;0;0];
        pedotdot = [0;0;0];
    else
        pedot = (pe - pe_k_1)./0.02;
        pedotdot = (pedot - pedot_k_1)./0.02;
    end

    pe_k_1 = pe;
    pedot_k_1 = pedot;

    pe_plot = [pe_plot; transpose(pe)];
    pedot_plot = [pedot_plot; transpose(pedot)];
    pedotdot_plot = [pedotdot_plot; transpose(pedotdot)];
end

% error_x_rms = 0;
% for i=1:750
%     error_x_rms = error_x_rms + (pd_plot(i,1) - pe_plot(i,1))^2;
% end
% error_x_rms = sqrt(error_x_rms);
% 
% error_y_rms = 0;
% for i=1:750
%     error_y_rms = error_y_rms + (pd_plot(i,2) - pe_plot(i,2))^2;
% end
% error_y_rms = sqrt(error_y_rms);
% 
% error_z_rms = 0;
% for i=1:750
%     error_z_rms = error_z_rms + (pd_plot(i,3) - pe_plot(i,3))^2;
% end
% error_z_rms = sqrt(error_z_rms);

figures = cell(3,1);
figure('WindowState', 'maximized');
tile = tiledlayout(3,1);
for i=1:3
    figures{i} = nexttile;

    plot(T, pe_plot(:,i),'-');
    hold on;
    plot(T, pd_plot(:,i),'-');
    if i==1
        legend(strcat('$p_{e_{x}}$'), strcat('$p_{d_{x}}$'),'Interpreter','latex','FontSize',12);
    elseif i==2
        legend(strcat('$p_{e_{y}}$'), strcat('$p_{d_{y}}$'),'Interpreter','latex','FontSize',12);
    elseif i==3
        legend(strcat('$p_{e_{z}}$'), strcat('$p_{d_{z}}$'),'Interpreter','latex','FontSize',12);
    end
    grid on;
end
figures_arr = [];
for i=1:3
    figures_arr = [figures_arr figures{i}];
end
linkaxes(figures_arr,'x');
ylabel(tile, 'Position (m)');
xlabel(tile, 'Time (sec)');
if strcmp(is_saved, 'y')
    savefig(strcat(save_dir_and_prefix, '_pe'));
end

figures = cell(3,1);
figure('WindowState', 'maximized');
tile = tiledlayout(3,1);
for i=1:3
    figures{i} = nexttile;

    plot(T, pedot_plot(:,i),'-');
    hold on;
    plot(T, pddot_plot(:,i),'-');
    if i==1
        legend(strcat('$\dot{p}_{e_{x}}$'), strcat('$\dot{p}_{d_{x}}$'),'Interpreter','latex','FontSize',12);
    elseif i==2
        legend(strcat('$\dot{p}_{e_{y}}$'), strcat('$\dot{p}_{d_{y}}$'),'Interpreter','latex','FontSize',12);
    elseif i==3
        legend(strcat('$\dot{p}_{e_{z}}$'), strcat('$\dot{p}_{d_{z}}$'),'Interpreter','latex','FontSize',12);
    end
    grid on;
end
figures_arr = [];
for i=1:3
    figures_arr = [figures_arr figures{i}];
end
linkaxes(figures_arr,'x');
ylabel(tile, 'Velocity (m/s)');
xlabel(tile, 'Time (sec)');
if strcmp(is_saved, 'y')
    savefig(strcat(save_dir_and_prefix, '_pedot'));
end

figures = cell(3,1);
figure('WindowState', 'maximized');
tile = tiledlayout(3,1);
for i=1:3
    figures{i} = nexttile;

    plot(T, pedotdot_plot(:,i),'-');
    hold on;
    plot(T, pddotdot_plot(:,i),'-');
    if i==1
        legend(strcat('$\ddot{p}_{e_{x}}$'), strcat('$\ddot{p}_{d_{x}}$'),'Interpreter','latex','FontSize',12);
    elseif i==2
        legend(strcat('$\ddot{p}_{e_{y}}$'), strcat('$\ddot{p}_{d_{y}}$'),'Interpreter','latex','FontSize',12);
    elseif i==3
        legend(strcat('$\ddot{p}_{e_{z}}$'), strcat('$\ddot{p}_{d_{z}}$'),'Interpreter','latex','FontSize',12);
    end
    grid on;
end
figures_arr = [];
for i=1:3
    figures_arr = [figures_arr figures{i}];
end
linkaxes(figures_arr,'x');
ylabel(tile, 'Acceleration (m/s^2)');
xlabel(tile, 'Time (sec)');
if strcmp(is_saved, 'y')
    savefig(strcat(save_dir_and_prefix, '_pedotdot'));
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting q
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
s = size(q_plot);
Tfinal = s(1)*0.02;
T = 0:(Tfinal/(s(1)-1)):Tfinal;

figures = cell(number_of_joint,1);
figure('WindowState', 'maximized');
tile = tiledlayout(number_of_joint,1);
for i=1:number_of_joint
    figures{i} = nexttile;

    plot(T, q_plot(:,i),'-');
    legend(strcat('$q_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
    grid on;
end
figures_arr = [];
for i=1:number_of_joint
    figures_arr = [figures_arr figures{i}];
end
linkaxes(figures_arr,'x');
ylabel(tile, 'Position (rad)');
xlabel(tile, 'Time (sec)');
if strcmp(is_saved, 'y')
    savefig(strcat(save_dir_and_prefix, '_load_pos'));
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting qdot
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
s = size(qdot_plot);
Tfinal = s(1)*0.02;
T = 0:(Tfinal/(s(1)-1)):Tfinal;
figures = cell(number_of_joint,1);
figure('WindowState', 'maximized');
tile = tiledlayout(number_of_joint,1);
for i=1:number_of_joint
    figures{i} = nexttile;

    plot(T, qdot_plot(:,i),'-');
    legend(strcat('$\dot{q}_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
    grid on;
end
figures_arr = [];
for i=1:number_of_joint
    figures_arr = [figures_arr figures{i}];
end
linkaxes(figures_arr,'x');
ylabel(tile, 'Velocity (rad/s)');
xlabel(tile, 'Time (sec)');
if strcmp(is_saved, 'y')
    savefig(strcat(save_dir_and_prefix, '_load_vel'));
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting qdotdot
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
s = size(qdotdot_plot);
Tfinal = s(1)*0.02;
T = 0:(Tfinal/(s(1)-1)):Tfinal;
figures = cell(number_of_joint,1);
figure('WindowState', 'maximized');
tile = tiledlayout(number_of_joint,1);
for i=1:number_of_joint
    figures{i} = nexttile;

    plot(T, qdotdot_plot(:,i),'-');
    legend(strcat('$\ddot{q}_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
    grid on;
end
figures_arr = [];
for i=1:number_of_joint
    figures_arr = [figures_arr figures{i}];
end
linkaxes(figures_arr,'x');
ylabel(tile, 'Acceleration (rad/s^2)');
xlabel(tile, 'Time (sec)');
if strcmp(is_saved, 'y')
    savefig(strcat(save_dir_and_prefix, '_load_acc'));
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting theta
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
s = size(theta_plot);
Tfinal = s(1)*0.02;
T = 0:(Tfinal/(s(1)-1)):Tfinal;
figures = cell(number_of_elastic_joint,1);
figure('WindowState', 'maximized');
tile = tiledlayout(number_of_elastic_joint,1);
for i=1:number_of_elastic_joint
    figures{i} = nexttile;

    plot(T, theta_plot(:,i),'-');
    hold on;
    plot(T, thetad_k_plot(:,i),'-');
    legend(strcat('$\theta_{', num2str(i), '}$'), strcat('$\theta_{d_', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
    grid on;
end
figures_arr = [];
for i=1:number_of_elastic_joint
    figures_arr = [figures_arr figures{i}];
end
linkaxes(figures_arr,'x');
ylabel(tile, 'Position (rad)');
xlabel(tile, 'Time (sec)');
if strcmp(is_saved, 'y')
    savefig(strcat(save_dir_and_prefix, '_motor_pos'));
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting thetadot
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
s = size(theta_plot);
% t_k_1 = 0;
% theta_k_1 = theta_plot(1,:);
% thetadot_plot = [0, 0, 0];
% for i=2:s
%     theta_k = theta_plot(i,:);
%     t_k = T(i);
%     delta_t = t_k-t_k_1;
%     thetadot = (theta_k - theta_k_1)/delta_t;
%     thetadot_plot = [thetadot_plot; thetadot];
% end
Tfinal = s(1)*0.02;
T = 0:(Tfinal/(s(1)-1)):Tfinal;
figures = cell(number_of_elastic_joint,1);
figure('WindowState', 'maximized');
tile = tiledlayout(number_of_elastic_joint,1);
for i=1:number_of_elastic_joint
    figures{i} = nexttile;

    plot(T, thetadot_plot(:,i),'-');
    legend(strcat('$\dot{\theta}_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
    grid on;

end
figures_arr = [];
for i=1:number_of_elastic_joint
    figures_arr = [figures_arr figures{i}];
end
linkaxes(figures_arr,'x');
ylabel(tile, 'Velocity (rad/s)');
xlabel(tile, 'Time (sec)');
if strcmp(is_saved, 'y')
    savefig(strcat(save_dir_and_prefix, '_motor_vel'));
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting thetadotdot
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
s = size(thetadotdot_plot);
Tfinal = s(1)*0.02;
T = 0:(Tfinal/(s(1)-1)):Tfinal;
figures = cell(number_of_elastic_joint,1);
figure('WindowState', 'maximized');
tile = tiledlayout(number_of_elastic_joint,1);
for i=1:number_of_elastic_joint
    figures{i} = nexttile;

    plot(T, thetadotdot_plot(:,i),'-');
    legend(strcat('$\ddot{\theta}_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
    grid on;

end
figures_arr = [];
for i=1:number_of_elastic_joint
    figures_arr = [figures_arr figures{i}];
end
linkaxes(figures_arr,'x');
ylabel(tile, 'Acceleration (rad/s^2)');
xlabel(tile, 'Time (sec)');
if strcmp(is_saved, 'y')
    savefig(strcat(save_dir_and_prefix, '_motor_acc'));
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting control voltages
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
s = size(v_control_mcu_plot);
Tfinal = s(1)*0.02;
T = 0:(Tfinal/(s(1)-1)):Tfinal;
figures = cell(number_of_joint,1);
figure('WindowState', 'maximized');
tile = tiledlayout(number_of_joint,1);
for i=1:4
    v_control_mcu_plot_plot(:,i) = v_control_mcu_plot(:,i)*24;
end
for i=5:6
    v_control_mcu_plot_plot(:,i) = v_control_mcu_plot(:,i)*12;
end
for i=1:number_of_joint
    figures{i} = nexttile;

    plot(T, v_control_mcu_plot_plot(:,i),'-');
    legend(strcat('$v_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
    grid on;

end
figures_arr = [];
for i=1:number_of_joint
    figures_arr = [figures_arr figures{i}];
end
linkaxes(figures_arr,'x');
ylabel(tile, 'Voltage');
xlabel(tile, 'Time (sec)');
if strcmp(is_saved, 'y')
    savefig(strcat(save_dir_and_prefix, '_motor_vol'));
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% 
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% s = size(controller_plot);
% Tfinal = s(1)*0.02;
% T = 0:(Tfinal/(s(1)-1)):Tfinal;
% 
% figure('WindowState', 'maximized');
% 
% 
% plot(T, controller_plot,'-');
% % legend(strcat('$v_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
% grid on;
% 
% ylabel('Controller');
% xlabel('Time (sec)');
% if strcmp(is_saved, 'y')
%     savefig(strcat(save_dir_and_prefix, '_ctrl'));
% end