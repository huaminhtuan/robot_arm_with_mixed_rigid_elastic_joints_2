close all;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Setting
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
is_drawing_all_q_in_one_fig = true;
is_drawing_all_qdot_in_one_fig = true;
is_drawing_all_qdotdot_in_one_fig = true;
is_drawing_all_theta_in_one_fig = true;
is_drawing_all_thetadot_in_one_fig = true;
is_drawing_all_thetadotdot_in_one_fig = true;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Input prefix and folder
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% is_saved = input('Save? (y/n): ', 's');
is_saved = 'y';
if strcmp(is_saved, 'y')
    prefix = input('Prefix: ', 's');
    save_folder = input('Folder to save: ', 's');

    save_dir = strcat('../../../project/img/sim/', save_folder);
    if ~exist(save_dir, 'dir')
       mkdir(save_dir);
    end

    save_dir_and_prefix = strcat('../../../project/img/sim/', save_folder, '/', prefix);
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Constants
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
total_num_joint = number_of_joint+number_of_elastic_joint;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting pe
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Number of paramters in the operational space
config_set_number_of_param_op_spa;

figure('WindowState', 'maximized');
for i=1:number_of_par_ana
    subplot(number_of_par_ana,1,i);
    if rd_type == DesiredSignalType.OperationalSpace
        plot(Tspan,rd_plot(:,i),'--');
        hold on;
        plot(T, pe_plot(:,i),'-');
        if i==1
            legend(strcat('$p_{d_{x}}$'),...
                   strcat('$p_{e_{x}}$'),'Interpreter','latex','FontSize',12);
        elseif i==2
            legend(strcat('$p_{d_{y}}$'),...
                   strcat('$p_{e_{y}}$'),'Interpreter','latex','FontSize',12);
        elseif i==3
            legend(strcat('$p_{d_{z}}$'),...
                   strcat('$p_{e_{z}}$'),'Interpreter','latex','FontSize',12);
        end
    elseif rd_type == DesiredSignalType.JointSpace
        plot(T, pe_plot(:,i),'-');
        if i==1
            legend(strcat('$p_{e_{x}}$'),'Interpreter','latex','FontSize',12);
        elseif i==2
            legend(strcat('$p_{e_{y}}$'),'Interpreter','latex','FontSize',12);
        elseif i==3
            legend(strcat('$p_{e_{z}}$'),'Interpreter','latex','FontSize',12);
        end
    end
    grid on;
    ylabel('Position (m)');
end
xlabel('Time (sec)');
if strcmp(is_saved, 'y')
 savefig(strcat(save_dir_and_prefix, '_pe'));
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting q
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
if is_drawing_all_q_in_one_fig
    figure('WindowState', 'maximized');
    for i=1:number_of_joint
        subplot(number_of_joint,1,i);
        if rd_type == DesiredSignalType.JointSpace
            plot(Tspan,rd_plot(:,i),'--');
            hold on;
            plot(T, qT(:,i),'-');
            legend(strcat('$q_{d', num2str(i), '}$'),...
                   strcat('$q_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
        elseif rd_type == DesiredSignalType.OperationalSpace
            plot(T, qT(:,i),'-');
            legend(strcat('$q_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);

        end
        grid on;
        ylabel('Position (rad)');
    end
    xlabel('Time (sec)');
    if strcmp(is_saved, 'y')
        savefig(strcat(save_dir_and_prefix, '_load_pos'));
    end
else 
    for i=1:number_of_joint %#ok<UNRCH> 
        figure('WindowState', 'maximized');
        if rd_type == DesiredSignalType.JointSpace
            plot(Tspan,qd_plot(:,i),'--');
            hold on;
            plot(T, qT(:,i),'-');
            legend(strcat('$q_{d', num2str(i), '}$'),...
                   strcat('$q_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
        elseif rd_type == DesiredSignalType.OperationalSpace
            plot(T, qT(:,i),'-');
            legend(strcat('$q_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
        end
        grid on;
        ylabel('Position (rad)');
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_load_pos_joint_', num2str(i)));
        end
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting qdot
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
if is_drawing_all_qdot_in_one_fig
    figure('WindowState', 'maximized');
    plot(T, qT(:,total_num_joint+1:total_num_joint+number_of_joint));
    grid on;
    str_legend_ = cell(1, number_of_joint);
    for i=1:number_of_joint
        str_legend_{i} = strcat('$\dot{q}_{',num2str(i),'}$');
    end
    legend(str_legend_,'Interpreter','latex','FontSize',12);
    ylabel('Velocity (rad/s)');
    xlabel('Time (sec)');
    if strcmp(is_saved, 'y')
        savefig(strcat(save_dir_and_prefix, '_load_vel'));
    end
else 
    for i=1:number_of_joint %#ok<UNRCH> 
        figure('WindowState', 'maximized');
        plot(T, qT(:,total_num_joint+i));
        legend(strcat('$\dot{q}_{',num2str(i),'}$'),'Interpreter','latex','FontSize',12);
        grid on;
        ylabel('Velocity (rad/s)');
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_load_vel_joint_', num2str(i)));
        end
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting qdotdot
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
s = size(qdotdot_plot);
if is_drawing_all_qdotdot_in_one_fig
    figure('WindowState', 'maximized');
    plot(0:(Tfinal/(s(1)-1)):Tfinal, qdotdot_plot);
    grid on;
    str_legend_ = cell(1, number_of_joint);
    for i=1:number_of_joint
        str_legend_{i} = strcat('$\ddot{q}_{',num2str(i),'}$');
    end
    legend(str_legend_,'Interpreter','latex','FontSize',12);
    ylabel('Acceleration (rad/s^2)');
    xlabel('Time (sec)');
    if strcmp(is_saved, 'y')
        savefig(strcat(save_dir_and_prefix, '_load_acc'));
    end
else 
    for i=1:number_of_joint %#ok<UNRCH> 
        figure('WindowState', 'maximized');
        plot(0:(Tfinal/(s(1)-1)):Tfinal, qdotdot_plot(:,i));
        legend(strcat('$\ddot{q}_{',num2str(i),'}$'),'Interpreter','latex','FontSize',12);
        grid on;
        ylabel('Acceleration (rad/s^2)');
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_load_acc_joint_', num2str(i)));
        end
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting theta
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
s = size(thetad_plot);
if is_drawing_all_theta_in_one_fig
    figure('WindowState', 'maximized');
    for i=1:number_of_elastic_joint
        subplot(number_of_elastic_joint,1,i);
        plot(0:(Tfinal/(s(1)-1)):Tfinal,thetad_plot(:,i),'--');
        hold on;
        plot(T, qT(:,number_of_joint+i),'-');
        legend(strcat('$\theta_{d', num2str(i), '}$'),...
               strcat('$\theta_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
        grid on;
        ylabel('Position (rad)');
    end
    xlabel('Time (sec)');
    if strcmp(is_saved, 'y')
        savefig(strcat(save_dir_and_prefix, '_motor_pos'));
    end
else 
    for i=1:number_of_elastic_joint %#ok<UNRCH> 
        figure('WindowState', 'maximized');
        plot(0:(Tfinal/(s(1)-1)):Tfinal, thetad_plot(:,i),'--');
        hold on;
        plot(T, qT(:,number_of_joint+i),'-');
        legend(strcat('$\theta_{d', num2str(i), '}$'),...
               strcat('$\theta_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
        grid on;
        ylabel('Position (rad)');
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_motor_pos_motor_', num2str(i)));
        end
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting thetadot
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
if is_drawing_all_thetadot_in_one_fig
    figure('WindowState', 'maximized');
    plot(T, qT(:,total_num_joint+number_of_joint+1:2*total_num_joint));
    grid on;
    str_legend_ = cell(1, number_of_elastic_joint);
    for i=1:number_of_elastic_joint
        str_legend_{i} = strcat('$\dot{\theta}_{',num2str(i),'}$');
    end
    legend(str_legend_,'Interpreter','latex','FontSize',12);
    ylabel('Velocity (rad/s)');
    xlabel('Time (sec)');
    if strcmp(is_saved, 'y')
        savefig(strcat(save_dir_and_prefix, '_motor_vel'));
    end
else 
    for i=1:number_of_elastic_joint %#ok<UNRCH> 
        figure('WindowState', 'maximized');
        plot(T, qT(:,total_num_joint+number_of_joint+i));
        legend(strcat('$\dot{\theta}_{',num2str(i),'}$'),'Interpreter','latex','FontSize',12);
        grid on;
        ylabel('Velocity (rad/s)');
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_motor_vel_motor_', num2str(i)));
        end
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting thetadotdot
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
s = size(thetadotdot_plot);
if is_drawing_all_qdotdot_in_one_fig
    figure('WindowState', 'maximized');
    plot(0:(Tfinal/(s(1)-1)):Tfinal, thetadotdot_plot);
    grid on;
    str_legend_ = cell(1, number_of_elastic_joint);
    for i=1:number_of_elastic_joint
        str_legend_{i} = strcat('$\ddot{\theta}_{',num2str(i),'}$');
    end
    legend(str_legend_,'Interpreter','latex','FontSize',12);
    ylabel('Acceleration (rad/s^2)');
    xlabel('Time (sec)');
    if strcmp(is_saved, 'y')
        savefig(strcat(save_dir_and_prefix, '_motor_acc'));
    end
else 
    for i=1:number_of_elastic_joint %#ok<UNRCH> 
        figure('WindowState', 'maximized');
        plot(0:(Tfinal/(s(1)-1)):Tfinal, thetadotdot_plot(:,i));
        legend(strcat('$\ddot{\theta}_{',num2str(i),'}$'),'Interpreter','latex','FontSize',12);
        grid on;
        ylabel('Acceleration (rad/s^2)');
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_motor_acc_motor_', num2str(i)));
        end
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting consig
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% consig_type = ControlSignalType.Torque;
% consig_type = ControlSignalType.Voltage;
s = size(consig_plot);
figure('WindowState', 'maximized');
plot(0:(Tfinal/(s(1)-1)):Tfinal, consig_plot);
grid on;
str_legend_ = cell(1, number_of_joint);
if consig_type == ControlSignalType.Torque
    for i=1:number_of_joint
        str_legend_{i} = strcat('$\tau_{m',num2str(i),'}$');
    end
elseif consig_type == ControlSignalType.Voltage
    for i=1:number_of_joint
        str_legend_{i} = strcat('$v_{c',num2str(i),'}$');
    end
end
legend(str_legend_,'Interpreter','latex','FontSize',12);
if consig_type == ControlSignalType.Torque
    ylabel('Torque (Nm)');
elseif consig_type == ControlSignalType.Voltage
    ylabel('Voltage (V)');
end
xlabel('Time (sec)');
if strcmp(is_saved, 'y')
    if consig_type == ControlSignalType.Torque
        savefig(strcat(save_dir_and_prefix, '_motor_torque'));
    elseif consig_type == ControlSignalType.Voltage
        savefig(strcat(save_dir_and_prefix, '_motor_voltage'));
    end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting specific variables
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
switch con_type
    case ControllerType.InverseDynamicsPositionController
        % figure('WindowState', 'maximized');
        % plot(T, TK_plot);
        % hold on;
        % plot(T, Ug_plot);
        % hold on;
        % plot(T, Ue_plot);
        % hold on;
        % plot(T, E_plot);
        % grid on;
        % legend('kinetic energy', 'pot.ene gravity','pot.ene elasticity', 'total energy','Interpreter','latex','FontSize',12);
        % ylabel('Energy');
        % xlabel('Time (sec)');
        % if strcmp(is_saved, 'y')
        %     savefig(strcat(save_dir_and_prefix, '_Eng'));
        % end

        figure('WindowState', 'maximized');
        plot(T, TK_plot);
        hold on;
        plot(T, Ug_plot);
        hold on;
        plot(T, E_plot);
        grid on;
        legend('kinetic energy', 'pot.ene gravity', 'total energy','Interpreter','latex','FontSize',12);
        ylabel('Energy');
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_Eng'));
        end

        figure('WindowState', 'maximized');
        plot(T, Ue_plot);
        grid on;
        legend('pot.ene elasticity','Interpreter','latex','FontSize',12);
        ylabel('Potential energy due to elasticity');
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_EngElas'));
        end

        figure('WindowState', 'maximized');
        plot(T, E_change_plot);
        grid on;
        legend('energy changes','Interpreter','latex','FontSize',12);
        ylabel('Energy changes');
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_EngChanges'));
        end

    case ControllerType.AdaptiveInverseDynamicsPositionController
    otherwise
end

% load('test_inverse_dyn_stiff_RRE_1000.mat');
% for i=1:number_of_joint
%     subplot(number_of_joint,1,i);
%     plot(Tspan,rd_plot(:,i),'--');
%     hold on;
%     plot(T, qT(:,i),'-');
%     grid on;
%     hold on;
% end

% clear all;clc;
% load('test_inverse_dyn_stiff_RER_1000.mat');
% for i=1:number_of_joint
%     subplot(number_of_joint,1,i);
%     plot(T, qT(:,i),':');
%     grid on;
%     hold on;
% end

% clear all;clc;
% load('test_inverse_dyn_stiff_ERR_1000.mat');
% for i=1:number_of_joint
%     subplot(number_of_joint,1,i);
%     plot(T, qT(:,i),'-.');
%     grid on;
%     hold on;
% end

% for i=1:number_of_joint
%     subplot(number_of_joint,1,i);
%     ylabel('Position (rad)');
% end
% xlabel('Time (sec)');

% for i=1:number_of_joint
%     subplot(number_of_joint,1,i);
%     legend(strcat('$q_{d', num2str(i), '}$'),...
%            strcat('$q_{', num2str(i), '}$, RRE'),...
%            strcat('$q_{', num2str(i), '}$, RER'),...
%            strcat('$q_{', num2str(i), '}$, ERR'),...
%            'Interpreter','latex','FontSize',12);
% end

% fontsize(gcf,30,"points");

% lines = findobj(gcf,'Type','Line');
% for i = 1:numel(lines)
%     lines(i).LineWidth = 3.0;
% end

% load('test_inverse_dyn_stiff_RRE_1000.mat');
% for i=1:3
%     subplot(3,1,i);
%     plot(T, pe_plot(:,i),'-');
%     grid on;
%     hold on;
% end

% clear all;clc;
% load('test_inverse_dyn_stiff_RER_1000.mat');
% for i=1:3
%     subplot(3,1,i);
%     plot(T, pe_plot(:,i),'-');
%     grid on;
%     hold on;
% end

% clear all;clc;
% load('test_inverse_dyn_stiff_ERR_1000.mat');
% for i=1:3
%     subplot(3,1,i);
%     plot(T, pe_plot(:,i),'-');
%     grid on;
%     hold on;
% end

% for i=1:3
%     subplot(3,1,i);
%     legend(strcat('$p_{e_{x}}$, RRE'),...
%            strcat('$p_{e_{x}}$, RER'),...
%            strcat('$p_{e_{x}}$, ERR'),...
%            'Interpreter','latex','FontSize',12);;
% end

% fontsize(gcf,30,"points");

% lines = findobj(gcf,'Type','Line');
% for i = 1:numel(lines)
%     lines(i).LineWidth = 3.0;
% end

% x0=0;
% y0=-1500;
% width=1536;
% height=864;
% set(gcf,'units','points','position',[x0,y0,width,height]);

% print('-depsc','inverse_dyn_stiff_1000_pe_all.eps');