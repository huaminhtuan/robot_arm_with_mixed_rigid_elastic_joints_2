% close all;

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
is_saved = 'n';
% is_saved = input('Save? (y/n): ', 's');
% if strcmp(is_saved, 'y')
%     prefix = input('Prefix: ', 's');
%     save_folder = input('Folder to save: ', 's');

%     save_dir = strcat('../../../project/img/sim/', save_folder);
%     if ~exist(save_dir, 'dir')
%        mkdir(save_dir);
%     end

%     save_dir_and_prefix = strcat('../../../project/img/sim/', save_folder, '/', prefix);
% end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Constants
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
total_num_joint = number_of_joint+number_of_elastic_joint;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting pe
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Number of paramters in the operational space
config_set_number_of_param_op_spa;

figures = cell(3,1);
figure('WindowState', 'maximized');
tile = tiledlayout(3,1);
for i=1:3
    figures{i} = nexttile;
    if rd_type == DesiredSignalType.OperationalSpace
        plot(Tspan,rd_plot(:,i),'--');
        hold on;
        plot(T, pe_plot(:,i),'-');
        str_axis = '';
        switch i
            case 1
                str_axis = 'x';
            case 2
                str_axis = 'y';
            case 3
                str_axis = 'z';
            otherwise
                str_axis = '';
        end
        legend(strcat('$p_{d', str_axis, '}$'),...
               strcat('$p_{e', str_axis, '}$'),'Interpreter','latex','FontSize',12);
    elseif rd_type == DesiredSignalType.JointSpace
        plot(T, pe_plot(:,i),'-');
        legend(strcat('$p_{e', str_axis, '}$'),'Interpreter','latex','FontSize',12);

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
    savefig(strcat(save_dir_and_prefix, '_xe'));
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plotting q
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
if is_drawing_all_q_in_one_fig
    figures = cell(number_of_joint,1);
    figure('WindowState', 'maximized');
    tile = tiledlayout(number_of_joint,1);
    for i=1:number_of_joint
        figures{i} = nexttile;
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
    figures = cell(number_of_joint,1);
    figure('WindowState', 'maximized');
    tile = tiledlayout(number_of_elastic_joint,1);
    for i=1:number_of_elastic_joint
        figures{i} = nexttile;
        plot(0:(Tfinal/(s(1)-1)):Tfinal,thetad_plot(:,i),'--');
        hold on;
        plot(T, qT(:,number_of_joint+i),'-');
        legend(strcat('$\theta_{d', num2str(i), '}$'),...
               strcat('$\theta_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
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
consig_type = ControlSignalType.Voltage;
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
    case ControllerType.AdaptiveInverseDynamicsPositionController
    case ControllerType.AdaptiveRobust2LoopControl
        s = size(con_output_plot{7});
        % PHI_1
        figure('WindowState', 'maximized');
        plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{7}(:,1:(number_of_joint-number_of_elastic_joint)));
        grid on;
        str_legend_ = cell(1, (number_of_joint-number_of_elastic_joint));
        for i=1:(number_of_joint-number_of_elastic_joint)
            str_legend_{i} = strcat('$\Phi_{1',num2str(i),'}$');
        end
        legend(str_legend_,'Interpreter','latex','FontSize',12);
        ylabel('{\boldmath$\Phi$}$_1$','Interpreter','latex')
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_PHI1'));
        end

        % PHI_2
        figure('WindowState', 'maximized');
        plot(0:(Tfinal/(s(1)-1)):Tfinal,...
         con_output_plot{7}(:,(number_of_joint-number_of_elastic_joint+1):(2*(number_of_joint-number_of_elastic_joint))));
        grid on;
        str_legend_ = cell(1, (number_of_joint-number_of_elastic_joint));
        for i=1:(number_of_joint-number_of_elastic_joint)
            str_legend_{i} = strcat('$\Phi_{2',num2str(i),'}$');
        end
        legend(str_legend_,'Interpreter','latex','FontSize',12);
        ylabel('{\boldmath$\Phi$}$_2$','Interpreter','latex')
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_PHI2'));
        end

        % PHI_3
        figure('WindowState', 'maximized');
        plot(0:(Tfinal/(s(1)-1)):Tfinal,...
         con_output_plot{7}(:,(2*(number_of_joint-number_of_elastic_joint)+1):(2*number_of_joint-number_of_elastic_joint)));
        grid on;
        str_legend_ = cell(1, number_of_elastic_joint);
        for i=1:number_of_elastic_joint
            str_legend_{i} = strcat('$\Phi_{3',num2str(i),'}$');
        end
        legend(str_legend_,'Interpreter','latex','FontSize',12);
        ylabel('{\boldmath$\Phi$}$_3$','Interpreter','latex')
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_PHI3'));
        end

        % PHI_4
        figure('WindowState', 'maximized');
        plot(0:(Tfinal/(s(1)-1)):Tfinal,...
         con_output_plot{7}(:,(2*number_of_joint-number_of_elastic_joint+1):(2*number_of_joint)));
        grid on;
        str_legend_ = cell(1, number_of_elastic_joint);
        for i=1:number_of_elastic_joint
            str_legend_{i} = strcat('$\Phi_{4',num2str(i),'}$');
        end
        legend(str_legend_,'Interpreter','latex','FontSize',12);
        ylabel('{\boldmath$\Phi$}$_4$','Interpreter','latex');
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_PHI4'));
        end
    case ControllerType.AdaptiveCartesianPositionControl
        % figures = cell(number_of_joint,1);
        % figure('WindowState', 'maximized');
        % tile = tiledlayout(number_of_joint,1);
        % con_output_plot{1} = [qT(1:9,(total_num_joint+1):(total_num_joint+number_of_joint)); con_output_plot{1}];
        % s = size(con_output_plot{1});
        % for i=1:number_of_joint
        %     figures{i} = nexttile;
        %     plot(0:(Tfinal/(s(1)-1)):Tfinal,con_output_plot{1}(:,i),'--');
        %     hold on;
        %     plot(T, qT(:,total_num_joint+i),'-');
        %     legend(strcat('$\dot{q}_{d', num2str(i), '}$'),...
        %            strcat('$\dot{q}_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
        %     grid on;
        % end
        % figures_arr = [];
        % for i=1:number_of_joint
        %     figures_arr = [figures_arr figures{i}];
        % end
        % linkaxes(figures_arr,'x');
        % ylabel(tile, 'Position (rad)');
        % xlabel(tile, 'Time (sec)');
        % if strcmp(is_saved, 'y')
        %     savefig(strcat(save_dir_and_prefix, '_load_vel'));
        % end
    case ControllerType.CartesianSpaceControlAndJointSpaceControl
        % pe and pd
        figures = cell(3,1);
        figure('WindowState', 'maximized');
        tile = tiledlayout(3,1);
        s = size(con_output_plot{1});
        for i=1:3
            figures{i} = nexttile;
            plot(0:(Tfinal/(s(1)-1)):Tfinal,con_output_plot{5}(:,i),'--');
            hold on;
            plot(T, pe_plot(:,i),'-');
            str_axis = '';
            switch i
                case 1
                    str_axis = 'x';
                case 2
                    str_axis = 'y';
                case 3
                    str_axis = 'z';
                otherwise
                    str_axis = '';
            end
            legend(strcat('$p_{d', str_axis, '}$'),...
                   strcat('$p_{e', str_axis, '}$'),'Interpreter','latex','FontSize',12);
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
            savefig(strcat(save_dir_and_prefix, '_xe'));
        end

        % q and qd
        figures = cell(number_of_joint+1,1);
        figure('WindowState', 'maximized');
        tile = tiledlayout(number_of_joint+1,1);
        s = size(con_output_plot{1});
        for i=1:number_of_joint
            figures{i} = nexttile;
            plot(0:(Tfinal/(s(1)-1)):Tfinal,con_output_plot{1}(:,i),'--');
            hold on;
            plot(T, qT(:,i),'-');
            legend(strcat('$q_{d', num2str(i), '}$'),...
                   strcat('$q_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
            grid on;
        end
        figures{number_of_joint+1} = nexttile;
        plot(0:(Tfinal/(s(1)-1)):Tfinal,con_output_plot{2});
        figures_arr = [];
        for i=1:(number_of_joint+1)
            figures_arr = [figures_arr figures{i}];
        end
        linkaxes(figures_arr,'x');
        ylabel(tile, 'Position (rad)');
        xlabel(tile, 'Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_load_pos'));
        end
    case ControllerType.ImpCtrlSecondOrderSlidingModeControl
        s = size(con_output_plot{1});
        % sigma_1, sigmadot_1
        figure('WindowState', 'maximized');
        subplot(2,1,1);
        plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{1});
        hold on;
        grid on;
        str_legend_ = cell(1, 3);
        for i=1:3
            str_legend_{i} = strcat('$\sigma_{1',num2str(i),'}$');
        end
        legend(str_legend_,'Interpreter','latex','FontSize',12);
        ylabel('{\boldmath$\sigma$}$_1$','Interpreter','latex');
        subplot(2,1,2);
        plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{2});
        str_legend_ = cell(1, 3);
        for i=1:3
            str_legend_{i} = strcat('$\dot{\sigma}_{1',num2str(i),'}$');
        end
        legend(str_legend_,'Interpreter','latex','FontSize',12);
        ylabel('{\boldmath$\dot{\sigma}$}$_1$','Interpreter','latex');
        grid on;
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_sigma1'));
        end

        % sigma_2, sigmadot_2
        figure('WindowState', 'maximized');
        subplot(2,1,1);
        plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{3});
        hold on;
        grid on;
        str_legend_ = cell(1, 3);
        for i=1:3
            str_legend_{i} = strcat('$\sigma_{2',num2str(i),'}$');
        end
        legend(str_legend_,'Interpreter','latex','FontSize',12);
        ylabel('{\boldmath$\sigma$}$_2$','Interpreter','latex');
        subplot(2,1,2);
        plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{4});
        str_legend_ = cell(1, 3);
        for i=1:3
            str_legend_{i} = strcat('$\dot{\sigma}_{2',num2str(i),'}$');
        end
        legend(str_legend_,'Interpreter','latex','FontSize',12);
        ylabel('{\boldmath$\dot{\sigma}$}$_2$','Interpreter','latex');
        grid on;
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_sigma2'));
        end

        % fe
        figures = cell(3,1);
        figure('WindowState', 'maximized');
        tile = tiledlayout(3,1);
        for i=1:3
            figures{i} = nexttile;
            plot(T, f_e_plot(:,i),'-');
            hold on;
            plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{5}(:,i),'-');
            legend(strcat('$w_{e', num2str(i), '}$'), strcat('$w_{d', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
            grid on;
        end
        figures_arr = [];
        for i=1:3
            figures_arr = [figures_arr figures{i}];
        end
        linkaxes(figures_arr,'x');
        ylabel(tile, 'End-effector Force (N)');
        xlabel(tile, 'Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_fe'));
        end
    case ControllerType.ImpCtrlSlidingModeControl
        s = size(con_output_plot{1});
        % sigma_1
        figure('WindowState', 'maximized');
        plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{1});
        grid on;
        str_legend_ = cell(1, 3);
        for i=1:3
            str_legend_{i} = strcat('$\sigma_{1',num2str(i),'}$');
        end
        legend(str_legend_,'Interpreter','latex','FontSize',12);
        ylabel('{\boldmath$\sigma$}$_1$','Interpreter','latex');
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_sigma1'));
        end

        % sigma_2
        figure('WindowState', 'maximized');
        plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{2});
        grid on;
        str_legend_ = cell(1, 3);
        for i=1:3
            str_legend_{i} = strcat('$\sigma_{2',num2str(i),'}$');
        end
        legend(str_legend_,'Interpreter','latex','FontSize',12);
        ylabel('{\boldmath$\sigma$}$_2$','Interpreter','latex');
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_sigma2'));
        end

        % fe
        figures = cell(3,1);
        figure('WindowState', 'maximized');
        tile = tiledlayout(3,1);
        for i=1:3
            figures{i} = nexttile;
            plot(T, f_e_plot(:,i),'-');
            hold on;
            plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{3}(:,i),'-');
            legend(strcat('$w_{e', num2str(i), '}$'), strcat('$w_{d', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
            grid on;
        end
        figures_arr = [];
        for i=1:3
            figures_arr = [figures_arr figures{i}];
        end
        linkaxes(figures_arr,'x');
        ylabel(tile, 'End-effector Force (N)');
        xlabel(tile, 'Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_fe'));
        end

        % end-effector error
        figures = cell(3,1);
        figure('WindowState', 'maximized');
        tile = tiledlayout(3,1);
        ee_error_plot = rd_plot - pe_plot;
        for i=1:3
            figures{i} = nexttile;
            plot(T, ee_error_plot(:,i),'-');
            legend(strcat('$e_{p', num2str(i), '}$'), 'Interpreter','latex','FontSize',12);
            grid on;
        end
        figures_arr = [];
            for i=1:3
                figures_arr = [figures_arr figures{i}];
            end
            linkaxes(figures_arr,'x');
        ylabel(tile, 'End-effector Error (m)');
        xlabel(tile, 'Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_xe_error'));
        end
    case ControllerType.ImpCtrlRo
        s = size(con_output_plot{1});
        % fd
        figure('WindowState', 'maximized');
        plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{1}(:,1:6));
        grid on;
        str_legend_ = cell(1, 6);
        for i=1:6
            str_legend_{i} = strcat('f$_{d',num2str(i),'}$');
        end
        legend(str_legend_,'Interpreter','latex','FontSize',12);
        ylabel('\textbf{f}$_d$','Interpreter','latex');
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_fd'));
        end

        % fe
        figures = cell(3,1);
        figure('WindowState', 'maximized');
        tile = tiledlayout(3,1);
        for i=1:3
            figures{i} = nexttile;
            plot(T, f_e_plot(:,i),'-');
            legend(strcat('$f_{e', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
            grid on;
        end
        figures_arr = [];
            for i=1:3
                figures_arr = [figures_arr figures{i}];
            end
            linkaxes(figures_arr,'x');
        ylabel(tile, 'End-effector Force (N)');
        xlabel(tile, 'Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_fe'));
        end

    case ControllerType.IntCtrlRo
        s = size(con_output_plot{1});
        % wd
        figure('WindowState', 'maximized');
        plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{1});
        grid on;
        str_legend_ = cell(1, 6);
        for i=1:6
            str_legend_{i} = strcat('w$_{d',num2str(i),'}$');
        end
        legend(str_legend_,'Interpreter','latex','FontSize',12);
        ylabel('\textbf{w}$_d$','Interpreter','latex');
        xlabel('Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_wd'));
        end

        % eo
        figures = cell(3,1);
        figure('WindowState', 'maximized');
        tile = tiledlayout(3,1);
        for i=1:3
            figures{i} = nexttile;
            plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{5}(:,i));
            legend(strcat('$e_{o', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
            grid on;
        end
        figures_arr = [];
        for i=1:3
            figures_arr = [figures_arr figures{i}];
        end
        linkaxes(figures_arr,'x');
        ylabel(tile, 'Orientation error');
        xlabel(tile, 'Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_eo'));
        end

        % eo_dot
        figures = cell(3,1);
        figure('WindowState', 'maximized');
        tile = tiledlayout(3,1);
        for i=1:3
            figures{i} = nexttile;
            plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{6}(:,i));
            legend(strcat('$\dot{e}_{o', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
            grid on;
        end
        figures_arr = [];
        for i=1:3
            figures_arr = [figures_arr figures{i}];
        end
        linkaxes(figures_arr,'x');
        ylabel(tile, 'Orientation error');
        xlabel(tile, 'Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_eo_dot'));
        end

        % eo_dotdot
        figures = cell(3,1);
        figure('WindowState', 'maximized');
        tile = tiledlayout(3,1);
        for i=1:3
            figures{i} = nexttile;
            plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{7}(:,i));
            legend(strcat('$\ddot{e}_{o', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
            grid on;
        end
        figures_arr = [];
        for i=1:3
            figures_arr = [figures_arr figures{i}];
        end
        linkaxes(figures_arr,'x');
        ylabel(tile, 'Orientation error');
        xlabel(tile, 'Time (sec)');
        if strcmp(is_saved, 'y')
            savefig(strcat(save_dir_and_prefix, '_eo_dotdot'));
        end

        % q and qd
        figures = cell(number_of_joint,1);
        figure('WindowState', 'maximized');
        tile = tiledlayout(number_of_joint,1);
        for i=1:number_of_joint
            figures{i} = nexttile;
            plot(0:(Tfinal/(s(1)-1)):Tfinal, con_output_plot{9}(:,i),'--');
            hold on;
            plot(T, qT(:,i),'-');
            legend(strcat('$q_{d', num2str(i), '}$'),...
                   strcat('$q_{', num2str(i), '}$'),'Interpreter','latex','FontSize',12);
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
    otherwise
end