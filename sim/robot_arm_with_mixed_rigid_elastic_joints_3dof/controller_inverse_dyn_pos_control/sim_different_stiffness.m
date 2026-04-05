file = fopen('controller_inverse_dyn_pos_control/current_stiffness_storage.m', 'wt');
        fprintf(file, num2str(100));
        fclose(file);
while(true)
    clear all; clc; close all;
    stiffness = load('controller_inverse_dyn_pos_control/current_stiffness_storage.m')

    pause(1);

    % Read file
    fid = fopen('config_system_parameters.m','r');
    i = 1;
    tline = fgetl(fid);
    read_lines{i} = tline;
    while ischar(tline)
        i = i+1;
        tline = fgetl(fid);
        read_lines{i} = tline;
    end
    fclose(fid);

    % Change line
    read_lines{122} = sprintf('K_{1} = %d;', stiffness);

    % Save file
    fid = fopen('config_system_parameters.m', 'w');
    for i = 1:numel(read_lines)
        if read_lines{i+1} == -1
            fprintf(fid,'%s', read_lines{i});
            break
        else
            fprintf(fid,'%s\n', read_lines{i});
        end
    end

    robot_arm_sim_ode;

    is_saved = 'y';

    prefix = strcat('inverse_dyn_stiff_ERR_', num2str(stiffness));
    save_folder = 'inverse_dyn_control';

    save_dir = strcat('../../../project/img/sim/', save_folder);
    save_dir_and_prefix = strcat('../../../project/img/sim/', save_folder, '/', prefix);
    plotting;

    save(strcat('controller_inverse_dyn_pos_control/test_inverse_dyn_stiff_ERR_', num2str(stiffness), '.mat'));

    if(stiffness<1000)
        stiffness = stiffness + 50;
        file = fopen('controller_inverse_dyn_pos_control/current_stiffness_storage.m', 'wt');
        fprintf(file, num2str(stiffness));
        fclose(file);
    else
        return;
    end
end