clear all; clc; close all;
sp = serialport("COM7", 921600);
configureTerminator(sp,"LF");

% 1: controller_adaptive_cartesian_position_control
% 2: controller_imp_ro
% 3: controller_cartesian_space_control_and_joint_space_control
controller_setting = 1;

% 1: point
% 2: trajectory
desired_signal_setting = 2;

timeStamp_stor = [];
q_plot = [];
qdot_plot = [];
qdotdot_plot = [];
theta_plot = [];
thetadot_plot = [];
thetadotdot_plot = [];
pd_plot = [];
pddot_plot = [];
pddotdot_plot = [];
v_control_plot = [];
v_control_raw_plot = [];
v_control_mcu_plot = [];
send_data_plot = [];
read_data_stor = [];

switch(controller_setting)
    case 1 % controller_adaptive_cartesian_position_control
        thetad_k_plot = [];
    case 2 % controller_imp_ro
        thetad_k_plot = [];
    case 3 % controller_cartesian_space_control_and_joint_space_control
        thetad_k_plot = [];
        qd_plot = [];
        qddot_plot = [];
        qddotdot_plot = [];
        was_inside_the_ball_plot = [];
        collision_point_plot = [];
        controller_plot = [];
end

% Calibrate home position
is_homing = input('Homing? (y/n): ', 's');
if strcmp(is_homing, 'y')
    send_data = [0x68; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0];
    write(sp,send_data,"uint8");
end

is_starting = input('Starting? (y/n): ', 's');
if strcmp(is_starting, 'y')
    send_data = [0x73; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0];
    write(sp,send_data,"uint8");
end
pause(2.0);

t_init = 0;
t_k_1 = 0;
q_k_1 = zeros(6,1);
qdot_k_1 = zeros(6,1);
qdotdot_k_1 = zeros(6,1);
theta_k_1 = zeros(3,1);
thetadot_k_1 = zeros(3,1);
thetadotdot_k_1 = zeros(3,1);

pd_k_1 = zeros(3,1);
pddot_k_1 = zeros(3,1);
pddotdot_k_1 = zeros(3,1);

is_first_time = true;
filtercounter = 0;
is_delay_done = false;
t_st = [];

joint4_offset = 0;
joint5_offset = 0;
joint6_offset = 0;

motor5_offset = 0;
motor6_offset = 0;

while(true)
    if(sp.NumBytesAvailable > 0)
        % Read data from serial port
        read_data_raw = readline(sp);
        if (~contains(read_data_raw,"DEBUG: ")) || ~contains(read_data_raw," END") % Incompleted string
            continue;
        end
        flush(sp,"input");
        read_data = split(read_data_raw, '	');
        read_data = erase(read_data, "DEBUG: ");
        read_data = erase(read_data, " END");
        read_data = str2double(read_data);
        s = size(read_data);
        if s(1)~=17
            continue;
        end

        % Extract data
        t_k = read_data(1)*0.02; % 20ms
        q_k = [read_data(2); read_data(3); read_data(4); read_data(8)+read_data(5); read_data(6); read_data(7)];
		theta_k = [read_data(8); read_data(9); read_data(10)];

        if(is_first_time==true)
            is_first_time = false;

            for i = 1:6
                disp(q_k(i));
            end
            for i = 1:3
                disp(theta_k(i));
            end

            disp('Calibrating Joint 4 done?');
            if getkey == 13
                joint4_offset = read_data(5);
            end

            disp('Calibrating Joint 5 and 6 done?');
            if getkey == 13
                % joint5_offset = q_k(5);
                % motor5_offset = theta_k(2);
                disp('Starting...');
            end

            t_st = tic;
        else
            if ~is_delay_done
                if toc(t_st) >= 5 % delay 5s
                    is_delay_done = true;
                    t_init = (read_data(1)-1)*0.02;
                    t_k_1 = (read_data(1)-1)*0.02;
                    q_k_1 = q_k;
                    theta_k_1 = theta_k;
                    t_st = tic;
                end
            end
        end

        q_k(4) = q_k(4) - joint4_offset;
        q_k(5) = q_k(5) - joint5_offset;
        q_k(6) = q_k(6) - joint6_offset;

        theta(2) = theta_k(2) - motor5_offset;
        theta(3) = theta_k(3) - motor6_offset;

        delta_t = (t_k - t_k_1);

        filtercounter = filtercounter + 1;
        % if filtercounter==5
            filtercounter = 0;
            if t_k>0
                if t_k ~= t_k_1
                    qdot_k = (q_k - q_k_1)./delta_t;
                    qdotdot_k = (qdot_k - qdot_k_1)./delta_t;
                else
                    qdot_k = qdot_k_1;
                    qdotdot_k = qdotdot_k_1;
                end
            else
                qdot_k = zeros(6,1);
                qdotdot_k = zeros(6,1);
            end

            if t_k>0
                if t_k ~= t_k_1
                    thetadot_k = (theta_k - theta_k_1)./delta_t;
                    thetadotdot_k = (thetadot_k - thetadot_k_1)./delta_t;
                else
                    thetadot_k = thetadot_k_1;
                    thetadotdot_k = thetadotdot_k_1;
                end
            else
                thetadot_k = zeros(3,1);
                thetadotdot_k = zeros(3,1);
            end
        % else
        %     qdot_k = qdot_k_1;
        %     qdotdot_k = qdotdot_k_1;
        %     thetadot_k = thetadot_k_1;
        %     thetadotdot_k = thetadotdot_k_1;
        % end

        if is_delay_done
            switch(desired_signal_setting)
                case 1 % point
                    pd_k = 0.9*pd_k_1 + 0.1*[-0.2; 0; 0.2];
                case 2 % trajectory
                    time = toc(t_st);
                    if time<3
                        pd_k = [-0.2; 0; 0.2];
                    elseif time>=3 && time <6
                        pd_k = 0.9*pd_k_1 + 0.1*[-0.3; 0; 0.2];
                    elseif time>=6 && time <9
                        pd_k = 0.9*pd_k_1 + 0.1*[-0.3; -0.1; 0.2];
                    elseif time>=9 && time <12
                        pd_k = 0.9*pd_k_1 + 0.1*[-0.3; 0; 0.2];
                    elseif time>=12
                        pd_k = 0.9*pd_k_1 + 0.1*[-0.2; 0; 0.2];
                    end
            end
        else
            pd_k = [-0.2; 0; 0.2];
        end

        if t_k ~= t_k_1
            pddot_k = (pd_k - pd_k_1)./delta_t;
            pddotdot_k = (pddot_k - pddot_k_1)./delta_t;
        else
            pddot_k = pddot_k_1;
            pddotdot_k = pddotdot_k_1;
        end

        % Calculate control voltage
        switch(controller_setting)
            case 1 % controller_adaptive_cartesian_position_control
                [v_control, thetad_k] = controller_adaptive_cartesian_position_control(...
                    q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                    pd_k, pddot_k, pddotdot_k, t_k);
            case 2 % controller_imp_ro
                [v_control, thetad_k] = controller_imp_ro(...
                    q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                    pd_k, t_k);
            case 3 % controller_cartesian_space_control_and_joint_space_control
                % if read_data(17) == 1 % collision occured
                %     is_collision_detected = true;
                % else
                    is_collision_detected = false;
                % end
                [v_control, thetad_k, qd_k, qddot_k, qddotdot_k,...
                    was_inside_the_ball_return, controller_return,...
                    collision_point_return, pd_k_return] =...
                    controller_cartesian_space_control_and_joint_space_control(...
                    q_k, qdot_k, qdotdot_k, theta_k, thetadot_k, thetadotdot_k,...
                    is_collision_detected, pd_k, pddot_k, pddotdot_k, t_k);
                pd_k = pd_k_return;
        end
        
        con_sig = [0; 0; 0; 0; 0; 0];
        v_control_raw = v_control;
        
        for i = 1:3
            if v_control(i)>12
                v_control(i) = 12;
            elseif v_control(i)<-12
                v_control(i) = -12;
            end

            con_sig(i) = v_control(i)/24;
            con_sig(i) = round(con_sig(i),2);
        end

        if v_control(4)>12
            v_control(4) = 12;
        elseif v_control(4)<-12
            v_control(4) = -12;
        end
        con_sig(4) = v_control(4)/24;
        con_sig(4) = round(con_sig(4),2);

        for i = 5:6
            if v_control(i)>12
                v_control(i) = 12;
            elseif v_control(i)<-12
                v_control(i) = -12;
            end

            con_sig(i) = v_control(i)/12;
            con_sig(i) = round(con_sig(i),2);
        end

        % Send to controller board
        send_data = [];
        con_sig_int = zeros(6,1);
        for i = 1:6
            con_sig_int(i) = int32(con_sig(i)*100);

            if(con_sig_int(i)<0)
                send_data = [send_data; 0]; % 0 if negative
                con_sig_int(i) = -con_sig_int(i);
            else
                send_data = [send_data; 1]; % 1 if positive
            end

            digits = num2str(con_sig_int(i)) - '0';
            digits = transpose(digits);
            if(con_sig_int(i)<10)
                send_data = [send_data; 0; 0; digits];
            elseif(con_sig_int(i)<100)
                send_data = [send_data; 0; digits];
            else
                send_data = [send_data; digits];
            end
        end

        if is_delay_done
            send_data = [0x72; send_data];
        else
            send_data = [0x72; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0; 0];
        end
        write(sp,send_data,"uint8");

        % Display
        v_control_mcu = [read_data(11), read_data(12), read_data(13), read_data(14), read_data(15), read_data(16)];
        clc;
        disp(read_data_raw);
        disp(['time: ', num2str(t_k-t_init)]);
        disp(['q_k: [', num2str(q_k.'), ']']);
        disp(['theta_k: [', num2str(theta_k.'), ']']);
        disp(['v_control: [', num2str(v_control.'), ']']);
        disp(['v_control_mcu: [', num2str(v_control_mcu), ']']);
        disp(['con_sig: [', num2str(con_sig.'), ']']);
        disp(['send_data: [', num2str(send_data.'), ']']);
        disp(['collision: [', num2str(read_data(17)), ']']);

        switch(controller_setting)
            case 1 % controller_adaptive_cartesian_position_control
            case 2 % controller_imp_ro
            case 3 % controller_cartesian_space_control_and_joint_space_control
                if controller_return == 1 % 1: cartesian space, 2: joint space
                    disp('controller: cartesian space');
                else
                    disp('controller: joint space');
                end
        end

        if is_delay_done
            % Storing data
            timeStamp_stor = [timeStamp_stor; t_k-t_init];
            q_plot = [q_plot; transpose(q_k)];
            qdot_plot = [qdot_plot; transpose(qdot_k)];
            qdotdot_plot = [qdotdot_plot; transpose(qdotdot_k)];
            theta_plot = [theta_plot; transpose(theta_k)];
            thetadot_plot = [thetadot_plot; transpose(thetadot_k)];
            thetadotdot_plot = [thetadotdot_plot; transpose(thetadotdot_k)];
            pd_plot = [pd_plot; transpose(pd_k)];
            pddot_plot = [pddot_plot; transpose(pddot_k)];
            pddotdot_plot = [pddotdot_plot; transpose(pddotdot_k)];
            send_data_plot = [send_data_plot; transpose(send_data)];
            read_data_stor = [read_data_stor; transpose(read_data)];
            v_control_plot = [v_control_plot; transpose(v_control)];
            v_control_raw_plot = [v_control_raw_plot; transpose(v_control_raw)];
            v_control_mcu_plot = [v_control_mcu_plot; v_control_mcu];

            switch(controller_setting)
                case 1 % controller_adaptive_cartesian_position_control
                    thetad_k_plot = [thetad_k_plot; transpose(thetad_k)];
                case 2 % controller_imp_ro
                    thetad_k_plot = [thetad_k_plot; transpose(thetad_k)];
                case 3 % controller_cartesian_space_control_and_joint_space_control
                    thetad_k_plot = [thetad_k_plot; transpose(thetad_k)];
                    qd_plot = [qd_plot; transpose(qd_k)];
                    qddot_plot = [qddot_plot; transpose(qddot_k)];
                    qddotdot_plot = [qddotdot_plot; transpose(qddotdot_k)];
                    was_inside_the_ball_plot = [was_inside_the_ball_plot; was_inside_the_ball_return];
                    collision_point_plot = [collision_point_plot; transpose(collision_point_return)];
                    controller_plot = [controller_plot; controller_return];
            end
        end

        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        % Prepare for the next loop
        %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
        t_k_1 = t_k;
        q_k_1 = q_k;
        qdot_k_1 = qdot_k;
        qdotdot_k_1 = qdotdot_k;
        theta_k_1 = theta_k;
        thetadot_k_1 = thetadot_k;
        thetadotdot_k_1 = thetadotdot_k;
        pd_k_1 = pd_k;
        pddot_k_1 = pddot_k;
        pddotdot_k_1 = pddotdot_k;
    end
end