function quat = calc_quat_from_rotmat(rotmat)
    % Note: 
    % Source: Accurate Computation of Quaternions from Rotation Matrices,
    % Soheil Sarabandi and Federico Thomas

    eta = 0;
    quat = [1;0;0;0];

    % q1
    temp = rotmat(1,1) + rotmat(2,2) + rotmat(3,3);
    if temp>eta
        quat(1,1) = 0.5*sqrt(1+temp);
    else
        quat(1,1) =...
         0.5*sqrt(((rotmat(3,2)-rotmat(2,3))^2 +...
                   (rotmat(1,3)-rotmat(3,1))^2 +...
                   (rotmat(2,1)-rotmat(1,2))^2)/(3-temp));
    end

    % q2
    temp = rotmat(1,1) - rotmat(2,2) - rotmat(3,3);
    if temp>eta
        quat(2,1) = 0.5*sqrt(1+temp);
    else
        quat(2,1) =...
         0.5*sqrt(((rotmat(3,2)-rotmat(2,3))^2 +...
                   (rotmat(1,2)+rotmat(2,1))^2 +...
                   (rotmat(1,3)+rotmat(3,1))^2)/(3-temp));
    end

    if(rotmat(3,2)-rotmat(2,3)<0)
        quat(2,1) = -quat(2,1);
    end

    % q3
    temp = -rotmat(1,1) + rotmat(2,2) - rotmat(3,3);
    if temp>eta
        quat(3,1) = 0.5*sqrt(1+temp);
    else
        quat(3,1) =...
         0.5*sqrt(((rotmat(1,3)-rotmat(3,1))^2 +...
                   (rotmat(1,2)+rotmat(2,1))^2 +...
                   (rotmat(2,3)+rotmat(3,2))^2)/(3-temp));
    end

    if(rotmat(1,3)-rotmat(3,1)<0)
        quat(3,1) = -quat(3,1);
    end

    % q4
    temp = -rotmat(1,1) - rotmat(2,2) + rotmat(3,3);
    if temp>eta
        quat(4,1) = 0.5*sqrt(1+temp);
    else
        quat(4,1) =...
         0.5*sqrt(((rotmat(2,1)-rotmat(1,2))^2 +...
                   (rotmat(3,1)+rotmat(1,3))^2 +...
                   (rotmat(3,2)+rotmat(2,3))^2)/(3-temp));
    end

    if(rotmat(2,1)-rotmat(1,2)<0)
        quat(4,1) = -quat(4,1);
    end

    % Normalise
    quat = quat/sqrt(quat(1,1)^2+quat(2,1)^2+quat(3,1)^2+quat(4,1)^2);
end