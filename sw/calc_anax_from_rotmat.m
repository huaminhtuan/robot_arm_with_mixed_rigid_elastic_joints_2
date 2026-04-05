function [ang, axi] = calc_anax_from_rotmat(rotmat)
    % Source: https://www.euclideanspace.com/maths/geometry/rotations/conversions/matrixToAngle/
    ang = acos((rotmat(1,1)+rotmat(2,2)+rotmat(3,3)-1)/2);
    axi = zeros(3,1);
    if ang == 0
        % ang = 0;
        axi = [0;1;0];
    elseif ang == 3.141593
        xx = (rotmat(1,1) + 1)/2;
        yy = (rotmat(2,2) + 1)/2;
        zz = (rotmat(3,3) + 1)/2;
        xy = (rotmat(1,2) + rotmat(2,1))/4;
        xz = (rotmat(1,3) + rotmat(3,1))/4;
        yz = (rotmat(2,3) + rotmat(3,2))/4;
        if (xx>yy) && (xx>zz)
            % R11 is the largest diagonal term
            axi(1,1) = sqrt(xx);
            axi(2,1) = xy/axi(1,1);
            axi(3,1) = xz/axi(1,1);
        elseif (yy > zz)
            % R22 is the largest diagonal term
            axi(2,1)= sqrt(yy);
            axi(1,1)= xy/axi(2,1);
            axi(3,1)= yz/axi(2,1);
        else
            % R33 is the largest diagonal term
            axi(3,1) = sqrt(zz);
            axi(1,1) = xz/axi(3,1);
            axi(2,1) = yz/axi(3,1);
        end
    else
        axi(1,1) = rotmat(3,2)-rotmat(2,3);
        axi(2,1) = rotmat(1,3)-rotmat(3,1);
        axi(3,1) = rotmat(2,1)-rotmat(1,2);
        axi = axi/(2*sin(ang));

        % nomalised
        axi = axi/(sqrt(axi(1,1)^2 + axi(2,1)^2 + axi(3,1)^2));
    end
end