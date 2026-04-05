function rotmat = calc_rotmat_from_roll_pitch_yaw(roll, pitch, yaw)
    % Note: roll (x) first, then the pitch (y), and finally the yaw (z)
    % Source: https://msl.cs.uiuc.edu/planning/node102.html
    rotmat = [cos(yaw)*cos(pitch), cos(yaw)*sin(pitch)*sin(roll)-sin(yaw)*cos(roll), cos(yaw)*sin(pitch)*cos(roll)+sin(yaw)*sin(roll)
              sin(yaw)*cos(pitch), sin(yaw)*sin(pitch)*sin(roll)+cos(yaw)*cos(roll), sin(yaw)*sin(pitch)*cos(roll)-cos(yaw)*sin(roll)
                      -sin(pitch),                             cos(pitch)*sin(roll),                             cos(pitch)*cos(roll)];
end