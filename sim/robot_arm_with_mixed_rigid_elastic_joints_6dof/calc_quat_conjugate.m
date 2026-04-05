function quat_conj = calc_quat_conjugate(quat)
    quat_conj = [quat(1,1); -quat(2,1); -quat(3,1); -quat(4,1)];
end