function vec_rotated = calc_quat_rotate(vec, quat)
    temp = calc_quat_product(calc_quat_conjugate(quat), calc_quat_product([0;vec], quat));
    vec_rotated = temp(2:4,1);
end