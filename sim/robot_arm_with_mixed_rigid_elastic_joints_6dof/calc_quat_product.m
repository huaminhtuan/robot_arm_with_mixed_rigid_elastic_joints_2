function quat_prod = calc_quat_product(quat1, quat2)
    quat1_scalar = quat1(1,1);
    quat1_vec = quat1(2:4,1);
    quat2_scalar = quat2(1,1);
	quat2_vec = quat2(2:4,1);
	quat_prod = zeros(4,1);
	quat_prod(1,1) = quat1_scalar*quat2_scalar - dot(quat1_vec, quat2_vec);
	quat_prod(2:4,1) = quat1_scalar*quat2_vec + quat2_scalar*quat1_vec...
	                  + cross(quat1_vec, quat2_vec);
end