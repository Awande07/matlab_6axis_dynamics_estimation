function T = linkTransforms(q, dh)
%LINKTRANSFORMS World-frame transforms for all 6 links.
%
%   T = LINKTRANSFORMS(q, dh) returns a 4x4x6 array where T(:,:,i)
%   is the world transform of link i's frame for joint angles q (6x1).
%
%   Uses the standard DH convention:
%     T_i = Rz(theta_i) * Tz(d_i) * Tx(a_i) * Rx(alpha_i)
%
%   Inputs:
%     q  - 6x1 joint angles (rad)
%     dh - 6x4 DH table [a, alpha, d, theta_offset] from robotParams.DH
%
%   The theta column in the DH table is the joint-angle *offset*
%   (usually 0); the actual angle is q(i) + dh(i,4).

if isrow(q), q = q(:); end
T = zeros(4, 4, 6);

T_prev = eye(4);
for i = 1:6
    a     = dh(i, 1);
    alpha = dh(i, 2);
    d     = dh(i, 3);
    theta = q(i) + dh(i, 4);   % actual joint angle + offset

    ct = cos(theta);  st = sin(theta);
    ca = cos(alpha);  sa = sin(alpha);

    T_i = [ ct    -st*ca    st*sa    a*ct;
        st     ct*ca   -ct*sa    a*st;
        0      sa       ca       d;
        0      0        0        1 ];

    T_prev = T_prev * T_i;
    T(:, :, i) = T_prev;
end
end