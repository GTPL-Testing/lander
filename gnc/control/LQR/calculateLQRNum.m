function [K,S,P] = calculateLQRNum(symA, symB, full_state, full_input, m, f, cDrag, areaVar, ...
    rc, rt, inertia, inertia_s, inertia_a, inertia_b, ...
    Q, R, t, m_num, state, input, rc_num, ...
    rt_num, f_num, cDrag_num, areaVar_num, inertia_num, inertia_s_num, inertia_a_num, inertia_b_num)
    
    A = subs(symA, [m f cDrag areaVar], [m_num f_num cDrag_num areaVar_num]);
    A = subs(A, full_input, input);
    A = subs(A, full_state, state);
    A = subs(A, rc, rc_num);
    A = subs(A, rt, rt_num);
    A = subs(A, [inertia inertia_s inertia_a inertia_b], [inertia_num inertia_s_num inertia_a_num inertia_b_num]);

    B = subs(symB, [m f cDrag areaVar], [m_num f_num cDrag_num areaVar_num]);
    B = subs(B, full_input, input);
    B = subs(B, full_state, state);
    B = subs(B, rc, rc_num);
    B = subs(B, rt, rt_num);
    B = subs(B, [inertia inertia_s inertia_a inertia_b], [inertia_num inertia_s_num inertia_a_num inertia_b_num]);

    A = double(A);
    B = double(B);

    % Each subs above must build on the previous result (they all used to start
    % from symA/symB, so only the last substitution survived).
    % Full-state output: C and D are only needed to build the ss object.
    C = eye(size(A, 1));
    D = zeros(size(A, 1), size(B, 2));
    sys_c = ss(A, B, C, D);
    sys_d = c2d(sys_c, t, 'zoh');
    A_d = sys_d.A;
    B_d = sys_d.B;

    % debugging - displays the rank of the controllability matrix
    % must be the same as the number of states for system to be
    % fully controllable.
    Co = ctrb(A_d, B_d);
    rank_Co = rank(Co);
    disp(rank_Co);

    [K, S, P] = dlqr(A_d, B_d, Q, R);
end