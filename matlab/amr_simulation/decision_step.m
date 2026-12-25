function ref = decision_step(d, xh, t)
% FOLLOW / CHANGE lane logic. Uses ONLY the sonar readings and the estimate.
% ref = [y_ref; heading_ref; turn_rate_feedforward; speed]
persistent state lane count x0
p = params(); dt = 0.05;
if isempty(state) || t < dt/2
    state = 1; lane = 1; count = 0; x0 = 0;      % state 1=FOLLOW, 2=CHANGE
end
yc = [-p.lane_w/2, p.lane_w/2];                  % lane centres: right, left
range = min(d);

if state == 1
    if range < p.detect_dist, count = count + 1; else, count = 0; end
    if count >= p.detect_n
        state = 2; count = 0; x0 = xh(1);
        lane = 3 - lane;                         % 1 <-> 2
    end
elseif xh(1) - x0 >= p.change_len
    state = 1;
end

v = p.v_ref;
y_ref = yc(lane); psi = 0; w_ff = 0;
if state == 2                                    % smooth 5th order curve
    s = (xh(1) + v*p.tau_motor - x0)/p.change_len;
    s = max(0, min(1, s));
    y_old = yc(3 - lane); D = yc(lane) - y_old;
    y_ref = y_old + D*(10*s^3 - 15*s^4 + 6*s^5);
    dy  = D*(30*s^2 - 60*s^3 + 30*s^4)/p.change_len;
    ddy = D*(60*s - 180*s^2 + 120*s^3)/p.change_len^2;
    psi = atan(dy);
    w_ff = v*cos(psi)*ddy/(1 + dy^2);
end
if (state == 1 && range < p.stop_dist) || xh(1) >= p.x_finish, v = 0; end
ref = [y_ref; psi; w_ff; v];
end
