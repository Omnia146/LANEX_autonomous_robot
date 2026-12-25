function d = sonar_read(q)
% One front-centre HC-SR04, computed from the TRUE pose.
p = params(); map = build_map(p, p.task);
d = p.us_max;
ox = q(1) + cos(q(3))*p.us_x - sin(q(3))*p.us_y;
oy = q(2) + sin(q(3))*p.us_x + cos(q(3))*p.us_y;
for a = linspace(-p.us_half, p.us_half, 9)          % rays inside the cone
    dx = cos(q(3) + a); dy = sin(q(3) + a);
    if abs(dx) < 1e-9, dx = 1e-9; end
    if abs(dy) < 1e-9, dy = 1e-9; end
    for i = 1:size(map.obs,1)                       % ray against each box
        o = map.obs(i,:);
        tx = sort(([o(1) o(2)] - ox)/dx);
        ty = sort(([o(3) o(4)] - oy)/dy);
        t0 = max(tx(1), ty(1)); t1 = min(tx(2), ty(2));
        if t1 >= t0 && t0 > 0, d = min(d, t0); end
    end
end
if d < p.us_max, d = d + 0.005*randn; end
end
