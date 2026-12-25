function [e, th, ok] = camera_lane2(q, xh)
% Camera + lane detection for one OR two lanes.
% q  = TRUE pose (only to draw the image)
% xh = last ESTIMATED pose (only to decide which tape is which)
% e  = measured y position + lane_w/2 (same meaning as in step 4 and 5)
p = params(); map = build_map(p, p.task);
W = 336; H = 188;

% Part A: the image (same as camera_lane.m)
f = (W/2)/tan(p.cam_hfov/2);
[u, v] = meshgrid(1:W, 1:H);
left = -(u - (W+1)/2)/f;
up   = -(v - (H+1)/2)/f;
down = sin(p.cam_pitch) - up*cos(p.cam_pitch);
floor_px = down > 0.02;
t = p.cam_h ./ max(down, 0.02);
X = p.cam_x + t.*(cos(p.cam_pitch) + up*sin(p.cam_pitch));
Y = p.cam_y + t.*left;
Xw = q(1) + cos(q(3))*X - sin(q(3))*Y;
Yw = q(2) + sin(q(3))*X + cos(q(3))*Y;
I = 0.8*ones(H, W);
for yL = map.lines
    I(floor_px & abs(Yw - yL) <= p.tape_w/2 & Xw < p.track_len + 2) = 0.1;
end
I = I + 0.05*randn(H, W);

% Part B: detection
dark = I < 0.45 & floor_px & X < 1.2;
px = zeros(1,1000); py = zeros(1,1000); n = 0;
for r = 1:H
    d = diff([0 dark(r,:) 0]);
    a = find(d == 1); b = find(d == -1) - 1;
    for k = 1:numel(a)
        if n >= 1000, break; end
        c = round((a(k) + b(k))/2);
        n = n + 1; px(n) = X(r,c); py(n) = Y(r,c);
    end
end
px = px(1:n); py = py(1:n);

ys = []; ths = []; w = [];
if n > 0
    % where each tape SHOULD appear, according to the estimate
    dist = zeros(numel(map.lines), n);
    for j = 1:numel(map.lines)
        dist(j,:) = abs(py - ((map.lines(j) - xh(2))/cos(xh(3)) - px*tan(xh(3))));
    end
    [dmin, idx] = min(dist, [], 1);
    for j = 1:numel(map.lines)
        m = idx == j & dmin < 0.12;
        if sum(m) < 8 || max(px(m)) - min(px(m)) < 0.1, continue; end
        cf = polyfit(px(m), py(m), 1);
        a = atan(-cf(1));
        ths(end+1) = a; ys(end+1) = map.lines(j) - cf(2)*cos(a); w(end+1) = sum(m); %#ok<AGROW>
    end
end
ok = double(~isempty(w));
if ok
    e  = sum(ys.*w)/sum(w) + p.lane_w/2;
    th = sum(ths.*w)/sum(w);
else
    e = 0; th = 0;
end
end
