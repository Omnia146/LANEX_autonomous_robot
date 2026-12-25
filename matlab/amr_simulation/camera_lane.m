function [e, th, ok, dbg] = camera_lane(q)
% Simulated camera + lane detection.
% Input  q  = TRUE robot pose [x; y; theta] (used ONLY to draw the image)
% Output e  = lateral offset from the lane centre [m] (+ = robot is left)
%        th = heading relative to the lane [rad]    (+ = pointing left)
%        ok = 1 if at least one tape was found
p = params();
W = 336; H = 188;                    % half the ZED size, same field of view

%% PART A: make the image the camera would see
f = (W/2)/tan(p.cam_hfov/2);                   % focal length [pixels]
[u, v] = meshgrid(1:W, 1:H);
left = -(u - (W+1)/2)/f;
up   = -(v - (H+1)/2)/f;
down = sin(p.cam_pitch) - up*cos(p.cam_pitch); % ray going downwards
floor_px = down > 0.02;                        % pixels that see the floor
t = p.cam_h ./ max(down, 0.02);
X = p.cam_x + t.*(cos(p.cam_pitch) + up*sin(p.cam_pitch));  % ahead of axle
Y = p.cam_y + t.*left;                                      % left of robot

Xw = q(1) + cos(q(3))*X - sin(q(3))*Y;         % same point on the track
Yw = q(2) + sin(q(3))*X + cos(q(3))*Y;
map = build_map(p, 1);
I = 0.8*ones(H, W);
for yL = map.lines
    I(floor_px & abs(Yw - yL) <= p.tape_w/2 & Xw < p.track_len + 2) = 0.1;
end
I = I + 0.05*randn(H, W);                      % sensor noise

%% PART B: detect the lane (uses only the image I and the camera geometry)
dark = I < 0.45 & floor_px & X < 1.2;          % 1) threshold, near floor only
L = zeros(0,2); R = zeros(0,2);                % [X Y] points of each tape
for r = 1:H                                    % 2) scan every image row
    d = diff([0 dark(r,:) 0]);
    a = find(d == 1); b = find(d == -1) - 1;   % start and end of dark runs
    if isempty(a), continue; end
    c = round((a + b)/2);                      % centre pixel of each run
    px = X(r,c); py = Y(r,c);                  % 3) pixel -> floor position
    iL = find(py > 0); iR = find(py <= 0);
    if ~isempty(iL)                            % nearest tape on the left
        [~, k] = min(py(iL)); L(end+1,:) = [px(iL(k)) py(iL(k))]; %#ok<AGROW>
    end
    if ~isempty(iR)                            % nearest tape on the right
        [~, k] = max(py(iR)); R(end+1,:) = [px(iR(k)) py(iR(k))]; %#ok<AGROW>
    end
end

off = []; slope = [];                          % 4) fit Y = c0 + c1*X
if size(L,1) >= 5
    cL = polyfit(L(:,1), L(:,2), 1); slope(end+1) = cL(1);
    off(end+1) = cL(2) - p.lane_w/2;
end
if size(R,1) >= 5
    cR = polyfit(R(:,1), R(:,2), 1); slope(end+1) = cR(1);
    off(end+1) = cR(2) + p.lane_w/2;
end
ok = double(~isempty(off));
if ok                                          % 5) errors of the robot
    th = atan(-mean(slope));
    e  = -mean(off)*cos(th);
else
    th = 0; e = 0;
end
dbg.I = I; dbg.L = L; dbg.R = R;
end
