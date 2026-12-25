function map = build_map(p, task)
% x = forward along the road, y = left. The middle tape is y = 0.
map.lane_y = [-p.lane_w/2, p.lane_w/2];     % centres: right lane, left lane

if task == 1
    map.lines = [-p.lane_w, 0];             % single lane
    map.obs   = zeros(0,4);
else
    map.lines = [-p.lane_w, 0, p.lane_w];   % two lanes
    map.obs   = zeros(numel(p.obs_x), 4);   % rows: [xmin xmax ymin ymax]
    for i = 1:numel(p.obs_x)
        yc = map.lane_y(p.obs_lane(i));
        map.obs(i,:) = [p.obs_x(i), p.obs_x(i) + p.obs_size(1), ...
                        yc - p.obs_size(2)/2, yc + p.obs_size(2)/2];
    end
end
end
