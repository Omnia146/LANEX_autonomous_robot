% Run AFTER simulating: replays the run and saves it as a video.
p = params(); map = build_map(p, p.task);
q = out.q_log; if ndims(q) == 3, q = squeeze(q).'; end
t = out.tout;
tq = 0:0.1:t(end);                              % 10 frames per second
Q = interp1(t, q, tq);
last = find(Q(:,1) >= Q(end,1) - 0.005, 1);     % cut after the robot stops
Q = Q(1:last,:); tq = tq(1:last);

fig = figure('Color', 'w', 'Position', [100 100 1000 420]);
hold on; axis equal; box on
for y = map.lines
    patch([-0.3 11 11 -0.3], y + p.tape_w/2*[-1 -1 1 1], 'k');
end
for i = 1:size(map.obs,1)
    o = map.obs(i,:); patch(o([1 2 2 1]), o([3 3 4 4]), [0.8 0.5 0.2]);
end
bx = p.body_x + p.body_L/2*[-1 1 1 -1];  by = p.body_W/2*[-1 -1 1 1];
wx = p.r*[-1 1 1 -1];                    wy = p.wheel_w/2*[-1 -1 1 1];
ang = linspace(-p.us_half, p.us_half, 8);
sx = [p.us_x, p.us_x + 0.8*cos(ang)];    sy = [0, 0.8*sin(ang)];  % drawn 0.8 m long

beam  = patch(sx, sy, [0.3 0.7 0.3], 'FaceAlpha', 0.2, 'EdgeColor', 'none');
body  = patch(bx, by, [0.4 0.6 0.9]);
wheel = [patch(wx, wy, 'k'), patch(wx, wy, 'k')];
trail = plot(0, 0, 'b');

save_video = exist('VideoWriter') > 0;
if save_video
    vid = VideoWriter(sprintf('task%d.mp4', p.task), 'MPEG-4');
    vid.FrameRate = 10; open(vid);
end
for k = 1:numel(tq)
    c = cos(Q(k,3)); s = sin(Q(k,3));
    X = @(a,b) Q(k,1) + c*a - s*b;  Y = @(a,b) Q(k,2) + s*a + c*b;
    set(body, 'XData', X(bx,by), 'YData', Y(bx,by));
    set(beam, 'XData', X(sx,sy), 'YData', Y(sx,sy));
    for j = 1:2
        off = wy + (2*j - 3)*p.track/2;
        set(wheel(j), 'XData', X(wx,off), 'YData', Y(wx,off));
    end
    set(trail, 'XData', Q(1:k,1), 'YData', Q(1:k,2));
    xlim(Q(k,1) + [-0.5 1.8]); ylim([-0.55 0.55]);
    title(sprintf('Task %d   t = %.1f s', p.task, tq(k)));
    drawnow
    if save_video, writeVideo(vid, getframe(fig)); end
end
if save_video, close(vid); fprintf('Saved task%d.mp4\n', p.task); end
