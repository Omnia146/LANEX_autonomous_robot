% Run AFTER simulating the Simulink model (needs "out" in the workspace).
p = params();
q = out.q_log;
if ndims(q) == 3, q = squeeze(q).'; end
t = out.tout;
x = q(:,1); y = q(:,2); th = q(:,3);
e = y - (-p.lane_w/2);                       % distance from lane centre

figure;
subplot(2,1,1); plot(x, y, 'b', 'LineWidth', 1.5); hold on; grid on
plot(x([1 end]), [0 0], 'k', 'LineWidth', 3);
plot(x([1 end]), -p.lane_w*[1 1], 'k', 'LineWidth', 3);
ylim([-0.45 0.05]); xlabel('x [m]'); ylabel('y [m]'); title('Path in the right lane');
subplot(2,1,2); plot(t, 100*e, 'LineWidth', 1.5); grid on
xlabel('t [s]'); ylabel('lateral error [cm]');

% gap between the wheels and the tape edges (negative = touching)
yl = y + p.track/2*cos(th);  yr = y - p.track/2*cos(th);
gap = min(min(-p.tape_w/2 - (yl + p.wheel_w/2)), ...
          min((yr - p.wheel_w/2) - (-p.lane_w + p.tape_w/2)));
k = find(abs(e) > 0.005, 1, 'last');
if isempty(k), ts = 0; else, ts = t(k); end
fprintf('Smallest wheel-to-tape gap: %.1f cm\n', 100*gap);
fprintf('Stays within 5 mm of centre after: %.1f s\n', ts);
fprintf('Final error: %.1f mm, distance travelled: %.2f m\n', 1000*abs(e(end)), x(end));
