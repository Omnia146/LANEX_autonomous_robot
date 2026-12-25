% Run AFTER simulating the Simulink model (needs the variable "out").
q = out.q_log;
if ndims(q) == 3, q = squeeze(q).'; end      % make it N-by-3
figure; plot(q(:,1), q(:,2), 'b', 'LineWidth', 1.5); axis equal; grid on
xlabel('x [m]'); ylabel('y [m]'); title('Robot path');
fprintf('Final pose: x = %.3f m, y = %.3f m, heading = %.1f deg\n', ...
        q(end,1), q(end,2), rad2deg(q(end,3)));
fprintf('Path height (circle test = diameter): %.3f m\n', max(q(:,2)) - min(q(:,2)));
