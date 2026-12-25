% Run AFTER simulating: path, sonar and scoring.
p = params(); map = build_map(p, p.task);
q = out.q_log; if ndims(q) == 3, q = squeeze(q).'; end
d = out.d_log; if ndims(d) == 3, d = squeeze(d).'; end

figure;
subplot(2,1,1); hold on; grid on
for y = map.lines, plot([-0.3 11], [y y], 'k', 'LineWidth', 3); end
for i = 1:size(map.obs,1)
    o = map.obs(i,:); patch(o([1 2 2 1]), o([3 3 4 4]), [0.8 0.5 0.2]);
end
plot(q(:,1), q(:,2), 'b', 'LineWidth', 1.5);
ylim([-0.5 0.5]); xlabel('x [m]'); ylabel('y [m]'); title('True path');
subplot(2,1,2); plot((0:size(d,1)-1)*0.05, min(d,[],2), 'LineWidth', 1.2); grid on
xlabel('t [s]'); ylabel('closest sonar [m]');

% wheels on tape
c = cos(q(:,3)); s = sin(q(:,3));
wx = [-p.r p.r];
on_outer = false(size(q,1),1); on_mid = on_outer;
for side = [-1 1]
    for k = 1:2
        yw = q(:,2) + s*wx(k) + c*side*p.track/2;
        for y = map.lines
            hit = abs(yw - y) <= (p.tape_w + p.wheel_w)/2;
            if y == 0 && p.task == 2, on_mid = on_mid | hit;
            else, on_outer = on_outer | hit; end
        end
    end
end
% body against obstacles
[bx, by] = meshgrid(linspace(-p.body_L/2, p.body_L/2, 15) + p.body_x, ...
                    linspace(-p.body_W/2, p.body_W/2, 15));
crash = false;
for k = 1:10:size(q,1)
    X = q(k,1) + c(k)*bx - s(k)*by;  Y = q(k,2) + s(k)*bx + c(k)*by;
    for i = 1:size(map.obs,1)
        o = map.obs(i,:);
        crash = crash || any(X(:)>=o(1) & X(:)<=o(2) & Y(:)>=o(3) & Y(:)<=o(4));
    end
end
fprintf('Collision: %d\n', crash);
fprintf('Outer tape touches: %d\n', sum(diff([0; on_outer]) == 1));
fprintf('Middle tape crossings (wheel events): %d\n', sum(diff([0; on_mid]) == 1));
fprintf('Final position: x = %.2f m, y = %.2f m\n', q(end,1), q(end,2));
i10 = find(q(:,1) >= p.track_len, 1);
if isempty(i10), disp('Did not reach 10 m');
else, fprintf('Time to 10 m: %.1f s\n', out.tout(i10)); end
