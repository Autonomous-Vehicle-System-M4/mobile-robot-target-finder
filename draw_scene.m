% 작성: Taeyoung Kim
function draw_scene(fig, cfg, navCfg, k, pose, L, scan, nav, tgt, confirmed, est, trueMap, trueTarget)

if ~ishandle(fig), return; end
set(0, 'CurrentFigure', fig); clf; hold on; box on;
S = cfg.mapSize;

% 지도
if isfield(nav, 'L') && ~isempty(nav.L)
    r = navCfg.res;
    imagesc([r/2, S - r/2], [r/2, S - r/2], -nav.L');
    colormap(gray); set(gca, 'YDir', 'normal');
end

% 정답 (테스트용)
for i = 1:size(trueMap, 1)
    m = trueMap(i,:);
    rectangle('Position', [m(1) m(2) m(3)-m(1) m(4)-m(2)], 'EdgeColor', 'r');
end
if ~isempty(trueTarget)
    plot(trueTarget(:,1), trueTarget(:,2), 'kx', 'MarkerSize', 12, 'LineWidth', 2);
end

% 관측 방향선 (최근 40개)
if isfield(tgt, 'obs') && ~isempty(tgt.obs)
    O = tgt.obs(max(1, end-40+1):end, :);
    if size(O,2) >= 4, len = O(:,4); else, len = tgt.rmax*ones(size(O,1),1); end
    X = [O(:,1)'; (O(:,1) + len.*cos(O(:,3)))'; nan(1, size(O,1))];
    Y = [O(:,2)'; (O(:,2) + len.*sin(O(:,3)))'; nan(1, size(O,1))];
    plot(X(:), Y(:), '-', 'Color', [0.8 0.6 1]);
end

% 레이저
ok = scan.range < scan.spec.max_range - 1e-6;
a  = pose.theta + scan.spec.angles(ok);
plot(pose.x + scan.range(ok).*cos(a), pose.y + scan.range(ok).*sin(a), 'r.', 'MarkerSize', 6);

% 경로/목표
if isfield(nav, 'path') && ~isempty(nav.path)
    plot(nav.path(:,1), nav.path(:,2), 'c-', 'LineWidth', 1.5);
end
if isfield(nav, 'goal') && ~isempty(nav.goal)
    plot(nav.goal(1), nav.goal(2), 'gp', 'MarkerSize', 14, 'MarkerFaceColor', 'g');
end

% 궤적
n = k + 1;
plot(L.pose(1:n,1), L.pose(1:n,2), 'b-', 'LineWidth', 1.5);

% 결과
if ~isempty(confirmed)
    plot(confirmed(:,1), confirmed(:,2), 'mo', 'MarkerSize', 14, 'LineWidth', 2.5);
end
if ~isempty(est)
    plot(est(:,1), est(:,2), 'gx', 'MarkerSize', 16, 'LineWidth', 3);
    for i = 1:size(est,1)
        text(est(i,1)+0.5, est(i,2)+0.5, sprintf('T%d (%.2f, %.2f)', i, est(i,1), est(i,2)), ...
            'Color', [0 0.5 0], 'FontWeight', 'bold');
    end
end

% 로봇 + 카메라 시야
th = linspace(0, 2*pi, 30);
plot(pose.x + cfg.robotRadius*cos(th), pose.y + cfg.robotRadius*sin(th), 'b-', 'LineWidth', 1.5);
plot([pose.x pose.x+0.6*cos(pose.theta)], [pose.y pose.y+0.6*sin(pose.theta)], 'b-', 'LineWidth', 2);
for s = [-1 1]
    plot([pose.x pose.x+3*cos(pose.theta+s*pi/4)], [pose.y pose.y+3*sin(pose.theta+s*pi/4)], ':', 'Color', [0.9 0.6 0]);
end

axis equal; xlim([0 S]); ylim([0 S]);
title(sprintf('step %d  (t = %.1f s)   Found targets %d/3', k, k*cfg.dt, size(confirmed,1)));
drawnow limitrate;
end
