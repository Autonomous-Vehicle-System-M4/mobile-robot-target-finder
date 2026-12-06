% 작성: Jeongeun Jung
function draw_nav(fig, state, cfg, traj, goal_pt, map, target)

figure(fig); clf; hold on; axis equal;
S = cfg.map_size;
imagesc([cfg.res/2, S - cfg.res/2], [cfg.res/2, S - cfg.res/2], -state.L');
colormap(gray); set(gca, 'YDir', 'normal');
if nargin >= 6 && ~isempty(map)
    for r = 1:size(map, 1)
        rectangle('Position', [map(r,1), map(r,2), map(r,3)-map(r,1), map(r,4)-map(r,2)], 'EdgeColor', 'r');
    end
end
if nargin >= 7 && ~isempty(target)
    plot(target(:,1), target(:,2), 'g*', 'MarkerSize', 12);
end
if ~isempty(traj)
    plot(traj(:,1), traj(:,2), 'b-', 'LineWidth', 1.2);
    plot(traj(end,1), traj(end,2), 'bo', 'MarkerSize', 8, 'MarkerFaceColor', 'b');
end
if ~isempty(state.path)
    plot(state.path(:,1), state.path(:,2), 'c-', 'LineWidth', 1.5);
end
if ~isempty(goal_pt)
    plot(goal_pt(1), goal_pt(2), 'ro', 'MarkerSize', 7, 'MarkerFaceColor', 'r');
end
xlim([0 S]); ylim([0 S]);
title(sprintf('step %d', state.step));
drawnow;
end
