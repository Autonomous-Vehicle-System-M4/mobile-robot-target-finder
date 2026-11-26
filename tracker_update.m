function state = tracker_update(state, robot, image)
if isempty(robot) || isempty(image), return; end
state.rmin = image.spec.range_min;
state.rmax = image.spec.range_max;

u = find(image.img > 0);                      % 타깃이 보이는 칸들
if isempty(u), return; end
br = [0, find(diff(u) > 1), numel(u)];        % 붙어 있는 칸은 한 타깃으로 묶기
for g = 1:numel(br)-1
    uc  = mean(u(br(g)+1 : br(g+1)));
    phi = atan((uc - image.spec.cx) / image.spec.f);
    state.obs(end+1,:) = [robot.x, robot.y, robot.theta - phi];
end
end