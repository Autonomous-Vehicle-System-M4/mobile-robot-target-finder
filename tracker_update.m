function state = tracker_update(state, robot, image, scan)
% 관측 기록: state.obs(end+1,:) = [로봇x 로봇y 타깃방향 선길이 프레임 그룹]
%   선길이 = 이 방향으로 타깃이 있을 수 있는 최대 거리.
%     scan 을 주고 state.clip 이 true 이면, 같은 방향 레이저가 장애물에 맞은 거리(+여유)까지만.
%   그룹 = 같은 타깃을 연달아 보며 쏜 선들의 번호.
%     타깃은 안 움직이므로, 로봇이 조금 움직이는 동안 같은 타깃의 (맵 기준) 방위는 거의 그대로다.
%     직전에 본 그룹과 방위가 grpGate 안이면 같은 그룹으로 이어 붙이고, 아니면 새 그룹.
%     한 프레임 안의 선들은 서로 다른 그룹에만 들어간다 (한 화면에 보인 두 점은 다른 타깃).
if nargin < 4, scan = []; end
if isempty(robot) || isempty(image), return; end
state.rmin = image.spec.range_min;
state.rmax = image.spec.range_max;
state.frame = state.frame + 1;

u = find(image.img > 0);                      % 타깃이 보이는 칸들
if isempty(u), return; end
br = [0, find(diff(u) > 1), numel(u)];        % 붙어 있는 칸은 한 타깃으로 묶기
used = [];                                    % 이번 프레임에 이미 쓴 그룹
for g = 1:numel(br)-1
    uc  = mean(u(br(g)+1 : br(g+1)));
    phi = atan((uc - image.spec.cx) / image.spec.f);
    b   = robot.theta - phi;
    r   = state.rmax;
    if state.clip && ~isempty(scan)
        r = clip_range(scan, -phi, state);
    end
    [state, gid] = assign_group(state, robot, b, used);
    used(end+1) = gid; %#ok<AGROW>
    state.obs(end+1,:) = [robot.x, robot.y, b, r, state.frame, gid];
end
end

function [state, gid] = assign_group(state, robot, b, used)
% 이어 붙일 수 있는 그룹이 딱 하나면 그 그룹, 없거나 둘 이상(애매)이면 새 그룹
T = state.trk;
ok = false(size(T,1), 1);
if ~isempty(T)
    dB  = abs(atan2(sin(b - T(:,2)), cos(b - T(:,2))));
    gap = state.frame - T(:,3);
    mv  = hypot(robot.x - T(:,4), robot.y - T(:,5));
    ok  = dB <= state.grpGate & gap <= state.grpMaxGap & mv <= state.grpMaxMove & ...
          ~ismember(T(:,1), used);
end
if sum(ok) == 1
    i = find(ok);
    gid = T(i,1);
    state.trk(i,2:5) = [b, state.frame, robot.x, robot.y];
else
    gid = state.nextGroup;
    state.nextGroup = state.nextGroup + 1;
    state.trk(end+1,:) = [gid, b, state.frame, robot.x, robot.y];
end
% 오래된 그룹은 목록에서 정리 (기록된 obs 의 그룹 번호는 그대로)
state.trk(state.frame - state.trk(:,3) > state.grpMaxGap, :) = [];
end

function r = clip_range(scan, relAng, state)
% 로봇 기준 각도 relAng 주변(±clipWin) 레이저 중 가장 먼 거리를 장애물 거리로 본다.
% (가장 먼 값을 쓰는 이유: 문틈 가장자리에서 옆 빔이 문틀에 맞아 선이 너무 짧아지는 것 방지)
r = state.rmax;
ang = scan.spec.angles(:);
rng = scan.range(:);
d = abs(atan2(sin(ang - relAng), cos(ang - relAng)));
near = d <= state.clipWin;
if ~any(near), return; end                    % 레이저가 이 방향을 안 봄 → 자르지 않음
m = max(rng(near));
if ~isfinite(m) || m >= scan.spec.max_range - 1e-6, return; end   % 아무것도 안 맞음
r = min(state.rmax, m + state.clipMargin);
end
