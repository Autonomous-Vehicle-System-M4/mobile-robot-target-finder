function state = tracker_update(state, robot, image, scan)
% 관측 기록: state.obs(end+1,:) = [로봇x 로봇y 타깃방향 선길이 프레임 그룹]
%   선길이 = 이 방향으로 타깃이 있을 수 있는 최대 거리 (state.clip)
%   그룹 = 같은 타깃을 쏜 선들의 번호 (기준: grpGate)
if nargin < 4, scan = []; end
if isempty(robot) || isempty(image), return; end
state.rmin = image.spec.range_min;
state.rmax = image.spec.range_max;
state.frame = state.frame + 1;

u = find(image.img > 0);                      % 타깃이 보이는 칸들
% (cfg.useNegCheck) 몇 프레임마다 '어디를 봤고 무엇이 보였는지' 기록 → tracker_check 의 음성 증거 검사에 사용
if isfield(state,'negCheck') && state.negCheck && ~isempty(scan) && mod(state.frame, state.visEvery) == 0
    state = log_view(state, robot, image, scan, u);
end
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
% 이어 붙일 수 있는 그룹이 있으면 방위가 가장 가까운 그룹, 없으면 새 그룹
T = state.trk;
ok = false(size(T,1), 1);
if ~isempty(T)
    dB  = abs(atan2(sin(b - T(:,2)), cos(b - T(:,2))));
    gap = state.frame - T(:,3);
    mv  = hypot(robot.x - T(:,4), robot.y - T(:,5));
    ok  = dB <= state.grpGate & gap <= state.grpMaxGap & mv <= state.grpMaxMove & ...
          ~ismember(T(:,1), used);
end
if any(ok)
    % 후보가 여럿이면 방위가 가장 가까운 그룹에 붙임
    c = find(ok);
    [~, j] = min(dB(c));
    i = c(j);
    gid = T(i,1);
    state.trk(i,2:5) = [b, state.frame, robot.x, robot.y];
else
    gid = state.nextGroup;
    state.nextGroup = state.nextGroup + 1;
    state.trk(end+1,:) = [gid, b, state.frame, robot.x, robot.y];
end
% 오래된 그룹은 목록에서 정리
state.trk(state.frame - state.trk(:,3) > state.grpMaxGap, :) = [];
end

function r = clip_range(scan, relAng, state)
% 로봇 기준 각도 relAng 주변(±clipWin) 레이저 중 가장 먼 거리를 장애물 거리로 사용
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

function state = log_view(state, robot, image, scan, u)
% 시야 기록: 로봇 자세, 그 프레임 레이저 거리, 감지된 픽셀 덩어리의 상대 방위(최대 4개)
state.fov = image.spec.fov;
if isempty(state.visAng), state.visAng = scan.spec.angles(:)'; end
det = nan(1, 4);
if ~isempty(u)
    br = [0, find(diff(u) > 1), numel(u)];
    for g = 1:min(numel(br)-1, 4)
        uc = mean(u(br(g)+1 : br(g+1)));
        det(g) = -atan((uc - image.spec.cx) / image.spec.f);
    end
end
state.vis(end+1,:) = [robot.x, robot.y, robot.theta];
state.visScan(end+1,:) = scan.range(:)';
state.visDet(end+1,:) = det;
end
