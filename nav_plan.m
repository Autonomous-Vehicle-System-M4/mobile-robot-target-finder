function [goal_pt, state, plan_info] = nav_plan(robot, scan, state, cfg)
% NAV_PLAN  [B 파트] 어디로 갈지 정하기
%   [goal_pt, state, plan_info] = nav_plan(robot, scan, state, cfg)
%
%   작성자: (이름을 적어 주세요)  - B: 목표 정하기 / 탐색 전략
%
%   매 걸음 호출합니다. 하는 일:
%     1) 레이저로 점유 격자 지도 갱신
%     2) 아직 안 가본 곳(미탐사 경계, frontier) 중 가장 가까운 곳을 목표로 정하고
%        BFS(너비 우선 탐색)로 벽을 피해 가는 경로 계산
%     3) 경로 위에서 로봇보다 cfg.lookahead 만큼 앞에 있는 점을 goal_pt 로 돌려줌
%
%   출력
%     goal_pt   : A 파트에 넘길 가까운 중간 목표 [x y].  [] 이면 멈추라는 뜻
%     state     : 지도와 경로가 들어 있는 상태 (다음 걸음에 다시 넣어 줌)
%     plan_info : 그림/디버깅용 (pose, final_goal, replanned)

[pose, ang, rng, max_range] = nav_read_sensors(robot, scan, cfg);
state.step = state.step + 1;
x = pose(1); y = pose(2);

% ---------- 1) 지도 갱신 ----------
state = update_map(state, cfg, pose, ang, rng, max_range);

goal_pt = [];
plan_info.pose = pose;
plan_info.final_goal = state.goal;
plan_info.replanned = false;

if state.stop
    return;
end

% ---------- 막힘 감지: 오래 제자리면 지금 목표를 포기 ----------
if isempty(state.stuck_ref) || hypot(x - state.stuck_ref(1), y - state.stuck_ref(2)) > cfg.stuck_move
    state.stuck_ref = [x y];
    state.stuck_count = 0;
else
    state.stuck_count = state.stuck_count + 1;
end
if state.stuck_count > cfg.stuck_steps && ~isempty(state.goal)
    state.blacklist(end+1, :) = state.goal;
    state.path = [];
    state.stuck_count = 0;
end

% ---------- 2) 경로계획 (필요할 때만) ----------
need_plan = isempty(state.path) || (state.step - state.last_plan >= cfg.replan_every);
if ~need_plan && ~isempty(state.goal)
    need_plan = hypot(x - state.goal(1), y - state.goal(2)) < cfg.goal_tol;
end
if need_plan
    [state.path, state.goal] = plan_path(state, cfg, pose);
    state.last_plan = state.step;
    plan_info.replanned = true;
    plan_info.final_goal = state.goal;
    if isempty(state.path)
        state.done = isempty(state.goal_override);   % 더 갈 곳 없음 = 탐사 끝
        return;
    end
    state.done = false;
end

% ---------- 3) 경로 위의 가까운 중간 목표 ----------
P = state.path;
d = hypot(P(:,1) - x, P(:,2) - y);
[~, k] = min(d);
ahead = find(d(k:end) >= cfg.lookahead, 1);
if isempty(ahead)
    goal_pt = P(end, :);
else
    goal_pt = P(k + ahead - 1, :);
end
end


% =====================================================================
function state = update_map(state, cfg, pose, ang, rng, max_range)
n = state.n;
L = state.L;
x = pose(1); y = pose(2); th = pose(3);
step = cfg.res / 2;
for b = 1:numel(ang)
    r = rng(b);
    a = th + ang(b);
    hit = r < max_range * 0.98;              % 최대거리 미만이면 무언가에 맞은 것
    if r - cfg.res > 0                       % 로봇~맞은 점 직전까지는 빈 공간
        s = 0:step:(r - cfg.res);
        [ci, cj] = w2c(x + s * cos(a), y + s * sin(a), cfg, n);
        idx = unique(ci + (cj - 1) * n);
        L(idx) = L(idx) + cfg.l_free;
    end
    if hit
        [ci, cj] = w2c(x + r * cos(a), y + r * sin(a), cfg, n);
        L(ci, cj) = L(ci, cj) + cfg.l_occ - cfg.l_free;
    end
end
% 다른 파트가 알려 준 장애물(타깃 등)은 확실한 장애물로 표시
for k = 1:size(state.known_obstacles, 1)
    o = state.known_obstacles(k, :);
    rc = ceil(o(3) / cfg.res);
    [ci, cj] = w2c(o(1), o(2), cfg, n);
    L(max(ci-rc,1):min(ci+rc,n), max(cj-rc,1):min(cj+rc,n)) = cfg.l_clamp;
end
state.L = max(-cfg.l_clamp, min(cfg.l_clamp, L));
end


% =====================================================================
function [path, goal] = plan_path(state, cfg, pose)
% 넉넉한 안전 거리로 먼저 찾고, 길이 없으면(구석, 좁은 통로) 좁은 안전 거리로 다시 찾음
for margin = [cfg.inflate_margin, cfg.inflate_margin_min]
    [path, goal] = plan_path_margin(state, cfg, pose, margin);
    if ~isempty(path), return; end
end
end


function [path, goal] = plan_path_margin(state, cfg, pose, margin)
n = state.n;
L = state.L;
occ  = L > cfg.occ_th;
free = L < cfg.free_th;
unknown = ~occ & ~free;

% 장애물을 (로봇 반지름 + 여유)만큼 부풀림 → 그 밖으로만 다니면 안전
rc = ceil((cfg.robot_radius + margin) / cfg.res);
infl = conv2(double(occ), disk_kernel(rc), 'same') > 0;
passable = free & ~infl;

[si, sj] = w2c(pose(1), pose(2), cfg, n);
% 로봇이 지금 부풀린 영역 안에 있으면 빠져나올 수 있게 주변만 조금 허용
rr = ceil(cfg.robot_radius / cfg.res);
hard = conv2(double(occ), disk_kernel(rr), 'same') > 0;
i0 = max(si-rc, 1); i1 = min(si+rc, n);
j0 = max(sj-rc, 1); j1 = min(sj+rc, n);
passable(i0:i1, j0:j1) = passable(i0:i1, j0:j1) | (free(i0:i1, j0:j1) & ~hard(i0:i1, j0:j1));
passable(si, sj) = true;

% 목표 후보
if ~isempty(state.goal_override)
    target = false(n, n);
    [gi, gj] = w2c(state.goal_override(1), state.goal_override(2), cfg, n);
    target(gi, gj) = true;
    min_d = 0;
else
    % 미탐사 경계(frontier): 다닐 수 있는 칸 중 상하좌우에 미탐사 칸이 있는 곳
    unk_nb = false(n, n);
    unk_nb(2:end, :)   = unk_nb(2:end, :)   | unknown(1:end-1, :);
    unk_nb(1:end-1, :) = unk_nb(1:end-1, :) | unknown(2:end, :);
    unk_nb(:, 2:end)   = unk_nb(:, 2:end)   | unknown(:, 1:end-1);
    unk_nb(:, 1:end-1) = unk_nb(:, 1:end-1) | unknown(:, 2:end);
    target = passable & unk_nb;
    b = ceil(cfg.blacklist_radius / cfg.res);
    for k = 1:size(state.blacklist, 1)
        [bi, bj] = w2c(state.blacklist(k,1), state.blacklist(k,2), cfg, n);
        target(max(bi-b,1):min(bi+b,n), max(bj-b,1):min(bj+b,n)) = false;
    end
    min_d = cfg.min_frontier_dist / cfg.res;
end

% BFS (8방향) : 로봇 위치에서 가장 가까운 목표 후보를 찾음
N = n * n;
parent = zeros(N, 1);
dist   = inf(N, 1);
queue  = zeros(N, 1);
s = si + (sj - 1) * n;
parent(s) = s; dist(s) = 0;
queue(1) = s; head = 1; tail = 1;
di = [-1 1 0 0 -1 -1 1 1];
dj = [0 0 -1 1 -1 1 -1 1];
dw = [1 1 1 1 sqrt(2) sqrt(2) sqrt(2) sqrt(2)];
best = 0;
while head <= tail
    c = queue(head); head = head + 1;
    if target(c) && dist(c) >= min_d
        best = c; break;
    end
    ci = mod(c - 1, n) + 1;
    cj = floor((c - 1) / n) + 1;
    for k = 1:8
        ni = ci + di(k); nj = cj + dj(k);
        if ni >= 1 && ni <= n && nj >= 1 && nj <= n
            nb = ni + (nj - 1) * n;
            if passable(nb) && parent(nb) == 0
                parent(nb) = c;
                dist(nb) = dist(c) + dw(k);
                tail = tail + 1;
                queue(tail) = nb;
            end
        end
    end
end

if best == 0
    path = []; goal = [];
    return;
end
% 목표에서 거꾸로 따라가며 경로 복원
cells = zeros(round(dist(best)) * 2 + 2, 1);
m = 0; c = best;
while c ~= s
    m = m + 1; cells(m) = c;
    c = parent(c);
end
if m == 0, cells(1) = s; m = 1; end    % 목표가 바로 현재 칸인 경우
cells = flipud(cells(1:m));
pi_ = mod(cells - 1, n) + 1;
pj_ = floor((cells - 1) / n) + 1;
path = [(pi_ - 0.5) * cfg.res, (pj_ - 0.5) * cfg.res];
goal = path(end, :);
end


% =====================================================================
function [i, j] = w2c(x, y, cfg, n)
% 맵 좌표(m) → 격자 칸 번호
i = min(max(floor(x / cfg.res) + 1, 1), n);
j = min(max(floor(y / cfg.res) + 1, 1), n);
end

function K = disk_kernel(r)
[X, Y] = meshgrid(-r:r, -r:r);
K = double(X.^2 + Y.^2 <= r^2);
end
