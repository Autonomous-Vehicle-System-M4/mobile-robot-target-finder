function [rs, ctl] = reobserve_step(rs, pose, tgt, confirmed, nav, navCfg, k, planFailed, tgtDone, force)
% REOBSERVE_STEP  미확정 타깃 능동 재관측 (막다른 칸 등에서 '봤는데 못 찾음' 해결용)
%   [rs, ctl] = reobserve_step(rs, pose, tgt, confirmed, nav, navCfg, k, planFailed, tgtDone, force)
%
%   문제: 로봇이 타깃 쪽으로 직진하며 관측하면 방위선들이 거의 평행 →
%         estimate_targets 의 교차각 10도 조건을 통과하는 쌍이 적어 확정 실패.
%   해결:
%     1) 확정 타깃으로 설명되지 않는 방위선 묶음(bundle)을 찾고, 방위각 퍼짐이 작으면
%        (= 삼각측량이 안 되는 기하) 기존 관측과 크게 다른 각도에서 볼 수 있는 지점을 고름
%     2) 그 지점을 nav.goal_override 로 보내 frontier 탐색보다 우선 처리 (칸을 떠나기 전에 확인)
%        도착하면 타깃 쪽으로 몸을 돌려 잠시 관측. 같은 묶음은 최대 max_attempts 번만 시도
%
%   입력
%     rs         : 이 함수의 상태. 처음엔 [] 를 넣으면 초기화
%     pose       : robot 구조체 (x, y, theta)
%     tgt        : tracker 상태 (obs, rmin, rmax)
%     confirmed  : 확정된 타깃 [x y; ...]
%     nav        : nav_plan 상태 (L 점유 격자, done)
%     navCfg     : nav_config 결과
%     k          : 현재 스텝 번호
%     planFailed : 직전 스텝에서 override 목표로 경로를 못 찾았으면 true
%     tgtDone    : 타깃 3개 확정 여부
%     force      : true 면 주기와 무관하게 지금 묶음 검사 (탐사 종료 직전 등)
%   출력
%     ctl.override   : nav.goal_override 에 넣을 값 ([] 이면 일반 탐색)
%     ctl.wheel      : [wL wR] 이 비어 있지 않으면 이 바퀴 명령으로 덮어씀 (관측 회전)
%     ctl.reset_path : true 면 nav.path = [] 로 즉시 재계획
%     ctl.mode       : 'idle' / 'go' / 'look'

if nargin < 10, force = false; end
if isempty(rs), rs = init_state(); end
p = params(navCfg);

switch rs.mode
    case 'idle'
        if ~tgtDone && (force || mod(k, p.check_every) == 0)
            B = find_bundle(rs, tgt, confirmed, nav, navCfg, p);
            if ~isempty(B)
                V = pick_viewpoint(B, pose, nav, navCfg, rs, p, tgt.rmin, tgt.rmax);
                if isempty(V)
                    rs = add_attempt(rs, B.anchor, p);          % 갈 곳이 없으면 시도 1회로 침
                else
                    rs.mode = 'go';
                    rs.vp = V;
                    rs.anchor = B.anchor;
                    rs.bundle = B;                              % 성공 판정용 (다발 방향/위치)
                    rs.obs_start = size(tgt.obs, 1);            % 이후 관측만 새 관측으로 봄
                    rs.deadline = k + ceil(p.timeout_factor * hypot(V(1)-pose.x, V(2)-pose.y) ...
                                          / (navCfg.v_max * p.dt)) + p.timeout_extra;
                    rs.need_reset = true;
                    fprintf(['[%5d] 재관측 시작: 후보 (%.1f, %.1f), 방위 퍼짐 %.1f도, 선 %d개, ' ...
                             '구간 (%.1f, %.1f)~(%.1f, %.1f) -> 관측점 (%.1f, %.1f)\n'], ...
                        k, B.anchor(1), B.anchor(2), B.spread, B.n, B.seg_pts(1,:), B.seg_pts(2,:), V(1), V(2));
                end
            end
        end

    case 'go'
        if tgtDone
            rs = finish(rs, false, p);
        elseif planFailed || k > rs.deadline
            rs.bad_vp(end+1, :) = rs.vp;                         % 이 관측점은 다시 안 고름
            fprintf('[%5d] 재관측 실패(%s): 관측점 (%.1f, %.1f)\n', k, ...
                ternary(planFailed, '경로 없음', '시간 초과'), rs.vp(1), rs.vp(2));
            rs = finish(rs, true, p);
        elseif hypot(rs.vp(1) - pose.x, rs.vp(2) - pose.y) < p.arrive_tol
            % [A-2] 관측점에서 구간 양 끝을 보는 방향 → 한쪽 끝(+여유)에서 다른 쪽 끝(+여유)까지 훑기
            E = rs.bundle.seg_pts;
            b1 = atan2(E(1,2) - pose.y, E(1,1) - pose.x);
            b2 = atan2(E(2,2) - pose.y, E(2,1) - pose.x);
            dirn = sign(wrap(b2 - b1)); if dirn == 0, dirn = 1; end
            mg = deg2rad(p.sweep_margin);
            rs.sweep_from = wrap(b1 - dirn * mg);
            rs.sweep_dir  = dirn;
            rs.sweep_span = abs(wrap(b2 - b1)) + 2 * mg;
            rs.swept = 0;
            rs.look_phase = 1;                                   % 1: 시작 방향 맞추기, 2: 훑기
            rs.mode = 'look';
            rs.look_left = p.look_steps;
        end

    case 'look'
        if tgtDone
            rs = finish(rs, false, p);
        elseif rs.look_left <= 0 || rs.look_phase == 3
            [ok, nGood] = reobs_success(rs, tgt, p);
            if ok
                % [A-1] 새 각도에서 실제로 봤음 → 이 다발은 해결된 것으로 기록, 다시 재관측 안 함
                rs.solved(end+1, :) = rs.anchor(:)';
                fprintf('[%5d] 재관측 성공: 후보 (%.1f, %.1f), 교차 관측 %d개\n', k, rs.anchor(1), rs.anchor(2), nGood);
                rs = finish(rs, false, p);
            else
                % [A-1] 새 각도 관측이 없음 → 실패. 시도 횟수만 올리고 다른 관측점으로 재시도
                rs.bad_vp(end+1, :) = rs.vp;
                fprintf('[%5d] 재관측 실패(새 각도 관측 없음): 후보 (%.1f, %.1f)\n', k, rs.anchor(1), rs.anchor(2));
                rs = finish(rs, true, p);
            end
        else
            rs.look_left = rs.look_left - 1;
        end
end

% ---------- 출력 ----------
ctl.mode = rs.mode;
ctl.override = [];
ctl.wheel = [];
if any(strcmp(rs.mode, {'go', 'look'})), ctl.override = rs.vp; end
if strcmp(rs.mode, 'look')
    % [A-2] 제자리 회전으로 타깃 가능 구간 전체를 훑음
    if rs.look_phase == 1
        % 시작 방향으로 돌기
        err = wrap(rs.sweep_from - pose.theta);
        w = max(-p.look_w, min(p.look_w, p.k_look * err));
        if abs(err) < deg2rad(5)
            rs.look_phase = 2;
        end
    elseif rs.look_phase == 2
        % 기준 방향을 일정 속도로 돌리며 따라감 (명령 적분이라 위치 노이즈 영향 적음)
        rs.swept = min(rs.swept + p.sweep_w * p.dt, rs.sweep_span);
        ref = wrap(rs.sweep_from + rs.sweep_dir * rs.swept);
        w = rs.sweep_dir * p.sweep_w + p.k_look * wrap(ref - pose.theta);
        w = max(-p.look_w, min(p.look_w, w));
        if rs.swept >= rs.sweep_span
            rs.look_phase = 3;                                   % 다음 스텝에 성공/실패 판정
        end
    else
        w = 0;
    end
    ws = w * navCfg.wheel_dist / 2;
    if strcmp(navCfg.wheel_input, 'angular'), ws = ws / navCfg.wheel_radius; end
    ctl.wheel = [-ws, ws];
end
ctl.reset_path = rs.need_reset;
rs.need_reset = false;
end


% =====================================================================
function p = params(navCfg)
p.check_every   = 25;    % 몇 스텝마다 묶음 검사 (tracker_check 와 같은 주기)
p.min_obs       = 6;     % 묶음으로 인정할 최소 (중복 제거 후) 방위선 수
p.explain_tol   = 0.5;   % 확정 타깃을 이 거리 안으로 지나는 선은 '설명됨' [m]
p.vote_step     = 0.5;   % 방위선 위 투표 점 간격 [m]
p.vote_bin      = 1.0;   % 투표 격자 크기 [m]
p.bundle_tol    = 0.75;  % 후보점을 이 거리 안으로 지나는 선을 묶음으로 봄 [m]
p.spread_ok     = 25;    % 방위각 퍼짐이 이 각도(도) 이상이면 기하가 충분 → 재관측 불필요
p.max_attempts  = 2;     % 같은 후보에 대한 최대 재관측 횟수
p.same_anchor   = 2.0;   % 이 거리 안의 후보는 같은 후보로 봄 [m]
p.view_dists    = [2 3 4 5 6];    % [A-2] 구간 중심선에서 옆으로 떨어진 거리 후보 [m]
p.view_shifts   = [-0.25 0 0.25]; % [A-2] 구간 길이 대비 중심선 방향 이동 후보
p.min_cross     = 30;    % [A-2] 구간 양 끝을 보는 시선이 다발과 이루는 최소 각도 [도]
p.w_dist        = 0.02;  % 관측점 점수: 이동 거리 1 m 당 감점
p.w_los         = 0.3;   % [A-2] 관측점 점수: 구간이 가려지지 않고 보이는 비율 가중치
p.bad_vp_radius = 0.7;   % 실패한 관측점 근처는 제외 [m]
p.arrive_tol    = 0.5;   % 관측점 도착 판정 [m]
p.look_steps    = 250;   % 관측 단계 최대 스텝 수 (안전용 제한)
p.look_w        = 1.5;   % 관측 회전 최대 각속도 [rad/s]
p.k_look        = 2.0;   % 관측 회전 게인
p.sweep_w       = 0.4;   % [A-2] 구간을 훑는 회전 속도 [rad/s]
p.sweep_margin  = 10;    % [A-2] 구간 양 끝 바깥으로 더 훑는 각도 [도]
p.success_min   = 2;     % [A-1] 다발과 spread_ok 이상 각도로 교차하는 새 관측이 이만큼 있으면 성공
p.dt            = 0.1;
p.timeout_factor = 3.0;  % 제한 시간 = 직선거리/최대속도 * 이 값 + timeout_extra
p.timeout_extra  = 300;  % [스텝]
if isfield(navCfg, 'reobs') && isstruct(navCfg.reobs)
    f = fieldnames(navCfg.reobs);
    for i = 1:numel(f), p.(f{i}) = navCfg.reobs.(f{i}); end
end
end

function rs = init_state()
rs.mode = 'idle';
rs.vp = [];
rs.anchor = [];
rs.deadline = inf;
rs.look_left = 0;
rs.look_phase = 0;
rs.sweep_from = 0; rs.sweep_dir = 1; rs.sweep_span = 0; rs.swept = 0;
rs.history = zeros(0, 3);    % [x y 시도횟수]
rs.bad_vp = zeros(0, 2);
rs.solved = zeros(0, 2);     % [A-1] 재관측에 성공한 후보 위치
rs.bundle = [];
rs.obs_start = 0;
rs.need_reset = false;
end

function [ok, nGood] = reobs_success(rs, tgt, p)
% [A-1] 재관측 시작 이후 새 방위선 중, 기존 다발 중심선과 spread_ok 이상 각도로
%       교차하고 교점이 양쪽 모두 카메라 거리 안에 있는 선의 수
N = tgt.obs(rs.obs_start+1:end, :);
nGood = 0; ok = false;
if isempty(N) || isempty(rs.bundle), return; end
F = rs.bundle.from; mu = rs.bundle.mu;
u = [cos(mu), sin(mu)];
d = [cos(N(:,3)), sin(N(:,3))];
den = d(:,1) * u(2) - d(:,2) * u(1);                  % d x u
dx = F(1) - N(:,1); dy = F(2) - N(:,2);
t = (dx * u(2) - dy * u(1)) ./ den;                   % 새 선 위 거리
s = (dx .* d(:,2) - dy .* d(:,1)) ./ den;             % 다발 중심선 위 거리
c = abs(wrap(N(:,3) - mu));
c = min(c, pi - c);                                   % 두 선의 교차각
good = abs(den) > 1e-6 & c >= deg2rad(p.spread_ok) & ...
       t >= tgt.rmin & t <= tgt.rmax & s >= 0 & s <= tgt.rmax + 2;
nGood = sum(good);
ok = nGood >= p.success_min;
end

function rs = finish(rs, countAttempt, p)
if countAttempt, rs = add_attempt(rs, rs.anchor, p); end
rs.mode = 'idle';
rs.vp = [];
rs.need_reset = true;       % 일반 frontier 탐색으로 바로 복귀
end

function rs = add_attempt(rs, A, p)
if ~isempty(rs.history)
    d = hypot(rs.history(:,1) - A(1), rs.history(:,2) - A(2));
    [m, i] = min(d);
    if m < p.same_anchor
        rs.history(i, 3) = rs.history(i, 3) + 1;
        return;
    end
end
rs.history(end+1, :) = [A(:)', 1];
end

function n = attempts_near(rs, A, p)
n = 0;
if isempty(rs.history), return; end
d = hypot(rs.history(:,1) - A(1), rs.history(:,2) - A(2));
n = sum(rs.history(d < p.same_anchor, 3));
end


% =====================================================================
function B = find_bundle(rs, tgt, confirmed, nav, navCfg, p)
% 확정 타깃으로 설명되지 않는 방위선들이 몰리는 곳을 찾고, 그 묶음의 방위각 퍼짐을 계산
B = [];
O = tgt.obs;
rmin = tgt.rmin; rmax = tgt.rmax;
if size(O, 1) < p.min_obs, return; end

% 1) 확정 타깃을 지나는 선 제외
keep = true(size(O, 1), 1);
for c = 1:size(confirmed, 1)
    keep = keep & ~line_support(confirmed(c, :), O, p.explain_tol, rmin, rmax);
end
O = O(keep, :);
% 비슷한 위치/방향 반복 관측 제거 (estimate_targets 와 같은 기준)
key = [round(O(:,1)/0.25), round(O(:,2)/0.25), round(O(:,3)/(3*pi/180))];
[~, ia] = unique(key, 'rows', 'stable');
O = O(ia, :);
N = size(O, 1);
if N < p.min_obs, return; end

% 2) 방위선 위 점으로 투표 (벽을 만나면 그 뒤는 투표하지 않음)
res = navCfg.res; n = nav.n;
s = rmin:p.vote_step:rmax;
X = O(:,1) + cos(O(:,3)) * s;
Y = O(:,2) + sin(O(:,3)) * s;
inside = X > 0 & Y > 0 & X < navCfg.map_size & Y < navCfg.map_size;
ci = min(max(floor(X / res) + 1, 1), n);
cj = min(max(floor(Y / res) + 1, 1), n);
occAt = nav.L(ci + (cj - 1) * n) > navCfg.occ_th;
valid = inside & ~(cumsum(occAt, 2) > 0);

nb = ceil(navCfg.map_size / p.vote_bin);
bx = min(max(floor(X / p.vote_bin) + 1, 1), nb);
by = min(max(floor(Y / p.vote_bin) + 1, 1), nb);
lin = bx + (by - 1) * nb;
id = repmat((1:N)', 1, numel(s));
pairs = unique([id(valid), lin(valid)], 'rows');      % 선 하나당 칸 하나에 한 표
if isempty(pairs), return; end
cnt = accumarray(pairs(:, 2), 1, [nb * nb, 1]);

% 이미 충분히 시도한 후보 근처는 투표 무효
[gx, gy] = ndgrid(((1:nb) - 0.5) * p.vote_bin, ((1:nb) - 0.5) * p.vote_bin);
for h = 1:size(rs.history, 1)
    if rs.history(h, 3) >= p.max_attempts
        near = hypot(gx(:) - rs.history(h,1), gy(:) - rs.history(h,2)) < p.same_anchor;
        cnt(near) = 0;
    end
end
[m, b] = max(cnt);
if m < p.min_obs, return; end
A = [gx(b), gy(b)];

% 3) 묶음 확정 + 후보점 다듬기
sup = line_support(A, O, p.bundle_tol, rmin, rmax);
if sum(sup) < p.min_obs, return; end
warning('off', 'MATLAB:rankDeficientMatrix');
warning('off', 'MATLAB:nearlySingularMatrix');
nv = [-sin(O(sup,3)), cos(O(sup,3))];
Ls = (nv \ sum(nv .* O(sup, 1:2), 2))';
if all(isfinite(Ls)) && hypot(Ls(1) - A(1), Ls(2) - A(2)) < 1.5 * p.vote_bin
    A = Ls;
end
if attempts_near(rs, A, p) >= p.max_attempts, return; end

% 4) 방위각 퍼짐 (후보점을 바라보는 방향들의 범위)
dirs = atan2(A(2) - O(sup,2), A(1) - O(sup,1));
mu = atan2(mean(sin(dirs)), mean(cos(dirs)));
rel = wrap(dirs - mu);
spread = rad2deg(max(rel) - min(rel));
if spread >= p.spread_ok, return; end
% [A-1] 이미 재관측에 성공한 후보가 이 다발의 선들 위(과반)에 있으면 같은 다발 → 다시 안 감
for h = 1:size(rs.solved, 1)
    if mean(line_support(rs.solved(h, :), O(sup, :), p.bundle_tol, rmin, rmax)) > 0.5
        return;
    end
end

B.anchor = A;
B.mu = mu;

% [A-2] 타깃이 있을 수 있는 구간 (다발 중심선 위 거리 s, 기준점 = 관측 위치 평균)
%   가장 앞선 관측 위치 + 최소거리  ~  모든 관측 위치에서 최대거리(벽 앞까지) 이내
F = mean(O(sup, 1:2), 1);
u = [cos(mu), sin(mu)];
Os = O(sup, :);
proj = (Os(:,1) - F(1)) * u(1) + (Os(:,2) - F(2)) * u(2);
cth = max(cos(Os(:,3) - mu), 0.5);
vs = valid(sup, :);
rEff = rmin * ones(size(Os, 1), 1);
for i = 1:size(Os, 1)
    last = find(vs(i, :), 1, 'last');
    if ~isempty(last), rEff(i) = s(last); end
end
s_lo = max(proj + rmin * cth);
s_hi = min(proj + rEff .* cth);
if s_hi < s_lo + 1, s_hi = max(proj + rEff .* cth); end
% 중심선이 벽을 만나면 그 앞까지
sw = s_lo:res/2:max(s_hi, s_lo);
wi = min(max(floor((F(1) + sw * u(1)) / res) + 1, 1), n);
wj = min(max(floor((F(2) + sw * u(2)) / res) + 1, 1), n);
hitw = find(nav.L(wi + (wj - 1) * n) > navCfg.occ_th, 1);
if ~isempty(hitw), s_hi = min(s_hi, sw(hitw) - 0.2); end
s_hi = max(s_hi, s_lo + 1);
B.seg_pts = [F + s_lo * u; F + s_hi * u];
B.from = mean(O(sup, 1:2), 1);
B.spread = spread;
B.n = sum(sup);
end


% =====================================================================
function V = pick_viewpoint(B, pose, nav, navCfg, rs, p, rmin, rmax)
% 기존 시선과 크게 다른 각도에서 후보점을 볼 수 있고, 안전하게 설 수 있는 지점
V = [];
res = navCfg.res; n = nav.n; L = nav.L;
occ  = L > navCfg.occ_th;
free = L < navCfg.free_th;
rc = ceil((navCfg.robot_radius + navCfg.inflate_margin) / res);
[KX, KY] = meshgrid(-rc:rc, -rc:rc);
infl = conv2(double(occ), double(KX.^2 + KY.^2 <= rc^2), 'same') > 0;
passable = free & ~infl;

% [A-2] 후보 한 점이 아니라 '타깃 가능 구간' 전체를 옆에서 볼 수 있는 지점
E = B.seg_pts;
M = mean(E, 1);
Lseg = hypot(E(2,1) - E(1,1), E(2,2) - E(1,2));
u = [cos(B.mu), sin(B.mu)];
nrm = [-u(2), u(1)];
Q = E(1,:) + linspace(0, 1, 5)' * (E(2,:) - E(1,:));   % 구간 위 확인 점 5개 (양 끝, 가운데 포함)
best = -inf;
for a = p.view_shifts
    for sgn = [1 -1]
        for d = p.view_dists
            P = M + a * Lseg * u + sgn * d * nrm;
            if any(P <= 0) || any(P >= navCfg.map_size), continue; end
            i = floor(P(1) / res) + 1; j = floor(P(2) / res) + 1;
            if ~passable(i, j), continue; end
            if ~isempty(rs.bad_vp) && ...
                    any(hypot(rs.bad_vp(:,1) - P(1), rs.bad_vp(:,2) - P(2)) < p.bad_vp_radius)
                continue;
            end
            % 구간 위 각 점: 카메라 거리 안 + 시선이 벽에 안 막히는지 + 다발과의 교차각
            D = Q - P;
            dq = hypot(D(:,1), D(:,2));
            inRange = dq >= rmin + 0.3 & dq <= rmax - 0.5;
            vis = false(size(Q, 1), 1);
            for q = 1:size(Q, 1)
                if ~inRange(q), continue; end
                t = 0:res/2:(dq(q) - 0.3);
                li = min(max(floor((P(1) + t * D(q,1) / dq(q)) / res) + 1, 1), n);
                lj = min(max(floor((P(2) + t * D(q,2) / dq(q)) / res) + 1, 1), n);
                vis(q) = ~any(occ(li + (lj - 1) * n));
            end
            if ~vis(3), continue; end                        % 구간 가운데는 반드시 보여야 함
            cr = acos(min(abs(D * u') ./ max(dq, eps), 1));   % 각 점을 보는 시선과 다발의 각도
            minCross = min(cr(vis));
            if minCross < deg2rad(p.min_cross) / 2, continue; end
            score = sin(minCross) + p.w_los * mean(vis) ...
                    - p.w_dist * hypot(P(1) - pose.x, P(2) - pose.y);
            if score > best
                best = score;
                V = P;
            end
        end
    end
end
end


% =====================================================================
function sup = line_support(c, M, tol, rmin, rmax)
dx = c(1) - M(:,1);
dy = c(2) - M(:,2);
along = dx .* cos(M(:,3)) + dy .* sin(M(:,3));
perp  = abs(-dx .* sin(M(:,3)) + dy .* cos(M(:,3)));
sup = perp < tol & along >= rmin & along <= rmax;
end

function a = wrap(a)
a = atan2(sin(a), cos(a));
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end
