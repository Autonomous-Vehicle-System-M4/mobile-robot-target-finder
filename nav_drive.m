function [vL, vR, info] = nav_drive(robot, scan, goal_pt, cfg)
% NAV_DRIVE  [A 파트] 목표점까지 장애물을 피해 가는 로컬 제어기 (DWA + 막힘 탈출)
%   [vL, vR, info] = nav_drive(robot, scan, goal_pt, cfg)
%   → update_robot(vL, vR) 에 그대로 넣으면 됩니다.
%
%   작성자: 방가은  - A: 로컬 제어기
%
%   입력  goal_pt : B 가 넘겨준 가까운 중간 목표 [x y] (맵 좌표). [] 이면 정지
%   출력  info    : pose, v, w, d_front (기존과 같음)
%                   + clearance, mode('dwa'/'follow'/'escape'), n_ok, traj (디버깅/그림용)
%
%   방식
%     1) 레이저가 맞은 점들을 "로봇 기준 좌표"로 바꿈 (robot 위치 노이즈 영향 없음)
%     2) 후보 (v, w) 여러 개에 대해 앞으로 horizon 초 동안의 궤적(호)을 미리 그려 봄
%     3) 궤적이 장애물과 min_clear 보다 가까워지면 후보에서 제외 → 충돌 경로 원천 차단
%     4) [dwa]    남은 후보 중 목표 방향 + 여유 + 속도 + 부드러움 점수가 가장 높은 것
%     5) [follow] 목표가 장애물 바로 뒤라 block_steps 걸음 동안 제자리에서만 맴돌면,
%                 follow_steps 걸음 동안 목표는 잠시 무시하고 넓은 쪽으로 장애물을 따라 이동
%     6) [escape] 안전한 후보가 하나도 없으면 제자리 회전 (원형 로봇이라 회전은 항상 안전)
%     7) (v, w) → 왼쪽/오른쪽 바퀴 속도 (12_Kinematics 차동구동 식)
%
%   설정값: nav_config.m 을 고치지 않아도 아래 drive_params 기본값으로 동작합니다.
%           바꾸고 싶으면 nav_config.m 에 cfg.drive.horizon = 2.0; 처럼 추가하면 덮어씁니다.
%   ※ 이전 걸음 정보를 기억(persistent)합니다. 새로 실행할 때는 clear all (또는 clear nav_drive).
%   ※ 타깃은 레이저에 안 보이므로 이 함수만으로는 타깃을 피하지 못합니다.

persistent prev_w escape_dir block_count follow_left follow_dir
if isempty(prev_w)
    prev_w = 0; escape_dir = 0; block_count = 0; follow_left = 0; follow_dir = 0;
end

p = drive_params(cfg);
[pose, ang, rng, max_range] = nav_read_sensors(robot, scan, cfg);
R = cfg.robot_radius;

% ---------- 1) 레이저 맞은 점 (로봇 기준: x = 앞, y = 왼쪽) ----------
hit = rng < max_range * 0.98;
P = [rng(hit) .* cos(ang(hit)), rng(hit) .* sin(ang(hit))];

% 기존과 같은 d_front (정면 통로 안 가장 가까운 장애물, 몸체 앞면 기준)
w2 = R + cfg.side_margin;
corr = P(:,1) > 0 & abs(P(:,2)) < w2;
d_front = min([P(corr, 1); inf]) - R;

info.pose = pose; info.v = 0; info.w = 0; info.d_front = d_front;
info.clearance = inf; info.mode = 'stop'; info.n_ok = 0; info.traj = zeros(0, 2);

if isempty(goal_pt)
    vL = 0; vR = 0;
    prev_w = 0; escape_dir = 0; block_count = 0; follow_left = 0;
    return;
end

% ---------- 목표점을 로봇 기준 좌표로 ----------
dx = goal_pt(1) - pose(1); dy = goal_pt(2) - pose(2);
c = cos(pose(3)); s = sin(pose(3));
gx =  c * dx + s * dy;
gy = -s * dx + c * dy;
gdist = hypot(gx, gy);

% ---------- 2)~3) 안전한 후보 모으기 ----------
if follow_left > 0
    v_cap = cfg.v_max;                           % 따라가기 중엔 목표 거리와 무관
else
    v_cap = min(cfg.v_max, p.k_goal * gdist);    % 목표 가까우면 감속
end
vs = linspace(0, v_cap, p.nv);
ws = linspace(-cfg.w_max, cfg.w_max, p.nw);
t  = linspace(p.horizon / p.nt, p.horizon, p.nt)';

C = zeros(0, 4);          % [v w clearance 끝점에서의 목표방향오차]
T = {};                   % 각 후보의 예측 궤적 (그림용)
for v = vs
    for w = ws
        if v == 0 && w == 0, continue; end
        [xs, ys, ths] = arc(v, w, t);
        clr = path_clearance(xs, ys, P) - R;
        if clr < p.min_clear, continue; end      % 충돌(또는 너무 가까움) → 제외
        e_end = wrap(atan2(gy - ys(end), gx - xs(end)) - ths(end));
        C(end+1, :) = [v w clr e_end];           %#ok<AGROW>
        T{end+1} = [0 0; xs ys];                 %#ok<AGROW>
    end
end
n_ok = size(C, 1);

% ---------- 4)~6) 고르기 ----------
if n_ok == 0
    % [escape] 안전한 후보 없음 → 더 넓은 쪽으로 제자리 회전 (방향은 탈출할 때까지 유지)
    if escape_dir == 0, escape_dir = open_side(ang, rng); end
    v = 0; w = escape_dir * cfg.w_max; clr = NaN; traj = zeros(0, 2);
    info.mode = 'escape';
else
    sv = C(:,1) / max(cfg.v_max, eps);
    sc = min(C(:,3), p.clear_cap) / p.clear_cap;
    if follow_left > 0
        % [follow] 목표 대신: 앞으로 나아가기 + 여유 + 정해 둔 쪽으로 도는 것 선호
        side  = (sign(C(:,2)) == follow_dir) .* abs(C(:,2)) / cfg.w_max;
        score = 1.0 * sv + 0.4 * sc + 0.3 * side .* (C(:,1) > 0) - 1.0 * (C(:,1) == 0);
        follow_left = follow_left - 1;
        info.mode = 'follow';
    else
        % [dwa] 목표 방향 + 여유 + 속도 + 부드러움
        sh = 1 - abs(C(:,4)) / pi;
        sm = 1 - abs(C(:,2) - prev_w) / (2 * cfg.w_max);
        score = p.a_head * sh + p.a_clear * sc + p.a_vel * sv + p.a_smooth * sm;
        info.mode = 'dwa';
    end
    [~, b] = max(score);
    v = C(b,1); w = C(b,2); clr = C(b,3); traj = T{b};

    if strcmp(info.mode, 'dwa')
        % 제자리 회전 방향이 걸음마다 뒤집히며 떠는 것 방지 (제자리 회전은 좌우 모두 안전)
        if v == 0 && prev_w ~= 0 && sign(w) ~= sign(prev_w)
            w = -w;
        end
        % 제자리에서만 맴돌면 '막힘' → 따라가기 모드로 전환
        if v == 0
            block_count = block_count + 1;
        else
            block_count = 0;
        end
        if block_count > p.block_steps
            block_count = 0;
            follow_left = p.follow_steps;
            follow_dir = open_side(ang, rng);
        end
    end
    if v > 0, escape_dir = 0; end
end
prev_w = w;

% ---------- 7) 바퀴 속도로 변환 ----------
vR = v + w * cfg.wheel_dist / 2;
vL = v - w * cfg.wheel_dist / 2;
if strcmp(cfg.wheel_input, 'angular')
    vR = vR / cfg.wheel_radius;
    vL = vL / cfg.wheel_radius;
end

info.v = v; info.w = w;
info.clearance = clr; info.n_ok = n_ok; info.traj = traj;
end


% =====================================================================
function p = drive_params(cfg)
% A 전용 설정 기본값. nav_config.m 에 cfg.drive.<이름> 을 넣으면 그 값으로 덮어씀
p.nv        = 6;      % 직진속도 후보 개수 (0 ~ v_max)
p.nw        = 21;     % 회전속도 후보 개수 (-w_max ~ w_max)
p.horizon   = 1.5;    % 몇 초 앞까지 궤적을 미리 볼지 [s]
p.nt        = 10;     % 궤적 위 확인 점 개수
p.min_clear = 0.08;   % 궤적이 몸체~장애물 이 거리보다 가까워지면 제외 [m]
                      % (B 의 inflate_margin 0.3 보다 작게: 경로는 넉넉히, 안전장치는 최후선)
p.clear_cap = 1.0;    % 이 거리 이상 떨어지면 여유 점수 만점 [m]
p.k_goal    = 1.0;    % 목표까지 거리 * k_goal 로 최대속도 제한
p.a_head    = 1.0;    % 점수 가중치: 목표 방향
p.a_clear   = 0.4;    %              장애물 여유
p.a_vel     = 0.3;    %              속도
p.a_smooth  = 0.15;   %              부드러움
p.block_steps  = 10;  % 이 걸음 넘게 제자리에서만 맴돌면 '막힘'
p.follow_steps = 100; % 막혔을 때 장애물을 따라 이동할 걸음 수
if isfield(cfg, 'drive') && isstruct(cfg.drive)
    f = fieldnames(cfg.drive);
    for k = 1:numel(f), p.(f{k}) = cfg.drive.(f{k}); end
end
end

function d = open_side(ang, rng)
% 왼쪽(+1)과 오른쪽(-1) 중 평균 거리가 더 먼(넓은) 쪽
left  = mean([rng(ang > 0); 0]);
right = mean([rng(ang < 0); 0]);
if left >= right, d = 1; else, d = -1; end
end

function [xs, ys, ths] = arc(v, w, t)
% 로봇 기준 (0,0, 방향 0) 에서 (v, w) 로 t 초 동안 움직인 위치
if abs(w) < 1e-6
    xs = v * t; ys = zeros(size(t)); ths = zeros(size(t));
else
    xs = v / w * sin(w * t);
    ys = v / w * (1 - cos(w * t));
    ths = w * t;
end
end

function d = path_clearance(xs, ys, P)
% 궤적 점들과 레이저 점들 사이 최소 거리 (로봇 중심 기준)
if isempty(P), d = inf; return; end
D2 = (xs - P(:,1)').^2 + (ys - P(:,2)').^2;   % (궤적 점 수) x (레이저 점 수)
d = sqrt(min(D2(:)));
end

function a = wrap(a)
a = atan2(sin(a), cos(a));
end
