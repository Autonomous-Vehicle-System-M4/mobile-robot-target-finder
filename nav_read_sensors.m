function [pose, ang, rng, max_range] = nav_read_sensors(robot, scan, cfg)
% NAV_READ_SENSORS  update_robot 이 돌려준 robot, scan 에서 필요한 값만 꺼냄
%   pose      = [x y theta]
%   ang, rng  = 레이저 각 빔의 각도(rad, 로봇 정면 기준)와 거리(m), 열벡터
%   max_range = 레이저 최대 거리
%
%   작성자: (이름을 적어 주세요)  - B: 목표 정하기 / 탐색 전략
%
%   ※ update_robot 내부가 암호화되어 있어 출력 형식을 정확히 모르는 상태로 작성했습니다.
%     흔히 쓰는 이름(x, y, theta, angle, range, maxRange ...)을 자동으로 찾아 봅니다.
%     못 찾으면 에러 메시지가 나오니, probe_outputs.m 결과를 보고 아래 부분을 고치세요.

% ---------- 로봇 위치 ----------
if isnumeric(robot)
    pose = double(robot(:)');
    pose = pose(1:3);
elseif isstruct(robot)
    p = find_field(robot, {'pose', 'pos', 'state'});
    if ~isempty(p) && numel(p) >= 3
        pose = double(p(:)'); pose = pose(1:3);
    else
        x  = find_field(robot, {'x'});
        y  = find_field(robot, {'y'});
        th = find_field(robot, {'theta', 'th', 'heading', 'yaw', 'q', 'psi'});
        if isempty(x) || isempty(y) || isempty(th)
            error('nav_read_sensors: robot 에서 x, y, theta 를 찾지 못했습니다. probe_outputs.m 결과를 보고 고쳐 주세요.');
        end
        pose = double([x(1) y(1) th(1)]);
    end
else
    error('nav_read_sensors: robot 형식을 알 수 없습니다.');
end

% ---------- 레이저 ----------
max_range = [];
if isnumeric(scan)
    s = double(scan);
    if size(s, 2) == 2 && size(s, 1) > 2       % N x 2 : [각도 거리]
        ang = s(:, 1); rng = s(:, 2);
    elseif size(s, 1) == 2 && size(s, 2) > 2   % 2 x N
        ang = s(1, :)'; rng = s(2, :)';
    else
        error('nav_read_sensors: scan 이 숫자 배열인데 각도 정보가 없습니다. 각도 범위를 직접 넣어 주세요.');
    end
elseif isstruct(scan)
    ang = find_field(scan, {'angle', 'angles', 'ang', 'theta', 'th', 'bearing'});
    rng = find_field(scan, {'range', 'ranges', 'dist', 'distance', 'r', 'data'});
    max_range = find_field(scan, {'maxrange', 'max_range', 'rmax', 'range_max', 'maxdist', 'max'});
    % 거리 값이 N x 2 행렬로 들어 있는 경우
    if isempty(ang) && ~isempty(rng) && size(rng, 2) == 2
        ang = rng(:, 1); rng = rng(:, 2);
    end
    if isempty(ang) || isempty(rng)
        error('nav_read_sensors: scan 에서 각도/거리를 찾지 못했습니다. probe_outputs.m 결과를 보고 고쳐 주세요.');
    end
    ang = double(ang(:)); rng = double(rng(:));
else
    error('nav_read_sensors: scan 형식을 알 수 없습니다.');
end

% 각도 단위가 도(degree)로 보이면 라디안으로
if max(abs(ang)) > 2*pi + 0.1
    ang = ang * pi / 180;
end
% 맵 기준 각도라면 로봇 기준으로 바꿈
if cfg.scan_angles_global
    ang = ang - pose(3);
end
ang = atan2(sin(ang), cos(ang));

if isempty(max_range) || ~isscalar(max_range)
    finite_r = rng(isfinite(rng));
    if isempty(finite_r)
        max_range = cfg.max_range_default;
    else
        max_range = max(cfg.max_range_default, max(finite_r));
    end
end
max_range = double(max_range);

% 최소거리(scan.spec.min_range = 0.3m)보다 가까운 값은 믿을 수 없으므로
% 안전하게 '최소거리에 장애물이 있다'고 처리
min_range = [];
if isstruct(scan)
    min_range = find_field(scan, {'min_range', 'minrange', 'rmin', 'range_min'});
end
if isempty(min_range) || ~isscalar(min_range)
    min_range = cfg.min_range_default;
end
% 측정 실패(NaN, Inf)는 '아무것도 안 맞음' = 최대거리로 처리
rng(~isfinite(rng)) = max_range;
rng = min(max(rng, min_range), max_range);
end


function v = find_field(s, names)
% 구조체 s 안에서 이름이 names 중 하나와 같은 필드를 (대소문자 무시, 2단계 깊이까지) 찾음
v = [];
if ~isstruct(s) || isempty(s), return; end
s = s(1);
f = fieldnames(s);
for k = 1:numel(names)
    idx = find(strcmpi(f, names{k}), 1);
    if ~isempty(idx)
        val = s.(f{idx});
        if isnumeric(val) && ~isempty(val)
            v = val; return;
        end
    end
end
for k = 1:numel(f)
    sub = s.(f{k});
    if isstruct(sub)
        v = find_field(sub, names);
        if ~isempty(v), return; end
    end
end
end
