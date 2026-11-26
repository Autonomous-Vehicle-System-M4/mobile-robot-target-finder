function cfg = nav_config(mapSize)
% NAV_CONFIG  로봇 움직이기 파트의 설정값 모음
%   cfg = nav_config(50)   % 맵 한 변 길이(m)를 넣음. 생략하면 50
%
%   작성자: (이름을 적어 주세요)  - B: 목표 정하기 / 탐색 전략
%
%   값을 바꿔 가며 튜닝할 때는 이 파일만 고치면 됩니다.

if nargin < 1, mapSize = 50; end

% ---- 지도(점유 격자) ----
cfg.map_size   = mapSize;  % 맵 한 변 길이 [m]
cfg.res        = 0.1;      % 격자 한 칸 크기 [m]. 느리면 0.2로 키우세요
cfg.l_occ      = 0.9;      % 장애물로 관측될 때 더하는 값
cfg.l_free     = -0.4;     % 빈 공간으로 관측될 때 더하는 값
cfg.l_clamp    = 4.0;      % 값의 최대/최소 한계
cfg.occ_th     = 0.5;      % 이보다 크면 장애물
cfg.free_th    = -0.5;     % 이보다 작으면 빈 공간 (그 사이는 미탐사)

% ---- 로봇 (main.m 의 global 값과 같게) ----
cfg.robot_radius = 0.2;    % gRobotRadius
cfg.wheel_dist   = 0.3;    % gRobotWheelDist
cfg.wheel_radius = 0.1;    % gRobotWheelRadius
% update_robot 이 받는 값이 바퀴 회전속도(rad/s)면 'angular', 바퀴 선속도(m/s)면 'linear'
cfg.wheel_input  = 'angular';

% ---- 경로계획 ----
cfg.inflate_margin    = 0.3;  % 로봇 반지름 + 이만큼 벽에서 떨어져서 다님 [m]
cfg.inflate_margin_min = 0.05; % 위 값으로 길이 없으면(구석 등) 이 값으로 한 번 더 찾음 [m]
cfg.replan_every      = 15;   % 몇 걸음마다 경로를 다시 계산할지
cfg.min_frontier_dist = 0.4;  % 너무 가까운 미탐사 경계는 목표로 안 잡음 [m]
cfg.goal_tol          = 0.3;  % 목표에 이만큼 가까워지면 도착으로 봄 [m]
cfg.blacklist_radius  = 0.5;  % 못 가는 목표 주변은 이 반경만큼 제외 [m]
cfg.stuck_steps       = 60;   % 이 걸음 동안 거의 안 움직이면 '막힘'으로 판단
cfg.stuck_move        = 0.15; % '거의 안 움직임' 기준 거리 [m]

% ---- 경로 추종 제어 ----
cfg.v_max     = 0.4;   % 최대 직진 속도 [m/s]
cfg.w_max     = 1.5;   % 최대 회전 속도 [rad/s]
cfg.k_w       = 2.0;   % 방향 오차에 곱하는 회전 게인
cfg.turn_in_place_err = 1.0; % 방향 오차가 이보다 크면(rad) 제자리 회전
cfg.lookahead = 0.5;   % 경로 위에서 이만큼 앞의 점을 따라감 [m]

% ---- 안전장치 (레이저 원본 데이터로 직접 판단) ----
% (경로계획의 inflate_margin 보다 작게 두어야 두 기능이 서로 싸우지 않음)
cfg.stop_dist   = 0.2;  % 로봇 몸체 앞 이 거리 안에 장애물이 있으면 정지 후 회전 [m]
cfg.slow_dist   = 1.0;  % 이 거리 안이면 속도를 줄임 [m]
cfg.side_margin = 0.08; % 앞으로 갈 때 몸체 옆으로 더 확인할 여유 [m]
cfg.max_range_default = 10.0; % 센서 최대거리를 못 읽었을 때 쓸 값 [m] (scan.spec.max_range)
cfg.min_range_default = 0.3;  % 센서 최소거리를 못 읽었을 때 쓸 값 [m] (scan.spec.min_range)

% 레이저 각도가 로봇 기준(0 = 로봇 정면)이면 false, 맵 기준이면 true
cfg.scan_angles_global = false;
end
