function state = tracker_init(cfg)
if nargin < 1, cfg = struct(); end
state.obs  = zeros(0,6);   % 관측 기록 [로봇x 로봇y 타깃방향 선길이 프레임 그룹]
state.rmin = 0.5;
state.rmax = 10;
% 방위선을 레이저가 장애물에 맞은 곳까지만 긋기 (default_config 의 useRayClip)
state.clip       = isfield(cfg, 'useRayClip') && cfg.useRayClip;   % 기본은 끔
state.clipWin    = 2*pi/180;   % 방위 주변 이 각도 안의 빔을 본다 [rad]
state.clipMargin = 0.5;        % 장애물 거리에 더하는 여유 [m]

% 선 그룹: 같은 타깃을 연달아 보며 쏜 선들을 한 그룹으로 묶는다 (기본 켬, cfg.useRayGroup = false 로 끔)
%   타깃이 확정되면 그 타깃에 쓰인 그룹의 선은 전부 다음 추정에서 뺀다 (estimate_targets)
state.group      = ~isfield(cfg, 'useRayGroup') || cfg.useRayGroup;
state.frame      = 0;           % tracker_update 호출 횟수
state.trk        = zeros(0,5);  % 열린 그룹 [그룹번호 마지막방위 마지막프레임 마지막x 마지막y]
state.nextGroup  = 1;
state.grpGate    = 3*pi/180;    % 직전 선과 방위 차이가 이 안이면 같은 그룹 [rad]
state.grpMaxGap  = 50;          % 이 프레임 수(5 s)보다 오래 안 보이면 그룹을 닫음 (제자리 한 바퀴 ≈ 42)
state.grpMaxMove = 0.5;         % 그사이 로봇이 이만큼(m) 넘게 움직였으면 이어 붙이지 않음
end
