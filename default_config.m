% 공용 설정 파일
% 수정: Hyunji You, Jeongeun Jung, Hyowon Lee
function cfg = default_config()
% 공용 상수/설정

% ---- 실행 ----
cfg.useOpen   = true;
cfg.envId     = 1;
cfg.maxSteps  = inf;
cfg.mapSize   = 50;        % 맵 크기
cfg.draw      = true;
cfg.drawEvery = 5;
cfg.saveLog   = false;

% ---- 로봇 / 시뮬레이터 사양 ----
cfg.dt          = 0.1;     % 0.1s 한 번 update_robot 호출
cfg.wheelRadius = 0.1;
cfg.wheelDist   = 0.3;
cfg.robotRadius = 0.2;

% ---- 타겟 ----
cfg.targetObsRadius = 0.0;
cfg.useRayClip      = false; % true: 방위선을 레이저가 장애물에 맞은 곳(+여유)까지만 긋기
cfg.useConfirmCheck = true; % true: 맵 밖 후보 제외 + 방위선 퍼짐 25° 미만이면 확정 보류 (tracker_check)
cfg.useNegCheck     = true; % true: 시야 안에 있었는데 안 보인 후보는 확정 보류 (tracker_check)

cfg.spinEvery = 4;     % 이만큼(m) 이동할 때마다 제자리 한 바퀴 (끄려면 inf)
cfg.spinW     = 1.5;   % 제자리 회전 속도 [rad/s]

% ---- 미확정 타깃 재관측 (reobserve_step.m) ----
cfg.useReobs  = true; % true: 방위선이 거의 평행한 후보를 다른 각도에서 다시 관측
end
