function result = run_mission(cfg)
% 메인 루프

if nargin < 1, cfg = default_config(); end

% update_robot 전역 변수
global gRobotRadius gRobotWheelDist gRobotWheelRadius gEnvId;
gRobotRadius      = cfg.robotRadius;
gRobotWheelDist   = cfg.wheelDist;
gRobotWheelRadius = cfg.wheelRadius;
gEnvId            = cfg.envId;

clear update_robot_open update_robot nav_drive;
if cfg.useOpen, sim = @update_robot_open; else, sim = @update_robot; end

% 정답 맵
trueMap = []; trueTarget = [];
if cfg.useOpen
    [trueMap, trueTarget, ms] = get_env();
    cfg.mapSize = ms;
end

% ---------------- 초기화 ----------------
[robot, scan, image] = sim(0, 0);
pose = robot;

navCfg = nav_config(cfg.mapSize);
nav    = nav_init(navCfg);
tgt    = tracker_init();
tgt    = tracker_update(tgt, pose, image);
confirmed = zeros(0, 2); tgtDone = false;

spinLeft = 0; distSinceSpin = cfg.spinEvery;      % 시작 직후에도 한 바퀴
spinSteps = ceil(2*pi / (cfg.spinW * cfg.dt));

L.rawPose = [robot.x robot.y robot.theta];
L.pose    = [pose.x pose.y pose.theta];
L.cmd     = zeros(0, 2);
L.minRange= zeros(0, 1);
L.mode    = {};

collided = false; stopReason = '스텝 상한';
if cfg.draw, fig = figure('Name', 'Final Project', 'Color', 'w'); end
tStart = tic;

% ---------------- 메인 루프 ----------------
k = 0;
while k < cfg.maxSteps
    k = k+1;

    % 1) 장애물 표시
    nav.known_obstacles = target_obstacles(tgt, confirmed, cfg.targetObsRadius);
    nav.stop = tgtDone;

    % 2) 경로 계획 및 이동
    [goal_pt, nav] = nav_plan(pose, scan, nav, navCfg);
    [wL, wR, dinfo] = nav_drive(pose, scan, goal_pt, navCfg);
    % 2b) 일정 거리마다 제자리에서 한 바퀴 돌아 카메라로 사방을 본다
    if spinLeft == 0
        distSinceSpin = distSinceSpin + dinfo.v * cfg.dt;   % 명령 속도로 거리 계산 (위치 노이즈 영향 없음)
        if distSinceSpin >= cfg.spinEvery && ~tgtDone
            spinLeft = spinSteps; distSinceSpin = 0;
        end
    end
    if spinLeft > 0
        ws = cfg.spinW * navCfg.wheel_dist / 2;             % 바퀴 선속도 [m/s]
        if strcmp(navCfg.wheel_input, 'angular'), ws = ws / navCfg.wheel_radius; end
        wL = -ws; wR = ws;                                  % 제자리 회전
        dinfo.mode = 'spin';
        spinLeft = spinLeft - 1;
        nav.stuck_ref = []; nav.stuck_count = 0;            % 제자리여도 '막힘'으로 보지 않게
    end
    L.mode{k} = dinfo.mode;

    % 3) (시뮬레이터에서) 한 스텝 이동
    [robot, scan, image] = sim(wL, wR);
    L.cmd(k,:) = [wL wR];
    if isempty(robot) || isempty(scan)
        collided = true; stopReason = 'collision';
        fprintf(2, '[%5d] 충돌 -> 마지막 추정 위치 (%.2f, %.2f), %s\n', k, pose.x, pose.y, dinfo.mode);
        break;
    end

    % 4) 위치
    pose = robot;
    L.rawPose(k+1,:) = [robot.x robot.y robot.theta];
    L.pose(k+1,:)    = [pose.x pose.y pose.theta];
    L.minRange(k)    = min(scan.range);

    % 6) 타겟 관측 및 확정
    tgt = tracker_update(tgt, pose, image);
    if mod(k, 25) == 0
        [tgt, confirmed, tgtDone] = tracker_check(tgt);
    end

    % 7) 시각화 / 종료
    if cfg.draw && mod(k, cfg.drawEvery) == 0
        draw_scene(fig, cfg, navCfg, k, pose, L, scan, nav, tgt, confirmed, [], trueMap, trueTarget);
    end
    if tgtDone,  stopReason = '타깃 3개 확정'; break; end
    if nav.done, stopReason = '더 탐사할 곳 없음'; break; end
    if cfg.draw && ~ishandle(fig), stopReason = '그림 창 닫음'; break; end
end
nSteps = k;

% ---------------- 최종 타겟 위치 ----------------
[est, estInfo] = estimate_targets(tgt);
result.collided   = collided;
result.stopReason = stopReason;
result.steps      = nSteps;
result.time       = nSteps*cfg.dt;
result.wallTime   = toc(tStart);
result.targets    = est;
result.confirmed  = confirmed;
result.err        = [];
if ~isempty(trueTarget), result.err = match_error(est, trueTarget); end

if cfg.draw
    draw_scene(fig, cfg, navCfg, nSteps, pose, L, scan, nav, tgt, confirmed, est, trueMap, trueTarget);
end

% ----------- 로그 -------------
fprintf('\n===== 결과 (env %d, %s) =====\n', cfg.envId, ternary(cfg.useOpen, 'open', 'hidden'));
fprintf('종료 이유 : %s\n', stopReason);
fprintf('%d 스텝 (시뮬 %.1f s, 실제 계산 %.1f s)\n', nSteps, result.time, result.wallTime);
if collided, fprintf(2, '>>> 미션 실패 (충돌)\n'); end
fprintf('관측 %d 개, 확정 %d 개, 최종 추정 %d 개\n', size(tgt.obs,1), size(confirmed,1), size(est,1));
for i = 1:size(est,1)
    s = sprintf('  타깃 %d : (%6.2f, %6.2f)  근거 선 %d개', i, est(i,1), est(i,2), estInfo(i,1));
    if ~isempty(result.err) && i <= numel(result.err.perTarget) && ~isnan(result.err.perTarget(i))
        s = [s sprintf('  / 정답과 오차 %.2f m', result.err.perTarget(i))]; %#ok<AGROW>
    end
    fprintf('%s\n', s);
end
if ~isempty(result.err), fprintf('평균 오차 : %.3f m\n', result.err.mean); end

if cfg.saveLog
    result.log = L;
    fname = sprintf('log_env%d_%s.mat', cfg.envId, datestr(now, 'yyyymmdd_HHMMSS'));
    save(fname, 'result', 'cfg', 'nav', 'tgt');
    fprintf('로그 저장 : %s\n', fname);
end
end

function O = target_obstacles(tgt, confirmed, r)
P = confirmed;
if isfield(tgt, 'cand') && ~isempty(tgt.cand), P = [P; tgt.cand(:,1:2)]; end
O = [P, r*ones(size(P,1), 1)];
end

function E = match_error(est, truth)
% 오차 계산
n = size(truth,1);
E.perTarget = nan(1, size(est,1)); E.mean = NaN; E.missing = n;
if isempty(est), return; end
m = min(size(est,1), n);
P = perms(1:n); best = inf; bestD = [];
for i = 1:size(P,1)
    d = sqrt(sum((est(1:m,:) - truth(P(i,1:m),:)).^2, 2));
    if sum(d) < best, best = sum(d); bestD = d; end
end
E.perTarget(1:m) = bestD'; E.mean = mean(bestD); E.missing = n - m;
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end
