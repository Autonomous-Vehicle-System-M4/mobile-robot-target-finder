function [state, confirmed, done] = tracker_check(state)
% 주기적으로(예: 25스텝마다) 부르는 함수
% 같은 자리에 2번 연속 추정된 타깃만 "확정"으로 인정
S   = 2;      % 연속 몇 번 나오면 확정할지
rad = 0.5;    % 같은 자리라고 볼 거리 (m)
maxT = 3;

if ~isfield(state, 'cand'), state.cand = zeros(0,3); end   % [x y 연속횟수]
[est, info] = estimate_targets(state);
% (cfg.useConfirmCheck) 맵 밖이거나 근거 방위선이 거의 평행한(퍼짐 < minSpread) 후보는 이번에 확정 후보에 넣지 않음
% → 확정되지 않은 평행 다발은 reobserve_step 이 다른 각도에서 다시 관측
if ~isempty(est) && isfield(state, 'confirmCheck') && state.confirmCheck
    inMap = est(:,1) >= 0 & est(:,1) <= state.mapSize & est(:,2) >= 0 & est(:,2) <= state.mapSize;
    wide  = info(:,3) >= state.minSpread;
    est = est(inMap & wide, :);
end
% (cfg.useNegCheck) 시야 안·감지 거리 안·벽에 가리지 않았는데 대부분 안 보였던 후보는 가짜 교점으로 보고 확정 보류
if ~isempty(est) && isfield(state, 'negCheck') && state.negCheck
    keep = true(size(est,1), 1);
    for i = 1:size(est,1)
        [bad, nExp, nMiss] = neg_rejected(state, est(i,:));
        keep(i) = ~bad;
        if bad && mod(state.frame, 50) == 0
            fprintf('[%5d] 확정 보류(안 보임): 후보 (%.1f, %.1f), 보였어야 할 기록 %d회 중 놓침 %d회\n', state.frame, est(i,1), est(i,2), nExp, nMiss);
        end
    end
    est = est(keep, :);
end

seen = false(size(state.cand,1), 1);
for i = 1:size(est,1)
    j = [];
    if ~isempty(state.cand)
        d = hypot(state.cand(:,1)-est(i,1), state.cand(:,2)-est(i,2));
        [m, jj] = min(d);
        if m < rad, j = jj; end
    end
    if isempty(j)
        state.cand(end+1,:) = [est(i,:), 1];       % 새 후보
        seen(end+1,1) = true;
    else
        state.cand(j,:) = [est(i,:), state.cand(j,3)+1];   % 같은 자리에 또 나옴
        seen(j) = true;
    end
end
state.cand(~seen,3) = 0;       % 이번에 안 나온 후보는 연속 횟수를 0으로

ok = state.cand(:,3) >= S;
confirmed = state.cand(ok, 1:2);
done = size(confirmed,1) >= maxT;   % 3개 다 확정되면 true
end

function [bad, nExp, nMiss] = neg_rejected(state, p)
% 후보 p 가 보였어야 하는 기록 프레임(시야 안·감지 거리 안·벽에 안 가림) 중 그 방향에 감지가 없었던 횟수가
% negMaxMiss 이상이면 true. 비율이 아니라 횟수로 판정 → 진짜 타깃과 같은 방향에 겹쳐 '보인' 기록이 많아도 영향 없음
bad = false; nExp = 0; nMiss = 0; V = state.vis;
if isempty(V), return; end
dx = p(1) - V(:,1); dy = p(2) - V(:,2); d = hypot(dx, dy);
rel = atan2(sin(atan2(dy, dx) - V(:,3)), cos(atan2(dy, dx) - V(:,3)));   % 로봇 기준 상대 방위
inFov = abs(rel) <= state.fov/2 - state.negEdge;
inRange = d >= state.rmin + 0.3 & d <= state.rmax - 0.5;
[~, bi] = min(abs(atan2(sin(rel - state.visAng(:)'), cos(rel - state.visAng(:)'))), [], 2);   % 가장 가까운 레이저 빔
idx = sub2ind(size(state.visScan), (1:size(V,1))', bi);
clear_ = state.visScan(idx) >= d - 0.3;   % 벽에 가리지 않음
expect = inFov & inRange & clear_;
nExp = sum(expect);
if nExp == 0, return; end
D = state.visDet(expect, :); r = rel(expect);
tol = max(state.negAngTol, atan(0.3 ./ d(expect)));   % 가까울수록 허용폭 넓게 (후보 추정 오차 0.3 m 감안)
seen = any(abs(atan2(sin(D - r), cos(D - r))) <= tol, 2);
nMiss = sum(~seen);
bad = nMiss >= state.negMaxMiss;
end
