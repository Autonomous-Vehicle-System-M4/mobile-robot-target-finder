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
