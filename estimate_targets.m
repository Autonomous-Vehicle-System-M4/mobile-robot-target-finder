% 작성: Hyowon Lee, Hyunji You
% 수정: Taeyoung Kim, Jeongeun Jung
function [targets, info] = estimate_targets(state)
% 출력: targets (타깃 x,y 최대 3개), info (각 타깃의 [근거 선 개수, 관측 위치 수])

tol = 0.25;          % 선이 어떤 점을 "지나간다"고 보는 거리 (m)
minLines = 4;        % 타깃으로 인정할 최소 선 개수
minCells = 2;        % 서로 다른 관측 위치가 최소 몇 군데여야 하는지
maxT = 3;            % 찾을 타깃 수
tolSteps = [1.0, 0.5];
warning('off', 'MATLAB:rankDeficientMatrix');

rmin = state.rmin; rmax = state.rmax; obs = state.obs;
targets = zeros(0,2); info = zeros(0,3);
if size(obs,1) < 2, return; end
% 4번째 열 = 선마다 최대 길이 (장애물까지)
if size(obs,2) < 4, obs(:,4) = rmax; end
% 6번째 열 = 선 그룹 (같은 타깃을 연달아 보며 쏜 선들, tracker_update)
grouped = isfield(state, 'group') && state.group && size(obs,2) >= 6;

% 1) 비슷한 위치/방향에서 반복된 관측은 하나로 줄이기
key = [round(obs(:,1)/0.25), round(obs(:,2)/0.25), round(obs(:,3)/(3*pi/180))];
[~, ia] = unique(key, 'rows', 'stable');
L = obs(ia,:);
cells    = round(L(:,1:2)/0.5);
alive    = true(size(L,1), 1);
allAlive = true(size(obs,1), 1);

for k = 1:maxT
    % 2) 남은 선들의 교점 후보 중, 점이 많이 몰린 곳 15군데를 뽑기
    P = pair_intersections(L, alive, rmin);
    if isempty(P), break; end
    cand = top_bins(P, 1.0, 15);

    % 3) 각 후보를 다듬어서, 지나가는 선이 가장 많은 것을 선택
    bestN = 0; bestP = [];
    for c = 1:size(cand,1)
        p = cand(c,:)';
        for t = [tolSteps, tol]
            sup = line_support(p, L, alive, t, rmin, rmax);
            if sum(sup) < 2, break; end
            p = ls_point(L(sup,:));
        end
        sup = line_support(p, L, alive, tol, rmin, rmax);
        n = sum(sup);
        if n < minLines || size(unique(cells(sup,:),'rows'),1) < minCells, continue; end
        % 원본 관측으로 다시 맞춘 좌표도 같은 등록 조건을 충족해야 함
        rawSupport = line_support(p, obs, allAlive, tol, rmin, rmax);
        refined = ls_point(obs(rawSupport,:));
        sL = line_support(refined, L, alive, tol, rmin, rmax);
        goodG = [];
        if grouped
            % 그룹 대부분이 이 점을 가리키는 그룹의 선만 근거로 인정
            % (다른 타깃을 보던 그룹이 우연히 한두 개 지나가는 경우 = 가짜 교점 방지)
            [sL, goodG] = group_filter(refined, sL, L, obs, allAlive, tol, rmin);
        end
        finalN = sum(sL);
        finalCells = size(unique(cells(sL,:),'rows'),1);
        if finalN < minLines || finalCells < minCells, continue; end

        if finalN > bestN
            bestN = finalN;
            bestP = refined;
            bestCells = finalCells;
            bestSupport = sL;
            bestGroups = goodG;
        end
    end
    if isempty(bestP), break; end

    targets(end+1,:) = bestP';
    a = L(bestSupport, 3);                                   % 근거 방위선들의 방향
    m = atan2(mean(sin(a)), mean(cos(a)));
    d = atan2(sin(a - m), cos(a - m));
    info(end+1,:) = [bestN, bestCells, max(d) - min(d)];     % 3열: 방위선 퍼짐 [rad] (tracker_check 의 useConfirmCheck)

    if grouped
        % 등록된 타깃에 쓰인 그룹은 선 전체를 다음 추정에서 제외
        alive = alive & ~ismember(L(:,6), bestGroups);
        allAlive = allAlive & ~ismember(obs(:,6), bestGroups);
    else
        % 등록된 타깃을 지지한 관측만 다음 추정에서 제외
        alive = alive & ~bestSupport;
        allAlive = allAlive & ~line_support(bestP, obs, allAlive, tol, rmin, rmax);
    end
end
end

% ---------- 도우미 함수들 ----------
function [sup, goodG] = group_filter(c, sup, L, obs, allAlive, tol, rmin)
minFrac = 0.5;
G = unique(L(sup,6));
good = false(size(G));
for i = 1:numel(G)
    m = allAlive & obs(:,6) == G(i);
    if ~any(m), continue; end
    M = obs(m,:);
    dx = c(1) - M(:,1); dy = c(2) - M(:,2);
    along = dx.*cos(M(:,3)) + dy.*sin(M(:,3));
    perp  = abs(-dx.*sin(M(:,3)) + dy.*cos(M(:,3)));
    hit = along >= rmin & along <= M(:,4) & perp < max(tol, along*tan(2*pi/180));
    good(i) = mean(hit) >= minFrac;
end
goodG = G(good);
sup = sup & ismember(L(:,6), goodG);
end

function P = pair_intersections(L, alive, rmin)
P = zeros(0,2);
idx = find(alive);
M = numel(idx);
if M < 2, return; end
if M > 1500
    idx = idx(round(linspace(1, M, 1500)));
    M = 1500;
end
[I, J] = find(triu(true(M), 1));
ii = idx(I); jj = idx(J);
ox = L(ii,1); oy = L(ii,2); ax = cos(L(ii,3)); ay = sin(L(ii,3));
px = L(jj,1); py = L(jj,2); bx = cos(L(jj,3)); by = sin(L(jj,3));
den = ax.*by - ay.*bx;
dx = px - ox; dy = py - oy;
ti = (dx.*by - dy.*bx) ./ den;
tj = (dx.*ay - dy.*ax) ./ den;
ok = abs(den) > sin(10*pi/180) & hypot(dx,dy) >= 1.0 & ...
     ti >= rmin & ti <= L(ii,4) & tj >= rmin & tj <= L(jj,4);
P = [ox(ok) + ti(ok).*ax(ok), oy(ok) + ti(ok).*ay(ok)];
end

function cand = top_bins(P, binSize, K)
sub = floor(P / binSize);
sub = sub - min(sub, [], 1) + 1;
[~, ~, g] = unique(sub, 'rows');
cnt = accumarray(g, 1);
sx  = accumarray(g, P(:,1));
sy  = accumarray(g, P(:,2));
[~, order] = sort(cnt, 'descend');
order = order(1:min(K, numel(order)));
cand = [sx(order)./cnt(order), sy(order)./cnt(order)];
end

function sup = line_support(c, M, alive, tol, rmin, ~)
dx = c(1) - M(:,1);
dy = c(2) - M(:,2);
along = dx.*cos(M(:,3)) + dy.*sin(M(:,3));
perp  = abs(-dx.*sin(M(:,3)) + dy.*cos(M(:,3)));
sup = alive & perp < tol & along >= rmin & along <= M(:,4);   % 선마다 자기 길이까지만
end

function p = ls_point(S)
nv = [-sin(S(:,3)), cos(S(:,3))];
b  = sum(nv .* S(:,1:2), 2);
p  = nv \ b;
end
