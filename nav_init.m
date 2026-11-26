function state = nav_init(cfg)
% NAV_INIT  로봇 움직이기 파트의 상태(지도, 경로 등)를 처음 만들 때 한 번 호출
%   state = nav_init(cfg)
%
%   작성자: (이름을 적어 주세요)  - B: 목표 정하기 / 탐색 전략
%
%   다른 파트와 주고받는 칸 (통합 담당/타깃 찾기 팀이 채움):
%     state.known_obstacles = [x y 반지름; ...]  알고 있는 타깃 위치. 장애물로 피해 감
%     state.goal_override   = [x y]              특정 지점으로 가 달라는 요청 (없으면 [])
%     state.stop            = true               타깃 3개를 다 찾았으면 멈추기

n = ceil(cfg.map_size / cfg.res);
state.n    = n;
state.L    = zeros(n, n);    % 점유 격자 (log-odds). L(i,j): i가 x방향, j가 y방향
state.path = [];             % 현재 따라가는 경로 [x y] 목록
state.goal = [];             % 현재 목표 지점 [x y]
state.step = 0;
state.last_plan = -inf;
state.blacklist = zeros(0, 2);   % 가지 못한 목표들
state.stuck_ref = [];
state.stuck_count = 0;
state.done = false;          % 더 탐사할 곳이 없으면 true

state.known_obstacles = zeros(0, 3);
state.goal_override   = [];
state.stop            = false;
end
