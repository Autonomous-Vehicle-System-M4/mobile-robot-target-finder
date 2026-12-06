% 작성: Jeongeun Jung
function state = nav_init(cfg)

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
