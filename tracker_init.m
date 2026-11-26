function state = tracker_init()
state.obs  = zeros(0,3);   % 관측 기록 [로봇x 로봇y 타깃방향]
state.rmin = 0.5;
state.rmax = 10;
end