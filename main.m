% 작성: Taeyoung Kim
%  main.m -> run_mission 호출
close all;
clear all;
clc;

cfg = default_config();

cfg.useOpen   = false;   % true : update_robot_open (get_env.m)
                        % false: update_robot (시연할 때)
cfg.envId     = 1;      % get_env.m 맵 번호
cfg.draw      = true;   % 시각화 on/off
cfg.drawEvery = 75;      % 그림 갱신

result = run_mission(cfg);
