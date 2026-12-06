% 수정: Taeyoung Kim
% run_tests.m  -  get_env.m 에서 맵 4개 뽑고 연속으로 돌려서 결과 표로 비교
close all; clear all; clc;

envList = 0:9;      % 전체 10개
R = cell(1, numel(envList));

for i = 1:numel(envList)
    cfg = default_config();
    cfg.useOpen  = true;
    cfg.envId    = envList(i);
    cfg.maxSteps = 20000;
    cfg.draw     = false;      % 시각화
    cfg.saveLog  = false;
    R{i} = run_mission(cfg);
end

fprintf('\n================ 요약 ================\n');
fprintf(' env | 충돌 | 시간[s] | 찾은 수 | 평균오차\n');
for i = 1:numel(envList)
    r = R{i};
    e = NaN; if ~isempty(r.err), e = r.err.mean; end
    fprintf(' %3d | %4s | %7.1f | %7d | %8.3f\n', envList(i), ...
        char('X' * r.collided + 'o' * ~r.collided), r.time, size(r.targets,1), e);
end
