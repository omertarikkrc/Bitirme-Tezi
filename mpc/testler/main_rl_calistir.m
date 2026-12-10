function out = main_rl_calistir()
% MAIN_RL_CALISTIR  Run utils/main_rl.m in this function's workspace
%   (main_rl starts with "clear"), close its figures and return its results.
%   out.prox_results_w, out.prox_results, out.plan_info, out.results, out.params
%   The figure list is kept in root appdata because main_rl's "clear" also
%   clears this function's local variables.
    here = fileparts(mfilename('fullpath'));
    setappdata(0, 'main_rl_calistir_file', fullfile(fileparts(fileparts(here)), 'utils', 'main_rl.m'));
    setappdata(0, 'main_rl_calistir_figs', findall(0, 'Type', 'figure'));
    log = evalc('run(getappdata(0, ''main_rl_calistir_file''));'); %#ok<NASGU>
    out.prox_results_w = prox_results_w;
    out.prox_results   = prox_results;
    out.plan_info      = plan_info;
    out.results        = results;
    out.params         = params;
    figs_after = findall(0, 'Type', 'figure');
    close(setdiff(figs_after, getappdata(0, 'main_rl_calistir_figs')));
    rmappdata(0, 'main_rl_calistir_file');
    rmappdata(0, 'main_rl_calistir_figs');
end
