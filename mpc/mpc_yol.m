function root = mpc_yol()
% MPC_YOL  Put utils/ and mpc/ on the MATLAB path and create output folders.
%   root = MPC_YOL() returns the repository root folder.
%   Order on the path (top first): mpc/testler, mpc, utils.

    here = fileparts(mfilename('fullpath'));    % .../tez/mpc
    root = fileparts(here);                     % .../tez

    addpath(fullfile(root, 'utils'));
    addpath(here);
    addpath(fullfile(here, 'testler'));

    out_dirs = {fullfile(here, 'sonuclar'), fullfile(here, 'sonuclar', 'figurler')};
    for i = 1:numel(out_dirs)
        if ~exist(out_dirs{i}, 'dir')
            mkdir(out_dirs{i});
        end
    end
end
