function script=kfgins_block_script(entry)
%KFGINS_BLOCK_SCRIPT Embed upstream MATLAB routines in the editable SLX charts.
source=fullfile(fileparts(mfilename('fullpath')),'source','KF-GINS');
upstream=fullfile(source,'upstream');
script=fileread(fullfile(source,[entry '.m']));
helpers={'Param','quat2dcm','getGravity','getRmRn'};
if strcmp(entry,'KfGinsStep')
    helpers=[helpers {'skew','rotvec2quat','quat2rotvec','quatProd','quatNormalized','quatInv', ...
        'qne2bl','euler2quat','euler2dcm','dcm2euler','bl2qne'}];
    initialize=fileread(fullfile(upstream,'Initialize.m'));
    initialize=strrep(initialize,'kf.RANK = 21','kf.RANK = 22');
    initialize=strrep(initialize,'kf.NOISE_RANK = 18','kf.NOISE_RANK = 19');
    initialize=strrep(initialize,'zeros(kf.RANK, kf.RANK)','zeros(22, 22)');
    initialize=strrep(initialize,'zeros(kf.NOISE_RANK, kf.NOISE_RANK)','zeros(19, 19)');
    initialize=strrep(initialize,'zeros(kf.RANK, 1)','zeros(22, 1)');
    initialize=strrep(initialize,'    % P0',sprintf('    kf.Qc(19,19) = cfg.baropsd;\n    kf.P(22,22) = cfg.barostd^2;\n\n    %% P0'));
    propagate=fileread(fullfile(upstream,'InsPropagate.m'));
    propagate=strrep(propagate,'eye(kf.RANK, kf.RANK)','eye(22)');
    propagate=strrep(propagate,'zeros(kf.RANK, kf.RANK)','zeros(22, 22)');
    propagate=strrep(propagate,'zeros(kf.RANK, kf.NOISE_RANK)','zeros(22, 19)');
    propagate=strrep(propagate,'    % discrete state noise',sprintf('    G(22,19) = 1;\n    %% discrete state noise'));
    feedback=fileread(fullfile(upstream,'ErrorFeedback.m'));
    feedback=strrep(feedback,'zeros(kf.RANK, 1)','zeros(22, 1)');
    mechanization=fileread(fullfile(upstream,'InsMech.m'));
    mechanization=strrep(mechanization,'    % copy current navstate', ...
        sprintf('    navstate = laststate;\n    %% copy current navstate'));
    script=[script newline initialize newline propagate newline feedback newline mechanization];
end
for k=1:numel(helpers)
    script=[script newline fileread(fullfile(upstream,[helpers{k} '.m']))]; %#ok<AGROW>
end
end
