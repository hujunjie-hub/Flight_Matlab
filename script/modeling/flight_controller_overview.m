function flight_controller_overview(model)
%FLIGHT_CONTROLLER_OVERVIEW Add the controller's entry points to its main diagram.
tag = 'FlightControllerNavigation';
existing = find_system(model, 'FindAll', 'on', 'SearchDepth', 1, ...
    'Type', 'annotation', 'Tag', tag);
if isempty(existing)
    panel = Simulink.Annotation(model, '控制器导航');
    panel.Tag = tag;
else
    panel = get_param(existing(1), 'Object');
end

mainBlocks = {'NMPC20ms', 'SO3_Attitude', 'RatePID', 'RateObserver', ...
    'X4_ControlAllocation', 'AntiWindupUpdate'};
mainLabels = {'NMPC 外环', 'SO(3) 姿态', '角速度 PID', 'ADRC 观测器', ...
    '电机分配', '积分抗饱和'};
grouped = getSimulinkBlockHandle([model '/PositionLoop_20ms']) > 0;
if grouped
    mainBlocks = {'PositionLoop_20ms','AttitudeCommand','BodyRateLoop_1ms','MotorAllocation','ControlEnable'};
    mainLabels = {'位置外环 20 ms','姿态目标','角速度内环 1 ms','电机分配','使能与复位'};
end
blockPaths = cell(size(mainBlocks));
for k = 1:numel(mainBlocks)
    blocks = find_system(model, 'SearchDepth', 1, 'Type', 'block', 'Name', mainBlocks{k});
    assert(isscalar(blocks), 'Flight:ControllerNavigation', 'Expected block %s.', mainBlocks{k});
    blockPaths{k} = blocks{1};
    if strcmp(get_param(blocks{1}, 'BlockType'), 'ModelReference')
        blockPaths{k} = get_param(blocks{1}, 'ModelName');
    end
end

exportModels = {'Flight_ReferenceGrid', 'Flight_ReferenceCurve', ...
    'Flight_X4Inverse', 'Flight_X4Allocation'};
exportLabels = {'参考点采样', '参考曲线', 'X4 逆矩阵', 'X4 约束分配'};
if getSimulinkBlockHandle([model '/FirmwareAlgorithms']) > 0
    exportModels(1:3) = strcat([model '/FirmwareAlgorithms/'], exportModels(1:3));
    exportModels{4} = [model '/X4_ControlAllocation/X4Allocator'];
    if grouped, exportModels{4} = [model '/MotorAllocation/X4_ControlAllocation/X4Allocator']; end
end
panel.Interpreter = 'rich';
panel.Text = sprintf(['<html><body style="font-size:13pt"><b>控制器导航</b><br>' ...
    '闭环模型&nbsp;&nbsp; %s<br>固件导出模型&nbsp;&nbsp; %s</body></html>'], ...
    modelLinks(blockPaths, mainLabels), modelLinks(exportModels, exportLabels));

blocks = find_system(model, 'SearchDepth', 1, 'Type', 'block');
positions = get_param(blocks, 'Position');
positions = vertcat(positions{:});
panel.Position = [min(positions(:, 1)), min(positions(:, 2)) - 110];
end

function links = modelLinks(paths, labels)
links = cellfun(@(path, label) sprintf('<a href="matlab:open_system(''%s'')">%s</a>', ...
    path, label), paths, labels, 'UniformOutput', false);
links = strjoin(links, '&nbsp;&nbsp;&nbsp;');
end
