function inlineReferences(model,parent,allowed)
%INLINEREFERENCES Copy immediate model references into atomic subsystems.
refs=find_system(parent,'SearchDepth',1,'BlockType','ModelReference');
if isempty(refs), return; end
if nargin==3
    refs=refs(ismember(get_param(refs,'ModelName'),allowed));
end
if isempty(refs), return; end
scope='root';
if ~strcmp(model,parent), scope=blockId(parent); end
edges=referenceConnections(parent,refs);
names=get_param(refs,'Name');
targets=get_param(refs,'ModelName');
remove=cellfun(@(ref) struct('op','delete','target',blockId(ref)),refs,'UniformOutput',false);
add=cellfun(@(name) struct('op','add_block','type','SubSystem','name',name, ...
    'params',struct('TreatAsAtomicUnit','on')),names,'UniformOutput',false);
fmt_edit(model,scope,[remove;add],'incremental');
for k=1:numel(refs)
    flightmodel.Graph.copyModel(targets{k},refs{k});
end
wire=cell(size(edges,1),1);
for k=1:size(edges,1)
    edge=edges(k,:);
    wire{k}=struct('op','connect','target',sprintf('%s.y%d -> %s.u%d', ...
        blockId(edge{1}),edge{2},blockId(edge{3}),edge{4}));
end
fmt_edit(model,scope,wire,'incremental');
end

function edges=referenceConnections(parent,refs)
blocks=find_system(parent,'SearchDepth',1,'Type','block');
edges=cell(0,4);
for k=1:numel(blocks)
    ports=get_param(blocks{k},'PortHandles');
    for i=1:numel(ports.Inport)
        line=get_param(ports.Inport(i),'Line');
        if line<0, continue; end
        from=get_param(line,'SrcPortHandle');
        if from<0, continue; end
        source=get_param(from,'Parent');
        if any(strcmp(source,refs) | strcmp(blocks{k},refs))
            edges(end+1,:)={source,get_param(from,'PortNumber'),blocks{k},i}; %#ok<AGROW>
        end
    end
end
end

function id=blockId(block)
id=['blk_' extractAfter(Simulink.ID.getSID(block),':')];
end
