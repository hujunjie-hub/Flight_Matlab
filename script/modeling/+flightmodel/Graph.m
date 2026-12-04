classdef Graph
    %GRAPH Shared block operations for the Flight model builders.
    methods (Static)
        function create(model,folder)
            if bdIsLoaded(model)
                assert(strcmp(get_param(model,'Dirty'),'off'),'Flight:MbdDirty','Save %s before rebuilding.',model);
                close_system(model,0);
            end
            new_system(model); open_system(model);
            if ~isfolder(folder), mkdir(folder); end
        end

        function save(model,folder)
            result=char(model_check(model,'root','["all"]'));
            assert(contains(result,'status: healthy'),'Flight:MbdStructure','%s',result);
            save_system(model,fullfile(folder,[model '.slx']));
            fprintf('MBD_SAVED %s\n',model);
        end

        function op=settings(model,step,embedded)
            params=struct('SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep',step, ...
                'EnableMultiTasking','off','StopTime','40','ReturnWorkspaceOutputs','on','SaveTime','on', ...
                'SaveOutput','on','SaveFormat','Dataset','AlgebraicLoopMsg','error');
            if embedded
                params.SystemTargetFile='ert.tlc';
                params.TargetLang='C';
                params.GenCodeOnly='on';
                params.GenerateReport='off';
                params.ProdHWDeviceType='ARM Compatible->ARM Cortex-M';
                params.ProdLongLongMode='on';
            end
            op=struct('op','configure','target',['config:' model],'params',params);
        end

        function op=inport(name,id,num,dim,type,sample)
            op=flightmodel.Graph.block('Inport',name,id,struct('Port',num2str(num),'PortDimensions',dim,'OutDataTypeStr',type, ...
                'SampleTime',sample,'Interpolate','off'));
        end

        function op=outport(name,id,num)
            op=flightmodel.Graph.block('Outport',name,id,struct('Port',num2str(num)));
        end

        function op=inBus(name,id,num,bus,period)
            op=flightmodel.Graph.inport(name,id,num,'1',['Bus: ' bus],period);
        end

        function op=outBus(name,id,num,bus)
            op=flightmodel.Graph.outport(name,id,num);
            op.params.OutDataTypeStr=['Bus: ' bus];
        end

        function op=busCreator(name,id,bus,count)
            op=flightmodel.Graph.block('BusCreator',name,id,struct('Inputs',num2str(count),'OutDataTypeStr',['Bus: ' bus], ...
                'InheritFromInputs','off','NonVirtualBus','on'));
        end

        function op=busSelector(name,id,signals)
            op=flightmodel.Graph.block('BusSelector',name,id,struct('OutputSignals',signals));
        end

        function names=busFields(type)
            definition=feval(type);
            names=strjoin({definition.Elements.Name},',');
        end

        function op=constant(name,id,value)
            op=flightmodel.Graph.block('Constant',name,id,struct('Value',value));
        end

        function op=delay(name,id,initial,period)
            if nargin<4, period='0.001'; end
            op=flightmodel.Graph.block('UnitDelay',name,id,struct('InitialCondition',initial,'SampleTime',period));
        end

        function op=modelReference(name,id,model)
            op=flightmodel.Graph.block('ModelReference',name,id,struct('ModelName',model,'SimulationMode','Normal'));
        end

        function op=block(type,name,id,params)
            op=struct('op','add_block','type',type,'name',name,'ref',id,'params',params);
        end

        function value=wire(a,ap,z,zp)
            value={a,ap,z,zp};
        end

        function connect(model,ids,wires)
            ops=cell(size(wires));
            for i=1:numel(wires)
                a=wires{i};
                ops{i}=struct('op','connect','target',sprintf('%s.y%d -> %s.u%d',ids.(a{1}),a{2},ids.(a{3}),a{4}));
            end
            fmt_edit(model,'root',ops,'full');
        end

        function chart=setScript(model,id,script)
            % The SATK structural command creates the block. EMChart owns its script.
            path=Simulink.ID.getFullName([model ':' extractAfter(id,'blk_')]);
            chart=sfroot().find('-isa','Stateflow.EMChart','Path',path);
            assert(isscalar(chart),'Flight:MbdFunction','Could not resolve %s.',path);
            chart.Script=script;
        end

        function [ops,wires]=constantInputs(destination,first,parameters)
            ops=cell(size(parameters));
            wires=cell(size(parameters));
            for index=1:numel(parameters)
                name=parameters{index};
                ops{index}=flightmodel.Graph.constant(name,name,name);
                wires{index}=flightmodel.Graph.wire(name,1,destination,first+index-1);
            end
        end

        function group(model,name,blocks)
            existing=find_system(model,'SearchDepth',1,'Name',name);
            if ~isempty(existing), return; end
            handles=zeros(1,numel(blocks));
            for k=1:numel(blocks)
                match=find_system(model,'SearchDepth',1,'Name',blocks{k});
                assert(isscalar(match),'Flight:ModelGroup','Expected %s in %s.',blocks{k},model);
                handles(k)=get_param(match{1},'Handle');
            end
            model_read(model,'root','0');
            Simulink.BlockDiagram.createSubsystem(handles,'Name',name);
            match=find_system(model,'SearchDepth',1,'Name',name);
            scope=['blk_' extractAfter(Simulink.ID.getSID(match{1}),':')];
            fmt_edit(model,scope,{},'full');
            fmt_edit(model,'root',{struct('op','layout','targets',{{scope}})},'incremental');
        end

        function copyModel(model,subsystem)
            load_system(model);
            Simulink.SubSystem.deleteContents(subsystem);
            Simulink.BlockDiagram.copyContentsToSubsystem(model,subsystem);
        end

        function labelGroupPorts(model,group,labels)
            scope=find_system(model,'SearchDepth',1,'Name',group);
            ops=cell(1,size(labels,1));
            for k=1:size(labels,1)
                block=find_system(scope{1},'SearchDepth',1,'Name',labels{k,1});
                direction=labels{k,2};
                portNumber=labels{k,3};
                name=labels{k,4};
                ports=get_param(block{1},'PortHandles');
                line=get_param(ports.(direction)(portNumber),'Line');
                if strcmp(direction,'Inport')
                    peers=get_param(line,'SrcPortHandle');
                else
                    peers=get_param(line,'DstPortHandle');
                end
                neighbors=arrayfun(@(port)get_param(port,'Parent'),peers(peers>0),'UniformOutput',false);
                edge=neighbors(strcmp(get_param(neighbors,'BlockType'),direction));
                assert(isscalar(edge),'Flight:GroupPort','Expected one %s for %s in %s.',direction,name,group);
                id=['blk_' extractAfter(Simulink.ID.getSID(edge{1}),':')];
                ops{k}=struct('op','configure','target',id,'params',struct('Name',name));
            end
            id=['blk_' extractAfter(Simulink.ID.getSID(scope{1}),':')];
            fmt_edit(model,id,ops,'incremental');
        end
    end
end
