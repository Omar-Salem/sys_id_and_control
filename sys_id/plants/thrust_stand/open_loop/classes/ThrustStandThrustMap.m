classdef ThrustStandThrustMap
    properties (Constant)
        NewtonPerGram = 9.80665e-3
    end
    methods (Static)
        function map = fit(records,cfg)
        plan=ThrustStandCalibrationValidation.supply_plan(cfg);
        assert(numel(records)==numel(plan.CalibrationVoltages),'ThrustMap:VoltageSlices', ...
            'Every planned calibration voltage requires an accepted manual sweep.');
        commands=records{1}.CommandLevels(:);
        slices=struct([]);
        for index=1:numel(records)
            record=records{index};
            assert(record.Passed && record.AcquisitionValidated && record.ResponseResolution.Passed, ...
                'ThrustMap:UnqualifiedSlice','Every voltage slice must pass acquisition and thrust-resolution checks.');
            assert(isequal(record.CommandLevels(:),commands),'ThrustMap:CommandGrid', ...
                'Calibration voltage slices must use the same measured command grid.');
            thrust=record.ThrustGrams(:)*ThrustStandThrustMap.NewtonPerGram;
            voltage=record.BusVoltageVolts(:);
            validateattributes([thrust voltage],{'numeric'},{'finite','nonnegative'});
            first=find(thrust>0,1);
            assert(~isempty(first) && first>1,'ThrustMap:MotorOffReference', ...
                'Every voltage slice requires measured zero motor-off thrust and a resolved powered response.');
            slices(index)=struct('TargetVoltageVolts',plan.CalibrationVoltages(index), ...
                'ThrustCurve',pchip(commands,thrust),'VoltageCurve',pchip(commands,voltage), ...
                'DeadbandUpperCommandUs',commands(first-1));
        end
        for index=1:numel(slices)-1
            gaps=slices(index+1).VoltageCurve.coefs-slices(index).VoltageCurve.coefs;
            for piece=1:size(gaps,1)
                width=commands(piece+1)-commands(piece);
                critical=roots(polyder(gaps(piece,:)));
                critical=real(critical(imag(critical)==0 & real(critical)>0 & real(critical)<width));
                assert(all(polyval(gaps(piece,:),[0;width;critical])>0), ...
                    'ThrustMap:OverlappingVoltageSlices', ...
                    'Measured voltage curves must remain strictly ordered throughout the command domain.');
            end
            lower=ppval(slices(index).ThrustCurve,commands);
            upper=ppval(slices(index+1).ThrustCurve,commands);
            assert(all(upper>=lower-cfg.manualThrustMap.maximumThrustErrorGrams*ThrustStandThrustMap.NewtonPerGram), ...
                'ThrustMap:VoltageDirection','Thrust decreased with voltage beyond the fixed error limit.');
        end
        common=[max(records{1}.BusVoltageVolts),min(records{end}.BusVoltageVolts)];
        requested=cfg.manualThrustMap.voltageRangeVolts(:).';
        assert(common(1)<=requested(1) && common(2)>=requested(2),'ThrustMap:VoltageCoverage', ...
            'Measured voltage support common to all commands is %.4g..%.4g V; requested %.4g..%.4g V. Adjust the source during boundary captures to cover the requested measured ESC voltages.', ...
            common,requested);
        map=struct('CommandBoundsUs',[commands(1),commands(end)],'Slices',slices, ...
            'RequestedVoltageRangeVolts',requested,'CommonVoltageRangeVolts',common);
        end

        function thrust = evaluate(command,voltage,map)
        validateattributes(command,{'numeric'},{'finite'});
        validateattributes(voltage,{'numeric'},{'finite','nonnegative'});
        if isscalar(command), command=repmat(command,size(voltage)); end
        if isscalar(voltage), voltage=repmat(voltage,size(command)); end
        assert(numel(command)==numel(voltage),'ThrustMap:QueryShape','Pair each command with its measured voltage.');
        shape=size(command);u=command(:);v=voltage(:);
        assert(all(u>=map.CommandBoundsUs(1) & u<=map.CommandBoundsUs(2)), ...
            'ThrustMap:CommandOutsideCalibration','Command is outside measured thrust-map coverage.');
        thrust=zeros(size(u));
        powered=u>map.CommandBoundsUs(1);
        if any(powered)
            up=u(powered);vp=v(powered);
            volts=zeros(numel(up),numel(map.Slices));forces=volts;
            for index=1:numel(map.Slices)
                volts(:,index)=reshape(ppval(map.Slices(index).VoltageCurve,up),[],1);
                forces(:,index)=reshape(ppval(map.Slices(index).ThrustCurve,up),[],1);
            end
            assert(all(vp>=volts(:,1) & vp<=volts(:,end)), ...
                'ThrustMap:VoltageOutsideCalibration', ...
                'Measured command/voltage pair is outside calibrated support; voltage extrapolation is prohibited.');
            lower=min(sum(vp>=volts,2),numel(map.Slices)-1);
            rows=(1:numel(up)).';
            left=sub2ind(size(volts),rows,lower);right=sub2ind(size(volts),rows,lower+1);
            fraction=(vp-volts(left))./(volts(right)-volts(left));
            thrust(powered)=forces(left)+(forces(right)-forces(left)).*fraction;
        end
        thrust=reshape(thrust,shape);
        end

        function shifted = shift_commands(map,offset)
        shifted=map;
        shifted.CommandBoundsUs=map.CommandBoundsUs-offset;
        for index=1:numel(map.Slices)
            shifted.Slices(index).ThrustCurve.breaks=map.Slices(index).ThrustCurve.breaks-offset;
            shifted.Slices(index).VoltageCurve.breaks=map.Slices(index).VoltageCurve.breaks-offset;
            shifted.Slices(index).DeadbandUpperCommandUs=map.Slices(index).DeadbandUpperCommandUs-offset;
        end
        end

        function expression = expression(map)
        pieces=cell(1,numel(map.Slices));
        for index=1:numel(map.Slices)
            slice=map.Slices(index);
            pieces{index}=sprintf('struct(''ThrustCurve'',mkpp(%s,%s),''VoltageCurve'',mkpp(%s,%s))', ...
                mat2str(slice.ThrustCurve.breaks,17),mat2str(slice.ThrustCurve.coefs,17), ...
                mat2str(slice.VoltageCurve.breaks,17),mat2str(slice.VoltageCurve.coefs,17));
        end
        literal=sprintf('struct(''CommandBoundsUs'',%s,''Slices'',[%s])', ...
            mat2str(map.CommandBoundsUs,17),strjoin(pieces,','));
        expression=sprintf('ThrustStandThrustMap.evaluate(command,voltage,%s)',literal);
        end
    end
end
