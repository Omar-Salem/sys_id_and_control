classdef ThrustStandScaleVerification
    % Verify scale accuracy before any MCU connection; no actuator callbacks.
    methods (Static)
        function result = run(masses,resolution,io,path)
        validateattributes(masses,{'numeric'},{'vector','finite','positive','increasing'});
        validateattributes(resolution,{'numeric'},{'scalar','positive','finite'});
        assert(numel(masses)>=2 && min(masses)>=10*resolution,'ThrustScale:ReferenceMasses', ...
            'Use at least two distinct known masses, each at least ten scale increments, spanning the intended thrust range.');
        result=struct('Passed',false,'KnownMassesGrams',masses(:),'ScaleResolutionGrams',resolution, ...
            'VerifiedRangeGrams',[0 max(masses)],'Attempts',{{}},'Checks',table);
        persist();
        for attempt=1:3
            io.Tare();
            expected=[0;masses(:);0];
            record=struct('ExpectedGrams',expected,'ReadingsGrams',nan(numel(expected),3), ...
                'ReadingTimesSeconds',nan(numel(expected),3),'Passed',false);
            result.Attempts{end+1,1}=record;
            for level=1:numel(expected)
                io.PlaceMass(expected(level));
                for sample=1:3
                    io.Wait(2);
                    record.ReadingsGrams(level,sample)=io.ReadReading(sprintf( ...
                        'Known %.3f g: reading %d/3 (g)',expected(level),sample));
                    record.ReadingTimesSeconds(level,sample)=io.Clock();
                    result.Attempts{end}=record;persist();
                end
            end
            measured=median(record.ReadingsGrams,2);
            errorGrams=abs(measured-expected);
            spread=range(record.ReadingsGrams,2);
            allowed=2*resolution*ones(size(expected));
            timed=all(diff(record.ReadingTimesSeconds,1,2)>=2,2);
            passed=all(isfinite(record.ReadingsGrams),2) & timed & errorGrams<=allowed & spread<=allowed;
            result.Checks=table(expected,measured,errorGrams,spread,allowed,passed, ...
                'VariableNames',{'KnownGrams','MeasuredGrams','ErrorGrams','SpreadGrams','AllowedGrams','Passed'});
            result.Passed=all(passed);
            record.Passed=result.Passed;result.Attempts{end}=record;persist();
            disp(result.Checks);
            if result.Passed
                fprintf('Scale verified over 0..%.0f g.\n',max(masses));
                return
            end
            fprintf('Scale verification failed. Check/calibrate the scale before retry %d/3.\n',attempt+1);
        end
        error('ThrustScale:VerificationFailed','Known-weight verification failed. Results saved; MCU was not connected.');
            function persist()
                scaleVerification=result; %#ok<NASGU>
                save(path,'scaleVerification','-v7.3');
            end
        end
    end
end
