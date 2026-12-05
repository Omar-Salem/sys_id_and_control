classdef EncoderEdgeReplayTest < matlab.unittest.TestCase
    methods (Test)
        function recordedReversalsPreservePositionAndInvalidateMixedDirectionPeriods(testCase)
        root = fileparts(which('setup_sys_id_paths'));
        folder = tempname; mkdir(folder);
        testCase.addTeardown(@() rmdir(folder,'s'));
        source = fullfile(root,'tests','helpers','EncoderEdgeReplay.cpp');
        include = fullfile(root,'firmware','sensors','encoder','src');
        mex('-R2018a','-silent',['-I' include],source,'-outdir',folder,'-output','encoder_edge_replay');
        addpath(folder); testCase.addTeardown(@() rmpath(folder));
        capture = load(hardware_fixture('encoder/quadrature_reversals.mat'));
        testCase.assertClass(capture.States,'uint8');
        testCase.assertClass(capture.TimestampsUs,'uint32');
        testCase.assertClass(capture.ReferenceCounts,'int64');
        testCase.assertNotEmpty(capture.ReturnIndices,'Independently verified physical returns are required.');
        testCase.assertNotEmpty(capture.RevolutionIntervals,'Marked full revolutions are required to verify scaling.');
        [counts,periods,valid,directions] = encoder_edge_replay(capture.States,capture.TimestampsUs,true);
        testCase.verifyEqual(counts,capture.ReferenceCounts-capture.ReferenceCounts(1));
        testCase.verifyEqual(counts(capture.ReturnIndices(:,1)),counts(capture.ReturnIndices(:,2)));
        cfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_position','config.json'));
        testCase.verifyEqual(capture.CountsPerRevolution,cfg.outputs(1).encoder.countsPerRevolution);
        revolutions = capture.RevolutionIntervals;
        testCase.verifyEqual(double(counts(revolutions(:,2))-counts(revolutions(:,1))), ...
            revolutions(:,3)*capture.CountsPerRevolution);
        edges = find(diff(capture.ReferenceCounts)~=0)+1;
        steps = sign(diff(capture.ReferenceCounts)); steps = steps(edges-1);
        reversed = edges([false;diff(steps)~=0]);
        testCase.assertNotEmpty(reversed,'The real capture must exercise direction changes.');
        testCase.verifyFalse(any(valid(reversed)));
        testCase.verifyEqual(periods(reversed),zeros(size(reversed),'uint32'));
        testCase.verifyEqual(directions(edges),int8(steps));
        transitionsPerCycle = 4;
        for edgeIndex = transitionsPerCycle+1:numel(edges)
            current = edges(edgeIndex);
            if ~valid(current), continue; end
            previous = edges(edgeIndex-transitionsPerCycle);
            testCase.verifyEqual(capture.States(current),capture.States(previous));
            testCase.verifyEqual(periods(current), ...
                capture.TimestampsUs(current)-capture.TimestampsUs(previous));
            testCase.verifyEqual(steps(edgeIndex-transitionsPerCycle:edgeIndex), ...
                repmat(steps(edgeIndex),transitionsPerCycle+1,1));
        end

        [counts,periods,valid,directions] = encoder_edge_replay(capture.States,capture.TimestampsUs,false);
        rising = find(diff(bitget(capture.States,2))==1)+1;
        testCase.assertGreaterThan(numel(rising),1,'Recorded A rising edges are required.');
        risingDirections = int8(1-2*double(bitget(capture.States(rising),1)));
        testCase.verifyEqual(counts(rising),cumsum(int64(risingDirections),'native'));
        testCase.verifyEqual(directions(rising),risingDirections);
        sameDirection = risingDirections(2:end)==risingDirections(1:end-1);
        testCase.assertTrue(any(~sameDirection),'Recorded A rising edges must include reversals.');
        expectedPeriods = diff(capture.TimestampsUs(rising));
        expectedPeriods(~sameDirection) = 0;
        testCase.verifyEqual(periods(rising(2:end)),expectedPeriods);
        testCase.verifyFalse(valid(rising(1)));
        testCase.verifyEqual(valid(rising(2:end)),sameDirection);
        velocityCfg = config.ProjectConfig.build_cfg(fullfile(root,'sys_id','plants','dc_motor_velocity','config.json'));
        testCase.verifyEqual(velocityCfg.outputs(1).encoder.countsPerRevolution, ...
            capture.CountsPerRevolution);
        end
    end
end
