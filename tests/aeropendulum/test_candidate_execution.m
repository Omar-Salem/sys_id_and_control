function tests = test_candidate_execution
tests=functiontests(localfunctions);
end

function testCachedCandidatesAreNotRefitted(testCase)
spec=struct('Name',"cached",'Family',"fixture",'Fit',@(~) error('Fixture:UnexpectedFit','Must reuse checkpoint.'));
cached=struct('State',"Failed",'Failure',struct('Name',"cached",'Message',"saved outcome"));
settings=struct('MinimumValidationFitPercent',0,'ResidualMaximumLagSamples',5);
[outcomes,~]=model_fitting.non_linear.NonlinearCandidateExecutor.run(spec,[],[],settings,false, ...
    InitialOutcomes={cached},MaximumCandidateSeconds=1);
verifyEqual(testCase,outcomes,{cached});
end

function testCheckpointMatchesDataAndRejectsChangedSignature(testCase)
path=[tempname '.mat'];cleanup=onCleanup(@() remove_checkpoint(path)); %#ok<NASGU>
data=iddata((1:20)',(21:40)',.1);
signature=struct('Training',data,'Source',"version one");
checkpoint=execution.CandidateCheckpoint(path,signature,2);
outcome=struct('State',"Failed",'Failure',struct('Name',"fixture",'Message',"test"));
checkpoint.completed(2,outcome);
resumed=execution.CandidateCheckpoint(path,signature,2);
verifyEqual(testCase,resumed.Outcomes{2},outcome);
signature.Source="changed";
fresh=execution.CandidateCheckpoint(path,signature,2);
verifyTrue(testCase,all(cellfun(@isempty,fresh.Outcomes)));
end

function testCandidateTimeoutPreservesCompletedCandidate(testCase)
assumeTrue(testCase,~isempty(ver('parallel')) && license('test','Distrib_Computing_Toolbox'));
pool=gcp('nocreate');
if isempty(pool)
 pool=parpool('Processes',2);
 cleanup=onCleanup(@() delete(pool)); %#ok<NASGU>
end
u=sin((1:200)'*.19);
y=filter([0 .1],[1 -.9],u);
data=iddata(y,u,.1);
specs=[struct('Name',"fast",'Family',"fixture",'Fit',@delayed_fast_model), ...
 struct('Name',"slow",'Family',"fixture",'Fit',@slow_model), ...
 struct('Name',"queued",'Family',"fixture",'Fit',@queued_model)];
settings=struct('MinimumValidationFitPercent',0,'ResidualMaximumLagSamples',5);
completed=cell(3,1);
outcomes=model_fitting.non_linear.NonlinearCandidateExecutor.run(specs,data,data,settings,true, ...
    MaximumCandidateSeconds=8,Completed=@record);
verifyEqual(testCase,outcomes{1}.State,"Accepted");
verifyEqual(testCase,outcomes{2}.State,"Failed");
verifyEqual(testCase,outcomes{3}.State,"Accepted");
verifyTrue(testCase,contains(outcomes{2}.Failure.Message,'exceeded'));
verifyFalse(testCase,any(cellfun(@isempty,completed)));
    function record(index,outcome)
        completed{index}=outcome;
    end
end

function model=delayed_fast_model(data)
pause(3);
model=fast_model(data);
end

function model=queued_model(data)
% Queue wait is excluded from the per-candidate execution budget.
pause(6);
model=fast_model(data);
end

function model=fast_model(~)
model=idpoly(1,[0 .1],1,1,[1 -.9],0,.1);
end

function model=slow_model(data)
pause(30);
model=fast_model(data);
end

function remove_checkpoint(path)
if isfile(path), delete(path); end
if isfile([path '.tmp.mat']), delete([path '.tmp.mat']); end
end
