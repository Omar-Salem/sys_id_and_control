function outcomes = run_candidates(evaluate,failed,outcomes,useParallel,limit,completed)
pending=find(cellfun(@isempty,outcomes));
if isempty(pending), return; end
if ~useParallel
    assert(isinf(limit),'CandidateExecutor:TimeoutRequiresWorkers', ...
        'A finite candidate runtime limit requires process workers.');
    for index=pending(:).'
        outcomes{index}=evaluate_job(evaluate,failed,index);
        completed(index,outcomes{index});
    end
    return
end
pool=gcp('nocreate');
if isempty(pool), pool=parpool('Processes'); end
assert(~isa(pool,'parallel.ThreadPool'),'CandidateExecutor:ProcessPoolRequired', ...
    'Candidate execution requires a process pool.');
futures=parallel.FevalFuture.empty;
cleanups=cell(numel(pending),1);
for position=1:numel(pending)
    futures(position)=parfeval(pool,@evaluate_job,1,evaluate,failed,pending(position));
    job=futures(position); cleanups{position}=onCleanup(@() cancel(job));
end
done=false(size(pending));
while ~all(done)
    for position=find(~done(:).')
        future=futures(position);
        if isfinite(limit) && strcmp(future.State,'running') && seconds(future.RunningDuration)>=limit
            cancel(future);
            index=pending(position);
            outcomes{index}=failed(index,sprintf('Exceeded %.1f seconds; cancellation requested.',limit));
            completed(index,outcomes{index}); done(position)=true;
            cleanups{position}=[];
        end
    end
    active=find(~done);
    if isempty(active), break; end
    try
        [position,outcome]=fetchNext(futures(active),.05);
    catch exception
        position=find([futures(active).Read],1);
        if isempty(position), rethrow(exception); end
        outcome=failed(pending(active(position)),exception.message);
    end
    if ~isempty(position)
        position=active(position); index=pending(position);
        outcomes{index}=outcome; completed(index,outcome);
        done(position)=true; cleanups{position}=[];
    end
    drawnow;
end
end

function outcome = evaluate_job(evaluate,failed,index)
try
    outcome=evaluate(index);
catch exception
    outcome=failed(index,exception.message);
end
end
