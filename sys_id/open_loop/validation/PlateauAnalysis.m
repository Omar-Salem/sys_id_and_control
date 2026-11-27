classdef PlateauAnalysis
    methods (Static)
        function stats = summarize(samples)
        % Each column is one window; drift is the fitted change over that window.
        count=size(samples,1);
        drift=nan(1,size(samples,2));
        noise=zeros(1,size(samples,2));
        if count>=2
            time=(0:count-1)';
            for index=1:size(samples,2)
                line=polyfit(time,samples(:,index),1);
                drift(index)=abs(line(1))*(count-1);
                residual=samples(:,index)-polyval(line,time);
                noise(index)=signals.robust_standard_deviation(residual(:), 1);
            end
        end
        stats=struct('Mean',mean(samples,1),'Median',median(samples,1), ...
            'RobustSigma',signals.robust_standard_deviation(samples, 1),'DetrendedSigma',noise, ...
            'Span',diff(prctile(samples,[5 95],1),1,1),'DriftSpan',drift);
        end
    end
end
