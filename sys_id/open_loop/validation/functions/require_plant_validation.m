function evidence = require_plant_validation(cfg,path,resultVariable)
% Require the explicitly named saved verdict before identification can acquire.
arguments
    cfg struct
    path (1,1) string
    resultVariable (1,1) string
end
assert(isfile(path),'PlantValidation:EvidenceRequired', ...
    'Passed validation evidence is required before identification. Run this plant''s validation script: %s',path);
try
    saved = load(path,'cfg','validationSavedAt',resultVariable);
    result = saved.(resultVariable);
    passed = result.Passed;
    savedConfig = saved.cfg;
    savedAt = saved.validationSavedAt;
catch failure
    error('PlantValidation:InvalidEvidence', ...
        'Validation evidence is incomplete or unreadable. Rerun this plant''s validation script: %s\n%s', ...
        path,failure.message);
end
assert(islogical(passed) && isscalar(passed) && passed, ...
    'PlantValidation:ValidationFailed', ...
    'Saved validation did not pass. Resolve the validation failure and rerun validation before identification: %s',path);
assert(isequaln(savedConfig,cfg),'PlantValidation:ConfigurationChanged', ...
    'The active resolved configuration differs from saved validation. Rerun validation with the active configuration: %s',path);
assert(isdatetime(savedAt) && isscalar(savedAt) && ~isnat(savedAt), ...
    'PlantValidation:InvalidEvidence','Validation needs a valid save timestamp. Rerun validation: %s',path);
try
    for report = [result.Repeatability,result.PoweredRepeatability]
        if report.QualificationRequired
            qualification = report.Qualification;
            minimumFit = cfg.identification.modelSelection.minimumValidationFitPercent;
            fits = qualification.FitPercentByExperiment;
            assert(qualification.Passed && qualification.RequiredFitPercent==minimumFit && ...
                numel(fits)==report.Settings.RunCount && all(isfinite(fits)) && all(fits>=minimumFit), ...
                'PlantValidation:RepeatabilityFailed', ...
                'Saved repeatability must pass the configured identification-fit requirement on every recorded run.');
        end
    end
catch failure
    error('PlantValidation:RepeatabilityQualificationRequired', ...
        'Saved validation needs the current repeatability qualification. Rerun this plant''s validation script: %s\n%s', ...
        path,failure.message);
end
assert(ismember('FirmwareIdentity',fieldnames(result)), ...
    'PlantValidation:FirmwareIdentityRequired', ...
    'Saved validation has no verified firmware identity. Build/upload matching open-loop firmware and rerun validation: %s',path);
expected = acquisition.FirmwareProtocol.expected_firmware(cfg.mcu);
identity = acquisition.FirmwareProtocol.validate_firmware_fingerprint( ...
    unicode2native(char(result.FirmwareIdentity.Fingerprint),'UTF-8'),expected);
evidence = struct('Path',path,'SavedAt',savedAt,'FirmwareIdentity',identity);
fprintf('Identification prerequisite passed: matching validation saved %s (%s).\n',string(savedAt),path);
end
