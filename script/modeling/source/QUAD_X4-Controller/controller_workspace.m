% Assemble the internal vectors from named tuning fields in the local MAT file.
cfg = load(fullfile(fileparts(which('controller_model_init')), 'control_default_config.mat'));
So3Parameters = [cfg.MassKg;cfg.GravityMps2;cfg.RatePeriodS;cfg.So3GainPerS(:);cfg.BodyRateLimitRadps(:)];
RateParameters = [cfg.RatePeriodS;cfg.BodyInertiaKgM2(:);cfg.RateKp(:);cfg.RateKd(:); ...
    cfg.RateKi(:);cfg.RateIntegralLimitNm(:);cfg.RateCutoffHz;cfg.RateAntiWindupPerS(:)];
MpcWeights = [cfg.MpcQ(:);cfg.MpcQFinal(:);cfg.MpcR(:);cfg.MpcS(:)];
MpcLimits = [cfg.MpcPeriodS;cfg.AccelerationMin(:);cfg.AccelerationMax(:);cfg.MpcJerkLimit(:); ...
    cfg.GravityMps2;cfg.MpcThrustPerMass(:);cfg.MpcTiltTangentSquared;cfg.MpcStateMin(:);cfg.MpcStateMax(:)];
ActuatorLimits = [cfg.MotorMinN(:);cfg.MotorMaxN(:);cfg.MotorStepLimitN(:)];
Effectiveness = cfg.Effectiveness;
AllocationInverse = Effectiveness\eye(4);
PositionKp = cfg.PositionKp;
VelocityKd = cfg.VelocityKd;
AccelerationMin = cfg.AccelerationMin;
AccelerationMax = cfg.AccelerationMax;
clear cfg
