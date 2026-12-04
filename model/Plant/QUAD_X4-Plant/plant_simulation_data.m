function config = plant_simulation_data(overrides)
%PLANT_SIMULATION_DATA Combine the airframe snapshot and local Plant tuning.
arguments
    overrides (1,1) struct = struct
end
folder = fileparts(mfilename('fullpath'));
config = load(fullfile(folder,'plant_default_config.mat'));
settings = jsondecode(fileread(fullfile(folder,'vehicle_model.yaml')));
if isfield(settings,'identified_parameters')
    fitted = settings.identified_parameters;
    for name = string(fieldnames(overrides)).'
        fitted.(name) = overrides.(name);
    end
    overrides = fitted;
end

% Keep the Flight airframe values in the MAT file. The editable local file
% owns the simulated aerodynamics, ground contact and initial state.
p = config.PlantParameters;
p(11) = settings.motor_thrust_coefficient_n_s2;
p(13:15) = settings.drag_ned_kgps(:);
p(16:22) = [settings.rate_damping_nm_s;settings.ground_stiffness_npm; ...
    settings.ground_damping_ns_pm;settings.ground_down_m;settings.contact_lever_frd_m(:)];
p(24:26) = [settings.skid_half_span_m(:);settings.ground_friction];
for name = string(fieldnames(overrides)).'
    value = overrides.(name);
    switch name
        case "MassKg"
            validateattributes(value,{'double'},{'scalar','real','finite','positive'});
            p(1) = value;
        case "InertiaKgM2"
            validateattributes(value,{'double'},{'size',[3 3],'real','finite'});
            assert(issymmetric(value) && all(eig(value)>0),'Flight:PlantInertia', ...
                'InertiaKgM2 must be symmetric positive definite.');
            p(2:10) = value(:);
        case "MotorThrustCoefficient"
            validateattributes(value,{'double'},{'scalar','real','finite','positive'});
            p(11) = value;
        case "MotorTimeConstantS"
            validateattributes(value,{'double'},{'scalar','real','finite','positive'});
            p(12) = value;
            config.MotorTau = value;
        case "DragNEDKgPerS"
            validateattributes(value,{'double'},{'vector','numel',3,'real','finite','nonnegative'});
            p(13:15) = value(:);
        case "RateDampingNmS"
            validateattributes(value,{'double'},{'scalar','real','finite','nonnegative'});
            p(16) = value;
        otherwise
            error('Flight:PlantParameter','Unknown Plant parameter %s.',name);
    end
end
config.PlantParameters = p;
config.MotorKf = p(11);
config.PlantState0 = settings.plant_state0(:);
end
