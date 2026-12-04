function [stable,contact] = GroundEvidence(velocity,acceleration,navReady,ground)
%#codegen
contact = (ground == 1);
stable = navReady && contact && all(isfinite(velocity)) && isfinite(acceleration) && ...
    hypot(velocity(1),velocity(2)) <= 0.20 && abs(velocity(3)) <= 0.15 && ...
    abs(acceleration) <= 0.50;
end
