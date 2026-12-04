# KF-GINS-Matlab in Flight

The bundled GPL-3.0 source is from [i2Nav-WHU/KF-GINS-Matlab](https://github.com/i2Nav-WHU/KF-GINS-Matlab/tree/021ad5385c6000dae2c70b59c91bd2303f45b55e).
The corresponding editable source for the embedded MATLAB Function charts is in this directory and in `kfgins_block_script.m`. The upstream files and the license are retained in `upstream`.

- `InsMech` and its math dependencies retain the upstream two-sample strapdown mechanization. Its output starts as a copy of the previous state so MATLAB Coder preserves the initialized field order.
- The model builder adapts `Initialize`, `InsPropagate` and `ErrorFeedback` to fixed 22-state and 19-noise dimensions by appending the Flight barometer bias and its process noise.
- The streaming wrapper implements GNSS antenna position and velocity updates, barometric relative altitude, tilt-compensated magnetic heading, innovation validation and Joseph covariance updates. It exports Flight NED, NB and FRD signals and accepted-measurement counts.
- The MATLAB integration processes observations on the incoming sample epoch. Flight firmware's delayed-observation replay, PPS/time-service and live driver admission are outside this simulation model.
