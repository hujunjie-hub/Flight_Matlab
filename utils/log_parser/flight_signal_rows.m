function rows = flight_signal_rows(signal)
%FLIGHT_SIGNAL_ROWS Normalize scalar, vector and column-vector timeseries.
data = signal.Data;
count = numel(signal.Time);
if signal.IsTimeFirst
    rows = reshape(data,count,[]);
else
    rows = reshape(data,[],count).';
end
end
