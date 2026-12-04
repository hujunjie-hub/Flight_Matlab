function build_mbd_plant_mex
%BUILD_MBD_PLANT_MEX Build the historical Plant gateways for comparison.
root=flight_startup;
mexDir=fullfile(root,'work','mex');
if ~isfolder(mexDir),mkdir(mexDir);end
addpath(mexDir);
for name={'fmt_ground_sfun','fmt_rigid_sfun','fmt_normalize_sfun'}
    source=fullfile(root,'lib','sil','plant',[name{1} '.c']);
    mex('-R2018a','-silent',source,'-outdir',mexDir);
end
end
