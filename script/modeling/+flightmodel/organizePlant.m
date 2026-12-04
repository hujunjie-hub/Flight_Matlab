function organizePlant
%ORGANIZEPLANT Keep each dynamics equation in the one reusable RK4 RHS.
rhs='FMT_PlantRHS';
open_system(rhs);
flightmodel.inlineReferences(rhs,rhs);
plant='FMT_QuadPlant';
open_system(plant);
flightmodel.inlineReferences(plant,plant,{'FMT_QuadPlantStep'});
end
