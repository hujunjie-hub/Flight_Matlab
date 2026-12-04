% Model workspace source for the QUAD_X4 Plant and its reusable dynamics model.
plant = plant_simulation_data;
PlantParameters = plant.PlantParameters;
PlantState0 = plant.PlantState0;
WrenchMatrix = plant.WrenchMatrix;
MotorKf = plant.MotorKf;
MotorTau = plant.MotorTau;
MotorMinN = plant.MotorMinN;
MotorMaxN = plant.MotorMaxN;
PlantStepS = plant.PlantStepS;
GravityMps2 = plant.GravityMps2;
clear plant
