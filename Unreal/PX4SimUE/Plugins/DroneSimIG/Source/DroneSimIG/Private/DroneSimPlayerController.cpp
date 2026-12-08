#include "DroneSimPlayerController.h"

#include "Components/InputComponent.h"
#include "DroneSimIgSubsystem.h"
#include "DroneSimVehiclePawn.h"
#include "InputCoreTypes.h"

using px4link::ig::Command;

void ADroneSimPlayerController::SetupInputComponent()
{
	Super::SetupInputComponent();
	InputComponent->BindKey(EKeys::F, IE_Pressed, this, &ADroneSimPlayerController::ToggleFreeze);
	InputComponent->BindKey(EKeys::G, IE_Pressed, this, &ADroneSimPlayerController::ToggleGnss);
	InputComponent->BindKey(EKeys::W, IE_Pressed, this, &ADroneSimPlayerController::ToggleWind);
	InputComponent->BindKey(EKeys::C, IE_Pressed, this, &ADroneSimPlayerController::CycleCamera);
}

void ADroneSimPlayerController::ToggleFreeze()
{
	bFrozen = !bFrozen;
	GetWorld()->GetSubsystem<UDroneSimIgSubsystem>()->SendCommand(bFrozen ? Command::Freeze : Command::Unfreeze);
}

void ADroneSimPlayerController::ToggleGnss()
{
	bGnssOff = !bGnssOff;
	GetWorld()->GetSubsystem<UDroneSimIgSubsystem>()->SendCommand(bGnssOff ? Command::GnssOff : Command::GnssOn);
}

void ADroneSimPlayerController::ToggleWind()
{
	bWind = !bWind;
	GetWorld()->GetSubsystem<UDroneSimIgSubsystem>()->SendCommand(Command::SetWind, 0.0, bWind ? 8.0 : 0.0, 0.0);
}

void ADroneSimPlayerController::CycleCamera()
{
	if (ADroneSimVehiclePawn* P = Cast<ADroneSimVehiclePawn>(GetPawn())) P->CycleCamera();
}
