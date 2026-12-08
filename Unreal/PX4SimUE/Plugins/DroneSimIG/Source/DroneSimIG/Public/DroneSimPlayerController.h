// Instructor station: keys send commands to the host (freeze, GNSS outage, wind), C cycles cameras.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/PlayerController.h"
#include "DroneSimPlayerController.generated.h"

UCLASS()
class DRONESIMIG_API ADroneSimPlayerController : public APlayerController
{
	GENERATED_BODY()
protected:
	virtual void SetupInputComponent() override;
private:
	void ToggleFreeze();
	void ToggleGnss();
	void ToggleWind();
	void CycleCamera();
	bool bFrozen = false, bGnssOff = false, bWind = false;
};
