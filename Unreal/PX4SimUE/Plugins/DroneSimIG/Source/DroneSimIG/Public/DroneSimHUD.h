#pragma once

#include "CoreMinimal.h"
#include "GameFramework/HUD.h"
#include "DroneSimHUD.generated.h"

UCLASS()
class DRONESIMIG_API ADroneSimHUD : public AHUD
{
	GENERATED_BODY()
public:
	virtual void DrawHUD() override;
};
