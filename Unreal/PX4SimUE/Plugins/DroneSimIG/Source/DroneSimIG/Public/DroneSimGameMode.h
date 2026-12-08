// Builds the scene in code (ground, sun, sky, fog, markers) on an empty engine map, so that the
// repository holds no binary asset. Also supports scripted captures for automated visual checks:
//   -IgShotAfter=SECONDS -IgShotPath=FILE.png -IgQuitAfter=SECONDS
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "DroneSimGameMode.generated.h"

UCLASS()
class DRONESIMIG_API ADroneSimGameMode : public AGameModeBase
{
	GENERATED_BODY()

public:
	ADroneSimGameMode();
	virtual void BeginPlay() override;
	virtual void Tick(float DeltaSeconds) override;
	virtual AActor* ChoosePlayerStart_Implementation(AController* Player) override;

private:
	void BuildScene();
	AActor* SpawnShape(const TCHAR* Mesh, const FVector& Loc, const FVector& Scale, const TCHAR* Material = nullptr);

	double StartWallTime = 0.0;
	double ShotAfter = -1.0, QuitAfter = -1.0;
	FString ShotPath;
	bool bShotTaken = false;
};
