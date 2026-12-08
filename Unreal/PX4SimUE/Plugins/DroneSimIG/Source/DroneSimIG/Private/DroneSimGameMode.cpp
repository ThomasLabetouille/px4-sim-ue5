#include "DroneSimGameMode.h"

#include "Components/DirectionalLightComponent.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/SkyAtmosphereComponent.h"
#include "Components/SkyLightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "DroneSimHUD.h"
#include "DroneSimPlayerController.h"
#include "DroneSimVehiclePawn.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "GameFramework/PlayerStart.h"
#include "HAL/PlatformTime.h"
#include "Kismet/GameplayStatics.h"
#include "Misc/CommandLine.h"
#include "UnrealClient.h"

ADroneSimGameMode::ADroneSimGameMode()
{
	PrimaryActorTick.bCanEverTick = true;
	DefaultPawnClass = ADroneSimVehiclePawn::StaticClass();
	HUDClass = ADroneSimHUD::StaticClass();
	PlayerControllerClass = ADroneSimPlayerController::StaticClass();
}

AActor* ADroneSimGameMode::ChoosePlayerStart_Implementation(AController* Player)
{
	if (AActor* Found = Super::ChoosePlayerStart_Implementation(Player)) return Found;
	// The empty engine map has no player start: create one at the home point.
	FActorSpawnParameters P;
	P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	return GetWorld()->SpawnActor<APlayerStart>(FVector(0, 0, 50), FRotator::ZeroRotator, P);
}

AActor* ADroneSimGameMode::SpawnShape(const TCHAR* Mesh, const FVector& Loc, const FVector& Scale, const TCHAR* Material)
{
	AStaticMeshActor* A = GetWorld()->SpawnActor<AStaticMeshActor>(Loc, FRotator::ZeroRotator);
	if (!A) return nullptr;
	A->GetStaticMeshComponent()->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, Mesh));
	if (Material) A->GetStaticMeshComponent()->SetMaterial(0, LoadObject<UMaterialInterface>(nullptr, Material));
	A->SetActorScale3D(Scale);
	A->GetStaticMeshComponent()->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	return A;
}

void ADroneSimGameMode::BuildScene()
{
	UWorld* W = GetWorld();
	// Ground: 4 km square with the engine grid material (1 m cells), which makes speed readable.
	SpawnShape(TEXT("/Engine/BasicShapes/Plane.Plane"), FVector(0, 0, 0), FVector(4000, 4000, 1),
	           TEXT("/Engine/EngineMaterials/WorldGridMaterial.WorldGridMaterial"));
	// Home pad and the corners of the reference missions (quad: 20 m square, plane: 400 m square).
	SpawnShape(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"), FVector(0, 0, 1), FVector(2, 2, 0.02));
	for (const FVector2D& C : {FVector2D(20, 0), FVector2D(20, 20), FVector2D(0, 20)})
		SpawnShape(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"), FVector(C.X * 100, C.Y * 100, 500), FVector(0.1, 0.1, 10));
	for (const FVector2D& C : {FVector2D(400, 0), FVector2D(400, 400), FVector2D(0, 400)})
		SpawnShape(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"), FVector(C.X * 100, C.Y * 100, 3000), FVector(1, 1, 60));

	AActor* Env = W->SpawnActor<AActor>();
	USceneComponent* EnvRoot = NewObject<USceneComponent>(Env, TEXT("EnvRoot"));
	Env->SetRootComponent(EnvRoot);
	EnvRoot->RegisterComponent();

	UDirectionalLightComponent* Sun = NewObject<UDirectionalLightComponent>(Env, TEXT("Sun"));
	Sun->SetupAttachment(EnvRoot);
	Sun->SetWorldRotation(FRotator(-35.f, 35.f, 0.f));
	Sun->SetIntensity(8.f);
	Sun->SetAtmosphereSunLight(true);
	Sun->RegisterComponent();

	USkyAtmosphereComponent* Sky = NewObject<USkyAtmosphereComponent>(Env, TEXT("Sky"));
	Sky->SetupAttachment(EnvRoot);
	Sky->RegisterComponent();

	USkyLightComponent* SkyLight = NewObject<USkyLightComponent>(Env, TEXT("SkyLight"));
	SkyLight->SetupAttachment(EnvRoot);
	SkyLight->bRealTimeCapture = true;
	SkyLight->SetMobility(EComponentMobility::Movable);
	SkyLight->RegisterComponent();
	SkyLight->RecaptureSky();

	UExponentialHeightFogComponent* Fog = NewObject<UExponentialHeightFogComponent>(Env, TEXT("Fog"));
	Fog->SetupAttachment(EnvRoot);
	Fog->SetFogDensity(0.004f);
	Fog->RegisterComponent();
}

void ADroneSimGameMode::BeginPlay()
{
	Super::BeginPlay();
	BuildScene();
	StartWallTime = FPlatformTime::Seconds();
	FParse::Value(FCommandLine::Get(), TEXT("IgShotAfter="), ShotAfter);
	FParse::Value(FCommandLine::Get(), TEXT("IgQuitAfter="), QuitAfter);
	FParse::Value(FCommandLine::Get(), TEXT("IgShotPath="), ShotPath);
}

void ADroneSimGameMode::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	const double Elapsed = FPlatformTime::Seconds() - StartWallTime;
	if (ShotAfter >= 0.0 && !bShotTaken && Elapsed >= ShotAfter)
	{
		bShotTaken = true;
		FScreenshotRequest::RequestScreenshot(ShotPath.IsEmpty() ? FString(TEXT("ig_capture.png")) : ShotPath, true, false);
		UE_LOG(LogTemp, Log, TEXT("DroneSimIG: screenshot requested (%s)"), *ShotPath);
	}
	if (QuitAfter >= 0.0 && Elapsed >= QuitAfter)
	{
		QuitAfter = -1.0;
		if (APlayerController* PC = UGameplayStatics::GetPlayerController(this, 0)) PC->ConsoleCommand(TEXT("quit"));
	}
}
