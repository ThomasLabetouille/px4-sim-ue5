#include "DroneSimVehiclePawn.h"

#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "DrawDebugHelpers.h"
#include "DroneSimIgSubsystem.h"
#include "Engine/StaticMesh.h"
#include "GameFramework/SpringArmComponent.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "UObject/ConstructorHelpers.h"

ADroneSimVehiclePawn::ADroneSimVehiclePawn()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PostPhysics;

	Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
	SetRootComponent(Root);
	Body = CreateDefaultSubobject<USceneComponent>(TEXT("Body"));
	Body->SetupAttachment(Root);

	// Multirotor (iris-like, Unreal axes: X forward, Y right, Z up, cm)
	const FLinearColor Orange(0.9f, 0.35f, 0.05f), Dark(0.05f, 0.05f, 0.06f), Light(0.85f, 0.85f, 0.88f);
	QuadParts.Add(AddShape(TEXT("QuadBody"), TEXT("/Engine/BasicShapes/Cube.Cube"), FVector(0, 0, 0), FVector(0.22, 0.14, 0.07), Orange, false));
	QuadParts.Add(AddShape(TEXT("QuadArmA"), TEXT("/Engine/BasicShapes/Cube.Cube"), FVector(0, 0, 2), FVector(0.03, 0.52, 0.02), Dark, false, FRotator(0, 31, 0)));
	QuadParts.Add(AddShape(TEXT("QuadArmB"), TEXT("/Engine/BasicShapes/Cube.Cube"), FVector(0, 0, 2), FVector(0.03, 0.50, 0.02), Dark, false, FRotator(0, -31, 0)));
	const FVector RotorPos[4] = {FVector(13, 22, 4), FVector(-13, -20, 4), FVector(13, -22, 4), FVector(-13, 20, 4)};
	for (int32 i = 0; i < 4; ++i)
	{
		UStaticMeshComponent* R = AddShape(*FString::Printf(TEXT("Rotor%d"), i), TEXT("/Engine/BasicShapes/Cylinder.Cylinder"), RotorPos[i],
		                                   FVector(0.25, 0.03, 0.005), Dark, false);
		Rotors.Add(R);
		QuadParts.Add(R);
	}
	// Fixed wing (Aerosonde-like: span 2.9 m)
	PlaneParts.Add(AddShape(TEXT("Fuselage"), TEXT("/Engine/BasicShapes/Cube.Cube"), FVector(0, 0, 0), FVector(1.7, 0.18, 0.18), Light, true));
	PlaneParts.Add(AddShape(TEXT("Wing"), TEXT("/Engine/BasicShapes/Cube.Cube"), FVector(10, 0, 6), FVector(0.22, 2.9, 0.03), Orange, true));
	PlaneParts.Add(AddShape(TEXT("Stab"), TEXT("/Engine/BasicShapes/Cube.Cube"), FVector(-78, 0, 4), FVector(0.18, 0.8, 0.02), Orange, true));
	PlaneParts.Add(AddShape(TEXT("Fin"), TEXT("/Engine/BasicShapes/Cube.Cube"), FVector(-80, 0, 20), FVector(0.2, 0.02, 0.32), Orange, true));
	Propeller = AddShape(TEXT("Prop"), TEXT("/Engine/BasicShapes/Cube.Cube"), FVector(88, 0, 0), FVector(0.02, 0.5, 0.04), Dark, true);
	PlaneParts.Add(Propeller);

	// PX4 estimate, drawn as a small green sphere (attached to the root, placed in world space).
	Ekf2Marker = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Ekf2Marker"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Sphere(TEXT("/Engine/BasicShapes/Sphere.Sphere"));
	Ekf2Marker->SetStaticMesh(Sphere.Object);
	Ekf2Marker->SetupAttachment(Root);
	Ekf2Marker->SetUsingAbsoluteLocation(true);
	Ekf2Marker->SetUsingAbsoluteRotation(true);
	Ekf2Marker->SetWorldScale3D(FVector(0.15));
	Ekf2Marker->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Ekf2Marker->SetVisibility(false);

	SpringArm = CreateDefaultSubobject<USpringArmComponent>(TEXT("SpringArm"));
	SpringArm->SetupAttachment(Root);
	SpringArm->TargetArmLength = 450.f;
	SpringArm->SetRelativeRotation(FRotator(-15.f, 0.f, 0.f));
	SpringArm->bDoCollisionTest = false;
	SpringArm->bEnableCameraLag = true;
	SpringArm->CameraLagSpeed = 6.f;
	SpringArm->bInheritRoll = false;
	SpringArm->bInheritPitch = false;
	Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
	Camera->SetupAttachment(SpringArm);
	Camera->FieldOfView = 75.f;
	RotorAngles.Init(0.f, 4);
}

UStaticMeshComponent* ADroneSimVehiclePawn::AddShape(const TCHAR* Name, const TCHAR* Mesh, const FVector& Loc, const FVector& Scale,
                                                     const FLinearColor& Color, bool bPlane, const FRotator& Rot)
{
	ConstructorHelpers::FObjectFinder<UStaticMesh> M(Mesh);
	UStaticMeshComponent* C = CreateDefaultSubobject<UStaticMeshComponent>(Name);
	C->SetStaticMesh(M.Object);
	C->SetupAttachment(Body);
	C->SetRelativeLocation(Loc);
	C->SetRelativeRotation(Rot);
	C->SetRelativeScale3D(Scale);
	C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	C->ComponentTags.Add(bPlane ? FName("plane") : FName("quad"));
	C->ComponentTags.Add(FName(*FString::Printf(TEXT("color:%f,%f,%f"), Color.R, Color.G, Color.B)));
	return C;
}

void ADroneSimVehiclePawn::BeginPlay()
{
	Super::BeginPlay();
	UMaterialInterface* Base = LoadObject<UMaterialInterface>(nullptr, TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
	TArray<UStaticMeshComponent*> All = QuadParts;
	All.Append(PlaneParts);
	All.Add(Ekf2Marker);
	for (UStaticMeshComponent* C : All)
	{
		if (!Base) break;
		FLinearColor Color(0.1f, 0.8f, 0.2f);  // EKF2 marker: green
		for (const FName& Tag : C->ComponentTags)
		{
			FString S = Tag.ToString();
			if (S.RemoveFromStart(TEXT("color:")))
			{
				TArray<FString> P;
				S.ParseIntoArray(P, TEXT(","));
				if (P.Num() == 3) Color = FLinearColor(FCString::Atof(*P[0]), FCString::Atof(*P[1]), FCString::Atof(*P[2]));
			}
		}
		UMaterialInstanceDynamic* MID = UMaterialInstanceDynamic::Create(Base, this);
		MID->SetVectorParameterValue(TEXT("Color"), Color);
		C->SetMaterial(0, MID);
	}
	ApplyVehicleType(0);
}

void ADroneSimVehiclePawn::ApplyVehicleType(int32 Type)
{
	if (Type == CurrentType) return;
	CurrentType = Type;
	for (UStaticMeshComponent* C : QuadParts) C->SetVisibility(Type == 0);
	for (UStaticMeshComponent* C : PlaneParts) C->SetVisibility(Type == 1);
	SpringArm->TargetArmLength = Type == 1 ? 1400.f : 450.f;
}

void ADroneSimVehiclePawn::CycleCamera()
{
	CameraMode = static_cast<EDroneSimCamera>((static_cast<uint8>(CameraMode) + 1) % 3);
}

void ADroneSimVehiclePawn::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	const UDroneSimIgSubsystem* Ig = GetWorld()->GetSubsystem<UDroneSimIgSubsystem>();
	if (!Ig || !Ig->GetState().bValid) return;
	const FDroneSimState& S = Ig->GetState();
	ApplyVehicleType(S.VehicleType);

	// Pose from the host. The actor itself never yaws: only the body does, so the chase camera can
	// follow the heading smoothly through the spring arm.
	SetActorLocation(S.LocationCm);
	Body->SetWorldRotation(S.Rotation);

	// Rotors and propeller spin at a visible fraction of the simulated speed (rad/s -> deg).
	if (S.VehicleType == 0)
	{
		for (int32 i = 0; i < Rotors.Num() && i < S.Actuators.Num(); ++i)
		{
			const float Dir = (i < 2) ? 1.f : -1.f;
			RotorAngles[i] = FMath::Fmod(RotorAngles[i] + Dir * S.Actuators[i] * DeltaSeconds * 3.f, 360.f);
			Rotors[i]->SetRelativeRotation(FRotator(0.f, RotorAngles[i], 0.f));
		}
	}
	else if (Propeller && S.Actuators.Num() >= 4)
	{
		RotorAngles[0] = FMath::Fmod(RotorAngles[0] + S.Actuators[3] * 2000.f * DeltaSeconds, 360.f);
		Propeller->SetRelativeRotation(FRotator(0.f, 0.f, RotorAngles[0]));
	}

	Ekf2Marker->SetVisibility(S.bEkf2Valid);
	if (S.bEkf2Valid) Ekf2Marker->SetWorldLocation(S.Ekf2LocationCm);

	switch (CameraMode)
	{
	case EDroneSimCamera::Chase:
		SpringArm->SetUsingAbsoluteRotation(true);
		SpringArm->SetWorldRotation(FRotator(-15.f, S.Rotation.Yaw, 0.f));
		Camera->SetRelativeLocation(FVector::ZeroVector);
		Camera->SetRelativeRotation(FRotator::ZeroRotator);
		break;
	case EDroneSimCamera::TopDown:
		SpringArm->SetUsingAbsoluteRotation(true);
		SpringArm->SetWorldRotation(FRotator(-89.f, 0.f, 0.f));
		break;
	case EDroneSimCamera::GroundStation:
	{
		// Fixed observer 15 m behind the home point, looking at the vehicle.
		const FVector Eye(-1500.f, -300.f, 170.f);
		Camera->SetWorldLocation(Eye);
		Camera->SetWorldRotation((S.LocationCm - Eye).Rotation());
		break;
	}
	}
	DrawTrails();
}

void ADroneSimVehiclePawn::DrawTrails() const
{
	const UDroneSimIgSubsystem* Ig = GetWorld()->GetSubsystem<UDroneSimIgSubsystem>();
	const TArray<FVector>& T = Ig->GetTruthTrail();
	for (int32 i = 1; i < T.Num(); ++i) DrawDebugLine(GetWorld(), T[i - 1], T[i], FColor(255, 140, 20), false, -1.f, 0, 3.f);
	const TArray<FVector>& E = Ig->GetEkf2Trail();
	for (int32 i = 1; i < E.Num(); ++i) DrawDebugLine(GetWorld(), E[i - 1], E[i], FColor(40, 220, 60), false, -1.f, 0, 2.f);
}
