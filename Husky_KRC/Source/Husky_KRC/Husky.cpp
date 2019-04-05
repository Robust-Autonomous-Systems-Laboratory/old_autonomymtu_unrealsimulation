// Fill out your copyright notice in the Description page of Project Settings.

#include "Husky.h"
#include "ConstructorHelpers.h"

// Sets default values
AHusky::AHusky()
{
 	// Set this pawn to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = true;

	// --- SOME CONSTANTS ---
	// The Block All Collision Profile/Preset
	static FName blockAll = TEXT("BlockAll");

	// BIG TODO: Potentially load Static Meshes and materials in the editor and not in code.
	// Since we're not deploying as a game, it might be okay, but the Unreal Docs recommend not doing it this way.

	// The various Static Meshes that we use
	static ConstructorHelpers::FObjectFinder<UStaticMesh>   baseLinkMesh(TEXT("StaticMesh'/Game/Husky/Meshes/base_link.base_link'"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> topChassisMesh(TEXT("StaticMesh'/Game/Husky/Meshes/top_chassis.top_chassis'"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh>      wheelMesh(TEXT("StaticMesh'/Game/Husky/Meshes/wheel.wheel'"));

	// The various Materials that we use
	static ConstructorHelpers::FObjectFinder<UMaterial>  blackMaterial(TEXT("Material'/Game/Husky/Materials/Black.Black'"));
	static ConstructorHelpers::FObjectFinder<UMaterial> yellowMaterial(TEXT("Material'/Game/Husky/Materials/HuskyYellow.HuskyYellow'"));

	// --- THE COMPONENTS ---
	// Base Link will be our RootComponent
	UStaticMeshComponent* baseLink = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Base Link"));
	RootComponent = baseLink;
	baseLink->SetSimulatePhysics(true);
	baseLink->SetCollisionProfileName(blockAll);
	if (baseLinkMesh.Succeeded()) {
		baseLink->SetStaticMesh(baseLinkMesh.Object);
	}
	if (blackMaterial.Succeeded()) {
		baseLink->SetMaterial(0, blackMaterial.Object);
	}

	// Spring Arm with External Camera
	springArm = CreateDefaultSubobject<USpringArmComponent>(TEXT("Camera Spring Arm"));
	springArm->SetupAttachment(RootComponent);
	springArm->SetRelativeLocation(FVector(0.0F, 0.0F, 50.0F));
	springArm->bUsePawnControlRotation = true;
	externalCam = CreateDefaultSubobject<UCameraComponent>(TEXT("External Camera"));
	externalCam->SetupAttachment(springArm);
	externalCam->bUsePawnControlRotation = true;

	// Top Chassis
	topChassis = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Top Chassis"));
	topChassis->SetupAttachment(RootComponent);
	topChassis->SetEnableGravity(false);
	if (topChassisMesh.Succeeded()) {
		topChassis->SetStaticMesh(topChassisMesh.Object);
	}
	if (yellowMaterial.Succeeded()) {
		topChassis->SetMaterial(0, yellowMaterial.Object);
	}

	// Wheels!
	// These are all the same except for positions. Hence why we use a method.
	setupWheel(wheelFR, wheelphysFR, TEXT("Wheel FR"), TEXT("Wheel Physics FR"), FVector( 25.6F,  28.54F, 3.282F), wheelMesh.Object, blackMaterial.Object);
	setupWheel(wheelFL, wheelphysFL, TEXT("Wheel FL"), TEXT("Wheel Physics FL"), FVector( 25.6F, -28.54F, 3.282F), wheelMesh.Object, blackMaterial.Object);
	setupWheel(wheelRR, wheelphysRR, TEXT("Wheel RR"), TEXT("Wheel Physics RR"), FVector(-25.6F,  28.54F, 3.282F), wheelMesh.Object, blackMaterial.Object);
	setupWheel(wheelRL, wheelphysRL, TEXT("Wheel RL"), TEXT("Wheel Physics RL"), FVector(-25.6F, -28.54F, 3.282F), wheelMesh.Object, blackMaterial.Object);

	// Others coming soon
}

FORCEINLINE void AHusky::setupWheel(UStaticMeshComponent* wheel, UPhysicsConstraintComponent* phys, FName wheelName, FName physName, FVector pos, UStaticMesh* mesh, UMaterial* mat) {
	// Wheel itself
	wheel = CreateDefaultSubobject<UStaticMeshComponent>(wheelName);
	wheel->SetupAttachment(RootComponent);
	wheel->SetRelativeLocation(pos);
	wheel->SetSimulatePhysics(true);
	wheel->SetMassOverrideInKg(NAME_None, 1.8F);
	wheel->SetEnableGravity(false);
	// The !! thing is what the Success() method does on the FObjectFinder does. So just do it here.
	if (!!mesh) {
		wheel->SetStaticMesh(mesh);
	}
	if (!!mat) {
		wheel->SetMaterial(0, mat);
	}

	// Physics Constraint
	phys = CreateDefaultSubobject<UPhysicsConstraintComponent>(physName);
	phys->SetupAttachment(RootComponent);
	phys->SetRelativeLocation(wheel->RelativeLocation); // Using this instead of pos because idk, it feels more right.
	phys->SetHiddenInGame(true);
	// We know that our RootComponent is a UStaticMeshComponent, which is a UPrimitiveComponent.
	phys->SetConstrainedComponents(dynamic_cast<UPrimitiveComponent*>(RootComponent), NAME_None, wheel, NAME_None);
	phys->SetDisableCollision(true);
	phys->ConstraintInstance.ProfileInstance.ProjectionLinearTolerance = 0.2F;
	phys->ConstraintInstance.ProfileInstance.ProjectionAngularTolerance = 0.0F;
	phys->SetAngularSwing1Limit(EAngularConstraintMotion::ACM_Locked, 45.0F);
	phys->SetAngularTwistLimit(EAngularConstraintMotion::ACM_Locked, 45.0F);
}

// Called when the game starts or when spawned
void AHusky::BeginPlay()
{
	Super::BeginPlay();
	
}

// Called every frame
void AHusky::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

}

// Called to bind functionality to input
void AHusky::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent)
{
	Super::SetupPlayerInputComponent(PlayerInputComponent);

}

