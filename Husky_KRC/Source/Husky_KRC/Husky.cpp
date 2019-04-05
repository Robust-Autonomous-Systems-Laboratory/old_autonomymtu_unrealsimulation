// Fill out your copyright notice in the Description page of Project Settings.

#include "Husky.h"
#include "ConstructorHelpers.h"
#include "Materials/Material.h"

// Sets default values
AHusky::AHusky()
{
 	// Set this pawn to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = true;

	// BUILD ALL THE THINGS
	// Er, setup all the components of the Husky
	// Base Link will be our RootComponent
	// BIG TODO: Potentially load Static Meshes and materials in the editor and not in code.
	// Since we're not deploying as a game, it might be okay, but the Unreal Docs recommend not doing it this way.
	UStaticMeshComponent* baseLink = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Base Link"));
	RootComponent = baseLink;
	baseLink->SetSimulatePhysics(true);
	baseLink->SetCollisionProfileName(TEXT("BlockAll"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> baseLinkMesh(TEXT("StaticMesh'/Game/Husky/Meshes/base_link.base_link'"));
	if (baseLinkMesh.Succeeded()) {
		baseLink->SetStaticMesh(baseLinkMesh.Object);
	}
	static ConstructorHelpers::FObjectFinder<UMaterial> blackMaterial(TEXT("Material'/Game/Husky/Materials/Black.Black'"));
	if (blackMaterial.Succeeded()) {
		baseLink->SetMaterial(0, blackMaterial.Object);
	}

	// Others coming soon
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

