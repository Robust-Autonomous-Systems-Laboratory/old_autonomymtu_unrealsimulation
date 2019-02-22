// Fill out your copyright notice in the Description page of Project Settings.

#include "Lidar.h"
#include "Components/StaticMeshComponent.h"
#include "ConstructorHelpers.h"

// Sets default values
ALidar::ALidar()
{
 	// Set this actor to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = true;

	lidarComponent = CreateDefaultSubobject<USceneComponent>(TEXT("LiDAR"));
	lidarComponent->SetupAttachment(RootComponent);

	UStaticMeshComponent* cylinder = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Cylinder"));
	cylinder->SetupAttachment(lidarComponent);
	static ConstructorHelpers::FObjectFinder<UStaticMesh> cylinderMesh(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
	if (cylinderMesh.Succeeded()) {
		cylinder->SetStaticMesh(cylinderMesh.Object);
		cylinder->SetRelativeScale3D(FVector(0.25, 0.25, 0.25));
	}

	startTrace = CreateDefaultSubobject<UArrowComponent>(TEXT("Start Trace Location"));
	startTrace->SetupAttachment(lidarComponent);
	startTrace->SetRelativeLocation(FVector(55.0, 0.0, 0.0));

	endTrace = CreateDefaultSubobject<UArrowComponent>(TEXT("End Trace Location"));
	endTrace->SetupAttachment(lidarComponent);
	endTrace->SetRelativeLocation(FVector(55.0, 0.0, 0.0));
}

// Called when the game starts or when spawned
void ALidar::BeginPlay()
{
	Super::BeginPlay();
	
}

// Called every frame
void ALidar::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

}

