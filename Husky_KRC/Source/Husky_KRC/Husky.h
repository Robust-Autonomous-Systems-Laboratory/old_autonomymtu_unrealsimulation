// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "GameFramework/SpringArmComponent.h"
#include "Materials/Material.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "Husky.generated.h"

UCLASS()
class HUSKY_KRC_API AHusky : public APawn
{
	GENERATED_BODY()
	
public:
	// Sets default values for this pawn's properties
	AHusky();

protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;

public:	
	// Called every frame
	virtual void Tick(float DeltaTime) override;

	// Called to bind functionality to input
	virtual void SetupPlayerInputComponent(class UInputComponent* PlayerInputComponent) override;

private:
	// Helper method for setting up the wheels
	void setupWheel(UStaticMeshComponent* wheel, UPhysicsConstraintComponent* phys, FName wheelName, FName physName, FVector pos, UStaticMesh* mesh, UMaterial* mat);
	// All the components
	// TODO: See how many of these need to be held on to
	// base_link will be RootComponent
	// Currently skipping husky cam
	USpringArmComponent* springArm;
	UCameraComponent* externalCam, *onboardCam;
	UStaticMeshComponent* topChassis, *wheelFL, *wheelFR, *wheelRL, *wheelRR, *frontBumper, *rearBumper, *topPlate, *topFrame, *vn100, *vlp, *emlid;
	UPhysicsConstraintComponent* wheelphysFL, *wheelphysFR, *wheelphysRL, *wheelphysRR;
};
