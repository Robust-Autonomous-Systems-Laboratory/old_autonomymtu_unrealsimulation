// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Kismet/BlueprintFunctionLibrary.h"
#include "ROS_actor.generated.h"

UCLASS()
class HUSKY_KRC_API AROS_actor : public AActor
{
	GENERATED_BODY()
	
	// Activate our String publisher
	UFUNCTION(BlueprintCallable, Category="String Publisher")
	virtual void stringMsg(FString message, FString TopicName, FString frame_id);
	
	// pointCloud2 publisher. Data port expects vector in x,y,z order concatenated.
	UFUNCTION(BlueprintCallable, Category="pointCloud2 Publisher")
	virtual void pointCloud2Msg(const float &data, FString TopicName, FString frame_id, int cloudSize, int cloudSeq);
	
	// Activate our Twist Subscriber Function
	UFUNCTION(BlueprintCallable, Category="Twist Subscriber")
	virtual void twistMsgSub(FString TopicName, FVector &angular, FVector &linear);

	// GPS position publisher. X Y Z position in FVector
	UFUNCTION(BlueprintCallable, Category="GPS position Publisher")	
	virtual void gpsOdomMsg(const FVector &position, FString TopicName, FString frame_id, int msgSeq);
	
public:	
	// Sets default values for this actor's properties
	AROS_actor();
	
	// Called every frame
	virtual void Tick(float DeltaTime) override;

protected:
	// Called when the game starts or when spawned
	virtual void BeginPlay() override;
	
	UFUNCTION(BlueprintImplementableEvent, Category = Twister)
	void OnTwistMessage(const FVector& linear, const FVector& angular);

private:	

	

};
