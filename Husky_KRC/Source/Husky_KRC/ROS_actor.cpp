// Fill out your copyright notice in the Description page of Project Settings.
// Standard Includes
#include <algorithm>

// ROS Includes
#include "ROS_actor.h"
#include "ROSTime.h"
#include "ROSIntegration/Classes/RI/Topic.h"
#include "ROSIntegration/Classes/ROSIntegrationGameInstance.h"
#include "ROSIntegration/Public/std_msgs/String.h"
#include "ROSIntegration/Public/sensor_msgs/PointCloud2.h"



// Sets default values
AROS_actor::AROS_actor()
{
 	// Set this actor to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = true;

}

// Called when the game starts or when spawned
void AROS_actor::BeginPlay()
{
	Super::BeginPlay();

}

// Called every frame
void AROS_actor::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

}

// String message function
void AROS_actor::stringMsg(FString message, FString TopicName, FString frame_id)
{
	// Initialize a topic
	UTopic *ExampleTopic = NewObject<UTopic>(UTopic::StaticClass());
	UROSIntegrationGameInstance* rosinst = Cast<UROSIntegrationGameInstance>(GetGameInstance());
	ExampleTopic->Init(rosinst->ROSIntegrationCore, TopicName, TEXT("std_msgs/String"));

	// (Optional) Advertise the topic
	ExampleTopic->Advertise();

	// Publish a string to the topic
	TSharedPtr<ROSMessages::std_msgs::String> StringMessage(new ROSMessages::std_msgs::String(message));
	ExampleTopic->Publish(StringMessage);
		
}

// pointCloud2 message function
void AROS_actor::pointCloud2Msg(float &float1,float &char1, float &char2, float &char3, float &char4, const float &data, FString TopicName, FString frame_id, int cloudSize, int cloudCount)
{
	// Initialize a topic
	UTopic *ExampleTopic = NewObject<UTopic>(UTopic::StaticClass());
	UROSIntegrationGameInstance* rosinst = Cast<UROSIntegrationGameInstance>(GetGameInstance());
	//void Init(UROSIntegrationCore *Ric, FString Topic, FString MessageType, int32 QueueSize = 10);
	ExampleTopic->Init(rosinst->ROSIntegrationCore, TopicName, TEXT("sensor_msgs/PointCloud2"), 1);

	// (Optional) Advertise the topic
	ExampleTopic->Advertise();

	// Create an instance of our point cloud message
	TSharedPtr<ROSMessages::sensor_msgs::PointCloud2> PointCloud2Message(new ROSMessages::sensor_msgs::PointCloud2());
	
	//-------------------Message header creation and population-----------//
	
    // Create a ROS time instance
	// FROSTime(unsigned long Sec, unsigned long Nsec)
	TSharedPtr<FROSTime> timeNow(new FROSTime());
	
	// Create a header instance
	TSharedPtr<ROSMessages::std_msgs::Header> localHeader(new ROSMessages::std_msgs::Header((uint32)cloudCount, *timeNow, frame_id));
	
	
    // Create our data fields array
	namespace ptCld2 = ROSMessages::sensor_msgs;
	ptCld2::PointCloud2::PointField pointDataField[3] = {{"x",0,ptCld2::PointCloud2::PointField::EType::FLOAT32,1},
														{"y",4,ptCld2::PointCloud2::PointField::EType::FLOAT32,1},
														{"z",8,ptCld2::PointCloud2::PointField::EType::FLOAT32,1}};//,
														//{"intensity",16,ptCld2::PointCloud2::PointField::EType::FLOAT32,1},
														//{"ring",20,ptCld2::PointCloud2::PointField::EType::UINT16,1}};
	
	// Data fields
	PointCloud2Message->fields = TArray<ptCld2::PointCloud2::PointField>(pointDataField, 3);
	
	// Because the size of the array passed in is x followed by y followed by z. (i.e. 3 times to big)
	cloudSize = cloudSize/3;
	
	cloudSize = std::max((size_t)1,(size_t)cloudSize);
	
	// Is the data bigendian
	PointCloud2Message->is_bigendian = false;
	PointCloud2Message->point_step = 12;
	PointCloud2Message->row_step = (uint32)cloudSize*(PointCloud2Message->point_step);//(PointCloud2Message->width)*(PointCloud2Message->point_step);
	
	// Set the height and width of the message
	PointCloud2Message->height = 1;
	PointCloud2Message->width = (uint32)cloudSize;//(PointCloud2Message->row_step)/(PointCloud2Message->point_step);
	
	
	// True if there are no invalid points
	PointCloud2Message->is_dense = false;
	
	// Header(uint32 seq, FROSTime time, FString frame_id)
	PointCloud2Message->header = *localHeader;
	
	// Now apply data
	//char* dataPTR = TCHAR_TO_ANSI(*data);
	//unsigned char *pFloat = reinterpret_cast<unsigned char *>(&yourFloatVar)
	
	float data2[12] = {1,2,3,-1,2,3,1,-2,3,-1,-2,3};
	
	float *floatData = const_cast<float*>(&data); //<-----Valid at this point..............
	
	PointCloud2Message->data_ptr = reinterpret_cast<const uint8*>(floatData);
	//PointCloud2Message->data_ptr = reinterpret_cast<const uint8*>(data2);
	
	uint8 *test3 = const_cast<uint8*>(PointCloud2Message->data_ptr);
	float *test4 = reinterpret_cast<float*>(test3);

	ExampleTopic->Publish(PointCloud2Message);
	float1 = (float)data2[0];
	char1 = (float)floatData[0];
	char2 = (float)floatData[1];
	char3 = (float)floatData[2];
	char4 = (float)PointCloud2Message->data_ptr[3];
		
}