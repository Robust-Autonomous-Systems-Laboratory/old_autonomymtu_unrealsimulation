// Fill out your copyright notice in the Description page of Project Settings.

#include "ReadWriteFile.h"
#include "FileHelper.h"
#include "Paths.h"

bool UReadWriteFile::LoadText(FString FileName, FString& SaveText)
{
	return FFileHelper::LoadFileToString(SaveText, *(FPaths::GameDir() + FileName));
}

bool UReadWriteFile::SaveText(FString SaveText, FString FileName)
{
	return FFileHelper::SaveStringToFile(SaveText, *(FPaths::GameDir() + FileName));
}



